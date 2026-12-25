# Copyright 2026 Enactic, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Tests for the node's event loop."""

import datetime
import itertools
from unittest import mock

import numpy as np
import pyarrow as pa
import pytest

from dora_openarm.main import QPOS_TYPE, parse_args, run


# Unix time in nanoseconds, like time.time_ns(). The driver sends commands
# from this time, and observations are made 1 second later.
_TIMESTAMP = (
    int(datetime.datetime(2026, 1, 1, tzinfo=datetime.timezone.utc).timestamp())
    * 1_000_000_000
)
_OBSERVATION_TIMESTAMP = _TIMESTAMP + 1_000_000_000


class _Node:
    """Yields the given events and records the outputs."""

    def __init__(self, events):
        self.events = events
        self.outputs = []

    def __iter__(self):
        return iter(self.events)

    def send_output(self, output_id, data, metadata):
        self.outputs.append((output_id, data.to_pylist(), metadata))


class _Driver:
    """Sends targets clipped to [-1, 1], except for the targets in `rejected`.

    Fails to start if `started` is False. A target in `unsafe` latches a
    safety stop: no target is sent until the next start.
    """

    def __init__(self, started=True, rejected=(), unsafe=()):
        self.started = started
        self.rejected = rejected
        self.unsafe = unsafe
        self.safety_stop_reason = None
        # Whether each stop ran the stop trajectory.
        self.stops = []
        self._clock = itertools.count(_TIMESTAMP)
        self.last_command = np.zeros(8)
        self.last_command_dispatch_timestamp_ns = None

    def start(self):
        self.safety_stop_reason = None
        # The startup motion sends the current position.
        self.last_command_dispatch_timestamp_ns = next(self._clock)
        return self.started

    def stop(self, *, run_trajectory=True):
        self.stops.append(run_trajectory)

    def fetch_position(self, refresh=True):
        return np.zeros(8)

    def send_position(self, position):
        if any(np.array_equal(position, target) for target in self.unsafe):
            self.safety_stop_reason = "Joint 4 delta is too large"
        if self.safety_stop_reason is not None:
            return False
        if any(np.array_equal(position, target) for target in self.rejected):
            return False
        self.last_command = np.clip(position, -1, 1)
        self.last_command_dispatch_timestamp_ns = next(self._clock)
        return True


def _input(event_id, value=pa.array([]), **metadata):
    return {"type": "INPUT", "id": event_id, "value": value, "metadata": metadata}


def _move(position, **metadata):
    value = pa.array([{"qpos": position}], type=QPOS_TYPE)
    return _input("move_position", value, **metadata)


def _run(events, argv, driver):
    node = _Node(events)
    # Don't depend on the STOP environment variable.
    args = parse_args(["--stop", *argv])
    # Use a fixed wall-clock time.
    with mock.patch("time.time_ns", return_value=_OBSERVATION_TIMESTAMP):
        run(node, args, lambda name: driver)
    return node.outputs


def test_commanded_position():
    """commanded_position reports the target that the driver sent last."""
    outputs = _run(
        [
            _input("request_position", tag="startup"),
            _move([2.0] * 8),
            _input("request_position", tag="move"),
        ],
        ["--no-align", "--start-on-startup"],
        _Driver(),
    )
    assert outputs == [
        ("status", ["started"], {"start_epoch": 1}),
        (
            "position",
            [{"qpos": [0.0] * 8}],
            {
                "tag": "startup",
                "start_epoch": 1,
                "observation_timestamp": _OBSERVATION_TIMESTAMP,
            },
        ),
        (
            "commanded_position",
            [{"qpos": [0.0] * 8}],
            {
                "tag": "startup",
                "start_epoch": 1,
                "observation_timestamp": _OBSERVATION_TIMESTAMP,
                "dispatch_timestamp": _TIMESTAMP,
            },
        ),
        (
            "position",
            [{"qpos": [0.0] * 8}],
            {
                "tag": "move",
                "start_epoch": 1,
                "observation_timestamp": _OBSERVATION_TIMESTAMP,
            },
        ),
        # The driver clipped the target.
        (
            "commanded_position",
            [{"qpos": [1.0] * 8}],
            {
                "tag": "move",
                "start_epoch": 1,
                "observation_timestamp": _OBSERVATION_TIMESTAMP,
                "dispatch_timestamp": _TIMESTAMP + 1,
            },
        ),
    ]


def test_status_metadata():
    """Status keeps the input metadata except for the timestamp."""
    timestamp = datetime.datetime(2026, 1, 1, tzinfo=datetime.timezone.utc)
    outputs = _run(
        [
            _input("command", pa.array(["start"]), tag="start", timestamp=timestamp),
            _move([0.0] * 8, tag="move", timestamp=timestamp),
            _input("command", pa.array(["stop"]), tag="stop", timestamp=timestamp),
        ],
        ["--align"],
        _Driver(),
    )
    assert outputs == [
        ("status", ["stopped"], {"start_epoch": 0}),
        ("status", ["started"], {"tag": "start", "start_epoch": 1}),
        ("status", ["aligned"], {"tag": "move", "start_epoch": 1}),
        ("status", ["stopping"], {"tag": "stop", "start_epoch": 1}),
        ("status", ["stopped"], {"tag": "stop", "start_epoch": 1}),
    ]


def test_stop_status():
    """A started arm is `stopping` until the driver has stopped it."""
    node = _Node(
        [
            _input("command", pa.array(["start"])),
            _input("command", pa.array(["stop"]), tag="first"),
            _input("command", pa.array(["stop"]), tag="second"),
        ]
    )
    driver = _Driver()
    # The statuses published before the driver stops the arm.
    before_stop = []
    driver.stop = lambda: before_stop.extend(value for _, value, _ in node.outputs)
    run(node, parse_args(["--stop", "--no-align"]), lambda name: driver)
    assert before_stop == [["stopped"], ["started"], ["stopping"]]
    assert node.outputs[3:] == [
        ("status", ["stopped"], {"tag": "first", "start_epoch": 1}),
        # There is no arm to stop: nothing to wait for.
        ("status", ["stopped"], {"tag": "second", "start_epoch": 1}),
    ]


def test_start_failure():
    """A failed start keeps the arm stopped and the epoch unchanged."""
    outputs = _run(
        [
            _input("command", pa.array(["start"])),
            _input("request_position"),
            _move([0.5] * 8),
        ],
        ["--no-align"],
        _Driver(started=False),
    )
    assert outputs == [
        # The initial status.
        ("status", ["stopped"], {"start_epoch": 0}),
        # The status after the start command.
        ("status", ["stopped"], {"start_epoch": 0}),
    ]


def test_quit():
    """A quit stops the arm as a stop does, then ends the node."""
    driver = _Driver()
    outputs = _run(
        [
            _input("command", pa.array(["quit"]), tag="quit"),
            _input("command", pa.array(["start"])),
        ],
        ["--no-align", "--start-on-startup"],
        driver,
    )
    assert outputs == [
        ("status", ["started"], {"start_epoch": 1}),
        ("status", ["stopping"], {"tag": "quit", "start_epoch": 1}),
        ("status", ["stopped"], {"tag": "quit", "start_epoch": 1}),
    ]
    assert driver.stops == [True]


def test_error_disables_motors():
    """An error while handling an input disables the motors without motion."""
    driver = _Driver()
    driver.fetch_position = mock.Mock(side_effect=RuntimeError("CAN is down"))
    with pytest.raises(RuntimeError, match="CAN is down"):
        _run(
            [_input("request_position"), _move([0.5] * 8)],
            ["--no-align", "--start-on-startup"],
            driver,
        )
    assert driver.stops == [False]


def test_safety_stop():
    """A safety stop is an error until the arm is started again."""
    outputs = _run(
        [
            _move([0.25] * 8),
            _move([5.0] * 8),
            _move([0.5] * 8),
            _input("request_position"),
            _input("command", pa.array(["start"])),
            _move([0.75] * 8),
            _input("request_position"),
        ],
        ["--no-align", "--start-on-startup"],
        _Driver(unsafe=[[5.0] * 8]),
    )
    assert [
        (data, metadata)
        for output_id, data, metadata in outputs
        if output_id == "status"
    ] == [
        (["started"], {"start_epoch": 1}),
        (["error"], {"start_epoch": 1, "message": "Joint 4 delta is too large"}),
        (["started"], {"start_epoch": 2}),
    ]
    # The target before the safety stop stays the last sent one; after the
    # restart targets are sent again.
    assert [
        data[0]["qpos"][0]
        for output_id, data, _ in outputs
        if output_id == "commanded_position"
    ] == [0.25, 0.75]


def _commanded_position_metadata(outputs):
    return [
        metadata
        for output_id, _, metadata in outputs
        if output_id == "commanded_position"
    ]


def test_commanded_position_command_metadata():
    """Only the move_position that the driver sent last adds its metadata."""
    outputs = _run(
        [
            _input("request_position"),
            _move(
                [0.25] * 8,
                chunk_id="A",
                timestamp=datetime.datetime(2026, 1, 1, tzinfo=datetime.timezone.utc),
                observation_timestamp=1,
            ),
            _input("request_position"),
            _move([0.5] * 8, chunk_id="B"),
            _input("request_position"),
        ],
        ["--no-align", "--start-on-startup"],
        _Driver(rejected=[[0.5] * 8]),
    )
    assert _commanded_position_metadata(outputs) == [
        # The startup motion has no move_position metadata.
        {
            "start_epoch": 1,
            "observation_timestamp": _OBSERVATION_TIMESTAMP,
            "dispatch_timestamp": _TIMESTAMP,
        },
        # Dora's timestamp is dropped, and observation_timestamp is this
        # node's, not A's.
        {
            "start_epoch": 1,
            "observation_timestamp": _OBSERVATION_TIMESTAMP,
            "chunk_id": "A",
            "dispatch_timestamp": _TIMESTAMP + 1,
        },
        # The driver rejected B, so A is still the last sent command.
        {
            "start_epoch": 1,
            "observation_timestamp": _OBSERVATION_TIMESTAMP,
            "chunk_id": "A",
            "dispatch_timestamp": _TIMESTAMP + 1,
        },
    ]


def test_commanded_position_alignment_metadata():
    """An intermediate alignment step adds its move_position metadata."""
    outputs = _run(
        [
            _move([0.5] * 8, chunk_id="A"),
            _input("request_position"),
        ],
        ["--align", "--start-on-startup"],
        _Driver(),
    )
    assert _commanded_position_metadata(outputs) == [
        {
            "start_epoch": 1,
            "observation_timestamp": _OBSERVATION_TIMESTAMP,
            "chunk_id": "A",
            "dispatch_timestamp": _TIMESTAMP + 1,
        },
    ]


def test_commanded_position_metadata_after_restart():
    """Metadata from a previous session is not added."""
    outputs = _run(
        [
            _move([0.25] * 8, chunk_id="A"),
            _input("command", pa.array(["start"])),
            _input("request_position"),
        ],
        ["--no-align", "--start-on-startup"],
        _Driver(),
    )
    assert _commanded_position_metadata(outputs) == [
        # The new session's startup motion has no move_position metadata.
        {
            "start_epoch": 2,
            "observation_timestamp": _OBSERVATION_TIMESTAMP,
            "dispatch_timestamp": _TIMESTAMP + 2,
        },
    ]

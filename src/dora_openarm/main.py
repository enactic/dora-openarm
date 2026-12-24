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

"""Node to control OpenArm."""

import argparse
import dataclasses
import enum
import dora
import openarm_driver
import os
import pathlib
import time
import pyarrow as pa
import numpy as np


class ArmStatus(str, enum.Enum):
    """Arm control states."""

    STOPPED = "stopped"
    STOPPING = "stopping"
    STARTED = "started"
    ALIGNED = "aligned"
    ERROR = "error"


@dataclasses.dataclass
class AlignState:
    """State for alignment."""

    align_target: np.ndarray = None
    step_limit: float = 0.001


def _align(arm, state, new_position, name, threshold, trigger=None):
    """Safety: Align OpenArm with the position."""
    if trigger == "gripper":  # Check if gripper is active (threshold ~ -10 deg)
        gripper_position = new_position[-1]  # Last value is gripper's position
        if name == "right_arm":
            is_gripping = gripper_position > np.deg2rad(-5)
        elif name == "left_arm":
            is_gripping = gripper_position < np.deg2rad(5)
        if not is_gripping:
            return False

    current_position = np.array(arm.fetch_position(), dtype=np.float32)

    if state.align_target is None:
        state.align_target = current_position.copy()

    def is_aligned(position1, position2):
        return np.all(np.abs(position1[:-1] - position2[:-1]) < threshold)

    # If OpenArm is already aligned, alignment completes once the driver
    # accepts the final target.
    if is_aligned(new_position, current_position):
        return arm.send_position(new_position)
    diff = new_position - state.align_target
    step_move = np.clip(diff, -state.step_limit, state.step_limit)
    next_target = state.align_target + step_move

    # Advance only when the driver accepts the target, so that a rejected
    # step is retried instead of skipped.
    if arm.send_position(next_target):
        state.align_target = next_target

    # Check the physical position on the next command after the arm has moved.
    return False


def _env_flag(name, default=False):
    v = os.getenv(name)
    if v is None:
        return default
    return v.strip().lower() in ("1", "true", "yes", "on")


QPOS_TYPE = pa.struct([("qpos", pa.list_(pa.float32()))])

# Counters openarm_can keeps per interface. They latch, so a consumer that
# wants "during this episode" has to difference them against a baseline of
# its own rather than expect them to fall back to zero.
BUS_TYPE = pa.struct(
    [
        # The only instantaneous field. A bus-off with no auto-restart shows
        # up here; one that auto-restarts only moves the counters.
        ("carrier", pa.bool_()),
        ("bus_off", pa.int64()),
        ("error_passive", pa.int64()),
        ("error_warning", pa.int64()),
        ("ack_error", pa.int64()),
        ("tx_overflow", pa.int64()),
        ("rx_overflow", pa.int64()),
        ("net_down", pa.int64()),
    ]
)

STATE_TYPE = pa.struct(
    [
        ("qpos", pa.list_(pa.float32())),
        ("qvel", pa.list_(pa.float32())),
        ("qtorque", pa.list_(pa.float32())),
        ("tmos", pa.list_(pa.int32())),
        ("trotor", pa.list_(pa.int32())),
        # One entry per motor, in the same order as qpos: the motor's own
        # status nibble by name, or "SILENT" when it has stopped answering.
        ("motor_status", pa.list_(pa.string())),
        ("bus", BUS_TYPE),
    ]
)


_EMPTY_BUS = {
    "carrier": True,
    "bus_off": 0,
    "error_passive": 0,
    "error_warning": 0,
    "ack_error": 0,
    "tx_overflow": 0,
    "rx_overflow": 0,
    "net_down": 0,
}


def build_qpos_output(qpos: np.ndarray) -> pa.Array:
    """Wrap a qpos array as a length-1 StructArray: [{"qpos": [...]}]."""
    return pa.array([{"qpos": qpos}], type=QPOS_TYPE)


def _bus_snapshot(bus: dict) -> dict:
    """Narrow openarm_driver's get_health() bus dict to what `state` publishes.

    get_health() reports every counter openarm_can tracks; `state` only ever
    surfaced the subset an operator acts on, so this keeps that surface
    unchanged rather than growing STATE_TYPE (and every UI reading it) every
    time openarm_driver's own diagnostics grow.
    """
    if not bus:
        return dict(_EMPTY_BUS)
    return {
        "carrier": bus["carrier"],
        "bus_off": bus["bus_off"],
        "error_passive": bus["error_passive"],
        "error_warning": bus["error_warning"],
        "ack_error": bus["ack_error"],
        "tx_overflow": bus["tx_overflow"],
        "rx_overflow": bus["rx_overflow"],
        "net_down": bus["write_net_down"],
    }


def build_state_output(state, health: tuple[list[str], dict]) -> pa.Array:
    """Wrap a state dict as a length-1 StructArray: [{"qpos": [...], ...}].

    `health` is `arm.get_health()`'s return value, forwarded as-is: this
    node reports what openarm_driver already knows and does not read
    openarm_can itself.
    """
    motor_status, bus = health
    bus = _bus_snapshot(bus)
    return pa.array(
        [
            {
                "qpos": state["qpos"],
                "qvel": state["qvel"],
                "qtorque": state["qtorque"],
                "tmos": state["tmos"],
                "trotor": state["trotor"],
                "motor_status": motor_status,
                "bus": bus,
            }
        ],
        type=STATE_TYPE,
    )


def extract_position(value: pa.Array) -> np.ndarray:
    """Read a position from a struct, or a flat array as-is.

    The struct is a length-1 struct containing `qpos` (`[{"qpos": [...]}]`),
    or a legacy struct with one `new_position` row per joint.
    """
    if pa.types.is_struct(value.type):
        if "qpos" in value.type.names:
            value = value.field("qpos")[0].values
        else:
            value = value.field("new_position")
    return np.array(value, dtype=np.float32)


def command_epoch_matches(metadata: dict, start_epoch: int) -> bool:
    """Accept legacy commands or commands addressed to the current start."""
    if "start_epoch" not in metadata:
        return True
    value = metadata["start_epoch"]
    return (
        isinstance(value, int) and not isinstance(value, bool) and value == start_epoch
    )


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Parse the node's command line arguments."""
    parser = argparse.ArgumentParser(description="Control OpenArm")
    parser.add_argument(
        "--side",
        choices=["right", "left"],
        default="right",
        help="right or left",
    )
    parser.add_argument(
        "--config",
        default=None,
        help="The configuration file for this OpenArm",
        type=pathlib.Path,
    )
    parser.add_argument(
        "--can-interface",
        default=None,
        help=(
            "SocketCAN interface, overriding the config. Which interface an "
            "arm is on is a property of the machine rather than of the arm, "
            "so a host that names them differently can be handled without "
            "editing the config (default: the config's)."
        ),
    )
    parser.add_argument(
        "--align-trigger",
        choices=["gripper"],
        default=None,
        help="Alignment trigger: gripper (default: None)",
    )
    parser.add_argument(
        "--align-threshold",
        default=0.1,
        help="Alignment threshold [rad] (default: 0.1)",
        type=float,
    )
    parser.add_argument(
        "--align-delta-limit",
        default=0.001,
        help="Maximum joint delta per alignment command [rad] (default: 0.001).",
        type=float,
    )
    parser.add_argument(
        "--align",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Align to incoming position commands after start (default: enabled).",
    )
    parser.add_argument(
        "--stop",
        action=argparse.BooleanOptionalAction,
        default=_env_flag("STOP", True),
        help="Stop the arm on exit.",
    )
    parser.add_argument(
        "--refresh-every-request",
        action=argparse.BooleanOptionalAction,
        default=_env_flag("REFRESH", True),
        help="Refresh OpenArm on every request to make it more accurate.",
    )
    parser.add_argument(
        "--start-on-startup",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Start the arm on startup.",
    )
    args = parser.parse_args(argv)
    if args.align_delta_limit <= 0.0:
        parser.error("--align-delta-limit must be positive")
    return args


def run(node, args: argparse.Namespace, create_driver):
    """Move to the given position and output the current position.

    `create_driver(name)` creates a new, not yet started, OpenArm driver
    for the arm `name`.
    """
    name = f"{args.side}_arm"
    align_threshold = args.align_threshold
    arm = None
    start_epoch = 0
    ready_status = ArmStatus.ALIGNED if args.align else ArmStatus.STARTED

    def output_metadata(metadata: dict | None = None) -> dict:
        result = dict(metadata or {})
        # Dora supplies the timestamp of an output; the input's would say
        # the output was sent when the input was.
        result.pop("timestamp", None)
        result["start_epoch"] = start_epoch
        return result

    # The dispatch timestamp and metadata of the last move_position whose
    # target the driver sent.
    sent_command = None

    def send_commanded_position(metadata: dict):
        # The driver resets this on start, so it is None until the
        # first position command of this session is dispatched.
        dispatch_timestamp = arm.last_command_dispatch_timestamp_ns
        if dispatch_timestamp is None:
            return
        # Add the metadata only if the last sent target came from a
        # move_position, not from e.g. the driver's startup motion.
        command_metadata = {}
        if sent_command is not None and sent_command[0] == dispatch_timestamp:
            command_metadata = sent_command[1]
        node.send_output(
            "commanded_position",
            build_qpos_output(np.asarray(arm.last_command, dtype=np.float32)),
            {
                **metadata,
                **command_metadata,
                # Keys this node sets take precedence over the command's.
                "start_epoch": metadata["start_epoch"],
                "observation_timestamp": metadata["observation_timestamp"],
                "dispatch_timestamp": dispatch_timestamp,
            },
        )

    align_state = None
    status = ArmStatus.STOPPED

    def start_arm():
        nonlocal arm, start_epoch, align_state, status
        if arm is not None:
            arm.stop()  # Stop the existing session before replacing it
        align_state = None
        status = ArmStatus.STOPPED
        # Re-initialize the arm to ensure a fresh start
        arm = create_driver(name)
        # Keep the failed arm so that a later stop disables its motors.
        if not arm.start():
            return
        start_epoch += 1
        align_state = (
            AlignState(step_limit=args.align_delta_limit) if args.align else None
        )
        status = ArmStatus.STARTED

    try:
        if args.start_on_startup:
            start_arm()
        node.send_output("status", pa.array([status]), output_metadata())
        for event in node:
            if event["type"] != "INPUT":
                continue

            event_id = event["id"]
            if event_id == "command":
                command = event["value"][0].as_py()
                if command == "start":
                    start_arm()
                    node.send_output(
                        "status", pa.array([status]), output_metadata(event["metadata"])
                    )
                elif command in ("stop", "quit"):
                    if arm is not None:
                        # Stopping takes as long as the stop trajectory, and
                        # the node reads no input meanwhile: say so before.
                        status = ArmStatus.STOPPING
                        node.send_output(
                            "status",
                            pa.array([ArmStatus.STOPPING]),
                            output_metadata(event["metadata"]),
                        )
                        arm.stop()
                        arm = None  # Drop the instance to free resources
                    align_state = None
                    status = ArmStatus.STOPPED
                    node.send_output(
                        "status",
                        pa.array([ArmStatus.STOPPED]),
                        output_metadata(event["metadata"]),
                    )
                    if command == "quit":
                        break
            elif event_id == "request_position":
                if status is ArmStatus.STOPPED:
                    continue
                current_position = arm.fetch_position(
                    refresh=args.refresh_every_request,
                )
                snapshot_timestamp = time.time_ns()
                metadata = output_metadata(event["metadata"])
                metadata["observation_timestamp"] = snapshot_timestamp
                node.send_output(
                    "position",
                    build_qpos_output(np.asarray(current_position, dtype=np.float32)),
                    metadata,
                )
                send_commanded_position(metadata)
            elif event_id == "request_state":
                if status is ArmStatus.STOPPED:
                    continue
                state = arm.fetch_state(refresh=args.refresh_every_request)
                health = arm.get_health()
                snapshot_timestamp = time.time_ns()
                metadata = output_metadata(event["metadata"])
                metadata["observation_timestamp"] = snapshot_timestamp
                node.send_output("state", build_state_output(state, health), metadata)
                send_commanded_position(metadata)
            elif event_id == "move_position":
                if status in (ArmStatus.STOPPED, ArmStatus.ERROR):
                    continue
                if not command_epoch_matches(event["metadata"], start_epoch):
                    print(
                        "Ignoring move_position with malformed or stale "
                        f"start_epoch: {event['metadata'].get('start_epoch')!r} "
                        f"(current={start_epoch})",
                        flush=True,
                    )
                    continue
                new_position = extract_position(event["value"])

                dispatch_timestamp = arm.last_command_dispatch_timestamp_ns
                if status is ready_status:
                    arm.send_position(new_position)
                elif status is ArmStatus.STARTED:
                    is_aligned = _align(
                        arm,
                        align_state,
                        new_position,
                        name,
                        align_threshold,
                        trigger=args.align_trigger,
                    )
                    if is_aligned:
                        status = ArmStatus.ALIGNED
                        node.send_output(
                            "status",
                            pa.array([ArmStatus.ALIGNED]),
                            output_metadata(event["metadata"]),
                        )
                # The dispatch timestamp changes only when the driver sends a
                # target, including an intermediate alignment step.
                if arm.last_command_dispatch_timestamp_ns != dispatch_timestamp:
                    command_metadata = dict(event["metadata"])
                    command_metadata.pop("timestamp", None)
                    sent_command = (
                        arm.last_command_dispatch_timestamp_ns,
                        command_metadata,
                    )
                # A safety stop makes the driver drop every target until the
                # arm is started again. Say so instead of staying ready.
                if arm.safety_stop_reason is not None:
                    status = ArmStatus.ERROR
                    node.send_output(
                        "status",
                        pa.array([ArmStatus.ERROR]),
                        output_metadata({"message": arm.safety_stop_reason}),
                    )
    except Exception:
        # Whatever failed, send the arm no new target: disable its motors
        # without the stop trajectory, then let the error end the node.
        if arm is not None:
            arm.stop(run_trajectory=False)
        raise
    if arm is not None:
        if args.stop:
            arm.stop()
        else:
            arm.move_to_start_position()


def main():
    """Run the node."""
    args = parse_args()
    node = dora.Node()
    config = openarm_driver.Config(args.config)
    run(
        node,
        args,
        lambda name: openarm_driver.SingleArmDriver(
            name, config, can_interface=args.can_interface
        ),
    )


if __name__ == "__main__":
    main()

# Copyright 2026 The HuggingFace Inc. team. All rights reserved.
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

"""
Bilateral teleoperation: SO-101 leader drives an SO-101 follower, and the
leader pushes back on the user when the follower stalls (e.g. on contact).

Stall detection uses the follower's Present_Current register (STS3215 has no
true torque-control mode). When |current| exceeds a per-joint threshold for
several consecutive ticks, the leader's torque is engaged and Goal_Position is
pinned to the leader's current pose — the user feels a hard wall. When current
drops below the release threshold, the leader returns to free-wheeling.

Example:

```shell
lerobot-bilateral-teleoperate \\
    --robot.type=so101_follower \\
    --robot.port=/dev/tty.usbmodem5AE60581321 \\
    --robot.id=follower-arm \\
    --teleop.type=so101_leader \\
    --teleop.port=/dev/tty.usbmodem5AE60582441 \\
    --teleop.id=leader-arm \\
    --teleop.haptic=true
```
"""

import logging
import time
from dataclasses import asdict, dataclass
from pprint import pformat

from lerobot.cameras.opencv import OpenCVCameraConfig  # noqa: F401
from lerobot.cameras.realsense import RealSenseCameraConfig  # noqa: F401
from lerobot.configs import parser
from lerobot.robots import (  # noqa: F401
    Robot,
    RobotConfig,
    make_robot_from_config,
    so_follower,
)
from lerobot.robots.so_follower import SOFollower
from lerobot.teleoperators import (  # noqa: F401
    Teleoperator,
    TeleoperatorConfig,
    make_teleoperator_from_config,
    so_leader,
)
from lerobot.teleoperators.so_leader import SOLeader
from lerobot.utils.import_utils import register_third_party_plugins
from lerobot.utils.robot_utils import precise_sleep
from lerobot.utils.utils import init_logging, move_cursor_up


@dataclass
class BilateralTeleoperateConfig:
    teleop: TeleoperatorConfig
    robot: RobotConfig
    fps: int = 60
    teleop_time_s: float | None = None


def bilateral_teleop_loop(
    teleop: SOLeader,
    robot: SOFollower,
    fps: int,
    duration: float | None = None,
):
    display_len = max(len(key) for key in robot.action_features)
    start = time.perf_counter()
    while True:
        loop_start = time.perf_counter()

        # Forward path: leader → follower (standard teleop).
        action = teleop.get_action()
        sent = robot.send_action(action)

        # Reverse path: follower → leader (haptic feedback).
        # Read positions + currents as a side channel so we don't perturb the
        # standard observation schema used by recording / training.
        follower_pos = robot.bus.sync_read("Present_Position")
        follower_current = robot.get_present_currents()
        feedback = {f"{m}.pos": v for m, v in follower_pos.items()}
        feedback.update({f"{m}.current": v for m, v in follower_current.items()})
        teleop.send_feedback(feedback)

        print("\n" + "-" * (display_len + 44))
        print(
            f"{'NAME':<{display_len}} | {'GOAL':>7} | "
            f"{'F.CUR':>5} | {'L.CUR':>5} | {'PUSH':>4} | {'ALPHA':>5} | {'P':>3}"
        )
        for motor in robot.bus.motors:
            goal = sent.get(f"{motor}.pos", float("nan"))
            f_cur = int(follower_current.get(motor, 0)) & 0x7FFF
            l_cur = teleop._leader_effort.get(motor, 0)
            push = "*" if teleop._is_pushing.get(motor, False) else ""
            alpha = teleop._haptic_alpha.get(motor, 0.0)
            p = teleop._active_p.get(motor, 0)
            print(
                f"{motor:<{display_len}} | {goal:>7.2f} | "
                f"{f_cur:>5d} | {l_cur:>5d} | {push:>4} | {alpha:>5.2f} | {p:>3d}"
            )
        move_cursor_up(len(robot.bus.motors) + 3)

        dt_s = time.perf_counter() - loop_start
        precise_sleep(max(1 / fps - dt_s, 0.0))
        loop_s = time.perf_counter() - loop_start
        print(f"Bilateral loop: {loop_s * 1e3:.2f}ms ({1 / loop_s:.0f} Hz)")
        move_cursor_up(1)

        if duration is not None and time.perf_counter() - start >= duration:
            return


@parser.wrap()
def bilateral_teleoperate(cfg: BilateralTeleoperateConfig):
    init_logging()
    logging.info(pformat(asdict(cfg)))

    teleop = make_teleoperator_from_config(cfg.teleop)
    robot = make_robot_from_config(cfg.robot)

    if not isinstance(teleop, SOLeader):
        raise ValueError(
            f"lerobot-bilateral-teleoperate only supports SO leaders, got {type(teleop).__name__}."
        )
    if not isinstance(robot, SOFollower):
        raise ValueError(
            f"lerobot-bilateral-teleoperate only supports SO followers, got {type(robot).__name__}."
        )
    if not teleop.config.haptic:
        logging.warning(
            "Leader was constructed with haptic=False; bilateral feedback will be a no-op. "
            "Pass --teleop.haptic=true to enable."
        )

    teleop.connect()
    robot.connect()

    try:
        bilateral_teleop_loop(
            teleop=teleop,
            robot=robot,
            fps=cfg.fps,
            duration=cfg.teleop_time_s,
        )
    except KeyboardInterrupt:
        pass
    finally:
        teleop.disconnect()
        robot.disconnect()


def main():
    register_third_party_plugins()
    bilateral_teleoperate()


if __name__ == "__main__":
    main()

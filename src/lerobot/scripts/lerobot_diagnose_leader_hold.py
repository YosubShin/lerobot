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
Diagnostic: can the leader arm hold a pose against gravity?

This bypasses the bilateral teleop loop entirely and just engages the leader
in plain Position-mode torque hold with a fixed Goal_Position. If a joint sags
here, no amount of haptic-loop tuning will fix it — it's the motor's stall
torque vs. the joint's gravity moment.

Usage:

    uv run python -m lerobot.scripts.lerobot_diagnose_leader_hold \\
        --port /dev/tty.usbmodem5AE60582441 \\
        --id leader-arm \\
        --p-coef 64

Try P values: 32 (default), 64, 128, 254 (max). If 254 still sags, the joint
is stalled out of torque headroom — only solutions then are reducing the
gravity moment (lighter wrist, retracted pose) or adding gravity feedforward.
"""

import argparse
import time

from lerobot.teleoperators.so_leader import SOLeader
from lerobot.teleoperators.so_leader.config_so_leader import SOLeaderTeleopConfig


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--port", required=True, help="Leader serial port")
    p.add_argument("--id", required=True, help="Leader id (for calibration lookup)")
    p.add_argument("--p-coef", type=int, default=64, help="P_Coefficient (1-254)")
    p.add_argument("--i-coef", type=int, default=0, help="I_Coefficient (0-254). Non-zero eliminates steady-state sag but can oscillate.")
    p.add_argument("--d-coef", type=int, default=32, help="D_Coefficient (0-254). Damping.")
    p.add_argument("--seconds", type=float, default=15.0, help="Observation window")
    args = p.parse_args()

    # Bring leader up with torque OFF so the user can pose it freely.
    cfg = SOLeaderTeleopConfig(port=args.port, id=args.id, haptic=False)
    leader = SOLeader(cfg)
    leader.connect()
    bus = leader.bus

    print("\nLeader connected with torque OFF.")
    print("Pose the arm into the worst-case sag position you want to test")
    print("(typically: elbow extended, wrist out — maximum gravity moment).")
    input("Press ENTER when ready to engage hold...")

    # Apply gains, latch the current pose as the goal, then enable torque.
    for motor in bus.motors:
        bus.write("P_Coefficient", motor, args.p_coef)
        bus.write("I_Coefficient", motor, args.i_coef)
        bus.write("D_Coefficient", motor, args.d_coef)

    initial = bus.sync_read("Present_Position")
    bus.sync_write("Goal_Position", initial)
    bus.enable_torque()

    motor_names = list(bus.motors.keys())
    width = max(len(m) for m in motor_names)
    print(f"\nHOLD ENGAGED  P={args.p_coef}  I={args.i_coef}  D={args.d_coef}")
    print(f"Watching drift for {args.seconds:.1f}s. Hands off the arm.\n")
    print(f"{'time':>5} | " + " | ".join(f"{m:>{width}}" for m in motor_names))
    print("-" * (8 + (width + 3) * len(motor_names)))
    print(f"{'init':>5} | " + " | ".join(f"{initial[m]:>{width}.2f}" for m in motor_names))

    start = time.perf_counter()
    try:
        while True:
            elapsed = time.perf_counter() - start
            if elapsed >= args.seconds:
                break
            time.sleep(0.5)
            now = bus.sync_read("Present_Position")
            drift = {m: now[m] - initial[m] for m in motor_names}
            print(
                f"{elapsed:5.1f} | "
                + " | ".join(f"{drift[m]:>+{width}.2f}" for m in motor_names)
            )
    except KeyboardInterrupt:
        pass
    finally:
        # Capture final drift before letting the bus tear down torque.
        final = bus.sync_read("Present_Position")
        leader.disconnect()

    print("\n--- SUMMARY ---")
    print(f"{'joint':<{width}}  {'initial':>8}  {'final':>8}  {'drift':>8}")
    for m in motor_names:
        d = final[m] - initial[m]
        flag = "  <-- SAG" if abs(d) > 2.0 else ""
        print(f"{m:<{width}}  {initial[m]:>8.2f}  {final[m]:>8.2f}  {d:>+8.2f}{flag}")


if __name__ == "__main__":
    main()

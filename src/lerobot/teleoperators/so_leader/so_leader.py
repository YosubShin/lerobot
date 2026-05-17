# !/usr/bin/env python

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

import logging
import time
from typing import Any

from lerobot.motors import Motor, MotorCalibration, MotorNormMode
from lerobot.motors.feetech import (
    FeetechMotorsBus,
    OperatingMode,
)
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from ..teleoperator import Teleoperator
from .config_so_leader import SOLeaderTeleopConfig

logger = logging.getLogger(__name__)


class SOLeader(Teleoperator):
    """Generic SO leader base for SO-100/101/10X teleoperators."""

    config_class = SOLeaderTeleopConfig
    name = "so_leader"

    def __init__(self, config: SOLeaderTeleopConfig):
        super().__init__(config)
        self.config = config
        norm_mode_body = MotorNormMode.DEGREES if config.use_degrees else MotorNormMode.RANGE_M100_100
        self.bus = FeetechMotorsBus(
            port=self.config.port,
            motors={
                "shoulder_pan": Motor(1, "sts3215", norm_mode_body),
                "shoulder_lift": Motor(2, "sts3215", norm_mode_body),
                "elbow_flex": Motor(3, "sts3215", norm_mode_body),
                "wrist_flex": Motor(4, "sts3215", norm_mode_body),
                "wrist_roll": Motor(5, "sts3215", norm_mode_body),
                "gripper": Motor(6, "sts3215", MotorNormMode.RANGE_0_100),
            },
            calibration=self.calibration,
        )
        # Haptic state: per-motor smoothed α ∈ [0, 1] driving the goal-position blend.
        self._haptic_alpha: dict[str, float] = {m: 0.0 for m in self.bus.motors}
        # User-effort gate state.
        self._prev_leader_pos: dict[str, float] = {}
        self._last_feedback_t: float | None = None
        # When the user isn't pushing (low leader current), this is the position
        # the motor actively holds. None when the user is pushing so the next
        # hands-off entry latches afresh on the leader's current pose.
        self._hold_pos: dict[str, float | None] = {m: None for m in self.bus.motors}
        # Last per-motor leader effort (LSB) — exposed for the bilateral script's
        # status display so users can tune `user_effort_threshold` empirically.
        self._leader_effort: dict[str, int] = {m: 0 for m in self.bus.motors}
        # Per-motor currently-active P value, so we only write on transitions.
        self._active_p: dict[str, int] = {m: 0 for m in self.bus.motors}
        # Last-decided pushing state per motor (exposed for status display).
        self._is_pushing: dict[str, bool] = {m: False for m in self.bus.motors}
        # Per-motor torque-enable state. Tracks whether Torque_Enable=1 on the
        # motor, so we only flip the register on transitions. Passive joints
        # (P_idle=P_kinetic=D=0) toggle this based on α to avoid the
        # electromagnetic damping that an active H-bridge produces even at P=0.
        self._torque_enabled: dict[str, bool] = {m: False for m in self.bus.motors}

    @property
    def action_features(self) -> dict[str, type]:
        return {f"{motor}.pos": float for motor in self.bus.motors}

    @property
    def feedback_features(self) -> dict[str, type]:
        if not self.config.haptic:
            return {}
        # Bilateral feedback: per-motor follower position (for re-targeting on stall)
        # and Present_Current (for stall detection).
        features: dict[str, type] = {}
        for motor in self.bus.motors:
            features[f"{motor}.pos"] = float
            features[f"{motor}.current"] = int
        return features

    @property
    def is_connected(self) -> bool:
        return self.bus.is_connected

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        self.bus.connect()
        if not self.is_calibrated and calibrate:
            logger.info(
                "Mismatch between calibration values in the motor and the calibration file or no calibration file found"
            )
            self.calibrate()

        self.configure()
        logger.info(f"{self} connected.")

    @property
    def is_calibrated(self) -> bool:
        return self.bus.is_calibrated

    def calibrate(self) -> None:
        if self.calibration:
            # Calibration file exists, ask user whether to use it or run new calibration
            user_input = input(
                f"Press ENTER to use provided calibration file associated with the id {self.id}, or type 'c' and press ENTER to run calibration: "
            )
            if user_input.strip().lower() != "c":
                logger.info(f"Writing calibration file associated with the id {self.id} to the motors")
                self.bus.write_calibration(self.calibration)
                return

        logger.info(f"\nRunning calibration of {self}")
        self.bus.disable_torque()
        for motor in self.bus.motors:
            self.bus.write("Operating_Mode", motor, OperatingMode.POSITION.value)

        input(f"Move {self} to the middle of its range of motion and press ENTER....")
        homing_offsets = self.bus.set_half_turn_homings()

        full_turn_motor = "wrist_roll"
        unknown_range_motors = [motor for motor in self.bus.motors if motor != full_turn_motor]
        print(
            f"Move all joints except '{full_turn_motor}' sequentially through their "
            "entire ranges of motion.\nRecording positions. Press ENTER to stop..."
        )
        range_mins, range_maxes = self.bus.record_ranges_of_motion(unknown_range_motors)
        range_mins[full_turn_motor] = 0
        range_maxes[full_turn_motor] = 4095

        self.calibration = {}
        for motor, m in self.bus.motors.items():
            self.calibration[motor] = MotorCalibration(
                id=m.id,
                drive_mode=0,
                homing_offset=homing_offsets[motor],
                range_min=range_mins[motor],
                range_max=range_maxes[motor],
            )

        self.bus.write_calibration(self.calibration)
        self._save_calibration()
        print(f"Calibration saved to {self.calibration_fpath}")

    def configure(self) -> None:
        self.bus.disable_torque()
        self.bus.configure_motors()
        for motor in self.bus.motors:
            self.bus.write("Operating_Mode", motor, OperatingMode.POSITION.value)

        if self.config.haptic:
            # Pre-stage the goal at the current pose so the motors don't snap when
            # torque turns on, then set static P (will be modulated per-tick by
            # send_feedback based on user effort). Once torque is on, send_feedback
            # owns Goal_Position and P_Coefficient.
            for motor in self.bus.motors:
                p_static = self._p_static(motor)
                self.bus.write("P_Coefficient", motor, p_static)
                self._active_p[motor] = p_static
                d = self._d_coefficient(motor)
                if d is not None:
                    self.bus.write("D_Coefficient", motor, d)
            present = self.bus.sync_read("Present_Position", normalize=False)
            self.bus.sync_write("Goal_Position", present, normalize=False)
            self.bus.enable_torque()
            for motor in self.bus.motors:
                self._torque_enabled[motor] = True

            # Passive joints (P=D=0) immediately go torque-off so the operator
            # gets truly free motion. Torque re-enables in send_feedback when
            # α crosses the cutoff and the haptic spring needs to engage.
            passive_motors = [m for m in self.bus.motors if self._is_passive(m)]
            if passive_motors:
                self.bus.disable_torque(passive_motors)
                for m in passive_motors:
                    self._torque_enabled[m] = False
                logger.info(
                    f"{self} passive joints (torque off until haptic engages): "
                    f"{passive_motors}"
                )

            logger.info(
                f"{self} haptic mode active. Per-motor settings:\n"
                + "\n".join(
                    f"  {m}: P_static={self._p_static(m)} "
                    f"P_idle={self._p_idle(m)} "
                    f"P_kinetic={self._p_kinetic(m)} "
                    f"effort_thresh={self._effort_thresh(m)} "
                    f"lookahead={self._lookahead(m):.2f}"
                    for m in self.bus.motors
                )
            )

    def setup_motors(self) -> None:
        for motor in reversed(self.bus.motors):
            input(f"Connect the controller board to the '{motor}' motor only and press enter.")
            self.bus.setup_motor(motor)
            print(f"'{motor}' motor id set to {self.bus.motors[motor].id}")

    def _p_static(self, motor: str) -> int:
        return self.config.haptic_p_coefficient_per_motor.get(
            motor, self.config.haptic_p_coefficient
        )

    def _p_idle(self, motor: str) -> int:
        # Per-motor idle overrides explicitly. Otherwise fall back to the global
        # idle value, then to P_static. This lets users set a low idle P only on
        # specific joints (e.g. the gripper) without losing gravity hold elsewhere.
        override = self.config.haptic_p_coefficient_idle_per_motor.get(motor)
        if override is not None:
            return override
        if self.config.haptic_p_coefficient_idle is not None:
            return self.config.haptic_p_coefficient_idle
        return self._p_static(motor)

    def _p_kinetic(self, motor: str) -> int:
        return self.config.haptic_p_coefficient_kinetic_per_motor.get(
            motor, self.config.haptic_p_coefficient_kinetic
        )

    def _effort_thresh(self, motor: str) -> int:
        return self.config.user_effort_threshold_per_motor.get(
            motor, self.config.user_effort_threshold
        )

    def _lookahead(self, motor: str) -> float:
        return self.config.haptic_velocity_lookahead_per_motor.get(
            motor, self.config.haptic_velocity_lookahead
        )

    def _v_maintain(self, motor: str) -> float:
        return self.config.haptic_velocity_maintain_threshold_per_motor.get(
            motor, self.config.haptic_velocity_maintain_threshold
        )

    def _d_coefficient(self, motor: str) -> int | None:
        override = self.config.haptic_d_coefficient_per_motor.get(motor)
        if override is not None:
            return override
        return self.config.haptic_d_coefficient

    def _floor(self, motor: str) -> int:
        return self.config.haptic_floor_current_per_motor.get(
            motor, self.config.haptic_floor_current
        )

    def _ceiling(self, motor: str) -> int:
        return self.config.haptic_ceiling_current_per_motor.get(
            motor, self.config.haptic_ceiling_current
        )

    def _is_passive(self, motor: str) -> bool:
        """Joints with P_idle=P_kinetic=0 and D=0: motor stays detorqued in all
        no-haptic regimes. We toggle Torque_Enable based on α so the motor's
        H-bridge goes high-Z when α is low (eliminating electromagnetic damping)
        and re-energizes only when the haptic spring engages."""
        return (
            self._p_idle(motor) == 0
            and self._p_kinetic(motor) == 0
            and self._d_coefficient(motor) == 0
        )

    @check_if_not_connected
    def get_action(self) -> dict[str, float]:
        start = time.perf_counter()
        action = self.bus.sync_read("Present_Position")
        action = {f"{motor}.pos": val for motor, val in action.items()}
        dt_ms = (time.perf_counter() - start) * 1e3
        logger.debug(f"{self} read action: {dt_ms:.1f}ms")
        return action

    @check_if_not_connected
    def send_feedback(self, feedback: dict[str, Any]) -> None:
        """Bilateral haptic gated by leader's own current (user-effort detector).

        Per joint:
          1. Read leader Present_Position and Present_Current.
          2. Pick a `base_goal` for the no-haptic regime:
               - |leader current| ≤ user_effort_threshold ("hands off"): latch a
                 held position. The motor actively holds — no gravity sag.
               - |leader current| > user_effort_threshold ("user pushing"): set
                 base_goal = leader_pos + lookahead·dt·v_leader, with lookahead < 1
                 so the motor partially anticipates motion (cancelling drag) but
                 velocity still decays geometrically when the user releases.
          3. Compute α ∈ [0,1] from *follower* |Present_Current| via the floor/
             ceiling ramp, EMA-smoothed.
          4. Final goal = (1-α)·base_goal + α·follower_pos. α=0 → free / held;
             α=1 → pulled fully to follower (hard wall).

        The leader-current gate is the right signal because gravity-induced
        motion looks identical to user motion in velocity space; only the user
        produces sustained motor effort above the gravity-hold baseline.

        Torque stays enabled for the whole session (set up in `configure`).
        """
        if not self.config.haptic:
            return

        follower_currents = {
            k.removesuffix(".current"): v for k, v in feedback.items() if k.endswith(".current")
        }
        follower_positions = {
            k.removesuffix(".pos"): v for k, v in feedback.items() if k.endswith(".pos")
        }
        if not follower_currents or not follower_positions:
            return

        leader_positions = self.bus.sync_read("Present_Position")
        leader_currents = self.bus.sync_read("Present_Current")

        now = time.perf_counter()
        dt = (now - self._last_feedback_t) if self._last_feedback_t is not None else (1.0 / 60.0)
        dt = max(dt, 1e-3)
        self._last_feedback_t = now

        beta = self.config.haptic_alpha_smoothing
        release_factor = self.config.haptic_effort_release_factor

        # Pass 1: per-joint detection (drives Schmitt-trigger hysteresis state).
        # Updates self._is_pushing; cached values for pass 2 in motor_state.
        motor_state: dict[str, dict] = {}
        for motor in self.bus.motors:
            if (
                motor not in follower_currents
                or motor not in follower_positions
                or motor not in leader_positions
                or motor not in leader_currents
            ):
                continue

            leader_p = float(leader_positions[motor])
            # STS3215 sign-magnitude on bit 15; mask to magnitude (LSB ≈ 6.5 mA).
            leader_eff = int(leader_currents[motor]) & 0x7FFF

            prev_p = self._prev_leader_pos.get(motor, leader_p)
            velocity = (leader_p - prev_p) / dt
            self._prev_leader_pos[motor] = leader_p
            self._leader_effort[motor] = leader_eff

            # Schmitt trigger: once pushing, allow lower bar to stay pushing.
            already_pushing = self._is_pushing.get(motor, False)
            v_gate = self.config.velocity_gate_threshold_per_motor.get(motor, 0.0)
            if v_gate > 0:
                # Velocity-gated joint (no gravity load): any motion is user-driven.
                threshold = v_gate * release_factor if already_pushing else v_gate
                pushing = abs(velocity) > threshold
            else:
                base = self._effort_thresh(motor)
                threshold = base * release_factor if already_pushing else base
                pushing = leader_eff > threshold
                # While already pushing, low-but-nonzero velocity also maintains the
                # gate. This prevents stick-slip during slow motion when low
                # P_kinetic means the motor isn't drawing detectable current.
                if already_pushing and not pushing:
                    v_maintain = self._v_maintain(motor)
                    if v_maintain > 0 and abs(velocity) > v_maintain:
                        pushing = True
            self._is_pushing[motor] = pushing
            motor_state[motor] = {"leader_p": leader_p, "velocity": velocity}

        # Cross-joint coupling: OR all per-joint PUSH states together so a single
        # joint detecting user motion releases the entire arm to kinetic mode.
        # Whole-arm end-effector motions feel smoother because the kinematic
        # chain often forces multiple joints to move but only one crosses its
        # current threshold first. Per-joint hysteresis state is preserved for
        # next-tick detection — only the regime selection is coupled.
        any_pushing = any(self._is_pushing[m] for m in motor_state) if motor_state else False

        # Pass 2: compute base_goal, α, P, and final goal per joint using the
        # unified pushing state.
        goal: dict[str, float] = {}
        for motor, state in motor_state.items():
            leader_p = state["leader_p"]
            velocity = state["velocity"]
            pushing = any_pushing

            if pushing:
                base_goal = leader_p + self._lookahead(motor) * dt * velocity
                self._hold_pos[motor] = None
            else:
                if self._hold_pos[motor] is None:
                    self._hold_pos[motor] = leader_p
                base_goal = self._hold_pos[motor]

            mag = int(follower_currents[motor]) & 0x7FFF
            floor_m = self._floor(motor)
            span_m = max(1, self._ceiling(motor) - floor_m)
            raw_alpha = max(0.0, min(1.0, (mag - floor_m) / span_m))
            smoothed = (1.0 - beta) * self._haptic_alpha[motor] + beta * raw_alpha
            self._haptic_alpha[motor] = smoothed

            # Modulate P_Coefficient across three regimes:
            #   α >= cutoff (haptic engaged) → P_static (stiff wall)
            #   α <  cutoff AND pushing      → P_kinetic (low drag)
            #   α <  cutoff AND idle         → P_idle (gravity hold; can be 0
            #                                  per-motor for light joints)
            # Only write on transitions.
            if smoothed >= self.config.kinetic_p_alpha_cutoff:
                target_p = self._p_static(motor)
            elif pushing:
                target_p = self._p_kinetic(motor)
            else:
                target_p = self._p_idle(motor)
            if self._active_p[motor] != target_p:
                self.bus.write("P_Coefficient", motor, target_p)
                self._active_p[motor] = target_p

            # For passive joints, toggle Torque_Enable based on α. When α is
            # below cutoff the motor goes high-Z so back-EMF can't dissipate
            # through the H-bridge (which would feel like damping). When α
            # crosses cutoff we re-energize and stage the goal at the current
            # leader position to avoid snapping to a stale Goal_Position.
            if self._is_passive(motor):
                should_torque = smoothed >= self.config.kinetic_p_alpha_cutoff
                if should_torque != self._torque_enabled[motor]:
                    if should_torque:
                        cur = self.bus.sync_read(
                            "Present_Position", [motor], normalize=False
                        )
                        self.bus.sync_write(
                            "Goal_Position",
                            {motor: cur[motor]},
                            normalize=False,
                        )
                        self.bus.enable_torque([motor])
                    else:
                        self.bus.disable_torque([motor])
                    self._torque_enabled[motor] = should_torque

            # Skip writing Goal_Position for motors whose torque is off — the
            # motor ignores it anyway, and skipping saves bus bandwidth.
            if self._torque_enabled[motor]:
                follower_p = float(follower_positions[motor])
                goal[motor] = (1.0 - smoothed) * base_goal + smoothed * follower_p

        if goal:
            self.bus.sync_write("Goal_Position", goal)

    @check_if_not_connected
    def disconnect(self) -> None:
        self.bus.disconnect()
        logger.info(f"{self} disconnected.")


SO100Leader = SOLeader
SO101Leader = SOLeader

#!/usr/bin/env python

# Copyright 2025 The HuggingFace Inc. team. All rights reserved.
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

from dataclasses import dataclass, field

from ..config import TeleoperatorConfig


@dataclass
class SOLeaderConfig:
    """Base configuration class for SO Leader teleoperators."""

    # Port to connect to the arm
    port: str

    # Whether to use degrees for angles
    use_degrees: bool = True

    # When True, the leader actuates against the user when the follower stalls,
    # producing a "hard wall" haptic effect. Only meaningful when paired with a
    # follower that streams Present_Current back via send_feedback.
    haptic: bool = False
    # Continuous blend region in raw STS3215 current units (~6.5 mA / LSB).
    # Below `haptic_floor_current`: α=0, leader follows its own pose (no force).
    # Above `haptic_ceiling_current`: α=1, leader is pulled fully to follower pose
    # (max force). Linear interpolation in between produces a position-coupled
    # spring whose effective stiffness scales smoothly with follower load —
    # no on/off mode switching, no oscillation at the threshold.
    haptic_floor_current: int = 25
    haptic_ceiling_current: int = 80
    # Per-motor overrides for the floor/ceiling. The gripper especially needs a
    # lower mapping because its follower has Protection_Current=250 LSB and
    # typically saturates well under the body joints' working range.
    # Example: --teleop.haptic_floor_current_per_motor='{"gripper": 5}' \
    #          --teleop.haptic_ceiling_current_per_motor='{"gripper": 30}'
    haptic_floor_current_per_motor: dict[str, int] = field(default_factory=dict)
    haptic_ceiling_current_per_motor: dict[str, int] = field(default_factory=dict)
    # Exponential smoothing on α to suppress current-sensor noise (β ∈ (0, 1];
    # lower = smoother but laggier).
    haptic_alpha_smoothing: float = 0.4
    # "Static" P_Coefficient: applied when the haptic spring is engaged (α high)
    # — i.e. the wall stiffness when the follower stalls. STS3215 firmware
    # default is 32; 48 gives a firmer wall.
    haptic_p_coefficient: int = 48
    # Optional per-motor overrides; missing keys fall back to the global value.
    # Use to compensate for joints with different reduction ratios or load.
    # Example: --teleop.haptic_p_coefficient_per_motor='{"shoulder_lift": 64}'
    haptic_p_coefficient_per_motor: dict[str, int] = field(default_factory=dict)
    # "Idle" P_Coefficient: applied when α is low AND the user is not pushing —
    # i.e. the gravity-hold strength when hands are off. Defaults (None) to the
    # static P, so behavior is unchanged for joints that need to fight gravity.
    # Set to a low value per-motor for joints that *don't* need a hold (the
    # gripper is the canonical case — it's light, no gravity moment).
    # Example: --teleop.haptic_p_coefficient_idle_per_motor='{"gripper": 0}'
    haptic_p_coefficient_idle: int | None = None
    haptic_p_coefficient_idle_per_motor: dict[str, int] = field(default_factory=dict)
    # "Kinetic" P_Coefficient: applied while the user is actively driving the
    # leader (L.CUR > effort threshold) AND the haptic spring is mostly disengaged
    # (α < kinetic_p_alpha_cutoff). Should be small to minimize free-motion drag —
    # the motor barely resists you. Drag scales with P, so 8–16 feels light.
    haptic_p_coefficient_kinetic: int = 12
    # Per-motor overrides for kinetic P. High-reduction or high-inertia joints
    # (e.g. shoulder_pan, shoulder_lift) usually want a *lower* kinetic P than
    # the elbow because the same motor torque is amplified more at the joint.
    haptic_p_coefficient_kinetic_per_motor: dict[str, int] = field(default_factory=dict)
    # When α exceeds this during a push, P is restored to the static value so the
    # haptic wall is stiff. Below this, low kinetic P keeps free motion light.
    kinetic_p_alpha_cutoff: float = 0.25
    # D_Coefficient: damping. Resists velocity regardless of P. Firmware default
    # is 32. Lower → less viscous feel; 0 → no damping (may oscillate during
    # haptic engage). None leaves the firmware setting alone.
    # Useful per-motor: gripper often wants D=0 for truly free trigger feel.
    # Example: --teleop.haptic_d_coefficient_per_motor='{"gripper": 0}'
    haptic_d_coefficient: int | None = None
    haptic_d_coefficient_per_motor: dict[str, int] = field(default_factory=dict)
    # User-effort gate: per-tick |leader Present_Current| above this is interpreted
    # as "user is actively pushing the arm" → goal slides with the user. Below it,
    # goal is *frozen* so the motor actively holds against gravity (no sag).
    # Velocity is *not* used as the gate — gravity and user motion produce the
    # same velocity signature, but only the user makes the leader fight back.
    # Units = raw LSB on STS3215 Present_Current (~6.5 mA / LSB). Tune above the
    # gravity-hold baseline of your worst joint (read off the bilateral status line).
    user_effort_threshold: int = 50
    # Per-motor overrides for the effort threshold. Joints carrying more weight
    # (shoulder_lift, shoulder_pan) have a higher gravity-hold current baseline
    # and need a higher threshold so PUSH doesn't fire when hands are off.
    user_effort_threshold_per_motor: dict[str, int] = field(default_factory=dict)
    # Schmitt-trigger hysteresis on PUSH detection. Once PUSH activates, the
    # threshold to *release* it is `effort_threshold * this`. Prevents stick-slip
    # oscillation when motor effort drops mid-push (e.g. when P_kinetic is low,
    # the motor barely fights, current drops, naive threshold flickers PUSH).
    # Applies to both current and velocity gates. 1.0 = no hysteresis.
    haptic_effort_release_factor: float = 0.4
    # Velocity-maintenance signal for current-gated joints: while PUSH is active,
    # velocity above this also keeps PUSH on (logical OR with the current gate).
    # Solves the slow-motion stick-slip problem: at low P_kinetic, motor draws
    # ~no current during steady slow motion, so current alone can't tell user-
    # pushing from idle. Velocity bridges the gap until user actually releases.
    # Set above the noise floor of velocity at rest. 0 = disabled.
    # Per-motor override is the recommended pattern (gravity-loaded joints want it).
    haptic_velocity_maintain_threshold: float = 0.0
    haptic_velocity_maintain_threshold_per_motor: dict[str, float] = field(
        default_factory=dict
    )
    # Per-motor *velocity*-based gate. When set (> 0), the motor uses velocity
    # instead of current to detect user effort: |v| > this → PUSH. Use only on
    # joints with NO gravity load (e.g. the gripper) where any motion is by
    # definition user-driven. On gravity-loaded joints velocity gating fails
    # because gravity-induced drift looks the same as user motion.
    # Units = degrees/second (use_degrees=True) or %/second otherwise.
    # Example: --teleop.velocity_gate_threshold_per_motor='{"gripper": 3.0}'
    velocity_gate_threshold_per_motor: dict[str, float] = field(default_factory=dict)
    # Velocity feedforward applied during kinetic motion. The motor commands a
    # position `lookahead · dt · v` ahead of where the leader currently is, so
    # the motor's response cancels (or boosts) the position-loop's natural drag:
    #   < 1.0 : motor lags behind the user → residual drag (safest)
    #   = 1.0 : motor matches user's velocity → drag fully cancelled
    #   > 1.0 : motor *out-runs* the user → active assistance, arm feels lighter
    #           than it physically is
    # The current-based gate keeps this safe: when the user releases, L.CUR drops
    # below threshold within a tick or two, the regime switches to idle, and the
    # arm stops. Lookahead = 1.5–2.0 typically feels noticeably assistive without
    # going self-driving. Push higher only if you understand the tradeoff.
    haptic_velocity_lookahead: float = 0.5
    # Per-motor overrides — joints with higher reduction ratios (shoulders) feel
    # the same lookahead more strongly, so you may want them lower than the elbow's.
    # Example: --teleop.haptic_velocity_lookahead_per_motor='{"elbow_flex": 1.5}'
    haptic_velocity_lookahead_per_motor: dict[str, float] = field(default_factory=dict)


@TeleoperatorConfig.register_subclass("so101_leader")
@TeleoperatorConfig.register_subclass("so100_leader")
@dataclass
class SOLeaderTeleopConfig(TeleoperatorConfig, SOLeaderConfig):
    pass


SO100LeaderConfig = SOLeaderTeleopConfig
SO101LeaderConfig = SOLeaderTeleopConfig

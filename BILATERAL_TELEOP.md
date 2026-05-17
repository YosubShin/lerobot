# Bilateral Teleoperation (SO-101)

Working configuration for `lerobot-bilateral-teleoperate` — bilateral teleop
with active leader assist and haptic feedback on the SO-101 arms.

The leader's motors are actively driven (instead of being passive sensors) to:

1. **Help you move the arm** (motor anticipates and assists your motion via velocity lookahead).
2. **Resist when the follower stalls on something** (haptic wall — you feel contact).
3. **Hold position when hands are off** (gravity hold — no sag).

See `src/lerobot/scripts/lerobot_bilateral_teleoperate.py` for the script and
`src/lerobot/teleoperators/so_leader/config_so_leader.py` for the full set of
tunable parameters.

## Tested-good command

```bash
uv run lerobot-bilateral-teleoperate \
    --robot.type=so101_follower \
    --robot.port=/dev/tty.usbmodem5AE60581321 \
    --robot.id=follower-arm \
    --teleop.type=so101_leader \
    --teleop.port=/dev/tty.usbmodem5AE60582441 \
    --teleop.id=leader-arm \
    --teleop.haptic=true \
    --teleop.haptic_p_coefficient_kinetic=32 \
    --teleop.haptic_velocity_lookahead=2.5 \
    --teleop.user_effort_threshold_per_motor='{"shoulder_lift": 15}' \
    --teleop.haptic_p_coefficient_kinetic_per_motor='{"shoulder_pan": 0, "shoulder_lift": 24, "wrist_flex": 0, "wrist_roll": 0, "gripper": 0}' \
    --teleop.haptic_velocity_lookahead_per_motor='{"elbow_flex": 2.0}' \
    --teleop.haptic_velocity_maintain_threshold_per_motor='{"shoulder_lift": 8.0, "elbow_flex": 10.0}' \
    --teleop.haptic_p_coefficient_idle_per_motor='{"shoulder_pan": 0, "wrist_flex": 0, "wrist_roll": 0, "gripper": 0}' \
    --teleop.haptic_d_coefficient_per_motor='{"shoulder_pan": 0, "wrist_flex": 0, "wrist_roll": 0, "gripper": 0}'
```

Replace the two `--*.port=` values with whatever your serial devices enumerate as
(`lerobot-find-port` will tell you).

## Per-joint configuration this command applies

Two distinct joint classes emerge:

**Active joints** (gravity-loaded) — idle hold, motion assist, haptic wall:

| Joint | P_static | P_idle | P_kinetic | lookahead | effort_threshold | v_maintain |
|---|---:|---:|---:|---:|---:|---:|
| `shoulder_lift` | 48 | 48 | 24 | 2.5 | 15 | 8.0 |
| `elbow_flex` | 48 | 48 | 32 | 2.0 | 50 | 10.0 |

**Passive haptic-only joints** (no gravity load) — free until follower stalls:

| Joint | P_static | P_idle | P_kinetic | D | Notes |
|---|---:|---:|---:|---:|---|
| `shoulder_pan` | 48 | 0 | 0 | 0 | Vertical axis → zero gravity moment |
| `wrist_flex` | 48 | 0 | 0 | 0 | Light, no gravity moment |
| `wrist_roll` | 48 | 0 | 0 | 0 | Aligned with arm axis |
| `gripper` | 48 | 0 | 0 | 0 | Light, no gravity moment |

Values not in the per-motor dicts inherit from the globals:
`P_static=48`, `P_kinetic=32`, `lookahead=2.5`, `effort_threshold=50`,
`release_factor=0.4`, `alpha_smoothing=0.4`, `floor_current=25`,
`ceiling_current=80`.

## How it works (brief)

Each joint operates in one of three regimes per tick, decided from two flags:

- **α** — haptic engagement, ∈ [0,1], computed from the **follower's** `Present_Current`
  via a linear ramp between `haptic_floor_current` and `haptic_ceiling_current`.
  Per-joint.
- **PUSH** — user-pushing detection, computed from the **leader's** `Present_Current`
  (or velocity, for joints with no gravity load like the gripper). Detected
  per-joint but **unified at the regime-selection stage**: if any joint detects
  PUSH, all joints enter the kinetic regime that tick. This avoids transient
  jerkiness during whole-arm motion when only one joint crosses its threshold
  first.

| Regime | Trigger | Effect |
|---|---|---|
| **Engaged** (haptic wall) | α ≥ `kinetic_p_alpha_cutoff` (0.25) | `P_static`, Goal_Position pulled toward follower's actual position. Stiff resistance. |
| **Kinetic** (free / assisted) | α low + PUSH = true | `P_kinetic`, Goal_Position = leader_pos + lookahead·dt·v. Low drag, optional active assist (lookahead > 1). |
| **Idle** (gravity hold) | α low + PUSH = false | `P_idle`, Goal_Position = latched hold pose. Motor actively holds against gravity. |

The leader stays in POSITION mode with torque always enabled — we modulate
`P_Coefficient` and `Goal_Position` per tick instead of toggling torque.

## Tuning notes

The live status line during operation shows per-joint **GOAL, F.CUR, L.CUR,
PUSH, ALPHA, P** — use it to tune by feel:

- **Joint feels stiff in motion:** raise its `P_kinetic` and/or `lookahead` per-motor.
- **Joint runs away after you release (especially when gravity helps):** raise its
  `v_maintain` per-motor, or lower its lookahead toward 1.0.
- **P column oscillates between kinetic and static during a slow push** (stick-slip):
  add per-motor `v_maintain` so velocity keeps the gate open when motor current goes silent.
- **Joint sags slowly when hands off:** raise `P_idle_per_motor` for that joint
  (default = `P_static`, usually 48).
- **PUSH never fires when you push a joint:** check L.CUR baseline (hands off) vs.
  peak (pushing) and set `user_effort_threshold_per_motor` between them.
- **Gripper specifically:** uses velocity-gated detection because `P_idle=0` means
  L.CUR is always 0, so current-gating is dead. `velocity_gate_threshold_per_motor`
  is what wakes it up.

For diagnosing whether the hardware itself can hold a pose against gravity (vs.
the algorithm being wrong), use `lerobot-diagnose-leader-hold`.

## Related files

- `src/lerobot/scripts/lerobot_bilateral_teleoperate.py` — CLI entry point
- `src/lerobot/scripts/lerobot_diagnose_leader_hold.py` — hardware hold diagnostic
- `src/lerobot/teleoperators/so_leader/so_leader.py` — `configure()` + `send_feedback()`
- `src/lerobot/teleoperators/so_leader/config_so_leader.py` — all knobs with docstrings
- `src/lerobot/robots/so_follower/so_follower.py` — `get_present_currents()` side-channel

# Heading of the optional foot and upper-arm trackers (experimental)

**Status: hypothesis, synthetic tests only.** Nothing here has been checked on a worn body,
with real IMUs or against SlimeVR. The mechanisms add a lower-drift heading reference for the
optional trackers and, through a planted foot, for the leg chain; they do **not** eliminate
drift, and no reduction of drift has been demonstrated. The absolute heading reference of the
whole system remains the headset.

Code: `crates/tracking-core/src/optional_heading.rs` (module doc is the design), the ankle prior
in `crates/tracking-core/src/stance_heading.rs`. Synthetic tests:
`crates/tracking-core/tests/optional_heading.rs` (written alongside this change; no numbers are
quoted here). App switches: **Foot heading from the ankle**, **Planted foot anchors the shin**,
**Upper-arm heading from the hand** in *Estimator · experimental* (core defaults off, app
defaults on; they act only on assigned optional trackers). Replay key:
`--estimator '{"optional_heading": {...}}'`.

## Problem

The stance heading filter estimates yaw drift for the six core segments (chest, hip, thighs,
calves). Foot and upper-arm IMUs have no magnetometer either, so after movement calibration
their world yaw drifts without bound unless other evidence holds it. Each mechanism below writes
the role's dynamic yaw `ψ` (the same left world-yaw factor `Ry(ψ)` that heading recovery uses);
mounting rotations from calibration are never changed.

## 1. Foot: ankle hinge (`enable_foot`)

Model: dorsi/plantar flexion rotates the foot about the shin's lateral axis. With `R_c`, `R_f`
the calf and foot rotations and `X` the segment lateral axis, the horizontal directions of
`a_c = R_c·X` and `a_f = R_f·X` agree in every posture where neither is near vertical. With
`h(a) = atan2(−a_z, a_x)`:

- residual `r = wrap(h(a_c) − h(a_f))` — exactly the foot's yaw error relative to the calf,
  because a yaw error rotates `a_f` about +Y alone;
- geometry `g = min(|a_c|²_xz, |a_f|²_xz)`; frames with `g < min_axis_horizontal` are skipped
  (`poor_joint_axis_geometry`);
- flexion `φ = atan2(t_z, t_y)` with `t = R_c⁻¹·R_f·Y`.

Outside a dead band `d` (room for real inversion and toe-out) the foot is steered toward the calf:
`Δψ_f = sign(r)·min(|r| − d, rate·dt·c·g)` with `c = min(confidence_calf, confidence_foot)`.
The calf is the reference and is never moved; its heading is the stance filter's job. Frames with
held (firmware) inputs, stale inputs or sensor acceleration above `max_acceleration_mps2` are
skipped.

**Guard.** If `|r| > foot_guard_enter_degrees` or `φ` is outside
`[foot_min_flexion_degrees, foot_max_flexion_degrees]` for `guard_hold_secs`, the foot is
*suppressed*: it stops counting as a measured foot (the published foot falls back to the inferred
one) while the correction re-acquires its heading at the faster `foot_reacquire_rate`; it counts
again after agreeing within `foot_guard_exit_degrees` for the hold time. The same path recovers a
foot IMU that restarted with a new yaw origin: the app calls
`TrackingCore::optional_sensor_restarted`, which forces the guard on instead of voiding the
calibration (with `enable_foot` off, the foot loses its certification instead).

## 2. Planted foot: heading anchor (`enable_foot_anchor`)

**Hold.** While the contact gate holds a foot planted and its IMU's angular speed is below
`anchor_max_rate_degrees_per_sec` and its acceleration below `anchor_max_acceleration_mps2`, the
foot is assumed not to be turning, so any change of its lateral heading relative to the value at
the start of the hold is drift and is cancelled (a zero-angular-rate hold). A change beyond
`anchor_break_degrees` is taken as motion and restarts the hold.

**Anchor.** After `anchor_settle_secs` the held foot heading `ψ_foot` is passed to the stance
heading filter (`StanceHeadingFilter::set_foot_anchor`), which adds a deadbanded ankle prior on
the calf state only: residual `wrap(ψ_calf − ψ_foot) + applied_calf`, measurement row nonzero
only in the calf column (the foot is outside the state), with its own dead band, σ and rate
(`stance.ankle_prior`). Through the existing knee, pelvis and chest priors this couples the
low-drift foot to the rest of the chain. While the filter consumes the anchor the foot is not
steered toward the calf (that would cancel the reference); in swing, or without the filter, the
foot follows the calf as in section 1. Diagnostics: `estimator.stance.priors.ankle[side]`.

**Contact veto.** A measured foot turning faster than `foot_release_rate_degrees_per_sec` is not
planted: both contact gates (heading filter and foot lock) are released for it.

## 3. Upper arm: forearm length (`enable_arm`)

With a fresh hand/controller anchor that moved by at least `hand_motion_m` within
`hand_motion_window_secs`, the shoulder `S` (from the neck and chest rotation, half the shoulder
width), the upper arm rotation `R_a`, upper-arm length `L_u` and forearm length `L_f`, the elbow
is `E(δ) = S − Ry(δ)·R_a·Y·L_u` and must lie `L_f` from the wrist `W`. Residual
`e = |W − E| − L_f`, gradient `∂e/∂δ = −((W − E)/|W − E|)·(Y × (E − S))`. When `|e|` exceeds the
dead band and the gradient exceeds `arm_min_gradient_m_per_rad`, the yaw step
`Δψ = clamp(−sign(e)·(|e| − d)/(∂e/∂δ), ±rate·dt·c)` is applied. The hand is ignored when at
rest, out of reach (`|W − S| > L_u + L_f + arm_reach_margin_m`) or absent; then the upper arm's
heading is not observable and is left alone.

**Guard.** An elbow further than `arm_max_residual_m` from the forearm sphere for the hold time is
published with reduced confidence (`arm_inconsistent_confidence`), never invalidated: the anchor
may be a controller that is not in the hand. A restarted upper-arm IMU loses its certification
(no elbow tracker until a new movement calibration), because nothing could re-acquire its yaw
origin without a held hand.

## Assumptions

- Ankle: a hinge about the shin's lateral axis; inversion/eversion and toe-out smaller than the
  dead band.
- Planted foot: the contact gate's planted hypothesis is right, and a foot that is planted and
  quiet is not turning.
- Arm: the hand anchor is at the wrist; body dimensions (shoulder width, upper-arm and forearm
  lengths) are right.
- Calibration (mounting) is right; these layers correct yaw only.

## Failure modes

- A foot pivoting slowly on the spot, below the hold's rate threshold, is treated as drift and its
  real turn is cancelled; only a fast pivot ends the hold.
- A wrong planted hypothesis freezes a moving foot's heading until the hold breaks, and through
  the ankle prior pulls the calf toward it.
- A foot held turned against the shin beyond the dead band (strong toe-out, a sprained or
  deliberately rotated ankle) is slowly drawn back toward the shin.
- A hand anchor that is a controller not held in the hand (on a desk, in the other hand) biases
  the upper-arm heading by up to the dead band over the lever arm until the guard lowers its
  confidence.
- Wrong arm lengths or shoulder width bias the elbow heading in the same way.
- The foot's own heading still drifts during swing; the hold only stops drift while planted, so
  these mechanisms bound drift rather than eliminate it.
- The absolute reference remains the headset: through the stance filter the chain is held
  relative to the headset's motion, and a planted foot adds a slower-drifting local reference,
  not an absolute one. Common-mode body drift without headset evidence is not observable here.

## How it would be tested on a worn body

See hypothesis H11 in [RESEARCH-PLAN.md](../RESEARCH-PLAN.md#hypotheses-to-test-on-worn-recordings):
the same 30-minute recording replayed with each switch on and off
(`--estimator '{"optional_heading":{"enable_foot":false}}'` and so on), return-to-marked-pose
heading error of feet, calves and upper arms every 5 minutes, plus scripted slow pivots, toe-out
stances and a controller set down, to measure the failure modes above.

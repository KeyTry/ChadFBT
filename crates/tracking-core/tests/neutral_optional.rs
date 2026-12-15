//! Neutral capture and optional (foot, upper-arm) trackers: one that is not
//! holding still, or silent, is left out with a reported reason and never
//! blocks the six core roles. Synthetic values only; this checks the capture
//! bookkeeping, not tracking accuracy.
use glam::Quat;
use tracking_core::*;

const OPTIONAL: [Role; 3] = [Role::LeftFoot, Role::LeftUpperArm, Role::RightUpperArm];

fn id(role: Role) -> String {
    format!("neutral-optional-{role:?}")
}

fn sample(role: Role, time: f64, orientation: Quat) -> SensorSample {
    SensorSample {
        id: id(role),
        orientation_xyzw: orientation.to_array(),
        received_at_secs: time,
        acceleration_mps2: None,
        provenance: SensorProvenance::Measured,
    }
}

/// Six core roles plus a left foot and both upper arms, all assigned.
fn core_with_optional() -> TrackingCore {
    let mut core = TrackingCore::new(TrackingConfig::default()).unwrap();
    core.set_assignments(
        Role::CORE
            .into_iter()
            .chain(OPTIONAL)
            .map(|role| RoleAssignment {
                sensor_id: id(role),
                role,
            })
            .collect(),
    )
    .unwrap();
    core
}

/// 100 Hz desktop-preview stream over `ticks`: still core roles and left foot,
/// a right upper arm that swings while `arm_swings(tick)`, and a left upper
/// arm that never sends anything.
fn feed(
    core: &mut TrackingCore,
    ticks: std::ops::RangeInclusive<u32>,
    arm_swings: impl Fn(u32) -> bool,
) {
    for tick in ticks {
        let time = f64::from(tick) / 100.0;
        for role in Role::CORE.into_iter().chain([Role::LeftFoot]) {
            core.ingest(sample(role, time, Quat::IDENTITY)).unwrap();
        }
        let arm = if arm_swings(tick) {
            Quat::from_rotation_x(0.02 * tick as f32)
        } else {
            Quat::IDENTITY
        };
        core.ingest(sample(Role::RightUpperArm, time, arm)).unwrap();
        core.solve(time, &Anchors::default());
    }
}

fn roles(entries: &[(Role, String)]) -> Vec<Role> {
    entries.iter().map(|(role, _)| *role).collect()
}

fn movement_optional_roles(core: &TrackingCore) -> Vec<Role> {
    core.motion_calibration_status()
        .unwrap()
        .optional_segments
        .iter()
        .map(|segment| segment.role)
        .collect()
}

#[test]
fn moving_or_silent_optional_trackers_are_reported_and_never_block_the_core() {
    let mut core = core_with_optional();
    assert!(core.neutral_skipped_optional().is_empty());
    feed(&mut core, 0..=100, |_| true);

    // Before the capture: the same rule, as a preview.
    let blockers = core.neutral_optional_blockers(1.0);
    assert_eq!(
        roles(&blockers),
        vec![Role::LeftUpperArm, Role::RightUpperArm]
    );
    assert!(
        blockers[0].1.contains("no orientation"),
        "{}",
        blockers[0].1
    );
    assert!(!blockers[1].1.trim().is_empty());
    // The six core roles are ready regardless, and the check changes nothing.
    core.neutral_capture_ready(1.0, &Anchors::default(), true, None)
        .unwrap();
    assert!(core.neutral_skipped_optional().is_empty());

    core.calibrate_neutral(1.0, &Anchors::default(), true)
        .unwrap();
    assert_eq!(core.neutral_skipped_optional(), blockers.as_slice());

    // Only the still foot enters the movement calibration.
    core.begin_motion_calibration(1.0).unwrap();
    assert_eq!(movement_optional_roles(&core), vec![Role::LeftFoot]);
    core.cancel_motion_calibration();
}

#[test]
fn an_optional_tracker_that_settles_is_captured_by_the_next_neutral() {
    let mut core = core_with_optional();
    feed(&mut core, 0..=100, |_| true);
    core.calibrate_neutral(1.0, &Anchors::default(), true)
        .unwrap();
    assert!(roles(core.neutral_skipped_optional()).contains(&Role::RightUpperArm));

    // The arm now holds still for longer than the stability window.
    feed(&mut core, 101..=250, |_| false);
    assert_eq!(
        roles(&core.neutral_optional_blockers(2.5)),
        vec![Role::LeftUpperArm]
    );
    core.calibrate_neutral(2.5, &Anchors::default(), true)
        .unwrap();
    assert_eq!(
        roles(core.neutral_skipped_optional()),
        vec![Role::LeftUpperArm]
    );
    core.begin_motion_calibration(2.5).unwrap();
    assert_eq!(
        movement_optional_roles(&core),
        vec![Role::LeftFoot, Role::RightUpperArm]
    );

    core.clear_calibration();
    assert!(core.neutral_skipped_optional().is_empty());
}

#[test]
fn readiness_check_reports_core_problems_without_capturing() {
    let mut core = core_with_optional();
    // No samples yet: the six core roles are not ready.
    assert!(
        core.neutral_capture_ready(0.5, &Anchors::default(), true, None)
            .is_err()
    );
    feed(&mut core, 0..=100, |_| false);
    // An invalid configuration is rejected and leaves the current one in place.
    let mut invalid = core.config().clone();
    invalid.anthropometrics.standing_eye_height_m = f32::NAN;
    let before = core.config().clone();
    assert!(
        core.neutral_capture_ready(1.0, &Anchors::default(), true, Some(&invalid))
            .is_err()
    );
    assert_eq!(core.config().anthropometrics, before.anthropometrics);
    // A valid candidate is used for the check only, then put back.
    let mut candidate = before.clone();
    candidate.stable_window_secs = 0.5;
    core.neutral_capture_ready(1.0, &Anchors::default(), true, Some(&candidate))
        .unwrap();
    assert_eq!(core.config().stable_window_secs, before.stable_window_secs);
    assert!(core.calibration_forward().is_none());
}

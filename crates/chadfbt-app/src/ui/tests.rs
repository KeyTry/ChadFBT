use super::diagnostics::estimator_rows;
use super::overview::floor_mismatch_text;
use super::preview::preview_facing;
use super::trackers::identification_observations;
use super::*;

mod workflows;

#[test]
fn facing_cue_distinguishes_preview_live_and_latched_heading() {
    let mut snapshot = Snapshot {
        desktop_session: true,
        ..Default::default()
    };
    assert_eq!(
        preview_facing(&snapshot),
        Some((-Vec3::Z, "Preview forward"))
    );
    snapshot.desktop_session = false;
    assert_eq!(preview_facing(&snapshot), None);
    snapshot.hmd_forward = Some([2., 1., 0.]);
    assert_eq!(preview_facing(&snapshot), Some((Vec3::X, "Headset facing")));
    snapshot.calibration_forward = Some([0., 0., 3.]);
    assert_eq!(
        preview_facing(&snapshot),
        Some((Vec3::Z, "Calibration forward"))
    );
    snapshot.calibration_forward = Some([f32::NAN, 0., 0.]);
    assert_eq!(preview_facing(&snapshot), None);
}

#[test]
fn floor_mismatch_notice_needs_a_finite_offset_beyond_two_centimetres() {
    for quiet in [
        None,
        Some(0.),
        Some(0.019),
        Some(-0.02),
        Some(f32::NAN),
        Some(f32::INFINITY),
    ] {
        assert_eq!(floor_mismatch_text(quiet), None, "{quiet:?}");
    }
    let float = floor_mismatch_text(Some(0.042)).unwrap();
    assert!(float.contains("4.2 cm shorter") && float.contains("float"));
    let sink = floor_mismatch_text(Some(-0.05)).unwrap();
    assert!(sink.contains("5.0 cm taller") && sink.contains("sink"));
}

#[test]
fn estimator_rows_never_print_nonfinite_values_or_invent_latency() {
    let mut snapshot = Snapshot {
        solve_rate_hz: f32::NAN,
        solve_micros: f64::INFINITY,
        ..Default::default()
    };
    snapshot.estimator.hmd_extrapolated_secs = f32::NAN;
    snapshot.estimator.standing_space_rebases = 2;
    snapshot.estimator.last_rebase_degrees = f32::NEG_INFINITY;
    let rows = estimator_rows(&snapshot);
    for row in &rows {
        assert!(
            !row.value.contains("NaN") && !row.value.replace("inflations", "").contains("inf"),
            "{}",
            row.value
        );
    }
    let latency = rows
        .iter()
        .find(|row| row.name.starts_with("Packet"))
        .unwrap();
    assert_eq!(latency.value, "no samples");
    assert!(!estimator_summary(&snapshot).contains("NaN"));
    snapshot.estimator_settings.prediction = false;
    snapshot.estimator.prediction_active = true;
    let prediction = estimator_rows(&snapshot)
        .into_iter()
        .find(|row| row.name == "Motion prediction")
        .unwrap();
    assert_eq!(prediction.value, "Off");
}

#[test]
fn estimator_rows_show_heading_in_degrees_and_never_print_nonfinite() {
    use tracking_core::contact::ContactPhase;
    let mut snapshot = Snapshot::default();
    snapshot.estimator.stance_active = true;
    snapshot.estimator.stance.corrections[2] = 0.05934119; // 3.4 deg
    snapshot.estimator.stance.sigma[2] = 0.020943952; // 1.2 deg
    snapshot.estimator.contacts[0].phase = ContactPhase::Planted;
    snapshot.estimator.contacts[1].phase = ContactPhase::Settling;
    snapshot.estimator.leg_ik.lock_error_m[0] = 0.013;
    let rows = estimator_rows(&snapshot);
    let thigh = rows
        .iter()
        .find(|r| r.name == "Heading correction · L thigh")
        .unwrap();
    assert_eq!(thigh.value, "+3.4° ± 1.2°");
    assert_eq!(
        rows.iter()
            .find(|r| r.name == "L foot contact")
            .unwrap()
            .value,
        "planted"
    );
    assert_eq!(
        rows.iter()
            .find(|r| r.name == "R foot contact")
            .unwrap()
            .value,
        "settling"
    );
    assert!(
        rows.iter()
            .find(|r| r.name == "L foot lock")
            .unwrap()
            .value
            .contains("error 1.3 cm")
    );
    assert!(estimator_summary(&snapshot).contains("1 planted"));
    assert!(estimator_summary(&snapshot).contains("3.4°"));

    snapshot.estimator.stance.corrections = [f32::NAN; 6];
    snapshot.estimator.stance.sigma = [f32::INFINITY; 6];
    snapshot.estimator.stance.feet[0].last_nis = f32::NAN;
    snapshot.estimator.contacts[0].speed_mps = f32::INFINITY;
    snapshot.estimator.contact_speed_allowance_mps = [f32::NAN; 2];
    snapshot.estimator.leg_ik.lock_error_m = [f32::NAN; 2];
    snapshot.estimator.leg_ik.root_correction = [f32::INFINITY, 0., 0.];
    snapshot.estimator.leg_ik.flat_weight = [f32::NAN; 2];
    for row in estimator_rows(&snapshot) {
        assert!(
            !row.value.contains("NaN") && !row.value.replace("inflations", "").contains("inf"),
            "{}: {}",
            row.name,
            row.value
        );
        assert!(!row.help.is_empty());
    }
    let summary = estimator_summary(&snapshot);
    assert!(!summary.contains("NaN") && !summary.contains("inf"));
    assert!(summary.contains("max heading correction n/a"));
}

#[test]
fn behind_camera_places_facing_to_the_away_side() {
    for direction in [-Vec3::Z, Vec3::X, Vec3::Z, -Vec3::X] {
        let front_yaw = direction.x.atan2(direction.z);
        let camera = Camera {
            yaw: front_yaw + std::f32::consts::PI,
            ..Camera::default()
        };
        let (_, forward, _, _) = camera.basis();
        assert!(forward.dot(direction) > 0.9);
    }
}

#[test]
fn queued_transport_rotations_cannot_identify_a_tracker_but_new_clean_motion_can() {
    let mut snapshot = Snapshot {
        trackers: vec![TrackerView {
            id: "moving".to_owned(),
            orientation: [0., 0., 0., 1.],
            packets: 100,
            age_seconds: 0.,
            device_packet_age_seconds: Some(0.),
            transport_invalidated: true,
            ..Default::default()
        }],
        ..Default::default()
    };
    let mut session = identification::Session::start(0., &identification_observations(&snapshot));
    for step in 1..=90 {
        snapshot.trackers[0].packets += 1;
        snapshot.trackers[0].orientation = Quat::from_rotation_y(step as f32 * 0.04).to_array();
        session.observe(
            f64::from(step) / 30.,
            &identification_observations(&snapshot),
        );
    }
    assert_eq!(
        session.outcome(),
        Some(&identification::Outcome::NoMovement)
    );
    snapshot.trackers[0].transport_invalidated = false;
    let mut clean = identification::Session::start(3., &identification_observations(&snapshot));
    for step in 1..=90 {
        snapshot.trackers[0].packets += 1;
        snapshot.trackers[0].orientation = Quat::from_rotation_y(step as f32 * 0.04).to_array();
        clean.observe(
            3. + f64::from(step) / 30.,
            &identification_observations(&snapshot),
        );
    }
    assert_eq!(clean.candidate_id(), Some("moving"));
    snapshot.trackers[0].transport_invalidated = true;
    assert!(!clean.candidate_still_connected(&identification_observations(&snapshot)));
}

//! Exercise the production egui widgets with synthetic events. There is no
//! window, tray, device, profile, network worker, or output endpoint here.
use super::*;
use egui::{Event, Key, Modifiers, PointerButton, Pos2, RawInput, Shape};

struct Window {
    app: ChadApp,
    ctx: egui::Context,
    snapshot: Snapshot,
    worker: WorkerStatus,
    commands: mpsc::Receiver<Command>,
    screen: Rect,
    now: f64,
    labels: Vec<(String, Rect)>,
}

fn connected_set(assigned: bool) -> Snapshot {
    let mut s = Snapshot {
        desktop_session: true,
        receiver_available: true,
        height_m: 1.5,
        ..Snapshot::default()
    };
    for (index, &(role, _)) in ROLES[..Role::CORE.len()].iter().enumerate() {
        let id = format!("test-{index}");
        if assigned {
            s.assignments.insert(role.to_owned(), id.clone());
        }
        s.trackers.push(TrackerView {
            id,
            label: format!("Unit {index}"),
            role: assigned.then(|| role.to_owned()),
            device_packet_age_seconds: Some(0.01),
            packets: 1,
            orientation: Quat::IDENTITY.to_array(),
            eligible_for_calibration: true,
            ..Default::default()
        });
    }
    s
}

impl Window {
    fn new(snapshot: Snapshot, width: f32, height: f32) -> Self {
        let ctx = egui::Context::default();
        theme::install(&ctx);
        let (tx, commands) = mpsc::channel();
        let handle = AppHandle {
            commands: tx,
            health: Default::default(),
            state: Default::default(),
        };
        let mut window = Self {
            app: ChadApp::from_handle(handle, mpsc::channel().1),
            ctx,
            snapshot,
            worker: WorkerStatus::Running,
            commands,
            screen: Rect::from_min_size(Pos2::ZERO, vec2(width, height)),
            now: 0.,
            labels: vec![],
        };
        window.refresh();
        window
    }

    fn frame(&mut self, events: Vec<Event>) {
        self.now += 0.05;
        let input = RawInput {
            time: Some(self.now),
            screen_rect: Some(self.screen),
            events,
            ..Default::default()
        };
        let mut output = self.ctx.run_ui(input, |ui| {
            self.app.render(ui, &self.snapshot, &self.worker);
        });
        // No GPU in these interaction tests.
        output.textures_delta.clear();
        self.labels.clear();
        for clipped in output.shapes {
            if let Shape::Text(text) = clipped.shape {
                let rect = text.galley.rect.translate(text.pos.to_vec2());
                // Exclude off-screen and clipped labels, including those
                // hidden below a scroll area. Allow pixel rounding.
                if self
                    .screen
                    .intersect(clipped.clip_rect)
                    .expand(2.)
                    .contains_rect(rect)
                {
                    self.labels.push((text.galley.text().to_string(), rect));
                }
            }
        }
    }

    fn refresh(&mut self) {
        self.frame(vec![]);
        self.frame(vec![]);
    }

    fn find(&self, name: &str) -> Option<Rect> {
        self.labels
            .iter()
            .find(|(text, _)| text.trim() == name)
            .map(|(_, r)| *r)
    }

    fn visible(&self, name: &str) -> Rect {
        self.find(name).unwrap_or_else(|| {
            panic!(
                "{name:?} missing at {:?} in {:?}",
                self.screen.size(),
                self.labels.iter().map(|(text, _)| text).collect::<Vec<_>>()
            )
        })
    }

    fn click(&mut self, name: &str) {
        self.click_at(self.visible(name).center());
    }

    fn click_at(&mut self, pos: Pos2) {
        for pressed in [true, false] {
            self.frame(vec![
                Event::PointerMoved(pos),
                Event::PointerButton {
                    pos,
                    button: PointerButton::Primary,
                    pressed,
                    modifiers: Modifiers::NONE,
                },
            ]);
        }
        self.refresh();
    }

    fn key(&mut self, key: Key) {
        for pressed in [true, false] {
            self.frame(vec![Event::Key {
                key,
                physical_key: None,
                pressed,
                repeat: false,
                modifiers: Modifiers::NONE,
            }]);
        }
        self.refresh();
    }

    fn command(&self) -> Command {
        let command = self.commands.try_recv().expect("expected one UI command");
        self.no_command();
        command
    }

    #[track_caller]
    fn no_command(&self) {
        if let Ok(cmd) = self.commands.try_recv() {
            panic!("unexpected UI command {cmd:?}");
        }
    }
}

#[test]
fn daily_tasks_fit_and_movement_starts_with_one_click() {
    for (width, height) in [
        (900., 600.),
        (1080., 600.),
        (1080., 680.),
        (1180., 720.),
        (1240., 780.),
        (1430., 820.),
        (1600., 980.),
        (1920., 1080.),
    ] {
        let mut w = Window::new(connected_set(true), width, height);
        for name in [
            "Eye height",
            "150.0",
            "6 of 6 ready",
            "6 connected",
            "Chest",
            "Body preview",
            "Front",
            "Side",
        ] {
            w.visible(name);
        }
        w.visible("Right calf");
        w.click("Calibrate by movement");
        assert!(matches!(w.command(), Command::CalibrateMotion));
    }
}

#[test]
fn disconnected_stale_unassigned_and_missing_live_anchor_block_calibration() {
    let mut w = Window::new(connected_set(false), 1180., 720.);
    w.visible("0 of 6 ready");
    w.click("Calibrate by movement");
    w.no_command();
    for issue in 0..5 {
        let mut s = connected_set(true);
        match issue {
            0 => s.trackers[0].device_packet_age_seconds = Some(2.),
            1 => s.trackers[0].transport_invalidated = true,
            2 => s.trackers[0].eligible_for_calibration = false,
            3 => s.desktop_session = false,
            _ => s.receiver_available = false,
        }
        w.snapshot = s;
        w.refresh();
        if issue < 3 {
            w.visible("5 of 6 ready");
        }
        w.click("Calibrate by movement");
        w.no_command();
    }
}

#[test]
fn height_edits_commit_only_on_accept_and_follow_later_measurements() {
    let mut w = Window::new(connected_set(true), 1180., 720.);
    w.click("150.0");
    w.frame(vec![Event::Text("160,5".into())]);
    w.no_command();
    w.key(Key::Enter);
    assert!(matches!(w.command(), Command::SetHeight(m) if (m - 1.605).abs() < 1e-5));
    w.snapshot.height_m = 1.7;
    w.refresh();
    w.click("170.0");
    w.frame(vec![Event::Text("180".into())]);
    w.key(Key::Escape);
    w.visible("170.0");
    w.no_command();
    w.click("170.0");
    w.frame(vec![Event::Text("600".into())]);
    w.key(Key::Enter);
    w.visible("Height unchanged. Enter 80 to 250 cm.");
    w.visible("170.0");
    w.no_command();
}

#[test]
fn headset_measurement_requires_a_valid_pose_in_a_mode_that_uses_it() {
    let mut w = Window::new(connected_set(true), 1240., 780.);
    w.click("Use headset");
    w.no_command();
    w.snapshot.hmd_connected = true;
    w.snapshot.hmd_standing_height_m = Some(1.5);
    w.snapshot.output_mode = OutputMode::DesktopOnly;
    w.refresh();
    w.click("Use headset");
    w.no_command();
    w.snapshot.output_mode = OutputMode::Auto;
    w.refresh();
    w.click("Use headset");
    assert!(matches!(w.command(), Command::UseCurrentHeadsetHeight));
}

#[test]
fn assignment_respects_the_location_in_either_click_order() {
    for location_first in [false, true] {
        let mut w = Window::new(connected_set(false), 1180., 720.);
        w.click("Trackers");
        if location_first {
            w.click("Right thigh");
            w.click("Unit 3");
        } else {
            w.click("Unit 3");
            w.click("Right thigh");
        }
        w.no_command();
        w.click("Assign to Right thigh");
        assert!(
            matches!(w.command(), Command::Assign { id, role: Some(role) }
            if id == "test-3" && role == "right_thigh")
        );
    }
}

#[test]
fn tracker_details_distinguish_wireless_health_from_mount_confirmation() {
    let mut s = connected_set(true);
    s.trackers[0].rssi_dbm = Some(-47);
    s.trackers[0].temperature_c = Some(28.5);
    let mut w = Window::new(s, 1240., 780.);
    w.click("Trackers");
    w.click("Unit 0");
    w.visible("Waiting for neutral capture");
    w.visible("Wi-Fi signal · -47 dBm");
    w.visible("IMU temperature · 28.5 °C");
    w.snapshot
        .manual_mounts
        .push(crate::model::ManualMountView {
            role: "chest".into(),
            ..Default::default()
        });
    w.refresh();
    w.visible("Direction not confirmed");
    w.snapshot.manual_mounts[0].confirmed = true;
    w.refresh();
    w.visible("Direction confirmed");
    w.no_command();
}

#[test]
fn a_spare_never_defaults_to_displacing_a_saved_tracker() {
    let mut s = connected_set(true);
    s.trackers.remove(0);
    s.trackers.push(TrackerView {
        id: "extra".into(),
        label: "Spare".into(),
        device_packet_age_seconds: Some(0.01),
        ..Default::default()
    });
    let mut w = Window::new(s, 1240., 780.);
    w.click("Trackers");
    w.visible("All six locations assigned");
    w.click("Spare");
    assert!(w.find("Assign to Chest").is_none());
    // The left column also lists this saved tracker by location.
    let (_, chest) = w.labels.iter().rfind(|(text, _)| text == "Chest").unwrap();
    w.click_at(chest.center());
    w.visible("Replaces test-0 at Chest.");
    w.no_command();
    w.click("Assign to Chest");
    assert!(
        matches!(w.command(), Command::Assign { id, role: Some(role) }
        if id == "extra" && role == "chest")
    );
}

#[test]
fn a_gesture_started_capture_can_be_cancelled_from_settings() {
    let mut w = Window::new(connected_set(true), 900., 600.);
    w.click("Settings");
    w.snapshot.calibration_request_kind = CalibrationRequestKind::MotionPose;
    w.snapshot.calibration_request.phase = CalibrationRequestPhase::Countdown;
    w.snapshot.calibration_request.seconds_remaining = 3.;
    w.refresh();
    w.visible("Get ready");
    w.visible("Output paused");
    w.click("Cancel capture");
    assert!(matches!(w.command(), Command::CancelCalibration));
    w.snapshot.calibration_request.phase = CalibrationRequestPhase::Moving;
    w.refresh();
    w.visible("Move now");
    w.key(Key::Escape);
    assert!(matches!(w.command(), Command::CancelCalibration));
}

#[test]
fn stopped_or_stalled_worker_hides_stale_status_and_all_edit_controls() {
    let mut w = Window::new(connected_set(true), 1180., 720.);
    w.visible("6 connected");
    for offline in [WorkerStatus::Stalled(3.), WorkerStatus::Stopped(None)] {
        w.worker = offline;
        w.refresh();
        w.visible("Tracking unavailable");
        for hidden in [
            "Eye height",
            "6 connected",
            "6 of 6 ready",
            "Calibrate by movement",
        ] {
            assert!(w.find(hidden).is_none(), "{hidden}");
        }
        w.no_command();
    }
}

/// A deliberate quarter-turn and return while the rest of the set moves.
fn movement_match() -> Window {
    let mut w = Window::new(connected_set(false), 900., 600.);
    w.click("Trackers");
    w.click("Identify Chest");
    w.visible("Rotate Chest now");
    for frame in 1..=60 {
        let phase = (frame as f32 * std::f32::consts::PI / 54.).sin().max(0.);
        for (index, t) in w.snapshot.trackers.iter_mut().enumerate() {
            t.packets += 1;
            let turn = if index == 4 { 90. } else { 30. };
            t.orientation = Quat::from_rotation_y((turn * phase).to_radians()).to_array();
        }
        w.frame(vec![]);
    }
    w.visible("Movement match");
    w.visible("Assign to Chest");
    w.no_command();
    w
}

#[test]
fn movement_match_allows_other_motion_and_waits_for_named_confirmation() {
    let mut w = movement_match();
    w.click("Right calf");
    w.no_command();
    w.click("Assign to Right calf");
    assert!(
        matches!(w.command(), Command::Assign { id, role: Some(role) }
        if id == "test-4" && role == "right_calf")
    );
    w.snapshot
        .assignments
        .insert("right_calf".into(), "test-4".into());
    w.snapshot.trackers[4].role = Some("right_calf".into());
    w.refresh();
    w.visible("1 of 6 assigned");
    w.visible("Identify Chest");
    w.no_command();
}

#[test]
fn an_unseen_restart_invalidates_a_pending_movement_match() {
    let mut w = movement_match();
    w.snapshot.trackers[4].packets += 1;
    w.snapshot.trackers[4].measurement_epoch += 1;
    w.refresh();
    w.visible("Try again");
    assert!(w.find("Assign to Chest").is_none());
    w.no_command();
}

#[test]
fn a_reconnected_match_cannot_be_confirmed_after_an_interruption() {
    let mut w = movement_match();
    w.snapshot.trackers[4].device_packet_age_seconds = None;
    w.frame(vec![]);
    w.snapshot.trackers[4].device_packet_age_seconds = Some(0.);
    w.refresh();
    w.visible("Try again");
    assert!(w.find("Assign to Chest").is_none());
    w.no_command();
}

#[test]
fn the_requested_sink_is_never_used_as_proof_of_valid_poses() {
    use crate::model::TargetView;
    let mut s = connected_set(true);
    s.desktop_session = false;
    s.targets = vec![TargetView::default(); 6];
    for sink in [OutputSink::SteamVr, OutputSink::Osc] {
        s.output_sink = sink;
        for target in &mut s.targets {
            target.valid = false;
        }
        let check = |s: &Snapshot, expected| {
            assert_eq!(output_status(s).label, expected);
            Window::new(s.clone(), 900., 600.).visible(expected);
        };
        check(&s, "No valid poses");
        s.targets[0].valid = true;
        check(&s, "Partial output");
        for target in &mut s.targets {
            target.valid = true;
        }
        assert_eq!(output_status(&s).color, TEAL);
        check(
            &s,
            if sink == OutputSink::SteamVr {
                "SteamVR ready"
            } else {
                "OSC ready"
            },
        );
        s.output_error = Some("Local send failed".into());
        check(&s, "Output error");
        assert_eq!(output_status(&s).color, RED);
        assert!(output_status(&s).detail.contains("Local send failed"));
        s.output_error = None;
        s.calibration_request.phase = CalibrationRequestPhase::WaitingStable;
        check(&s, "Paused");
        s.calibration_request.phase = CalibrationRequestPhase::Idle;
    }
}

#[test]
fn missing_optional_sensor_does_not_block_core_movement_calibration() {
    let mut s = connected_set(true);
    s.assignments.insert("left_foot".into(), "spare".into());
    s.manual_mounts.push(crate::model::ManualMountView {
        role: "left_foot".into(),
        ..Default::default()
    });
    let mut w = Window::new(s, 1180., 720.);
    w.click("Calibrate by movement");
    assert!(matches!(w.command(), Command::CalibrateMotion));
}

#[test]
fn manual_mounting_can_capture_neutral_without_changing_the_daily_method() {
    let mut w = Window::new(connected_set(true), 1180., 720.);
    w.click("Settings");
    w.click("Manual mounting");
    w.visible("Body preview");
    w.click("Capture neutral");
    assert!(matches!(w.command(), Command::Calibrate));
}

#[test]
fn manual_confirmation_requires_a_measured_rotation_and_the_workers_accepted_values() {
    let mut s = connected_set(true);
    s.calibrated = true;
    s.manual_mounts.push(crate::model::ManualMountView {
        role: "chest".into(),
        can_adjust: true,
        ..Default::default()
    });
    let mut w = Window::new(s, 1700., 1500.);
    w.click("Settings");
    w.click("Manual mounting");
    w.app.manual_values[0] = 10.;
    w.refresh();
    w.click("Confirm direction");
    w.no_command();
    w.click("Apply adjustments");
    assert!(matches!(
        w.command(),
        Command::SetManualMount {
            forward_degrees: 10.,
            ..
        }
    ));
    w.click("Confirm direction");
    w.no_command();
    w.snapshot.manual_mounts[0].forward_degrees = 10.;
    w.snapshot.trackers[0].estimated_held = true;
    w.refresh();
    w.click("Confirm direction");
    w.no_command();
    w.snapshot.trackers[0].estimated_held = false;
    w.refresh();
    w.click("Confirm direction");
    assert!(matches!(w.command(), Command::ConfirmManualMount { role } if role == "chest"));
    w.snapshot.manual_mounts[0].confirmed = true;
    w.refresh();
    w.click("Confirm direction");
    w.no_command();
}

#[test]
fn changing_output_and_recording_remain_directly_accessible() {
    let mut w = Window::new(connected_set(true), 1180., 720.);
    w.click("Output off");
    w.click("Desktop only");
    assert!(matches!(
        w.command(),
        Command::SetOutputMode(OutputMode::DesktopOnly)
    ));
    w.click("Diagnostics");
    w.click("Record session");
    assert!(matches!(w.command(), Command::StartRecording));
    w.snapshot.recording = Some("simulated".into());
    w.click("Overview");
    w.click("Stop recording");
    assert!(matches!(w.command(), Command::StopRecording));
}

#[test]
fn an_expanded_preview_still_exposes_the_last_capture_result() {
    let mut w = Window::new(connected_set(true), 900., 600.);
    w.app.expanded = true;
    w.snapshot.calibration_request_kind = CalibrationRequestKind::MotionPose;
    w.snapshot.calibration_request.phase = CalibrationRequestPhase::TimedOut;
    w.refresh();
    w.visible("Movement calibration timed out");
    w.click("View on Overview");
    w.visible("Eye height");
    w.visible("Movement calibration timed out");
    w.no_command();
}

#[test]
fn manual_recovery_rechecks_the_headset_at_confirmation_and_undo_waits() {
    let mut s = connected_set(true);
    s.desktop_session = false;
    s.calibrated = true;
    s.direction_calibrated = true;
    s.hmd_connected = true;
    s.hmd_standing_height_m = Some(s.height_m);
    let mut w = Window::new(s, 900., 600.);
    let confirm = "I'm upright and still · Recover";
    w.click("Recover heading");
    w.visible(confirm);
    w.no_command();
    w.snapshot.hmd_connected = false;
    w.snapshot.hmd_standing_height_m = None;
    w.refresh();
    w.click(confirm);
    w.no_command();
    w.key(Key::Escape);
    w.no_command();
    w.snapshot.hmd_connected = true;
    w.snapshot.hmd_standing_height_m = Some(w.snapshot.height_m);
    w.refresh();
    w.click("Recover heading");
    w.click(confirm);
    assert!(matches!(w.command(), Command::RequestRecovery));
    w.snapshot.can_undo_recovery = true;
    w.snapshot.recovery_pending = true;
    w.refresh();
    w.click("Undo recovery");
    w.no_command();
    w.snapshot.recovery_pending = false;
    w.refresh();
    w.click("Undo recovery");
    assert!(matches!(w.command(), Command::UndoRecovery));
}

#[test]
fn clearing_calibration_is_explicit_and_profile_protection_disables_saving() {
    let mut s = connected_set(true);
    s.calibrated = true;
    s.profile_locked = true;
    let mut w = Window::new(s, 1600., 1080.);
    w.click("Settings");
    w.click("Save profile now");
    w.no_command();
    w.click("Clear calibration");
    w.visible("Clear calibration?");
    w.no_command();
    w.click("Cancel");
    w.no_command();
    assert!(w.app.confirmation.is_none());
    w.click("Clear calibration");
    // The dialog and the disabled page behind it both contain this text.
    let position = w
        .labels
        .iter()
        .rev()
        .find(|(name, _)| name == "Clear calibration")
        .expect("explicit clear button")
        .1
        .center();
    w.click_at(position);
    assert!(matches!(w.command(), Command::ClearCalibration));
}

#[test]
fn timeout_offers_retry_only_while_the_worker_has_a_reusable_neutral() {
    let mut s = connected_set(true);
    s.calibration_request.phase = CalibrationRequestPhase::TimedOut;
    s.calibration_request_kind = CalibrationRequestKind::MotionPose;
    s.motion_move_available = true;
    let mut w = Window::new(s, 900., 600.);
    w.visible("Movement calibration timed out");
    w.click("Retry movement");
    assert!(matches!(w.command(), Command::CalibrateMotionMove));
    w.snapshot.motion_move_available = false;
    w.refresh();
    assert!(w.find("Retry movement").is_none());
    w.click("Use the held ski pose instead");
    assert!(matches!(
        w.command(),
        Command::SetCalibrationMethod(CalibrationMethod::SkiPose)
    ));
    w.snapshot.calibration_method = CalibrationMethod::SkiPose;
    w.refresh();
    w.click("Capture neutral");
    assert!(matches!(w.command(), Command::Calibrate));
}

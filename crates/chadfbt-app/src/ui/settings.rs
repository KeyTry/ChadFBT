//! Less frequent configuration is separated from the day-to-day workspace.
use super::*;
use crate::audio_cues::AudioMode;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum SettingsTab {
    Tracking,
    Mounting,
    Estimator,
}

impl ChadApp {
    pub(super) fn settings(&mut self, ui: &mut Ui, s: &Snapshot) {
        ui.horizontal_wrapped(|ui| {
            for (tab, label) in [
                (SettingsTab::Tracking, "Tracking"),
                (SettingsTab::Mounting, "Manual mounting"),
                (SettingsTab::Estimator, "Estimator"),
            ] {
                if choice(ui, label, self.settings_tab == tab).clicked() {
                    self.settings_tab = tab;
                    self.expanded = false;
                    self.prediction_lead_dirty = false;
                }
            }
        });
        ui.add_space(4.);
        match self.settings_tab {
            SettingsTab::Tracking => {
                let (mut left, mut right) = split(ui, 0.5);
                scroller(&mut left, "tracking", |ui| {
                    panel(ui, |ui| self.output_settings(ui, s));
                    ui.add_space(4.);
                    panel(ui, |ui| self.calibration_settings(ui, s));
                });
                scroller(&mut right, "feedback", |ui| {
                    panel(ui, |ui| self.audio_settings(ui, s));
                    ui.add_space(4.);
                    panel(ui, |ui| self.gesture_settings(ui, s));
                    ui.add_space(4.);
                    panel(ui, |ui| {
                        heading(ui, "Local profile");
                        small(
                            ui,
                            if s.profile_locked {
                                "This profile is protected. Changes apply to this session only."
                            } else {
                                "Changes save automatically on this PC. Assignments and eye height are kept between sessions."
                            },
                        );
                        ui.horizontal_wrapped(|ui| {
                            if ui
                                .add_enabled(
                                    !s.profile_locked,
                                    egui::Button::new("Save profile now"),
                                )
                                .clicked()
                            {
                                self.handle.send(Command::SaveProfile);
                            }
                            if ui
                                .add_enabled(
                                    s.calibrated && !calibration_active(s),
                                    egui::Button::new(
                                        RichText::new("Clear calibration").color(RED),
                                    ),
                                )
                                .clicked()
                            {
                                self.confirmation = Some(Confirmation::ClearCalibration);
                            }
                        });
                        ui.collapsing("Profile location", |ui| small(ui, &s.profile_path));
                    });
                });
            }
            SettingsTab::Estimator => {
                scroller(ui, "estimator", |ui| self.estimator_controls(ui, s))
            }
            SettingsTab::Mounting => {
                if self.expanded {
                    self.preview(ui, s);
                } else {
                    let (mut left, mut right) = split(ui, 0.47);
                    scroller(&mut left, "mounting", |ui| {
                        panel(ui, |ui| self.manual_mounting(ui, s));
                    });
                    self.preview(&mut right, s);
                }
            }
        }
    }

    fn output_settings(&self, ui: &mut Ui, s: &Snapshot) {
        heading(ui, "Tracking output");
        ui.horizontal_wrapped(|ui| {
            for mode in OutputMode::ALL {
                if choice(ui, mode.label(), mode == s.output_mode).clicked()
                    && mode != s.output_mode
                {
                    self.handle.send(Command::SetOutputMode(mode));
                }
            }
        });
        let status = output_status(s);
        ui.label(RichText::new(status.detail).color(status.color));
        small(
            ui,
            match s.output_mode {
                OutputMode::Auto => {
                    "Switches from desktop preview to SteamVR when the headset is worn and live calibration is valid."
                }
                OutputMode::SteamVr => {
                    "Sends live tracking to the SteamVR driver. Wear your headset and complete calibration first."
                }
                OutputMode::Osc => {
                    "Sends live tracking to VRChat over OSC on port 9000. VRChat may keep the last pose after output stops."
                }
                OutputMode::DesktopOnly => {
                    "Ignores the headset and keeps tracking on this PC. Choose Auto to use headset height."
                }
            },
        );
        small(
            ui,
            "Preview poses stay local. Live output pauses during calibration.",
        );
        divider(ui);
        let mut motion = s.desktop_motion_enabled;
        if ui
            .checkbox(&mut motion, "Estimate desktop movement")
            .changed()
        {
            self.handle.send(Command::SetDesktopMotion(motion));
        }
        small(
            ui,
            "Experimental. Foot contact is inferred, so movement can drift. Recalibrate to return to the center.",
        );
        if motion && s.desktop_session && !s.desktop_motion_status.is_empty() {
            small(ui, &s.desktop_motion_status);
        }
    }

    fn calibration_settings(&self, ui: &mut Ui, s: &Snapshot) {
        heading(ui, "Calibration method");
        ui.horizontal_wrapped(|ui| {
            for (method, name) in [
                (CalibrationMethod::Movement, "Movement"),
                (CalibrationMethod::SkiPose, "Held ski pose"),
            ] {
                if choice(ui, name, s.calibration_method == method).clicked()
                    && s.calibration_method != method
                {
                    self.handle.send(Command::SetCalibrationMethod(method));
                }
            }
        });
        small(
            ui,
            match s.calibration_method {
                CalibrationMethod::Movement => {
                    "Stand still, bow, then lift each knee twice or do two slow squats. Keep facing the same direction."
                }
                CalibrationMethod::SkiPose => {
                    "Capture neutral first, then hold a forward bend. Use this fallback if movement calibration is difficult."
                }
            },
        );
        ui.collapsing("Experimental limits", |ui| {
            small(ui, super::calibration::limits_detail(s.desktop_session))
        });
        divider(ui);
        let mut auto = s.auto_eye_height;
        if ui
            .checkbox(&mut auto, "Update eye height during live calibration")
            .changed()
        {
            self.handle.send(Command::SetAutoEyeHeight(auto));
        }
        small(
            ui,
            "A live neutral capture can rescale the body when the headset differs by more than 1.5 cm within the standing tolerance. Turn this off to keep a manual value.",
        );
    }

    fn audio_settings(&self, ui: &mut Ui, s: &Snapshot) {
        heading(ui, "Calibration audio");
        ui.horizontal_wrapped(|ui| {
            for mode in AudioMode::ALL {
                if choice(ui, mode.label(), mode == s.audio_mode).clicked() && mode != s.audio_mode
                {
                    self.handle.send(Command::SetAudioMode(mode));
                }
            }
        });
        small(ui, "Uses the default Windows audio device.");
        if ui
            .add_enabled(
                !calibration_active(s) && s.audio_mode != AudioMode::Silent,
                egui::Button::new("Test sound"),
            )
            .on_disabled_hover_text("Choose voice or tones, then test outside calibration.")
            .clicked()
        {
            self.handle.send(Command::TestCalibrationSound);
        }
        if s.audio_mode == AudioMode::VoiceAndTones && !s.voice_status.is_empty() {
            small(ui, &s.voice_status);
        }
    }

    fn gesture_settings(&mut self, ui: &mut Ui, s: &Snapshot) {
        heading(ui, "Heading & gestures");
        let mut enabled = s.gesture_enabled;
        if ui
            .checkbox(&mut enabled, "Hands-free taps on chest or hip")
            .changed()
        {
            self.handle.send(Command::SetGesture(enabled));
        }
        small(
            ui,
            "Double tap to request heading recovery. Triple tap to start movement calibration or cancel a capture.",
        );
        small(
            ui,
            "Experimental. Stand upright and still with your head and torso facing forward. The pose checks still apply.",
        );
        if enabled && !s.gesture_status.is_empty() {
            small(ui, &format!("Last gesture · {}", s.gesture_status));
        }
        self.recovery_controls(ui, s);
    }

    fn manual_mounting(&mut self, ui: &mut Ui, s: &Snapshot) {
        heading(ui, "Manual mounting");
        small(
            ui,
            "Adjust one tracker at a time after neutral capture. Move it to check the preview before confirming its direction.",
        );
        if calibration_active(s) {
            small(ui, "Manual adjustments are unavailable during capture.");
            return;
        }
        if !s.calibrated || s.manual_mounts.is_empty() {
            self.neutral_for_mounting(ui, s);
            return;
        }
        if !s.manual_mounts.iter().any(|m| m.role == self.manual_role) {
            self.manual_role = s.manual_mounts[0].role.clone();
            self.manual_observed = None;
        }
        let old_role = self.manual_role.clone();
        ui.horizontal_wrapped(|ui| {
            for mount in &s.manual_mounts {
                if choice(
                    ui,
                    body_role_label(&mount.role),
                    mount.role == self.manual_role,
                )
                .clicked()
                {
                    self.manual_role.clone_from(&mount.role);
                }
            }
        });
        if old_role != self.manual_role {
            self.manual_observed = None;
        }
        let Some(mount) = s.manual_mounts.iter().find(|m| m.role == self.manual_role) else {
            return;
        };
        let observed = [
            mount.forward_degrees,
            mount.physical_degrees_xyz[0],
            mount.physical_degrees_xyz[1],
            mount.physical_degrees_xyz[2],
        ];
        if self.manual_observed != Some(observed) {
            self.manual_values = observed;
            self.manual_observed = Some(observed);
        }
        let sensor = s
            .trackers
            .iter()
            .find(|t| t.role.as_deref() == Some(self.manual_role.as_str()));
        let fresh = sensor.is_some_and(|t| measured_reading(s, t));
        if let Some(sensor) = sensor {
            small(
                ui,
                &format!(
                    "Selected: {} · {}",
                    body_role_label(&self.manual_role),
                    short_tracker_id(&sensor.id)
                ),
            );
            assignment_orientation_status(ui, sensor);
        } else {
            small(
                ui,
                &format!("Selected {}", body_role_label(&self.manual_role)),
            );
            small(ui, "Waiting for this tracker's first reading.");
        }
        // Reserve the same space as readings change from measured to held.
        draw_raw_sensor_axes(ui, sensor.filter(|_| fresh));
        if !mount.can_adjust {
            small(ui, "This tracker needs a new neutral pose.");
            self.neutral_for_mounting(ui, s);
            return;
        }
        ui.label(RichText::new("Bend direction · Y").strong());
        small(
            ui,
            "Changes which way this tracker bends while preserving its captured neutral pose. Start here.",
        );
        let bend = ui.add(
            egui::Slider::new(&mut self.manual_values[0], -180.0..=180.0)
                .suffix("°")
                .fixed_decimals(1),
        );
        let mut commit =
            bend.drag_stopped() || bend.lost_focus() || (bend.changed() && bend.clicked());
        ui.add_space(4.);
        ui.label(RichText::new("Physical mount trim · local X / Y / Z").strong());
        small(
            ui,
            "Drag an axis handle or use the sliders. The local trim uses Rx × Ry × Rz. Unlike bend direction, X and Z can change the captured standing tilt.",
        );
        commit |= draw_manual_gizmo(ui, &mut self.manual_values[1..4]);
        for (index, label) in ["X", "Y", "Z"].into_iter().enumerate() {
            let response = ui.add(
                egui::Slider::new(&mut self.manual_values[index + 1], -180.0..=180.0)
                    .text(label)
                    .suffix("°")
                    .fixed_decimals(1),
            );
            commit |= response.drag_stopped()
                || response.lost_focus()
                || (response.changed() && response.clicked());
        }
        let finite = self.manual_values.iter().all(|v| v.is_finite());
        let changed = self.manual_values != observed;
        if ui
            .add_enabled(changed && finite, egui::Button::new("Apply adjustments"))
            .clicked()
        {
            commit = true;
        }
        let mut reset = false;
        let mut undo = false;
        ui.horizontal_wrapped(|ui| {
            undo = ui
                .add_enabled(mount.can_undo, egui::Button::new("Undo adjustment"))
                .clicked();
            reset = ui
                .add_enabled(
                    mount.can_undo || observed.iter().any(|v| *v != 0.),
                    egui::Button::new("Reset this tracker"),
                )
                .clicked();
        });
        small(
            ui,
            if changed {
                "Apply the adjustment and check the preview before confirming."
            } else if mount.confirmed {
                "Direction confirmed for this tracker."
            } else if !fresh {
                "Move this tracker to verify direction."
            } else {
                "Direction not yet confirmed."
            },
        );
        // Only confirm the worker's accepted values. A rejected or delayed
        // adjustment cannot implicitly confirm the previous mounting.
        let can_confirm = fresh && finite && !changed && !mount.confirmed;
        let confirm = primary(ui, "Confirm direction", can_confirm).clicked();
        if reset || undo {
            let role = self.manual_role.clone();
            self.handle.send(if reset {
                Command::ResetManualMount { role }
            } else {
                Command::UndoManualMount { role }
            });
            self.manual_observed = None;
        } else if commit && changed && finite && ui.is_enabled() {
            self.handle.send(Command::SetManualMount {
                role: self.manual_role.clone(),
                forward_degrees: self.manual_values[0],
                physical_degrees_xyz: [
                    self.manual_values[1],
                    self.manual_values[2],
                    self.manual_values[3],
                ],
            });
        } else if confirm {
            self.handle.send(Command::ConfirmManualMount {
                role: self.manual_role.clone(),
            });
        }
        if !s.manual_mount_message.is_empty() {
            hint(ui, &s.manual_mount_message, AMBER);
        }
        small(
            ui,
            "Check every required segment before confirming. Confirmation alone cannot verify accuracy.",
        );
    }

    /// Estimator switches. Every change is one `SetEstimator` with the full
    /// settings; the runtime validates, persists and echoes them back.
    fn estimator_controls(&mut self, ui: &mut egui::Ui, s: &Snapshot) {
        let current = s.estimator_settings;
        if !self.prediction_lead_dirty {
            self.prediction_lead_ms = current.prediction_lead_ms;
        }
        panel(ui, |ui| {
            heading(ui, "Estimator · experimental");
            small(
                ui,
                "Each layer has synthetic tests. Compare on your own setup before drawing conclusions about tracking quality.",
            );
            let mut next = current;
            for (value, title, description) in [
                (
                    &mut next.stance_heading,
                    "Stance heading filter",
                    "Compares headset travel with leg motion over a planted foot. Needs a live headset and movement. Foot slip or a mounting error can look like drift.",
                ),
                (
                    &mut next.leg_ik,
                    "Contact-aware legs",
                    "Infers foot contact and adjusts the hips and legs to hold planted feet flat. A bad guess can briefly pin a moving foot.",
                ),
                (
                    &mut next.prediction,
                    "Motion prediction",
                    "Projects recent rotation to solve time. Predicting further ahead can overshoot when motion stops.",
                ),
                (
                    &mut next.hmd_extrapolation,
                    "Headset extrapolation",
                    "Advances headset and controller positions by up to 30 ms using their reported velocities. Orientation is unchanged.",
                ),
                (
                    &mut next.auto_rebase,
                    "Preserve calibration on recenter",
                    "Carries calibration across headset tracking jumps. A fast real movement mistaken for a recenter can rotate the body.",
                ),
                (
                    &mut next.angular_velocity_output,
                    "Send angular velocity to SteamVR",
                    "Off by default. The reference frame is unverified. A mismatch could make trackers spin or wobble.",
                ),
            ] {
                divider(ui);
                ui.checkbox(value, RichText::new(title).font(medium(16.)));
                small(ui, description);
            }
            divider(ui);
            let slider = egui::Slider::new(&mut self.prediction_lead_ms, 0.0..=30.0)
                .step_by(1.)
                .fixed_decimals(0)
                .suffix(" ms")
                .text("Prediction lead");
            let response = ui.add_enabled(next.prediction, slider)
                .on_hover_text("Predicts ahead to offset output delay. Larger leads can overshoot when you stop suddenly. Start with 0 ms.")
                .on_disabled_hover_text("Turn on motion prediction to use a lead.");
            if !ui.is_enabled() || calibration_active(s) {
                self.prediction_lead_dirty = false;
                return;
            }
            self.prediction_lead_dirty |= response.changed();
            // Each change saves settings. Commit once on release or focus loss.
            if self.prediction_lead_dirty
                && (response.drag_stopped()
                    || response.lost_focus()
                    || (!response.dragged() && !response.has_focus()))
            {
                self.prediction_lead_dirty = false;
                if self.prediction_lead_ms.is_finite() {
                    next.prediction_lead_ms = self.prediction_lead_ms.clamp(0., 30.);
                }
            }
            if next != current {
                self.handle.send(Command::SetEstimator(next));
            }
        });
        ui.add_space(4.);
        panel(ui, |ui| {
            heading(ui, "Legacy correction");
            let mut correction = s.experimental_correction;
            if ui
                .checkbox(&mut correction, "Experimental drift correction")
                .changed()
            {
                self.handle.send(Command::SetCorrection(correction));
            }
            small(
                ui,
                "Estimates thigh drift from knee hinge motion. The stance heading filter takes priority when both are on.",
            );
            if !s.correction.is_empty() {
                small(ui, &s.correction);
            }
            divider(ui);
            small(ui, &estimator_summary(s));
        });
    }
}

fn draw_raw_sensor_axes(ui: &mut egui::Ui, tracker: Option<&TrackerView>) {
    let (rect, response) =
        ui.allocate_exact_size(egui::vec2(ui.available_width(), 88.), Sense::hover());
    response.widget_info(|| {
        egui::WidgetInfo::labeled(
            egui::Role::Image,
            ui.is_enabled(),
            "Selected tracker's raw sensor axes: X red, Y green, Z blue.",
        )
    });
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 8, CARD);
    p.text(
        rect.left_top() + egui::vec2(10., 8.),
        egui::Align2::LEFT_TOP,
        "RAW SENSOR AXES",
        FontId::proportional(10.),
        MUTED,
    );
    let Some(tracker) = tracker else {
        p.text(
            rect.center(),
            Align2::CENTER_CENTER,
            "Waiting for a fresh rotation",
            medium(14.),
            MUTED,
        );
        return;
    };
    let camera = Camera {
        yaw: 2.35,
        pitch: 0.45,
        distance: 2.4,
        target: Vec3::ZERO,
    };
    draw_axes(&p, &camera, &rect, Vec3::ZERO, tracker.orientation, 0.65);
    p.text(
        rect.right_bottom() - egui::vec2(10., 8.),
        egui::Align2::RIGHT_BOTTOM,
        "X red · Y green · Z blue",
        FontId::proportional(10.),
        MUTED,
    );
}

// Each handle edits a real physical-trim component. The diagram displays that
// local trim, while the separate raw-axes display above shows sensor evidence.
fn draw_manual_gizmo(ui: &mut egui::Ui, degrees: &mut [f32]) -> bool {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 126.), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 8, CARD);
    p.text(
        rect.left_top() + egui::vec2(10., 8.),
        egui::Align2::LEFT_TOP,
        "LOCAL TRIM · DRAG AXIS HANDLE",
        FontId::proportional(10.),
        MUTED,
    );
    let q = Quat::from_rotation_x(degrees[0].to_radians())
        * Quat::from_rotation_y(degrees[1].to_radians())
        * Quat::from_rotation_z(degrees[2].to_radians());
    let camera = Camera {
        yaw: 2.35,
        pitch: 0.45,
        distance: 2.4,
        target: Vec3::ZERO,
    };
    let (_, _, right, up) = camera.basis();
    let center = rect.center() + egui::vec2(0., 10.);
    let mut committed = false;
    for (index, (axis, label, color)) in [
        (Vec3::X, "X", Color32::from_rgb(240, 105, 120)),
        (Vec3::Y, "Y", TEAL),
        (Vec3::Z, "Z", Color32::from_rgb(101, 162, 255)),
    ]
    .into_iter()
    .enumerate()
    {
        let rotated = q * axis;
        let end = center + egui::vec2(rotated.dot(right), -rotated.dot(up)) * 43.;
        p.line_segment([center, end], Stroke::new(3., color));
        p.circle_filled(end, 10., color);
        p.text(
            end,
            egui::Align2::CENTER_CENTER,
            label,
            FontId::proportional(11.),
            BG,
        );
        let handle = ui.interact(
            egui::Rect::from_center_size(end, egui::vec2(24., 24.)),
            ui.make_persistent_id(("mount_handle", index)),
            Sense::drag(),
        );
        handle.widget_info(|| {
            egui::WidgetInfo::labeled(
                egui::Role::Button,
                ui.is_enabled(),
                format!("Drag {label} physical mounting rotation"),
            )
        });
        if handle.dragged() {
            let delta = ui.input(|i| i.pointer.delta());
            degrees[index] = (degrees[index] + (delta.x - delta.y) * 0.5).clamp(-180., 180.);
        }
        committed |= handle.drag_stopped();
    }
    committed
}

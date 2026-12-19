//! Calibration, manual recovery confirmation and results belong to the window,
//! even if a gesture starts the request from a different page.
use super::*;
use CalibrationRequestKind as Kind;
use CalibrationRequestPhase as Phase;

fn dialog(id: &str) -> egui::Modal {
    egui::Modal::new(egui::Id::unique(id))
        .frame(panel_frame(24))
        .backdrop_color(Color32::from_black_alpha(172))
}

fn recovery_allowed(s: &Snapshot) -> bool {
    s.calibrated
        && s.direction_calibrated
        && !s.desktop_session
        && !s.calibration_preview
        && s.can_capture_height()
        && s.receiver_available
        && !calibration_active(s)
        && !s.recovery_pending
}

fn request_name(kind: Kind) -> &'static str {
    match kind {
        Kind::StandingHeight => "Headset height",
        Kind::MotionPose => "Movement calibration",
        Kind::NeutralPose => "Neutral pose",
        Kind::ForwardPose => "Forward bend",
    }
}

impl ChadApp {
    pub(super) fn dialogs(&mut self, ctx: &egui::Context, s: &Snapshot) {
        if calibration_active(s) {
            let request = &s.calibration_request;
            let cancel = dialog("capture")
                .show(ctx, |ui| {
                    ui.set_width(520.);
                    ui.horizontal(|ui| {
                        heading(ui, request_name(s.calibration_request_kind));
                        end(ui, |ui| {
                            small(ui, "Output paused");
                        });
                    });
                    divider(ui);
                    let (title, color) = match request.phase {
                        Phase::Moving => ("Move now", TEAL),
                        Phase::WaitingStable => ("Checking your pose", AMBER),
                        _ => ("Get ready", LINK),
                    };
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(title).font(bold(29.)).color(color));
                        end(ui, |ui| {
                            ui.label(RichText::new(format!("{:.0} s", request.seconds_remaining.ceil())).font(bold(29.)).color(color));
                        });
                    });
                    // Do not scroll the clock or Cancel out of reach, even on a
                    // small screen when the worker reports several blockers.
                    egui::ScrollArea::vertical()
                        .id_salt(("capture", request.request_id, request.phase as u8))
                        .max_height((ctx.content_rect().height() - 260.).max(110.))
                        .show(ui, |ui| {
                            ui.set_width(ui.available_width());
                            let silent = s.audio_mode == crate::audio_cues::AudioMode::Silent;
                            let details = if request.phase == Phase::Moving {
                                "Bow forward, then lift each knee twice or do two slow squats. Keep your knees pointing forward and avoid twisting.".to_owned()
                            } else if silent {
                                request
                                    .message
                                    .replace("after the next tone", "when the screen says Move now")
                                    .replace("After the tone", "When the screen says Move now")
                            } else {
                                request.message.clone()
                            };
                            ui.label(RichText::new(details).size(17.));
                            if request.phase == Phase::Moving {
                                small(
                                    ui,
                                    &format!("{:.1} s of movement. Finishes automatically once all six locations stay ready.", s.motion_elapsed_secs),
                                );
                                motion_progress(ui, s);
                            } else if s.calibration_request_kind == Kind::ForwardPose {
                                draw_forward_bend_guide(ui);
                            }
                        });
                    divider(ui);
                    ui.button("Cancel capture").clicked()
                })
                .inner;
            if cancel || ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape))
            {
                self.handle.send(Command::CancelCalibration);
            }
        } else if self.confirmation == Some(Confirmation::Recover) {
            let response = dialog("heading").show(ctx, |ui| {
                ui.set_width(410.);
                heading(ui, "Recover heading");
                ui.label("Stand upright and still, with your head and torso facing forward together. Recovery checks your pose and keeps your mounting adjustments.");
                if !recovery_allowed(s) {
                    hint(
                        ui,
                        if s.recovery_pending {
                            "Already checking your pose."
                        } else {
                            "Wear your headset and finish live calibration before recovering heading."
                        },
                        AMBER,
                    );
                }
                if primary(ui, "I'm upright and still · Recover", recovery_allowed(s)).clicked() {
                    self.handle.send(Command::RequestRecovery);
                    return true;
                }
                ui.button("Cancel").clicked()
            });
            if response.inner || response.should_close() {
                self.confirmation = None;
            }
        } else if self.confirmation == Some(Confirmation::ClearCalibration) {
            let response = dialog("clear").show(ctx, |ui| {
                ui.set_width(380.);
                heading(ui, "Clear calibration?");
                ui.label("Live tracking will stop until you calibrate again. Your tracker assignments and eye height will stay.");
                ui.horizontal(|ui| {
                    if ui.button("Cancel").clicked() {
                        return true;
                    }
                    if ui.button(RichText::new("Clear calibration").color(RED)).clicked() {
                        self.handle.send(Command::ClearCalibration);
                        return true;
                    }
                    false
                })
                .inner
            });
            if response.inner || response.should_close() {
                self.confirmation = None;
            }
        }
    }

    pub(super) fn recovery_controls(&mut self, ui: &mut Ui, s: &Snapshot) {
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(recovery_allowed(s), egui::Button::new("Recover heading"))
                .on_disabled_hover_text(
                    "Requires live calibration, a fresh headset pose and no pending request.",
                )
                .clicked()
            {
                self.confirmation = Some(Confirmation::Recover);
            }
            if s.can_undo_recovery
                && ui
                    .add_enabled(
                        !calibration_active(s) && !s.recovery_pending,
                        egui::Button::new("Undo recovery"),
                    )
                    .on_hover_text(
                        "Remove the last recovery adjustment, preserving subsequent corrections.",
                    )
                    .clicked()
            {
                self.handle.send(Command::UndoRecovery);
            }
        });
        if !s.recovery.is_empty() {
            small(ui, &s.recovery);
        }
    }

    pub(super) fn show_result(&self, s: &Snapshot) -> bool {
        matches!(
            s.calibration_request.phase,
            Phase::Captured | Phase::TimedOut | Phase::Cancelled
        ) && self.dismissed_result != Some(s.calibration_request.request_id)
    }

    pub(super) fn result_notice(&mut self, ui: &mut Ui, s: &Snapshot, compact: bool) {
        let r = &s.calibration_request;
        let (state, color) = match r.phase {
            Phase::Captured => ("complete", TEAL),
            Phase::Cancelled => ("cancelled", MUTED),
            _ => ("timed out", AMBER),
        };
        egui::Frame::new()
            .fill(PANEL)
            .inner_margin(12)
            .corner_radius(10)
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!(
                            "{} {state}",
                            request_name(s.calibration_request_kind)
                        ))
                        .font(medium(16.))
                        .color(color),
                    );
                    end(ui, |ui| {
                        if icon_button(ui, Icon::X, "Dismiss result", None).clicked() {
                            self.dismissed_result = Some(r.request_id);
                        }
                        if compact && link(ui, "View on Overview").clicked() {
                            self.navigate(Page::Overview);
                        }
                    });
                });
                if !compact {
                    small(ui, &r.message);
                    if s.motion_calibration.is_some() {
                        ui.collapsing("Movement details", |ui| motion_progress(ui, s));
                    }
                }
            });
    }
}

pub(super) fn limits_detail(preview: bool) -> &'static str {
    if preview {
        "Movement calibration assumes each tracker moves forward and back in one plane. In desktop preview: a sideways lean of the torso or a leg looks exactly like a different tracker direction and cannot be detected. Knees or toes pointing outward during squats bias the leg directions by several degrees, and nothing corrects this afterwards in desktop preview. Turning during the movement is detected; swapped trackers are only suspected. Validated on synthetic data only, not on a worn body."
    } else {
        "Movement calibration assumes each tracker moves forward and back in one plane. A sideways leg movement looks like a different tracker direction; only a sideways torso lean is exposed, by the headset's movement. Knees or toes pointing outward during squats bias the leg directions by several degrees; with the headset, the stance heading filter (if enabled) refines this while you move afterwards. Turning during the movement is detected; swapped trackers are only suspected. Validated on synthetic data only, not on a worn body."
    }
}

/// The segment's current blocker in plain words.
fn motion_segment_hint(segment: &MotionSegmentStatus) -> String {
    if segment.ready {
        return "ready".into();
    }
    let Some(blocker) = segment.blockers.first() else {
        return "keep moving".into();
    };
    match blocker.gate {
        MotionGate::NotStarted => "waiting to start".into(),
        MotionGate::NoData => "no data from this tracker".into(),
        MotionGate::Stale => "tracker data stopped".into(),
        MotionGate::Excitation => match segment.role {
            Role::Chest => "tilt further: bow deeper".into(),
            Role::Hip => "tilt further: push the hips back".into(),
            Role::LeftThigh | Role::RightThigh => "tilt further: lift the knee higher".into(),
            _ => "tilt further: bend the knee forward".into(),
        },
        MotionGate::Planarity => "keep it in one plane".into(),
        MotionGate::OneSidedness => "bend one way only, no swinging".into(),
        MotionGate::Repeatability if segment.repeatability_degrees.is_none() => {
            "wait: checking consistency".into()
        }
        MotionGate::Repeatability => "repeat the same movement".into(),
        MotionGate::ModelResidual => "forward and back only, not sideways".into(),
        MotionGate::Stability => "keep going: still settling".into(),
        MotionGate::KneeHyperextension => "knee bends backward: check assignment".into(),
        MotionGate::KneeAxis => "thigh and calf disagree: face one way".into(),
        MotionGate::KneeUnchecked => "wait: checking the knee".into(),
        MotionGate::BodyTurn => "you turned: face one way".into(),
        MotionGate::Reference => "no forward reference".into(),
    }
}

fn motion_role_label(role: Role) -> &'static str {
    match role {
        Role::Chest => "Chest",
        Role::Hip => "Hip",
        Role::LeftThigh => "L thigh",
        Role::RightThigh => "R thigh",
        Role::LeftCalf => "L calf",
        Role::RightCalf => "R calf",
        _ => "Other",
    }
}

fn reference_name(reference: MotionReference) -> &'static str {
    match reference {
        MotionReference::HeadsetYaw => "head direction at neutral",
        MotionReference::Fused => "both combined",
        MotionReference::NeckDisplacement => "neck movement",
    }
}

/// Headset forward diagnostics (live mode only).
fn headset_forward_text(status: &MotionCalibrationStatus) -> Option<String> {
    let headset = status.headset.as_ref()?;
    let used = reference_name(status.selected_reference);
    Some(match headset.difference_from_yaw_radians {
        Some(difference) if headset.available => format!(
            "Headset forward: neck movement points {:+.1}° from the head direction at neutral (±{:.0}°){}; using {used}.",
            difference.to_degrees(),
            headset
                .displacement_sigma_radians
                .unwrap_or(0.)
                .to_degrees(),
            if headset.disagreement_flagged {
                ", too far apart to combine"
            } else {
                ""
            },
        ),
        _ => format!(
            "Headset forward: {}; using {used}.",
            headset
                .reason
                .as_deref()
                .unwrap_or("neck movement not measured yet")
        ),
    })
}

/// Per-segment progress rows, warnings and (live) headset diagnostics.
fn motion_progress(ui: &mut egui::Ui, s: &Snapshot) {
    let Some(status) = &s.motion_calibration else {
        return;
    };
    egui::Grid::new("motion_calibration_rows")
        .num_columns(3)
        .spacing(egui::vec2(8., 4.))
        .show(ui, |ui| {
            for segment in &status.segments {
                ui.label(RichText::new(motion_role_label(segment.role)).small());
                let progress = if segment.progress.is_finite() {
                    segment.progress.clamp(0., 1.)
                } else {
                    0.
                };
                ui.add(
                    egui::ProgressBar::new(progress)
                        .desired_width(90.)
                        .desired_height(10.)
                        .fill(if segment.ready { TEAL } else { AMBER }),
                );
                let detail = segment
                    .blockers
                    .first()
                    .map_or("Ready.", |blocker| blocker.message.as_str());
                ui.add(
                    egui::Label::new(
                        RichText::new(motion_segment_hint(segment))
                            .small()
                            .color(if segment.ready { TEAL } else { MUTED }),
                    )
                    .wrap(),
                )
                .on_hover_text(detail);
                ui.end_row();
            }
        });
    for blocker in &status.blockers {
        if blocker.gate != MotionGate::NotStarted {
            hint(ui, &blocker.message, AMBER);
        }
    }
    let mut shown = Vec::new();
    for warning in &status.warnings {
        // The headset disagreement is a live-mode diagnostic; body turns are
        // already shown as a calibration-wide blocker.
        let skip = (s.desktop_session && warning.kind == MotionWarningKind::HeadsetDisagreement)
            || (warning.kind == MotionWarningKind::BodyTurn
                && status
                    .blockers
                    .iter()
                    .any(|b| b.gate == MotionGate::BodyTurn));
        if skip || shown.contains(&warning.message) {
            continue;
        }
        let title = match warning.kind {
            MotionWarningKind::BodyTurn => "Turned during the procedure",
            MotionWarningKind::SuspectedThighCalfSwap => "Thigh and calf trackers may be swapped",
            MotionWarningKind::SuspectedLeftRightSwap => "Left and right trackers may be swapped",
            MotionWarningKind::KneeHyperextension => "Knee would bend backward",
            MotionWarningKind::KneeAxisMismatch => "Thigh and calf bend in different directions",
            MotionWarningKind::SignFromKneeRule => "Direction chosen from the knee's bend",
            MotionWarningKind::HeadsetDisagreement => {
                "Head and torso may not have faced the same way"
            }
        };
        hint(ui, &format!("{title}. {}", warning.message), AMBER);
        shown.push(warning.message.clone());
    }
    if !s.desktop_session
        && let Some(text) = headset_forward_text(status)
    {
        small(ui, &text);
    }
}

// A side-view guide only: capture still relies on the user to adopt the pose.
pub(super) fn draw_forward_bend_guide(ui: &mut egui::Ui) {
    let (rect, response) =
        ui.allocate_exact_size(egui::vec2(ui.available_width(), 130.), Sense::hover());
    response.widget_info(|| {
        egui::WidgetInfo::labeled(
            egui::Role::Image,
            ui.is_enabled(),
            "Side view of a shallow forward skiing pose: feet flat, knees forward, hips back, torso leaning forward.",
        )
    });
    let p = ui.painter();
    p.rect_filled(rect, 8, CARD);
    let point = |x: f32, y: f32| rect.left_top() + egui::vec2(x * rect.width(), y * rect.height());
    let head = point(0.52, 0.17);
    let shoulder = point(0.49, 0.30);
    let hip = point(0.39, 0.60);
    let knee = point(0.52, 0.72);
    let ankle = point(0.47, 0.90);
    let toe = point(0.59, 0.90);
    p.line_segment(
        [point(0.23, 0.91), point(0.75, 0.91)],
        Stroke::new(1., MUTED),
    );
    p.circle_stroke(head, 7., Stroke::new(3., TEAL));
    for (a, b) in [(shoulder, hip), (hip, knee), (knee, ankle), (ankle, toe)] {
        p.line_segment([a, b], Stroke::new(4., TEAL));
    }
    p.line_segment([shoulder, point(0.47, 0.55)], Stroke::new(3., MUTED));
    p.arrow(
        point(0.66, 0.27),
        egui::vec2(rect.width() * 0.15, 0.),
        Stroke::new(2., AMBER),
    );
    p.text(
        point(0.65, 0.11),
        egui::Align2::LEFT_TOP,
        "FORWARD",
        FontId::proportional(10.),
        AMBER,
    );
    p.text(
        point(0.05, 0.12),
        egui::Align2::LEFT_TOP,
        "SIDE VIEW",
        FontId::proportional(10.),
        MUTED,
    );
}

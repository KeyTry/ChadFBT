//! Health and research instrumentation. These numbers describe data
//! availability and estimator behavior, not tracking accuracy.
use super::*;

mod optional;
pub(super) use optional::optional_heading_diagnostics;

impl ChadApp {
    pub(super) fn diagnostics(&self, ui: &mut Ui, s: &Snapshot) {
        let (mut left, mut right) = split(ui, 0.48);
        scroller(&mut left, "health", |ui| {
            panel(ui, |ui| {
                heading(ui, "Recording & export");
                small(
                    ui,
                    "Files stay on this PC. They can contain tracker identifiers, body measurements and motion. Record before calibration for replay.",
                );
                ui.horizontal_wrapped(|ui| {
                    if s.recording.is_none() {
                        if ui.button("Record session").clicked() {
                            self.handle.send(Command::StartRecording);
                        }
                    } else if ui.button(RichText::new("Stop recording").color(RED)).clicked() {
                        self.handle.send(Command::StopRecording);
                    }
                    if ui
                        .button("Save diagnostic snapshot")
                        .on_hover_text("Save the current status, firmware and packet rates to diagnostics.json.")
                        .clicked()
                    {
                        self.handle.send(Command::ExportDiagnostics);
                    }
                });
                if let Some(file) = &s.recording {
                    small(ui, file);
                }
                ui.collapsing("Local profile", |ui| small(ui, &s.profile_path));
            });
            ui.add_space(4.);
            panel(ui, |ui| {
                heading(ui, "Connections");
                small(ui, &s.status);
                metric(
                    ui,
                    "Tracker receiver",
                    if s.receiver_available {
                        "UDP 6969"
                    } else {
                        "Unavailable"
                    },
                );
                metric(
                    ui,
                    "Headset",
                    if s.hmd_connected {
                        "Connected"
                    } else {
                        "Offline"
                    },
                );
                metric(
                    ui,
                    "Hands",
                    &format!(
                        "Left {} · Right {}",
                        if s.hands_connected[0] { "on" } else { "off" },
                        if s.hands_connected[1] { "on" } else { "off" }
                    ),
                );
                metric(
                    ui,
                    "SteamVR",
                    if s.steamvr_connected {
                        "Connected"
                    } else {
                        "Not connected"
                    },
                );
                divider(ui);
                metric(ui, "Received packets", &s.packets_received.to_string());
                metric(ui, "Rejected packets", &s.malformed_packets.to_string());
                metric(
                    ui,
                    "Transport backlog resets",
                    &s.transport_resets.to_string(),
                );
                metric(
                    ui,
                    "Missing sequence numbers",
                    &s.sequence_missing.to_string(),
                );
                metric(
                    ui,
                    "Duplicate datagrams",
                    &s.sequence_duplicates.to_string(),
                );
                metric(
                    ui,
                    "Out-of-order datagrams",
                    &s.sequence_out_of_order.to_string(),
                );
                metric(
                    ui,
                    "Session",
                    &format!("{} min", finite((s.uptime_seconds / 60.) as f32, 0)),
                );
                metric(ui, "Dropped at receiver", &s.receive_dropped.to_string());
                egui::CollapsingHeader::new("Packet type counters").show(ui, |ui| {
                    for (kind, count) in &s.datagram_types {
                        small(ui, &format!("Datagram type {kind}: {count}"));
                    }
                    for (kind, count) in &s.payload_types {
                        small(ui, &format!("Payload {kind}: {count}"));
                    }
                });
            });
            ui.add_space(4.);
            panel(ui, |ui| {
                heading(ui, "Recent messages");
                if s.messages.is_empty() {
                    small(ui, "No diagnostic messages.");
                }
                for message in s.messages.iter().rev().take(12) {
                    small(ui, message);
                }
                if let Some(error) = &self.tray_error {
                    hint(ui, error, AMBER);
                }
            });
            ui.add_space(4.);
            panel(ui, |ui| {
                heading(ui, "Measurement age");
                small(
                    ui,
                    "A connected device can hold an older orientation while firmware suppresses unchanged rotations.",
                );
                for tracker in &s.trackers {
                    ui.label(RichText::new(&tracker.label).strong());
                    let transport = tracker
                        .device_packet_age_seconds
                        .filter(|age| age.is_finite())
                        .map(|age| format!("{age:.2} s"))
                        .unwrap_or_else(|| "unknown".to_owned());
                    small(
                        ui,
                        &format!(
                            "Device packet {transport} · orientation sample {} s",
                            finite(tracker.age_seconds, 2)
                        ),
                    );
                    small(
                        ui,
                        &format!(
                            "{} device datagrams · {} rotations · {} acceleration samples",
                            tracker.device_packets, tracker.packets, tracker.acceleration_packets
                        ),
                    );
                    if tracker.estimated_held {
                        ui.label(RichText::new("Firmware-held orientation · compatibility assumption · confidence ≤45%").small().color(AMBER));
                    }
                }
                if s.trackers.iter().any(|t| t.estimated_held) {
                    hint(
                        ui,
                        "A held rotation depends on compatible firmware, continuous device traffic and healthy status. It expires after 1.5 seconds of silence, a sensor error, a reconnect or a gap that could hide a rotation. Heartbeats alone cannot verify orientation. Drift correction skips held motion evidence.",
                        AMBER,
                    );
                }
            });
        });
        scroller(&mut right, "timing", |ui| {
            panel(ui, |ui| {
                heading(ui, "Estimator & timing");
                small(
                    ui,
                    "Latency starts at packet arrival on this PC. Firmware and Wi-Fi delays are excluded. Hover over a value for details.",
                );
                optional_heading_diagnostics(ui, s);
                for row in estimator_rows(s) {
                    metric(ui, row.name, &row.value).on_hover_text(row.help);
                }
            });
            ui.add_space(4.);
            panel(ui, |ui| {
                heading(ui, "Output confidence");
                small(ui, &output_status(s).detail);
                for target in &s.targets {
                    ui.horizontal(|ui| {
                        dot(
                            ui,
                            if target.valid && !target.source.contains("FirmwareHeld") {
                                TEAL
                            } else {
                                AMBER
                            },
                        );
                        ui.label(&target.name);
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            small(ui, &format!("{}%", finite(target.confidence * 100., 0)));
                        });
                    });
                    small(
                        ui,
                        &format!(
                            "{} · {}",
                            if target.valid { "Valid" } else { "Invalid" },
                            target.source
                        ),
                    );
                }
                hint(
                    ui,
                    "Trackers provide orientation and acceleration. Foot contact and joint positions are inferred. Headsets and controllers can provide absolute anchors. Confidence is an estimate of available evidence.",
                    MUTED,
                );
            });
        });
    }
}

fn metric(ui: &mut Ui, label: &str, value: &str) -> egui::Response {
    let label_font = FontId::proportional(if large(ui) { 16. } else { 13. });
    let value_font = medium(if large(ui) { 16. } else { 14. });
    let width = text_width(ui, label, label_font) + text_width(ui, value, value_font.clone());
    if width + 12. > ui.available_width() {
        ui.vertical(|ui| {
            ui.spacing_mut().item_spacing.y = 2.;
            small(ui, label);
            ui.label(RichText::new(value).font(value_font));
        })
        .response
    } else {
        ui.horizontal(|ui| {
            small(ui, label);
            end(ui, |ui| {
                ui.label(RichText::new(value).font(value_font));
            });
        })
        .response
    }
}

/// One line of the Diagnostics page's estimator block.
pub(super) struct EstimatorRow {
    pub(super) name: &'static str,
    pub(super) value: String,
    pub(super) help: &'static str,
}

/// Estimator and timing diagnostics, in display order. To show a new
/// `EstimatorStatus` field, push one more row here; Diagnostics renders the list.
pub(super) fn estimator_rows(s: &Snapshot) -> Vec<EstimatorRow> {
    let e = &s.estimator;
    let settings = &s.estimator_settings;
    let latency = match (s.packet_to_solve_p50_ms, s.packet_to_solve_p95_ms) {
        (Some(p50), Some(p95)) => format!("{} / {} ms", finite(p50, 1), finite(p95, 1)),
        _ => "no samples".to_owned(),
    };
    let rebases = if e.standing_space_rebases == 0 {
        "0".to_owned()
    } else {
        format!(
            "{} · last {}°",
            e.standing_space_rebases,
            finite(e.last_rebase_degrees, 1)
        )
    };
    let mut rows = vec![
        EstimatorRow {
            name: "Solve rate",
            value: format!("{} Hz", finite(s.solve_rate_hz, 0)),
            help: "Body solves completed in the last second. Output depends on the selected mode, valid calibration and available measurements.",
        },
        EstimatorRow {
            name: "Solve time",
            value: format!("{} us", finite(s.solve_micros as f32, 0)),
            help: "Time spent computing the latest body pose.",
        },
        EstimatorRow {
            name: "Packet to solve p50 / p95",
            value: latency,
            help: "From datagram receipt on this PC to the solve that used it, over the last second.",
        },
        EstimatorRow {
            name: "Receive drops",
            value: s.receive_dropped.to_string(),
            help: "Datagrams dropped because the worker fell behind. They also appear as missing sequence numbers.",
        },
        EstimatorRow {
            name: "Motion prediction",
            value: if !settings.prediction {
                "Off".to_owned()
            } else if e.prediction_active {
                "Active".to_owned()
            } else {
                "Idle (no fresh rotation rate)".to_owned()
            },
            help: "Active when at least one sensor orientation was extrapolated from a fresh measured rotation rate in the latest frame.",
        },
        EstimatorRow {
            name: "Headset extrapolation",
            value: if settings.hmd_extrapolation {
                format!("{} ms", finite(e.hmd_extrapolated_secs * 1000., 1))
            } else {
                "Off".to_owned()
            },
            help: "How far the headset position was advanced along its reported velocity in the latest frame.",
        },
        EstimatorRow {
            name: "Recenter carry-overs",
            value: rebases,
            help: "Explicit and automatic play-space rebases since start, with the turn of the latest one about the vertical axis.",
        },
        EstimatorRow {
            name: "Tracking discontinuities",
            value: e.tracking_discontinuities.to_string(),
            help: "Headset jumps found by the automatic detector, including ones that could not be carried over (no usable horizontal facing).",
        },
    ];
    push_stance_rows(&mut rows, s);
    push_contact_rows(&mut rows, s);
    push_leg_ik_rows(&mut rows, s);
    rows
}

/// Radians to a signed degree string; "n/a" when nonfinite.
fn signed_degrees(radians: f32) -> String {
    if radians.is_finite() {
        format!("{:+.1}°", radians.to_degrees())
    } else {
        "n/a".to_owned()
    }
}

fn unsigned_degrees(radians: f32) -> String {
    if radians.is_finite() {
        format!("{:.1}°", radians.abs().to_degrees())
    } else {
        "n/a".to_owned()
    }
}

fn phase_name(phase: tracking_core::contact::ContactPhase) -> &'static str {
    use tracking_core::contact::ContactPhase;
    match phase {
        ContactPhase::Swing => "swing",
        ContactPhase::Settling => "settling",
        ContactPhase::Planted => "planted",
    }
}

fn push_stance_rows(rows: &mut Vec<EstimatorRow>, s: &Snapshot) {
    use tracking_core::stance_heading::StanceHeadingStatus as St;
    let e = &s.estimator;
    let status = if !s.estimator_settings.stance_heading {
        "Off".to_owned()
    } else if !e.stance_active {
        "Inactive (needs live headset and a usable leg chain)".to_owned()
    } else {
        match e.stance.status {
            St::Idle => "Active · idle (no planted foot)",
            St::Observing => "Active · observing planted foot",
            St::Updated => "Active · updated",
            St::Rejected => "Active · measurements rejected",
            St::Discontinuity => "Active · headset discontinuity",
            St::InvalidInput => "Active · invalid input ignored",
        }
        .to_owned()
    };
    rows.push(EstimatorRow {
        name: "Stance heading filter",
        value: status,
        help: "Whether the heading-drift filter ran this frame and what it did. 'Idle' just means no foot is standing still, so nothing can be learned. This describes the filter's own state, not tracking accuracy.",
    });
    const NAMES: [&str; 6] = [
        "Heading correction · chest",
        "Heading correction · hip",
        "Heading correction · L thigh",
        "Heading correction · R thigh",
        "Heading correction · L calf",
        "Heading correction · R calf",
    ];
    const HELPS: [&str; 6] = [
        "Estimated yaw drift removed from the chest sensor, with the filter's 1-sigma uncertainty. The uncertainty is the model's own consistency estimate, not a measurement of tracking accuracy.",
        "Estimated yaw drift removed from the hip sensor, with the filter's 1-sigma uncertainty. The uncertainty is the model's own consistency estimate, not a measurement of tracking accuracy.",
        "Estimated yaw drift removed from the left thigh sensor, with the filter's 1-sigma uncertainty. The uncertainty is the model's own consistency estimate, not a measurement of tracking accuracy.",
        "Estimated yaw drift removed from the right thigh sensor, with the filter's 1-sigma uncertainty. The uncertainty is the model's own consistency estimate, not a measurement of tracking accuracy.",
        "Estimated yaw drift removed from the left calf sensor, with the filter's 1-sigma uncertainty. The uncertainty is the model's own consistency estimate, not a measurement of tracking accuracy.",
        "Estimated yaw drift removed from the right calf sensor, with the filter's 1-sigma uncertainty. The uncertainty is the model's own consistency estimate, not a measurement of tracking accuracy.",
    ];
    for i in 0..6 {
        rows.push(EstimatorRow {
            name: NAMES[i],
            value: format!(
                "{} ± {}",
                signed_degrees(e.stance.corrections[i]),
                unsigned_degrees(e.stance.sigma[i])
            ),
            help: HELPS[i],
        });
    }
}

fn push_contact_rows(rows: &mut Vec<EstimatorRow>, s: &Snapshot) {
    let e = &s.estimator;
    const PHASE: [&str; 2] = ["L foot contact", "R foot contact"];
    const SPEED: [&str; 2] = ["L ankle speed / allowance", "R ankle speed / allowance"];
    const MEAS: [&str; 2] = ["L foot heading measurements", "R foot heading measurements"];
    const INNOV: [&str; 2] = ["L foot last innovation", "R foot last innovation"];
    for f in 0..2 {
        let contact = &e.contacts[f];
        let diag = &e.stance.feet[f];
        rows.push(EstimatorRow {
            name: PHASE[f],
            value: phase_name(contact.phase).to_owned(),
            help: "The heading filter infers contact from ankle motion. Swing means moving, settling means slowing down, planted means treated as still. Foot locking uses a separate contact test shown below.",
        });
        rows.push(EstimatorRow {
            name: SPEED[f],
            value: format!("{} / {} m/s", finite(contact.speed_mps, 2), finite(e.contact_speed_allowance_mps[f], 2)),
            help: "Computed ankle speed from the leg model, and the extra speed the contact gate currently tolerates because heading is uncertain or the headset is moving.",
        });
        rows.push(EstimatorRow {
            name: MEAS[f],
            value: format!("{} accepted / {} rejected", diag.accepted, diag.rejected),
            help: "Heading measurements from this foot that passed or failed the filter's consistency gate. Rejections mean the foot-versus-headset motion disagreed with the model; this is a self-consistency count, not an accuracy score.",
        });
        rows.push(EstimatorRow {
            name: INNOV[f],
            value: format!(
                "NIS {} · {} inflations",
                finite(diag.last_nis, 2),
                diag.inflations
            ),
            help: "Last normalised innovation (how surprising the latest measurement was relative to the model's expectation; about 2 is typical) and how many times the filter widened its uncertainty because of this foot. Diagnostic of model consistency only, not tracking accuracy.",
        });
    }
}

fn push_leg_ik_rows(rows: &mut Vec<EstimatorRow>, s: &Snapshot) {
    use tracking_core::leg_ik::LegIkStatus as K;
    let e = &s.estimator;
    let ik = &e.leg_ik;
    let status = if !s.estimator_settings.leg_ik {
        "Off"
    } else if !e.leg_ik_active {
        "Inactive"
    } else {
        match ik.status {
            K::Disabled => "Active · disabled",
            K::Active => "Active",
            K::HeldLastOutput => "Active · held last output",
            K::FkPassthrough => "Active · fell back to FK",
            K::Unavailable => "Active · unavailable",
        }
    };
    rows.push(EstimatorRow {
        name: "Contact-aware legs",
        value: status.to_owned(),
        help: "Whether leg IK produced the published leg and hip positions this frame. Positions are inferred; this reports the solver's state, not accuracy.",
    });
    const LOCK: [&str; 2] = ["L foot lock", "R foot lock"];
    for f in 0..2 {
        rows.push(EstimatorRow {
            name: LOCK[f],
            value: format!(
                "{} · gate {} · error {} cm · flat {}",
                match (ik.anchored[f], ik.foot_locked[f]) {
                    (true, true) => "anchored, pinned",
                    (true, false) => "anchored, not pinned",
                    (false, _) => "free",
                },
                phase_name(e.lock_contacts[f].phase),
                finite(ik.lock_error_m[f] * 100., 1),
                finite(ik.flat_weight[f], 2)
            ),
            help: "The hips follow anchored feet. The ankle stays on its anchor when pinned. The foot lock’s contact test can release the pin while both feet still support the hips. Error is the modelled distance to the anchor in cm. Flat ranges from 0 (follows calf) to 1 (fully flat).",
        });
    }
    let c = ik.root_correction;
    let magnitude = (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt();
    rows.push(EstimatorRow {
        name: "Hip root correction",
        value: format!("{} cm{}", finite(magnitude * 100., 1), if ik.root_limited { " · limited" } else { "" }),
        help: "How far the solver moved the hips to stay consistent with the planted feet. A large value indicates disagreement with the foot anchors. Limited means the hip correction reached its cap and foot locking takes the remainder.",
    });
}

/// Heading correction of largest magnitude in degrees; `None` if none is finite.
fn max_heading_correction_degrees(s: &Snapshot) -> Option<f32> {
    s.estimator
        .stance
        .corrections
        .iter()
        .filter(|c| c.is_finite())
        .map(|c| c.to_degrees().abs())
        .max_by(f32::total_cmp)
}

/// One compact line for the estimator section in the settings.
pub(super) fn estimator_summary(s: &Snapshot) -> String {
    let latency = s.packet_to_solve_p95_ms.map_or_else(
        || "no samples".to_owned(),
        |p95| format!("{} ms", finite(p95, 1)),
    );
    let planted = s.estimator.contacts.iter().filter(|c| c.planted()).count();
    let largest = max_heading_correction_degrees(s)
        .map_or_else(|| "n/a".to_owned(), |deg| format!("{deg:.1}°"));
    format!(
        "{} Hz · {} us solve · packet to solve p95 {latency} · prediction {} · {planted} planted · max heading correction {largest} · details in Diagnostics",
        finite(s.solve_rate_hz, 0),
        finite(s.solve_micros as f32, 0),
        if !s.estimator_settings.prediction {
            "off"
        } else if s.estimator.prediction_active {
            "active"
        } else {
            "idle"
        }
    )
}

pub(super) fn finite(value: f32, decimals: usize) -> String {
    if value.is_finite() {
        format!("{value:.decimals$}")
    } else {
        "n/a".to_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stance_and_lock_gates_are_independent_and_root_limits_are_visible() {
        use tracking_core::contact::ContactPhase;
        let mut s = Snapshot::default();
        s.estimator.contacts[0].phase = ContactPhase::Planted;
        s.estimator.lock_contacts[0].phase = ContactPhase::Settling;
        s.estimator.leg_ik.anchored = [true, true];
        s.estimator.leg_ik.foot_locked = [false, true];
        s.estimator.leg_ik.lock_error_m[0] = 0.013;
        s.estimator.leg_ik.root_limited = true;
        let rows = estimator_rows(&s);
        let value = |name| &rows.iter().find(|r| r.name == name).unwrap().value;
        assert_eq!(value("L foot contact"), "planted");
        assert!(
            value("L foot lock").contains("anchored, not pinned · gate settling · error 1.3 cm")
        );
        assert!(value("R foot lock").contains("anchored, pinned"));
        assert!(value("Hip root correction").ends_with(" · limited"));
    }
}

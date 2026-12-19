//! Connection summaries and the occasional role assignment workspace.
//! A scan only suggests a device. Both assignment paths require a deliberate
//! confirmation naming the target role and any assignments that will change.
use super::*;
use identification::{Outcome, Session};
use overview::REQUIRED;

const HELD: &str = "Firmware-held orientation uses the last real rotation with continuing device traffic and a healthy sensor status. This is an estimate with confidence capped at 45%. Move the tracker gently to refresh it.";

pub(super) fn identification_observations(
    snapshot: &Snapshot,
) -> Vec<identification::Observation<'_>> {
    snapshot
        .trackers
        .iter()
        .map(|tracker| identification::Observation {
            id: &tracker.id,
            quaternion_xyzw: tracker.orientation,
            rotation_packets: tracker.packets,
            measurement_epoch: tracker.measurement_epoch,
            rotation_age_seconds: tracker.age_seconds,
            device_packet_age_seconds: if tracker.transport_invalidated {
                None
            } else {
                tracker.device_packet_age_seconds
            },
        })
        .collect()
}

pub(super) fn short_tracker_id(id: &str) -> String {
    let (device, sensor) = id.split_once('/').map_or((id, None), |(a, b)| (a, Some(b)));
    let mut chars: Vec<_> = device.chars().rev().take(8).collect();
    chars.reverse();
    let mut label = chars.into_iter().collect::<String>();
    if let Some(sensor) = sensor {
        label.push_str(" · ");
        label.push_str(sensor);
    }
    label
}

fn tracker<'a>(s: &'a Snapshot, id: &str) -> Option<&'a TrackerView> {
    s.trackers.iter().find(|t| t.id == id)
}

fn sensor_label(s: &Snapshot, id: &str) -> String {
    tracker(s, id)
        .map(|t| t.label.clone())
        .unwrap_or_else(|| short_tracker_id(id))
}

fn battery(t: &TrackerView) -> Option<f32> {
    let level = t.battery.filter(|f| f.is_finite() && *f >= 0.)?;
    Some((if level <= 1. { level * 100. } else { level }).min(100.))
}

fn evidence(t: &TrackerView) -> (&'static str, Color32, &'static str) {
    if !connected(t) {
        (
            "Offline",
            MUTED,
            "No recent packets. Check power and the Wi-Fi connection.",
        )
    } else if t.transport_invalidated {
        (
            "Awaiting",
            AMBER,
            "Earlier rotations were discarded after a transport interruption. Rotate this tracker gently to send a new reading.",
        )
    } else if t.estimated_held {
        ("Held", AMBER, HELD)
    } else if !t.eligible_for_calibration {
        (
            "Stale",
            AMBER,
            "Device connected. Move this tracker gently to get a usable rotation.",
        )
    } else {
        (
            "Measured",
            TEAL,
            "Recent measured rotation. The rate counts received rotations, separate from IMU sampling rate.",
        )
    }
}

pub(super) fn assignment_orientation_status(ui: &mut Ui, t: &TrackerView) {
    let (name, color, details) = evidence(t);
    ui.label(
        RichText::new(format!(
            "{name} · last rotation {} s ago",
            finite(t.age_seconds, 2)
        ))
        .size(14.)
        .color(color),
    )
    .on_hover_text(details);
}

fn connected_count(ui: &mut Ui, s: &Snapshot) {
    let n = if s.receiver_available {
        s.trackers.iter().filter(|t| connected(t)).count()
    } else {
        0
    };
    let color = if n == 0 { MUTED } else { TEAL };
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 6.;
        dot(ui, color);
        ui.label(
            RichText::new(format!("{n} connected"))
                .font(medium(if large(ui) { 19. } else { 14. }))
                .color(color),
        );
    });
}

fn discovery_help(ui: &mut Ui, s: &Snapshot) {
    let available = s.receiver_available;
    ui.add_space(if large(ui) { 18. } else { 5. });
    ui.vertical_centered(|ui| {
        ui.label(icon(if available { Icon::Wifi } else { Icon::WifiOff }, 32., if available { ACCENT } else { AMBER }));
        ui.label(RichText::new(if available { "Waiting for trackers" } else { "Receiver unavailable" }).font(medium(18.)));
        if available {
            small(ui, "Use the same network as this PC. Gently rotate each tracker to send its first reading.");
        } else {
            small(ui, "Close other tracker servers, then restart ChadFBT.");
        }
    });
    ui.add_space(6.);
    ui.collapsing("Connection help", |ui| {
        small(
            ui,
            "Power on your Wi-Fi trackers and close other servers using UDP 6969. Check that Windows allows ChadFBT on your private network. No firmware change is needed.",
        );
        small(ui, "If the receiver cannot start, see Diagnostics and restart ChadFBT after freeing the port.");
        if !s.status.is_empty() {
            small(ui, &s.status);
        }
    });
}

/// A saved binding can be offline before the first packet arrives. Draw it
/// once at its assigned location and never manufacture a connected tracker.
struct DeviceRow<'a> {
    id: &'a str,
    role: Option<&'a str>,
    sensor: Option<&'a TrackerView>,
}

fn device_rows(s: &Snapshot) -> Vec<DeviceRow<'_>> {
    let mut rows = Vec::with_capacity(s.trackers.len());
    for &(role, _) in ROLES {
        if let Some(id) = s.assignments.get(role) {
            rows.push(DeviceRow {
                id,
                role: Some(role),
                sensor: tracker(s, id),
            });
        }
    }
    for t in &s.trackers {
        if !rows.iter().any(|r| r.id == t.id) {
            rows.push(DeviceRow {
                id: &t.id,
                role: t.role.as_deref(),
                sensor: Some(t),
            });
        }
    }
    rows
}

fn device_button(
    ui: &mut Ui,
    row: &DeviceRow<'_>,
    active: bool,
    summary_height: Option<f32>,
    listener: bool,
) -> bool {
    let width = ui.available_width();
    let big = large(ui);
    let summary = summary_height.is_some();
    let height = summary_height.unwrap_or_else(|| {
        if big {
            61.
        } else if compact(ui) {
            40.
        } else {
            46.
        }
    });
    let size = vec2(width, height);
    let label = row
        .sensor
        .map(|t| t.label.clone())
        .unwrap_or_else(|| short_tracker_id(row.id));
    let role = row.role.map(body_role_label).unwrap_or("Unassigned");
    let (state, color, detail) = row.sensor.filter(|_| listener).map(evidence).unwrap_or((
        "Offline",
        MUTED,
        "Saved location. Waiting for this device to reconnect.",
    ));
    let pct = row
        .sensor
        .filter(|t| listener && connected(t))
        .and_then(battery);
    let charge = pct.map_or_else(|| "—".to_owned(), |v| format!("{v:.0}%"));
    let reading = if let Some(t) = row.sensor.filter(|_| state == "Measured") {
        format!("{} Hz", finite(t.hz, 0))
    } else {
        state.to_owned()
    };
    let accessible =
        format!("{role}, {label}, {state}, {reading}, battery {charge}. Open tracker details");
    let (rect, r) = hit(ui, size, &accessible, None);
    outline(ui, rect, &r, active, false);
    let y = rect.center().y;
    let pt = |x: f32| egui::pos2(rect.left() + x, y);
    let font = if width < 370. {
        13.
    } else if big {
        19.
    } else {
        15.
    };
    let small_size = font - 1.;
    let left = if width < 370. { 21. } else { 32. };
    let show_rate = summary || state != "Measured";
    let right = width - if summary { 6. } else { 29. };
    let start = if width < 370. {
        left + 92.
    } else {
        left + width.min(550.) * 0.235
    };
    let charge_w = if width < 350. {
        53.
    } else if big {
        (width * 0.18).clamp(86., 126.)
    } else {
        74.
    };
    let end = right - charge_w;
    let label_end = if show_rate {
        end - if big { 76. } else { 61. }
    } else {
        end - 7.
    };
    ui.painter().circle_filled(
        pt(if width < 370. { 7. } else { 12. }),
        if big { 6. } else { 4.5 },
        color,
    );
    let clip = |a: f32, b: f32| {
        ui.painter_at(Rect::from_min_max(
            egui::pos2(rect.left() + a, rect.top()),
            egui::pos2(rect.left() + b, rect.bottom()),
        ))
    };
    let role_font = medium(font);
    let label_font = FontId::proportional(small_size);
    let compact_label = text_width(ui, &label, label_font.clone()) > label_end - start
        || text_width(ui, role, role_font.clone()) > start - left - 4.;
    let painter = clip(left - 1., label_end);
    let (role_at, label_at) = if compact_label {
        let dy = (font + 4.) * 0.5;
        (pt(left) - vec2(0., dy), pt(left) + vec2(0., dy))
    } else {
        (pt(left), pt(start))
    };
    painter.text(role_at, Align2::LEFT_CENTER, role, role_font, TEXT);
    painter.text(label_at, Align2::LEFT_CENTER, &label, label_font, MUTED);
    if show_rate {
        ui.painter().text(
            pt(end - 5.),
            Align2::RIGHT_CENTER,
            &reading,
            FontId::proportional(small_size.min(17.)),
            if state == "Measured" { MUTED } else { color },
        );
    }
    if let Some(p) = pct {
        let glyph = if p < 20. {
            Icon::BatteryLow
        } else if p < 65. {
            Icon::BatteryMedium
        } else {
            Icon::BatteryFull
        };
        paint_icon(
            ui,
            pt(right
                - if width < 350. {
                    42.
                } else if big {
                    60.
                } else {
                    50.
                }),
            glyph,
            if big { 30. } else { 20. },
            if p < 20. { AMBER } else { TEAL },
        );
    }
    ui.painter().text(
        pt(right),
        Align2::RIGHT_CENTER,
        &charge,
        medium(small_size),
        if pct.is_some() { TEXT } else { MUTED },
    );
    if !summary {
        paint_icon(ui, pt(width - 10.), Icon::ChevronRight, 16., MUTED);
    }
    ui.painter()
        .hline(rect.x_range(), rect.bottom(), Stroke::new(1., LINE));
    r.on_hover_ui(|ui| {
        ui.label(format!("{label} · {state}\n{detail}"));
        if let Some(t) = row.sensor.filter(|t| listener && connected(t)) {
            signal_and_temperature(ui, t);
        }
    })
    .clicked()
}

fn devices(
    ui: &mut Ui,
    s: &Snapshot,
    selection: Option<&str>,
    summary_height: Option<f32>,
) -> Option<String> {
    let mut clicked = None;
    let rows = device_rows(s);
    if rows.is_empty() {
        discovery_help(ui, s);
    } else {
        ui.scope(|ui| {
            ui.spacing_mut().item_spacing.y = 0.;
            divider(ui);
            for row in rows {
                ui.push_id(row.id, |ui| {
                    if device_button(
                        ui,
                        &row,
                        selection == Some(row.id),
                        summary_height,
                        s.receiver_available,
                    ) {
                        clicked = Some(row.id.to_owned());
                    }
                });
            }
        });
        if !s.trackers.iter().any(connected) {
            small(
                ui,
                "Saved locations reconnect automatically. Power on your trackers on this PC’s network.",
            );
        }
        if summary_height.is_none() && s.trackers.iter().any(|t| t.estimated_held && connected(t)) {
            small(
                ui,
                "Held = last orientation estimated from continued device traffic.",
            );
        }
    }
    clicked
}

impl ChadApp {
    pub(super) fn tracker_summary(&mut self, ui: &mut Ui, s: &Snapshot, free: f32) {
        panel(ui, |ui| {
            fill_panel(ui, free);
            ui.horizontal(|ui| {
                heading(ui, "Trackers");
                connected_count(ui, s);
                end(ui, |ui| {
                    let label = if s.trackers.iter().any(|t| t.role.is_none()) {
                        "Assign"
                    } else {
                        "Manage"
                    };
                    if ui
                        .add(
                            egui::Button::new((
                                RichText::new(label).color(LINK),
                                icon(Icon::ChevronRight, 15., LINK),
                            ))
                            .gap(3.)
                            .frame_when_inactive(false),
                        )
                        .clicked()
                    {
                        self.navigate(Page::Trackers);
                    }
                });
            });
            // Reserve space for the heading and panel edges. Fit the six
            // required roles first, with extras in the same scrolling column.
            let (min, max, allowance) = if large(ui) {
                (43., 75., 115.)
            } else if compact(ui) {
                (36., 46., 66.)
            } else {
                (41., 60., 85.)
            };
            let row_height = ((free - allowance) / REQUIRED as f32)
                .floor()
                .clamp(min, max);
            if let Some(id) = devices(ui, s, None, Some(row_height)) {
                self.navigate(Page::Trackers);
                self.assignment.select_device(s, id);
            }
        });
    }

    pub(super) fn trackers(&mut self, ui: &mut Ui, s: &Snapshot) {
        let (mut devices_ui, mut assignments) = split(ui, if compact(ui) { 0.47 } else { 0.455 });
        let available = devices_ui.available_height();
        scroller(&mut devices_ui, "devices", |ui| {
            panel(ui, |ui| {
                fill_panel(ui, available);
                ui.horizontal(|ui| {
                    heading(ui, "Devices");
                    connected_count(ui, s);
                });
                if !s.trackers.is_empty() {
                    small(ui, "Choose a device for details or manual assignment.");
                }
                let active = self
                    .assignment
                    .match_id()
                    .or(self.assignment.manual.as_deref());
                let picking = !self.assignment.scanning();
                let clicked = ui
                    .add_enabled_ui(picking, |ui| devices(ui, s, active, None))
                    .inner;
                if let Some(id) = clicked {
                    if self.assignment.manual.as_deref() == Some(&id) {
                        self.assignment.manual = None;
                    } else {
                        self.assignment.select_device(s, id);
                    }
                }
                if let Some(id) = self.assignment.manual.as_deref() {
                    ui.add_space(5.);
                    heading(ui, &sensor_label(s, id));
                    if let Some(t) = tracker(s, id) {
                        assignment_orientation_status(ui, t);
                        if let Some(role) = t.role.as_deref() {
                            let mount = s.manual_mounts.iter().find(|m| m.role == role);
                            let (text, color) = match mount {
                                Some(m) if m.confirmed => ("Direction confirmed", TEAL),
                                Some(_) => ("Direction not confirmed", AMBER),
                                None => ("Waiting for neutral capture", MUTED),
                            };
                            hint(ui, text, color);
                        }
                        sensor_details(ui, t);
                    } else {
                        small(ui, "This saved tracker has not reconnected yet.");
                    }
                }
            });
        });
        scroller(&mut assignments, "locations", |ui| {
            panel(ui, |ui| {
                fill_panel(ui, available);
                self.assignment.controls(ui, s, &self.handle);
                if self.assignment.destination(s).is_none()
                    && self.assignment.manual.is_none()
                    && link(ui, "Back to Overview").clicked()
                {
                    self.navigate(Page::Overview);
                }
            });
        });
    }
}

#[derive(Default)]
pub(super) struct Assignment {
    role: Option<&'static str>,
    manual: Option<String>,
    session: Option<Session>,
    optional: bool,
    last_request: Option<(String, Option<&'static str>)>,
}

fn required(id: &str) -> bool {
    ROLES[..REQUIRED].iter().any(|(role, _)| *role == id)
}

fn next_unassigned(s: &Snapshot) -> Option<&'static str> {
    ROLES[..REQUIRED]
        .iter()
        .find(|(role, _)| !s.assignments.contains_key(*role))
        .map(|(role, _)| *role)
}

impl Assignment {
    // A deliberate choice wins in either click order. Selecting a device
    // first shows its saved location. A spare never defaults to replacing
    // a working binding when all required locations are filled.
    fn destination(&self, s: &Snapshot) -> Option<&'static str> {
        self.role
            .or_else(|| {
                let id = self.manual.as_ref()?;
                ROLES
                    .iter()
                    .find(|(role, _)| s.assignments.get(*role) == Some(id))
                    .map(|(role, _)| *role)
            })
            .or_else(|| next_unassigned(s))
    }

    fn scanning(&self) -> bool {
        self.session
            .as_ref()
            .is_some_and(|scan| scan.outcome().is_none())
    }

    fn select_device(&mut self, s: &Snapshot, id: String) {
        self.session = None;
        self.manual = Some(id);
        self.last_request = None;
        if self.destination(s).is_some_and(|id| !required(id)) {
            self.optional = true;
        }
    }

    fn match_id(&self) -> Option<&str> {
        self.session.as_ref().and_then(Session::candidate_id)
    }

    pub(super) fn observe(&mut self, s: &Snapshot, now: f64) {
        if !s.receiver_available {
            self.session = None;
        }
        if let Some(session) = &mut self.session {
            session.observe(now, &identification_observations(s));
        }
    }

    fn start(&mut self, s: &Snapshot, now: f64) {
        self.session = Some(Session::start(now, &identification_observations(s)));
        self.last_request = None;
    }

    fn assign(&mut self, id: String, role: Option<&'static str>, handle: &AppHandle) {
        handle.send(Command::Assign {
            id: id.clone(),
            role: role.map(str::to_owned),
        });
        *self = Self {
            last_request: Some((id, role)),
            ..Self::default()
        };
    }

    fn controls(&mut self, ui: &mut Ui, s: &Snapshot, handle: &AppHandle) {
        let current = self.destination(s);
        let assigned = ROLES[..REQUIRED]
            .iter()
            .filter(|(role, _)| s.assignments.contains_key(*role))
            .count();
        ui.horizontal(|ui| {
            heading(ui, "Body locations");
            end(ui, |ui| {
                ui.label(
                    RichText::new(format!("{assigned} of {REQUIRED} assigned"))
                        .font(medium(if large(ui) { 19. } else { 14. }))
                        .color(if assigned == REQUIRED { TEAL } else { MUTED }),
                );
            });
        });
        ui.add_enabled_ui(!self.scanning(), |ui| {
            self.location_options(ui, s, &ROLES[..REQUIRED], current);
            let text = if self.optional {
                "Hide optional locations"
            } else {
                "Optional locations"
            };
            let arrow = if self.optional {
                Icon::ChevronDown
            } else {
                Icon::ChevronRight
            };
            if ui
                .add(egui::Button::new((icon(arrow, 15., MUTED), text)).frame_when_inactive(false))
                .on_hover_text("Feet and upper arms")
                .clicked()
            {
                self.optional = !self.optional;
                if !self.optional && current.is_some_and(|role| !required(role)) {
                    // Never retarget a pending match by collapsing the group.
                    self.role = None;
                    self.session = None;
                    self.manual = None;
                }
            }
            if self.optional {
                self.location_options(ui, s, &ROLES[REQUIRED..], current);
            }
        });
        divider(ui);
        if let Some((id, last_role)) = &self.last_request {
            let confirmed = last_role.map_or_else(
                || !s.assignments.values().any(|v| v == id),
                |k| s.assignments.get(k) == Some(id),
            );
            if confirmed {
                let label = last_role.map_or("Unassigned".to_owned(), |key| {
                    format!("Assigned to {}", body_role_label(key))
                });
                ui.label(RichText::new(format!("{} · {label}", sensor_label(s, id))).color(TEAL));
            } else {
                small(ui, "Waiting for the assignment to update…");
            }
        }
        if let Some(id) = self.manual.clone() {
            heading(ui, &format!("Assign {}", sensor_label(s, &id)));
            let current = s
                .assignments
                .iter()
                .find(|(_, v)| **v == id)
                .map(|(role, _)| role.as_str());
            match self.destination(s) {
                Some(role) if current != Some(role) => {
                    displacement(ui, s, &id, role);
                    if primary(ui, &format!("Assign to {}", body_role_label(role)), true).clicked()
                    {
                        self.assign(id.clone(), Some(role), handle);
                    }
                }
                Some(_) => small(ui, "Select a different location above to move this device."),
                None => small(
                    ui,
                    "Choose a location above to replace a tracker or add an optional location.",
                ),
            }
            if current.is_some_and(required) && s.calibrated {
                small(ui, "Unassigning this tracker clears calibration.");
            } else if current.is_some() && current == self.destination(s) {
                history_notice(ui, s);
            }
            ui.horizontal_wrapped(|ui| {
                if let Some(from) = current
                    && link(ui, &format!("Unassign {}", body_role_label(from))).clicked()
                {
                    self.assign(id, None, handle);
                }
                if link(ui, "Cancel").clicked() {
                    self.manual = None;
                }
            });
            return;
        }
        let Some(role) = self.destination(s) else {
            heading(ui, "All six locations assigned");
            small(
                ui,
                "Choose a location to identify a replacement, or select a device to see its details.",
            );
            return;
        };
        let can_scan = s.receiver_available
            && s.trackers
                .iter()
                .any(|t| connected(t) && !t.transport_invalidated);
        if self.session.is_none() {
            heading(ui, "Identify by movement");
            small(
                ui,
                "Choose a location. Turn that tracker a quarter turn and back over 1–2 seconds. Other trackers can move.",
            );
            if action(
                ui,
                &format!("Identify {}", body_role_label(role)),
                can_scan,
                Some(Icon::Radio),
            )
            .on_disabled_hover_text("Connect a tracker with a recent, usable rotation first.")
            .clicked()
            {
                self.role = Some(role);
                self.start(s, ui.input(|input| input.time));
            }
            small(
                ui,
                "You confirm each match. For manual assignment, select a device on the left.",
            );
            return;
        }
        self.scan_controls(ui, s, handle, role, can_scan);
    }

    fn location_options(
        &mut self,
        ui: &mut Ui,
        s: &Snapshot,
        locations: &[(&'static str, &str)],
        current: Option<&str>,
    ) {
        for row in locations.chunks(2) {
            ui.horizontal(|ui| {
                let width = ((ui.available_width() - ui.spacing().item_spacing.x) / 2.).floor();
                for &(role, name) in row {
                    let selected = self.role.or(current) == Some(role);
                    let label = s
                        .assignments
                        .get(role)
                        .map(|id| {
                            if tracker(s, id).is_some_and(connected) && s.receiver_available {
                                sensor_label(s, id)
                            } else {
                                "Offline".into()
                            }
                        })
                        .unwrap_or_else(|| "Unassigned".into());
                    let (rect, r) = hit(
                        ui,
                        vec2(width, if large(ui) { 72. } else { 53. }),
                        &format!("{name}, {label}"),
                        Some(selected),
                    );
                    outline(ui, rect, &r, selected, true);
                    paint_icon(
                        ui,
                        rect.left_center() + vec2(18., 0.),
                        if selected {
                            Icon::CircleDot
                        } else {
                            Icon::Circle
                        },
                        16.,
                        if selected { LINK } else { MUTED },
                    );
                    let x = rect.left() + 33.;
                    let font = if width < 160. {
                        13.
                    } else if large(ui) {
                        19.
                    } else {
                        15.
                    };
                    ui.painter_at(rect).text(
                        egui::pos2(x, rect.center().y - 10.),
                        Align2::LEFT_CENTER,
                        name,
                        medium(font),
                        TEXT,
                    );
                    ui.painter_at(rect).text(
                        egui::pos2(x, rect.center().y + 10.),
                        Align2::LEFT_CENTER,
                        &label,
                        FontId::proportional(font - 1.),
                        MUTED,
                    );
                    if r.clicked() {
                        self.role = Some(role);
                        self.last_request = None;
                    }
                }
            });
        }
    }

    fn scan_controls(
        &mut self,
        ui: &mut Ui,
        s: &Snapshot,
        handle: &AppHandle,
        role: &'static str,
        can_scan: bool,
    ) {
        let Some(session) = &self.session else {
            return;
        };
        let mut retry = false;
        let mut cancel = false;
        let mut confirmed = None;
        let role_name = body_role_label(role);
        match session.outcome() {
            None => {
                let remaining =
                    identification::WINDOW_SECONDS * (1. - f64::from(session.progress()));
                ui.horizontal(|ui| {
                    heading(ui, &format!("Rotate {role_name} now"));
                    end(ui, |ui| {
                        ui.label(
                            RichText::new(format!("{remaining:.1} s left"))
                                .font(medium(16.))
                                .color(LINK),
                        );
                    });
                });
                ui.add(
                    egui::ProgressBar::new(session.progress())
                        .fill(ACCENT)
                        .desired_height(11.),
                );
                small(
                    ui,
                    "Turn it a quarter turn and back smoothly over 1–2 seconds. Avoid a quick flick.",
                );
            }
            Some(Outcome::Candidate { tracker_id: id }) => {
                ui.horizontal_wrapped(|ui| {
                    heading(ui, "Movement match");
                    ui.label(
                        RichText::new(sensor_label(s, id))
                            .font(medium(17.))
                            .color(LINK),
                    );
                });
                let available = session.candidate_still_connected(&identification_observations(s));
                if available {
                    small(ui, "Confirm this is the tracker you rotated.");
                    displacement(ui, s, id, role);
                } else {
                    hint(
                        ui,
                        "The tracker disconnected or restarted. Reconnect it and try again.",
                        AMBER,
                    );
                }
                let unchanged = s.assignments.get(role) == Some(id);
                if unchanged {
                    small(ui, "Already assigned here. Your calibration is unchanged.");
                }
                if primary(
                    ui,
                    &format!("Assign to {role_name}"),
                    available && !unchanged,
                )
                .clicked()
                {
                    confirmed = Some(id.clone());
                }
            }
            Some(outcome) => {
                hint(
                    ui,
                    match outcome {
                        Outcome::NoMovement => {
                            "No clear movement. Rotate the intended tracker farther and more slowly."
                        }
                        Outcome::Ambiguous => {
                            "Two movements were too similar. Give the intended tracker a larger turn."
                        }
                        Outcome::CandidateDisconnected => {
                            "The leading tracker disconnected. Reconnect it and try again."
                        }
                        Outcome::Interrupted => {
                            "The device list, counter or timing changed. Try a full scan again."
                        }
                        Outcome::Candidate { .. } => unreachable!(),
                    },
                    AMBER,
                );
            }
        }
        ui.horizontal(|ui| {
            if session.outcome().is_some()
                && ui
                    .add_enabled(can_scan, egui::Button::new("Try again"))
                    .clicked()
            {
                retry = true;
            }
            if link(ui, "Cancel").clicked() {
                cancel = true;
            }
        });
        divider(ui);
        let activities = session.activities();
        let max = activities
            .first()
            .map_or(1., |a| a.observed_degrees_per_second.max(1.));
        for item in activities {
            let value = item.observed_degrees_per_second;
            ui.horizontal(|ui| {
                let width = (ui.available_width() - 196.).max(55.);
                ui.add_sized(
                    [108., 20.],
                    egui::Label::new(RichText::new(sensor_label(s, &item.tracker_id)).size(13.))
                        .truncate(),
                );
                ui.add(
                    egui::ProgressBar::new((value / max) as f32)
                        .desired_height(9.)
                        .desired_width(width)
                        .fill(if !item.connected {
                            AMBER
                        } else if self.match_id() == Some(item.tracker_id.as_str()) {
                            ACCENT
                        } else {
                            MUTED
                        }),
                );
                end(ui, |ui| {
                    small(
                        ui,
                        &if item.connected {
                            format!("{value:.0}°/s")
                        } else {
                            "Offline".into()
                        },
                    );
                });
            });
        }
        small(
            ui,
            "Filtered rotation per second during this scan. Held readings add no motion.",
        );
        if let Some(id) = confirmed {
            self.assign(id, Some(role), handle);
        } else if cancel {
            self.session = None;
        } else if retry {
            self.start(s, ui.input(|input| input.time));
        }
    }
}

fn displacement(ui: &mut Ui, s: &Snapshot, id: &str, role: &str) {
    if s.assignments.get(role).is_some_and(|v| v == id) {
        return;
    }
    let from = s
        .assignments
        .iter()
        .find(|(_, v)| v.as_str() == id)
        .map(|(old, _)| old.as_str());
    if let Some(old) = from {
        small(
            ui,
            &format!("Moves this tracker from {}.", body_role_label(old)),
        );
    }
    if let Some(old) = s.assignments.get(role).filter(|old| old.as_str() != id) {
        ui.label(
            RichText::new(format!(
                "Replaces {} at {}.",
                sensor_label(s, old),
                body_role_label(role)
            ))
            .color(AMBER),
        );
    }
    if s.calibrated && (required(role) || from.is_some_and(required)) {
        small(
            ui,
            "This change clears calibration. Calibrate again on Overview.",
        );
    }
    history_notice(ui, s);
}

fn history_notice(ui: &mut Ui, s: &Snapshot) {
    if s.can_undo_recovery
        || s.manual_mounts.iter().any(|mount| {
            mount.can_undo || mount.forward_degrees != 0. || mount.physical_degrees_xyz != [0.; 3]
        })
    {
        small(
            ui,
            "Changing locations clears edit history. Capture neutral again to adjust mounts.",
        );
    }
}

fn signal_and_temperature(ui: &mut Ui, tracker: &TrackerView) {
    if let Some(rssi) = tracker.rssi_dbm {
        small(ui, &format!("Wi-Fi signal · {rssi} dBm"));
    }
    if let Some(temp) = tracker.temperature_c.filter(|t| t.is_finite()) {
        small(ui, &format!("IMU temperature · {temp:.1} °C"));
    }
}

fn sensor_details(ui: &mut Ui, tracker: &TrackerView) {
    if tracker.estimated_held {
        hint(ui, HELD, AMBER);
    }
    if tracker.transport_invalidated {
        hint(ui, evidence(tracker).2, AMBER);
    }
    if let Some(pct) = battery(tracker) {
        small(ui, &format!("Battery · {pct:.0}%"));
    }
    signal_and_temperature(ui, tracker);
    small(
        ui,
        &format!("Received rotations · {} Hz", finite(tracker.hz, 0)),
    );
    small(
        ui,
        "Received packets can be less frequent than sensor samples, especially at rest.",
    );
    small(
        ui,
        &format!(
            "Firmware · {}",
            if tracker.firmware.is_empty() {
                "Unreported"
            } else {
                &tracker.firmware
            }
        ),
    );
    small(
        ui,
        &format!(
            "{} rotations · {} s since last orientation",
            tracker.packets,
            finite(tracker.age_seconds, 2)
        ),
    );
    if let Some(age) = tracker.device_packet_age_seconds {
        small(
            ui,
            &format!(
                "Last packet {} s ago · {} datagrams · {} missing sequence numbers",
                finite(age, 2),
                tracker.device_packets,
                tracker.device_sequence_missing
            ),
        );
    }
    if let Some(age) = tracker.acceleration_age_seconds {
        small(
            ui,
            &format!(
                "Last acceleration {} s ago · {} samples",
                finite(age, 2),
                tracker.acceleration_packets
            ),
        );
    }
    let q = tracker.orientation.map(|f| finite(f, 3));
    small(ui, &format!("Quaternion XYZW · {}", q.join("  ")));
    if let Some(a) = tracker.acceleration {
        small(
            ui,
            &format!("Acceleration · {}", a.map(|f| finite(f, 2)).join("  ")),
        );
    }
    if let Some(age) = tracker.last_tap_seconds {
        small(ui, &format!("Last tap · {} s ago", finite(age, 1)));
    }
}

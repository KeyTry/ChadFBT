//! Local camera and pose visualization. Uncalibrated scale guides are drawn
//! separately. They never enter the solver, the worker or an output stream.
use super::*;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum ViewAngle {
    Orbit,
    Front,
    Back,
    Side,
}

#[derive(Clone)]
pub(super) struct Camera {
    pub(super) yaw: f32,
    pub(super) pitch: f32,
    pub(super) distance: f32,
    pub(super) target: Vec3,
}
impl Default for Camera {
    fn default() -> Self {
        Self {
            yaw: std::f32::consts::PI + 0.12,
            pitch: 0.10,
            distance: 3.05,
            target: Vec3::new(0., 0.9, 0.),
        }
    }
}
impl Camera {
    pub(super) fn basis(&self) -> (Vec3, Vec3, Vec3, Vec3) {
        let eye = self.target
            + Vec3::new(
                self.yaw.sin() * self.pitch.cos(),
                self.pitch.sin(),
                self.yaw.cos() * self.pitch.cos(),
            ) * self.distance;
        let forward = (self.target - eye).normalize();
        let right = forward.cross(Vec3::Y).normalize();
        let up = right.cross(forward);
        (eye, forward, right, up)
    }
    fn project(&self, point: Vec3, rect: &egui::Rect) -> Option<egui::Pos2> {
        let (eye, forward, right, up) = self.basis();
        let delta = point - eye;
        let depth = delta.dot(forward);
        if !depth.is_finite() || depth < 0.1 {
            return None;
        }
        let focal = rect.height().min(rect.width() * 1.55) * 1.25;
        let at = rect.center()
            + vec2(
                delta.dot(right) * focal / depth,
                -delta.dot(up) * focal / depth,
            );
        at.is_finite().then_some(at)
    }
    fn interact(&mut self, ui: &egui::Ui, response: &egui::Response) {
        let delta = ui.input(|i| i.pointer.delta());
        if response.dragged_by(egui::PointerButton::Primary) {
            self.yaw -= delta.x * 0.008;
            self.pitch = (self.pitch + delta.y * 0.006).clamp(-0.25, 1.3);
        }
        if response.dragged_by(egui::PointerButton::Secondary)
            || response.dragged_by(egui::PointerButton::Middle)
        {
            let (_, _, right, up) = self.basis();
            let scale = self.distance * 0.0018;
            self.target += (-right * delta.x + up * delta.y) * scale;
        }
        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            self.distance = (self.distance * (-scroll * 0.002).exp()).clamp(1.1, 12.);
        }
    }
}

impl ChadApp {
    pub(super) fn reset_view(&mut self, s: &Snapshot) {
        self.view = ViewAngle::Orbit;
        let height = scale_height(s);
        self.framed_height_m = Some(height);
        self.camera = Camera {
            target: Vec3::Y * height * 0.49,
            distance: height * 1.84,
            ..Default::default()
        };
        if s.calibrated
            && let Some(hip) = joint(s, "Hip")
        {
            self.camera.target.x = hip.x;
            self.camera.target.z = hip.z;
            self.camera.target.y = self.camera.target.y.min(hip.y.max(height * 0.25));
        }
    }

    fn camera_bar(&mut self, ui: &mut Ui, s: &Snapshot) {
        let narrow = ui.available_width() < 390.;
        let h = if large(ui) {
            44.
        } else if narrow {
            31.
        } else {
            35.
        };
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = if narrow { 4. } else { 8. };
            let icons = if large(ui) {
                44.
            } else if compact(ui) {
                30.
            } else {
                34.
            };
            let w = ((ui.available_width() - 2. * icons - ui.spacing().item_spacing.x * 5.) / 4.)
                .floor();
            for (view, title) in [
                (ViewAngle::Orbit, "Orbit"),
                (ViewAngle::Front, "Front"),
                (ViewAngle::Back, "Back"),
                (ViewAngle::Side, "Side"),
            ] {
                let selected = self.view == view;
                let (rect, r) = hit(ui, vec2(w, h), &format!("{title} camera"), Some(selected));
                let fill = if selected {
                    ACCENT
                } else if r.hovered() {
                    HOVER
                } else {
                    Color32::TRANSPARENT
                };
                ui.painter().rect(
                    rect,
                    6,
                    fill,
                    Stroke::new(
                        1.,
                        if r.has_focus() {
                            TEXT
                        } else if selected {
                            ACCENT
                        } else {
                            OUTLINE
                        },
                    ),
                    egui::StrokeKind::Inside,
                );
                ui.painter().text(
                    rect.center(),
                    Align2::CENTER_CENTER,
                    title,
                    medium(if narrow {
                        13.
                    } else if large(ui) {
                        18.
                    } else {
                        15.
                    }),
                    if selected { BG } else { TEXT },
                );
                if r.on_hover_text("Changes only the preview camera.")
                    .clicked()
                {
                    self.view = view;
                    let facing = preview_facing(s).map_or(-Vec3::Z, |(v, _)| v);
                    let front = facing.x.atan2(facing.z);
                    use std::f32::consts::{FRAC_PI_2, PI};
                    (self.camera.yaw, self.camera.pitch) = match view {
                        ViewAngle::Orbit => (front + 0.12, 0.10),
                        ViewAngle::Front => (front, 0.05),
                        ViewAngle::Back => (front + PI, 0.05),
                        ViewAngle::Side => (front + FRAC_PI_2, 0.05),
                    };
                }
            }
            if icon_button(ui, Icon::RotateCcw, "Reset view", None).clicked() {
                self.reset_view(s);
            }
            if icon_button(
                ui,
                Icon::Axis3d,
                "Sensor axes and target labels",
                Some(self.show_axes),
            )
            .clicked()
            {
                self.show_axes = !self.show_axes;
            }
        });
    }

    pub(super) fn preview(&mut self, ui: &mut Ui, s: &Snapshot) {
        let margin = if compact(ui) {
            10
        } else if large(ui) {
            18
        } else {
            13
        };
        let height = ui.available_height() - 2. * (f32::from(margin) + 1.);
        let mounting = self.page == Page::Settings && self.settings_tab == SettingsTab::Mounting;
        panel_frame(margin).show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.set_min_height(height.max(0.));
            let big = large(ui);
            let narrow = ui.available_width() < 360.;
            ui.horizontal(|ui| {
                ui.vertical(|ui| {
                    ui.spacing_mut().item_spacing.y = 1.;
                    heading(ui, "Body preview");
                    let description = if !self.show_scene {
                        "Preview paused"
                    } else if !s.calibrated {
                        "Scale guide · Uncalibrated"
                    } else if s.calibration_preview || s.desktop_session {
                        if s.desktop_motion_enabled {
                            "Desktop preview · Estimated"
                        } else {
                            "Desktop preview · Fixed"
                        }
                    } else if s.output_sink == OutputSink::Off {
                        "Estimated pose · Output off"
                    } else {
                        "Estimated body pose"
                    };
                    ui.label(RichText::new(description).size(if big { 16. } else { 13. }).color(MUTED))
                        .on_hover_text(if s.calibrated {
                            "Positions are inferred. Ring markers show assigned segments. Use Axes for target names and orientations."
                        } else {
                            "Reference proportions only. Enable axes to inspect incoming orientations. Calibrate to see the estimated body."
                        });
                });
                end(ui, |ui| {
                    if icon_button(
                        ui,
                        if self.expanded { Icon::Minimize } else { Icon::Maximize },
                        if self.expanded { "Restore split view" } else { "Expand preview" },
                        None,
                    )
                    .clicked()
                    {
                        self.expanded = !self.expanded;
                    }
                    if icon_button(
                        ui,
                        if self.show_scene { Icon::Pause } else { Icon::Play },
                        if self.show_scene { "Pause preview only" } else { "Resume preview" },
                        None,
                    )
                    .clicked()
                    {
                        self.show_scene = !self.show_scene;
                    }
                });
            });
            let bottom = if big {
                111.
            } else if narrow {
                71.
            } else {
                82.
            };
            let size = vec2(ui.available_width(), (ui.available_height() - bottom).max(64.));
            let (rect, response) = ui.allocate_exact_size(size, Sense::click_and_drag());
            response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Image, ui.is_enabled(), "Interactive body preview. Drag to orbit, right-drag to pan, scroll to zoom."));
            if self.show_scene {
                if ui.is_enabled() {
                    self.camera.interact(ui, &response);
                }
                if response.dragged_by(egui::PointerButton::Primary) {
                    self.view = ViewAngle::Orbit;
                }
                if response.double_clicked() {
                    self.reset_view(s);
                }
                let manual = if mounting { self.manual_role.as_str() } else { "" };
                draw_scene(ui, &rect, &self.camera, s, self.show_axes, manual);
            } else {
                ui.painter().rect_filled(rect, 10, WELL);
                ui.painter().text(rect.center(), Align2::CENTER_CENTER, "Preview paused · tracking continues", medium(15.), MUTED);
            }
            ui.add_space(if big { 6. } else { 2. });
            self.camera_bar(ui, s);
            ui.vertical_centered(|ui| {
                let tip = if narrow {
                    "Drag to orbit  ·  Right-drag to pan  ·  Wheel to zoom"
                } else {
                    "Drag to orbit     ·     Right-drag to pan     ·     Scroll to zoom"
                };
                ui.label(
                    RichText::new(tip)
                        .size(if narrow {
                            12.
                        } else if big {
                            15.
                        } else {
                            13.
                        })
                        .color(MUTED),
                )
                .on_hover_text("Standing space · meters · Y up. Axes are X red, Y green, Z blue. Double-click to reset.");
            });
        });
    }
}

const PLANTED_TINT: Color32 = Color32::from_rgb(120, 190, 90);
const LOCKED_TINT: Color32 = Color32::from_rgb(140, 110, 230);

fn joint(s: &Snapshot, name: &str) -> Option<Vec3> {
    s.joints
        .iter()
        .find(|j| j.name == name)
        .map(|j| Vec3::from_array(j.position))
        .filter(|p| p.is_finite())
}

fn scale_height(s: &Snapshot) -> f32 {
    if (0.8..=2.5).contains(&s.height_m) {
        s.height_m
    } else {
        tracking_core::Anthropometrics::default().standing_eye_height_m
    }
}

/// Clip lines that cross the near plane before projecting. Dropping the
/// whole line would make the floor end abruptly halfway through the view.
fn draw_floor(p: &egui::Painter, rect: &Rect, camera: &Camera) {
    let center = Vec3::new(camera.target.x.round(), 0., camera.target.z.round());
    let (eye, forward, _, _) = camera.basis();
    let depth = |point: Vec3| (point - eye).dot(forward);
    const NEAR: f32 = 0.125;
    for i in -24..=24 {
        let color = if i % 4 == 0 {
            Color32::from_rgb(68, 62, 98)
        } else {
            Color32::from_rgb(46, 44, 68)
        };
        for (axis, other) in [(Vec3::X, Vec3::Z), (Vec3::Z, Vec3::X)] {
            let midpoint = center + axis * (i as f32 * 0.25);
            let (mut a, mut b) = (midpoint - other * 6., midpoint + other * 6.);
            if depth(a) > depth(b) {
                std::mem::swap(&mut a, &mut b);
            }
            let (near, far) = (depth(a), depth(b));
            if far <= NEAR {
                continue;
            }
            if near < NEAR {
                a = a.lerp(b, (NEAR - near) / (far - near));
            }
            if let (Some(a), Some(b)) = (camera.project(a, rect), camera.project(b, rect)) {
                p.line_segment([a, b], Stroke::new(1., color));
            }
        }
    }

    // Soften distant lines while keeping the floor fixed in standing space.
    if camera.pitch < 0.6 && eye.y > 0. {
        let start = (0.59 - camera.pitch * 0.95).clamp(0., 0.8);
        let mut fade = egui::Mesh::default();
        for (t, color) in [
            (0., WELL),
            (start, WELL),
            (start + 0.23, Color32::TRANSPARENT),
        ] {
            let y = rect.top() + rect.height() * t;
            fade.colored_vertex(egui::pos2(rect.left(), y), color);
            fade.colored_vertex(egui::pos2(rect.right(), y), color);
        }
        for index in [0, 2] {
            fade.add_triangle(index, index + 1, index + 2);
            fade.add_triangle(index + 1, index + 3, index + 2);
        }
        p.add(fade);
    }
}

fn draw_scene(
    ui: &Ui,
    rect: &Rect,
    camera: &Camera,
    s: &Snapshot,
    show_axes: bool,
    manual_role: &str,
) {
    let p = ui.painter_at(*rect);
    p.rect_filled(*rect, 10, WELL);
    draw_floor(&p, rect, camera);
    draw_facing_cue(&p, rect, camera, s);
    if show_axes {
        draw_axes(&p, camera, rect, Vec3::ZERO, [0., 0., 0., 1.], 0.28);
    }
    let scale = rect.height().min(rect.width() * 1.55) / camera.distance;
    let bone_r = (scale * scale_height(s) * 0.0135).clamp(2., 14.);
    let solved = s.calibrated && !s.joints.is_empty();
    let project = |v| camera.project(v, rect);
    let bone = |a: Vec3, b: Vec3, weight: f32| {
        if let (Some(a), Some(b)) = (project(a), project(b)) {
            let r = bone_r * weight;
            let main = if solved {
                Color32::from_rgb(195, 189, 230)
            } else {
                Color32::from_rgb(138, 134, 171)
            };
            let light = if solved {
                Color32::from_rgb(236, 232, 255)
            } else {
                Color32::from_rgb(177, 171, 212)
            };
            p.line_segment(
                [a, b],
                Stroke::new(2. * r + 2., Color32::from_rgb(77, 73, 112)),
            );
            p.line_segment([a, b], Stroke::new(2. * r, main));
            let mut d = (b - a).normalized().rot90() * r * 0.24;
            if d.y > 0. {
                d = -d;
            }
            p.line_segment([a + d, b + d], Stroke::new(r, light));
            for point in [a, b] {
                p.circle_filled(point, r * 1.22, main);
                p.circle_filled(point - vec2(0.4, 0.8), r * 0.84, light);
            }
        }
    };
    // Rounded end caps distinguish the hands and the soles from joint
    // pivots. Their centers use the same projected endpoints as the bones.
    let cap = |a: Vec3, b: Vec3, foot: bool, left: bool| {
        let (Some(start), Some(end)) = (project(a), project(b)) else {
            return;
        };
        let tangent = (end - start).normalized();
        let side = tangent.rot90() * if left { -1. } else { 1. };
        let r = bone_r;
        let base = if solved {
            Color32::from_rgb(191, 184, 228)
        } else {
            Color32::from_rgb(127, 123, 163)
        };
        let light = if solved {
            Color32::from_rgb(231, 227, 255)
        } else {
            Color32::from_rgb(173, 168, 206)
        };
        if foot {
            let sole = end - tangent * r * 1.25;
            p.line_segment([start, sole], Stroke::new(3.15 * r, base));
            p.line_segment([sole, end + side * r * 0.35], Stroke::new(4.3 * r, base));
            p.circle_filled(end + side * r * 0.35, 2.15 * r, base);
            p.line_segment([start, end], Stroke::new(1.35 * r, light));
            p.circle_filled(end - vec2(0.25, 0.34) * r, r * 1.35, light);
        } else {
            let palm = end + tangent * (1.8 * r);
            let fingers = palm + (tangent - side * 0.28) * (2.2 * r);
            p.line_segment([end, palm], Stroke::new(2.5 * r, base));
            p.circle_filled(palm, r * 1.24, base);
            p.line_segment([palm, fingers], Stroke::new(1.65 * r, base));
            p.circle_filled(fingers, r * 0.8, base);
            p.line_segment([end, palm - side * r * 1.4], Stroke::new(r, light));
            p.line_segment([end, fingers], Stroke::new(0.82 * r, light));
        }
    };
    let head;
    if solved {
        let mut bones = s.bones.clone();
        let (eye, forward, _, _) = camera.basis();
        bones.sort_by(|a, b| {
            let depth = |bone: &[usize; 2]| -> f32 {
                let Some(j0) = s.joints.get(bone[0]) else {
                    return 0.;
                };
                let Some(j1) = s.joints.get(bone[1]) else {
                    return 0.;
                };
                ((Vec3::from_array(j0.position) + Vec3::from_array(j1.position)) * 0.5 - eye)
                    .dot(forward)
            };
            depth(b).total_cmp(&depth(a))
        });
        for [a, b] in bones {
            if let (Some(a), Some(b)) = (s.joints.get(a), s.joints.get(b)) {
                let foot = b.name.ends_with("Toe");
                let (from, to) = (Vec3::from_array(a.position), Vec3::from_array(b.position));
                bone(from, to, if foot { 1.35 } else { 1. });
                if foot || b.name.ends_with("Hand") {
                    cap(from, to, foot, b.name.starts_with("Left"));
                }
            }
        }
        head = joint(s, "Head");
    } else {
        // A dimensional drawing, never a tracking pose. The head and floor
        // follow the eye-height setting. No synthetic sensor positions leave this view.
        let h = scale_height(s);
        let point = |x: f32, y: f32, z: f32| Vec3::new(x, y, z) * h;
        head = Some(point(0., 1., -0.04));
        let neck = point(0., 0.89, 0.);
        let hip = point(0., 0.57, 0.);
        bone(point(0., 1., -0.04), neck, 1.);
        bone(neck, hip, 1.);
        for side in [-1., 1.] {
            let mut last = neck;
            for next in [
                point(side * 0.12, 0.86, 0.),
                point(side * 0.18, 0.7, 0.),
                point(side * 0.24, 0.55, -0.03),
                point(side * 0.25, 0.51, -0.045),
            ] {
                bone(last, next, 1.);
                if next.y < h * 0.52 {
                    cap(last, next, false, side < 0.);
                }
                last = next;
            }
            let mut last = hip;
            for next in [
                point(side * 0.07, 0.55, 0.),
                point(side * 0.088, 0.30, 0.),
                point(side * 0.10, 0.05, 0.),
                point(side * 0.12, 0., -0.11),
            ] {
                bone(last, next, if next.y == 0. { 1.4 } else { 1. });
                if next.y == 0. {
                    cap(last, next, true, side < 0.);
                }
                last = next;
            }
        }
    }
    if let Some(at) = head.and_then(project) {
        // A visor marks the eye-height anchor. Its size follows camera zoom.
        let r = bone_r * 5.35;
        p.circle_stroke(
            at - vec2(0., r * 0.28),
            r * 0.85,
            Stroke::new(r * 0.2, Color32::from_rgb(133, 122, 181)),
        );
        p.circle_stroke(
            at - vec2(0., r * 0.26),
            r * 0.75,
            Stroke::new(r * 0.09, Color32::from_rgb(93, 80, 142)),
        );
        let lens = Rect::from_center_size(at, vec2(2.38 * r, 1.22 * r));
        p.rect(
            lens,
            r * 0.38,
            SELECTION,
            Stroke::new((r * 0.10).max(1.), LINK),
            egui::StrokeKind::Inside,
        );
        p.rect_filled(
            lens.shrink(r * 0.18),
            r * 0.26,
            Color32::from_rgb(47, 43, 77),
        );
        p.rect_filled(
            Rect::from_center_size(at - vec2(0., r * 0.19), vec2(r * 1.98, r * 0.46)),
            r * 0.21,
            Color32::from_rgb(65, 59, 105),
        );
        p.hline(
            (at.x - r * 0.68)..=(at.x + r * 0.68),
            at.y - r * 0.32,
            Stroke::new(r * 0.05, Color32::from_rgb(107, 99, 154)),
        );
    }
    for (role, a, b, reference) in [
        ("chest", "Chest", "Chest", [0., 0.79, 0.]),
        ("hip", "Hip", "Hip", [0., 0.57, 0.]),
        ("left_thigh", "LeftHip", "LeftKnee", [-0.079, 0.425, 0.]),
        ("right_thigh", "RightHip", "RightKnee", [0.079, 0.425, 0.]),
        ("left_calf", "LeftKnee", "LeftAnkle", [-0.094, 0.175, 0.]),
        ("right_calf", "RightKnee", "RightAnkle", [0.094, 0.175, 0.]),
        ("left_foot", "LeftAnkle", "LeftToe", [-0.11, 0.025, -0.055]),
        (
            "right_foot",
            "RightAnkle",
            "RightToe",
            [0.11, 0.025, -0.055],
        ),
        (
            "left_upper_arm",
            "LeftShoulder",
            "LeftElbow",
            [-0.15, 0.78, 0.],
        ),
        (
            "right_upper_arm",
            "RightShoulder",
            "RightElbow",
            [0.15, 0.78, 0.],
        ),
    ] {
        let t = s.trackers.iter().find(|t| t.role.as_deref() == Some(role));
        if crate::model::optional_role_id(role) && t.is_none() && !s.assignments.contains_key(role)
        {
            continue;
        }
        let pos = if solved {
            let (Some(a), Some(b)) = (joint(s, a), joint(s, b)) else {
                continue;
            };
            (a + b) * 0.5
        } else {
            Vec3::from_array(reference) * scale_height(s)
        };
        let Some(at) = project(pos) else {
            continue;
        };
        let color = match t {
            Some(t) if s.receiver_available && connected(t) && !t.transport_invalidated => {
                if t.eligible_for_calibration && !t.estimated_held {
                    ACCENT
                } else {
                    AMBER
                }
            }
            _ => Color32::from_rgb(105, 104, 140),
        };
        let r = bone_r * 2.45;
        p.circle_filled(at, r + 1., BG);
        p.circle_filled(at, r, color);
        p.circle_stroke(
            at,
            r * 0.73,
            Stroke::new(
                (r * 0.13).max(1.),
                if color == ACCENT { LINK } else { MUTED },
            ),
        );
        p.circle_filled(at, r * 0.43, WELL);
    }
    if solved {
        if !s.calibration_preview && !s.desktop_session {
            for (i, ankle) in ["LeftAnkle", "RightAnkle"].iter().enumerate() {
                let color = if s.estimator.leg_ik.foot_locked[i] {
                    LOCKED_TINT
                } else if s.estimator.contacts[i].planted() {
                    PLANTED_TINT
                } else {
                    continue;
                };
                if let Some(at) = joint(s, ankle).and_then(project) {
                    p.circle_filled(at, bone_r * 1.5, color);
                }
            }
            for (i, (color, caption)) in [
                (PLANTED_TINT, "Planted (inferred)"),
                (LOCKED_TINT, "Foot lock"),
            ]
            .into_iter()
            .enumerate()
            {
                let at = rect.left_top() + vec2(14., 18. + i as f32 * 18.);
                p.circle_filled(at, 4., color);
                p.text(
                    at + vec2(10., 0.),
                    Align2::LEFT_CENTER,
                    caption,
                    FontId::proportional(12.),
                    MUTED,
                );
            }
        }
        if show_axes {
            for target in &s.targets {
                let position = Vec3::from_array(target.position);
                let Some(at) = project(position) else {
                    continue;
                };
                let color = if target.valid { TEAL } else { AMBER };
                p.circle_stroke(at, 10., Stroke::new(1.5, color));
                p.text(
                    at + vec2(14., -5.),
                    Align2::LEFT_CENTER,
                    &target.name,
                    medium(12.),
                    color,
                );
                draw_axes(&p, camera, rect, position, target.orientation, 0.13);
            }
        }
    } else if show_axes {
        // Separate the incoming sensor orientations from the scale guide.
        let rows = s.trackers.len().div_ceil(2).max(3);
        for (i, t) in s.trackers.iter().enumerate() {
            let side = if i % 2 == 0 { -1. } else { 1. };
            let position = Vec3::new(
                side * scale_height(s) * 0.4,
                scale_height(s) * (0.88 - (i / 2) as f32 * 0.86 / rows as f32),
                0.,
            );
            if measured_reading(s, t) {
                draw_axes(&p, camera, rect, position, t.orientation, 0.13);
            }
            if let Some(at) = project(position - Vec3::Y * 0.095) {
                p.text(
                    at,
                    Align2::CENTER_TOP,
                    &t.label,
                    FontId::proportional(11.),
                    if measured_reading(s, t) { TEXT } else { AMBER },
                );
            }
        }
    }
    if s.calibrated {
        let joint_name = match manual_role {
            "chest" => "Chest",
            "hip" => "Hip",
            "left_thigh" => "LeftHip",
            "right_thigh" => "RightHip",
            "left_calf" => "LeftKnee",
            "right_calf" => "RightKnee",
            "left_foot" => "LeftAnkle",
            "right_foot" => "RightAnkle",
            "left_upper_arm" => "LeftShoulder",
            "right_upper_arm" => "RightShoulder",
            _ => "",
        };
        if let (Some(joint), Some(tracker)) = (
            s.joints.iter().find(|j| j.name == joint_name),
            s.trackers
                .iter()
                .find(|t| t.role.as_deref() == Some(manual_role)),
        ) {
            let position = Vec3::from_array(joint.position);
            if position.is_finite() {
                let fresh = measured_reading(s, tracker);
                if fresh {
                    draw_axes(&p, camera, rect, position, tracker.orientation, 0.28);
                }
                if let Some(at) = camera.project(position, rect) {
                    p.circle_stroke(at, 14., Stroke::new(2., AMBER));
                    let label = if fresh {
                        format!(
                            "Raw axes · {} · {} s old",
                            body_role_label(manual_role),
                            finite(tracker.age_seconds, 2)
                        )
                    } else {
                        format!("{} · Waiting for a rotation", body_role_label(manual_role))
                    };
                    p.text(
                        rect.left_bottom() + vec2(12., if show_axes { -27. } else { -10. }),
                        Align2::LEFT_BOTTOM,
                        label,
                        medium(12.),
                        AMBER,
                    );
                }
            }
        }
    }
    let held = s
        .trackers
        .iter()
        .filter(|t| t.estimated_held && usable_reading(s, t))
        .count();
    if held > 0 {
        let top = if solved && !s.calibration_preview && !s.desktop_session {
            47.
        } else {
            10.
        };
        p.text(
            rect.left_top() + vec2(10., top),
            Align2::LEFT_TOP,
            format!("{held} held · estimated"),
            medium(12.),
            AMBER,
        );
    }
    if show_axes {
        p.text(
            rect.left_bottom() + vec2(10., -8.),
            Align2::LEFT_BOTTOM,
            "X red · Y green · Z blue",
            FontId::proportional(12.),
            MUTED,
        );
    }
    p.rect_stroke(*rect, 10, Stroke::new(1., LINE), egui::StrokeKind::Inside);
}

// Desktop forward is a fixed coordinate reference. Live heading comes only from
// a fresh headset orientation, never from the standing-space -Z axis.
pub(super) fn preview_facing(s: &Snapshot) -> Option<(Vec3, &'static str)> {
    if s.desktop_session {
        Some((-Vec3::Z, "Preview forward"))
    } else {
        let (direction, label) = if let Some(direction) = s.calibration_forward {
            (direction, "Calibration forward")
        } else {
            (s.hmd_forward?, "Headset facing")
        };
        let direction = Vec3::from_array(direction);
        let horizontal = Vec3::new(direction.x, 0., direction.z);
        if !horizontal.is_finite() || horizontal.length_squared() < 1e-6 {
            return None;
        }
        Some((horizontal.normalize(), label))
    }
}

fn draw_facing_cue(p: &egui::Painter, rect: &egui::Rect, camera: &Camera, s: &Snapshot) {
    let Some((direction, label)) = preview_facing(s) else {
        p.text(
            rect.right_top() + egui::vec2(-16., 16.),
            egui::Align2::RIGHT_TOP,
            "Headset facing unavailable",
            FontId::proportional(12.),
            AMBER,
        );
        return;
    };
    let anchor = if s.desktop_session {
        Vec3::ZERO
    } else {
        s.joints
            .iter()
            .find(|j| j.name == "Hip")
            .map(|j| Vec3::from_array(j.position))
            .filter(|v| v.is_finite())
            .map_or(Vec3::ZERO, |v| Vec3::new(v.x, 0., v.z))
    };
    // The physical arrow lies on the floor and therefore follows camera orbit.
    let size = scale_height(s);
    let start = anchor + direction * (0.175 * size) + Vec3::Y * 0.015;
    let tip = anchor + direction * (0.375 * size) + Vec3::Y * 0.015;
    let side = Vec3::new(-direction.z, 0., direction.x);
    let wing = tip - direction * (0.098 * size);
    if let (Some(a), Some(b), Some(left), Some(right)) = (
        camera.project(start, rect),
        camera.project(tip, rect),
        camera.project(wing + side * (0.045 * size), rect),
        camera.project(wing - side * (0.045 * size), rect),
    ) {
        let width = ((b - a).length() * 0.22).clamp(3., 11.);
        p.line_segment(
            [a, left.lerp(right, 0.5)],
            Stroke::new(width, Color32::from_rgb(136, 109, 198)),
        );
        p.add(egui::Shape::convex_polygon(
            vec![b, left, right],
            Color32::from_rgb(144, 115, 208),
            Stroke::NONE,
        ));
    }
    let center = rect.right_top() + vec2(-27., 28.);
    let (_, forward, right, _) = camera.basis();
    let dir = vec2(
        direction.dot(right),
        -direction.dot(Vec3::new(forward.x, 0., forward.z).normalize_or_zero()),
    )
    .normalized();
    p.circle_filled(center, 17., PANEL);
    p.circle_stroke(center, 17., Stroke::new(1., OUTLINE));
    p.arrow(center - dir * 9., dir * 19., Stroke::new(2., ACCENT));
    if rect.width() > 440. {
        p.text(
            center - vec2(24., 0.),
            Align2::RIGHT_CENTER,
            label,
            FontId::proportional(12.),
            MUTED,
        );
    }
}

pub(super) fn draw_axes(
    p: &egui::Painter,
    camera: &Camera,
    rect: &egui::Rect,
    origin: Vec3,
    q: [f32; 4],
    length: f32,
) {
    if !q.iter().all(|v| v.is_finite()) || !origin.is_finite() {
        return;
    }
    let q = Quat::from_array(q);
    if !q.length_squared().is_finite() || q.length_squared() < 1e-8 {
        return;
    }
    let q = q.normalize();
    for (axis, color) in [
        (Vec3::X, Color32::from_rgb(240, 105, 120)),
        (Vec3::Y, TEAL),
        (Vec3::Z, Color32::from_rgb(101, 162, 255)),
    ] {
        if let (Some(a), Some(b)) = (
            camera.project(origin, rect),
            camera.project(origin + q * axis * length, rect),
        ) {
            p.line_segment([a, b], Stroke::new(2.5, color));
            p.circle_filled(b, 3., color);
        }
    }
}

//! Native application interface and local perspective preview. The model is the
//! sole runtime boundary; no socket, calibration, or solver state lives here.
use crate::{
    calibration_request::CalibrationRequestPhase,
    identification,
    model::{
        AppHandle, CalibrationMethod, CalibrationRequestKind, Command, ROLES, Snapshot,
        TrackerView, WorkerStatus,
    },
    output_mode::{OutputMode, OutputSink},
};
use eframe::egui::{self, Align, Color32, FontId, Layout, RichText, Sense, Stroke, Vec2};
use egui::{Align2, Rect, Ui, vec2};
use glam::{Quat, Vec3};
use lucide_icons::Icon;
use std::{sync::mpsc, time::Duration};
use tracking_core::Role;
use tracking_core::motion_calibration::{
    MotionCalibrationStatus, MotionGate, MotionReference, MotionSegmentStatus, MotionWarningKind,
};
use tray_icon::{
    TrayIcon, TrayIconBuilder, TrayIconEvent,
    menu::{Menu, MenuEvent, MenuItem, PredefinedMenuItem},
};

mod calibration;
mod diagnostics;
mod overview;
mod preview;
mod settings;
mod theme;
mod trackers;

use diagnostics::{estimator_summary, finite};
use overview::HeightEdit;
use preview::{Camera, ViewAngle, draw_axes};
use settings::SettingsTab;
use theme::*;
use trackers::{Assignment, assignment_orientation_status, short_tracker_id};

pub fn run(handle: AppHandle) -> eframe::Result {
    let options = eframe::NativeOptions {
        renderer: eframe::Renderer::Wgpu,
        viewport: egui::ViewportBuilder::default()
            .with_title("ChadFBT | Independent body tracking")
            .with_inner_size([1240., 780.])
            .with_min_inner_size([900., 600.])
            .with_icon(window_icon()),
        ..Default::default()
    };
    eframe::run_native(
        "ChadFBT",
        options,
        Box::new(move |cc| Ok(Box::new(ChadApp::new(cc, handle)))),
    )
}

#[derive(Clone, Copy)]
enum TrayAction {
    Show,
    Recover,
    Exit,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Confirmation {
    Recover,
    ClearCalibration,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Page {
    Overview,
    Trackers,
    Settings,
    Diagnostics,
}

impl Page {
    fn title(self) -> &'static str {
        match self {
            Self::Overview => "Overview",
            Self::Trackers => "Trackers",
            Self::Settings => "Settings",
            Self::Diagnostics => "Diagnostics",
        }
    }
}

struct ChadApp {
    handle: AppHandle,
    page: Page,
    settings_tab: SettingsTab,
    camera: Camera,
    framed_height_m: Option<f32>,
    view: ViewAngle,
    show_axes: bool,
    show_scene: bool,
    expanded: bool,
    height: HeightEdit,
    tray: Option<TrayIcon>,
    tray_events: mpsc::Receiver<TrayAction>,
    quitting: bool,
    tray_error: Option<String>,
    confirmation: Option<Confirmation>,
    assignment: Assignment,
    last_neutral_capture_id: Option<u64>,
    dismissed_result: Option<u64>,
    manual_role: String,
    manual_values: [f32; 4],
    manual_observed: Option<[f32; 4]>,
    prediction_lead_ms: f32,
    prediction_lead_dirty: bool,
}

impl ChadApp {
    fn new(cc: &eframe::CreationContext<'_>, handle: AppHandle) -> Self {
        theme::install(&cc.egui_ctx);
        let wake_context = cc.egui_ctx.clone();
        crate::single_instance::set_waker(std::sync::Arc::new(move || {
            wake_context.request_repaint()
        }));
        let (tx, tray_events) = mpsc::channel();
        let tray_result = create_tray(&cc.egui_ctx, tx);
        let (tray, tray_error) = match tray_result {
            Ok(tray) => (Some(tray), None),
            Err(error) => (None, Some(format!("System tray unavailable: {error}"))),
        };
        let mut app = Self::from_handle(handle, tray_events);
        app.tray = tray;
        app.tray_error = tray_error;
        app
    }

    fn from_handle(handle: AppHandle, tray_events: mpsc::Receiver<TrayAction>) -> Self {
        Self {
            handle,
            page: Page::Overview,
            settings_tab: SettingsTab::Tracking,
            camera: Camera::default(),
            framed_height_m: None,
            view: ViewAngle::Orbit,
            show_axes: false,
            show_scene: true,
            expanded: false,
            height: HeightEdit::default(),
            tray: None,
            tray_events,
            quitting: false,
            tray_error: None,
            confirmation: None,
            assignment: Assignment::default(),
            last_neutral_capture_id: None,
            dismissed_result: None,
            manual_role: String::new(),
            manual_values: [0.; 4],
            manual_observed: None,
            prediction_lead_ms: 0.,
            prediction_lead_dirty: false,
        }
    }

    fn quit(&mut self, ctx: &egui::Context) {
        self.quitting = true;
        self.handle.send(Command::Shutdown);
        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
    }

    fn navigate(&mut self, page: Page) {
        if page != Page::Trackers {
            self.assignment = Assignment::default();
        }
        self.expanded = false;
        self.prediction_lead_dirty = false;
        self.page = page;
    }

    fn show_output_settings(&mut self) {
        self.settings_tab = SettingsTab::Tracking;
        self.navigate(Page::Settings);
    }

    fn observe(&mut self, s: &Snapshot, now: f64) {
        if calibration_active(s) {
            self.assignment = Assignment::default();
            self.prediction_lead_dirty = false;
            self.manual_observed = None;
            self.height = HeightEdit::default();
            self.confirmation = None;
        } else if self.page == Page::Trackers {
            self.assignment.observe(s, now);
        }
        if (0.8..=2.5).contains(&s.height_m) && self.framed_height_m != Some(s.height_m) {
            self.reset_view(s);
        }
        let request = &s.calibration_request;
        if request.phase == CalibrationRequestPhase::Captured
            && matches!(
                s.calibration_request_kind,
                CalibrationRequestKind::NeutralPose | CalibrationRequestKind::MotionPose
            )
            && self.last_neutral_capture_id != Some(request.request_id)
        {
            self.reset_view(s);
            self.last_neutral_capture_id = Some(request.request_id);
        }
    }

    fn navigation(&mut self, ui: &mut Ui, s: &Snapshot) {
        let w = ui.available_width();
        let big = large(ui);
        let small_width = compact(ui);
        let logo = if small_width {
            20.
        } else if big {
            31.
        } else {
            23.
        };
        let (brand, response) =
            ui.allocate_exact_size(vec2(w, if big { 68. } else { 55. }), Sense::hover());
        response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Label, true, "ChadFBT"));
        let x = brand.left() + if small_width { 6. } else { 12. };
        paint_icon(
            ui,
            egui::pos2(x + logo * 0.68, brand.center().y),
            Icon::Activity,
            logo * 1.35,
            ACCENT,
        );
        ui.painter().text(
            egui::pos2(x + logo * 1.65, brand.center().y),
            Align2::LEFT_CENTER,
            "ChadFBT",
            bold(logo),
            TEXT,
        );
        ui.add_space(if big { 14. } else { 8. });
        ui.spacing_mut().item_spacing.y = 4.;
        for (page, glyph) in [
            (Page::Overview, Icon::House),
            (Page::Trackers, Icon::Radio),
            (Page::Settings, Icon::SlidersHorizontal),
            (Page::Diagnostics, Icon::Activity),
        ] {
            let selected = self.page == page;
            let (rect, r) = hit(
                ui,
                vec2(w, if big { 55. } else { 42. }),
                page.title(),
                Some(selected),
            );
            outline(ui, rect, &r, selected, false);
            let pos = rect.left_center() + vec2(if small_width { 18. } else { 25. }, 0.);
            let color = if selected || r.hovered() { TEXT } else { MUTED };
            paint_icon(ui, pos, glyph, if big { 25. } else { 19. }, color);
            let size = if big { 19. } else { 15. };
            ui.painter().text(
                pos + vec2(if small_width { 17. } else { 24. }, 0.),
                Align2::LEFT_CENTER,
                page.title(),
                if selected { bold(size) } else { medium(size) },
                color,
            );
            if r.clicked() {
                self.navigate(page);
            }
        }

        ui.with_layout(Layout::bottom_up(Align::Min), |ui| {
            ui.add_space(6.);
            ui.horizontal(|ui| {
                ui.add_space(6.);
                small(ui, "Research build");
            });
            ui.add_space(7.);
            ui.add_enabled_ui(self.tray.is_some(), |ui| {
                let (rect, r) = hit(ui, vec2(w, 39.), "Hide to tray", None);
                outline(ui, rect, &r, false, false);
                paint_icon(
                    ui,
                    rect.left_center() + vec2(20., 0.),
                    Icon::Download,
                    19.,
                    TEXT,
                );
                ui.painter().text(
                    rect.left_center() + vec2(39., 0.),
                    Align2::LEFT_CENTER,
                    "Hide to tray",
                    medium(15.),
                    TEXT,
                );
                if r.on_hover_text("Tracking continues. Click the tray icon to restore the window.")
                    .on_disabled_hover_text(
                        "System tray unavailable. Closing the window will quit.",
                    )
                    .clicked()
                {
                    ui.ctx()
                        .send_viewport_cmd(egui::ViewportCommand::Visible(false));
                }
            });
            let OutputStatus {
                label: status,
                color,
                detail,
            } = output_status(s);
            let mode = s.output_mode.label();
            let (rect, r) = hit(
                ui,
                vec2(w, 55.),
                &format!("{status}, mode {mode}. Output settings"),
                None,
            );
            outline(ui, rect, &r, false, false);
            let point = rect.left_top() + vec2(if small_width { 13. } else { 20. }, 17.);
            ui.painter().circle_filled(point, 5., color);
            ui.painter().text(
                point + vec2(17., 0.),
                Align2::LEFT_CENTER,
                status,
                medium(if small_width { 14. } else { 15. }),
                TEXT,
            );
            ui.painter().text(
                point + vec2(17., 21.),
                Align2::LEFT_CENTER,
                mode,
                FontId::proportional(14.),
                MUTED,
            );
            if r.on_hover_text(format!("{detail}\nOpen output settings"))
                .clicked()
            {
                self.show_output_settings();
            }
            divider(ui);
            if let Some(path) = &s.recording
                && ui
                    .add(
                        egui::Button::new(RichText::new("Stop recording").color(RED))
                            .min_size(vec2(w, 38.)),
                    )
                    .on_hover_text(path)
                    .clicked()
            {
                self.handle.send(Command::StopRecording);
            }
        });
    }

    fn header(&self, ui: &mut Ui, s: &Snapshot) {
        let big = large(ui);
        let hands = s.hands_connected.iter().filter(|present| **present).count();
        let pose = if s.hmd_connected {
            "Fresh headset pose"
        } else {
            "Waiting for a headset pose"
        };
        let headset_info = format!("{pose} · {hands}/2 hand anchors connected");
        let bridge_info = "SteamVR anchor helper connection. Check the sidebar for active output.";
        ui.horizontal(|ui| {
            ui.add_space(if big { 9. } else { 3. });
            ui.label(RichText::new(self.page.title()).font(bold(if big { 41. } else { 30. })));
            end(ui, |ui| {
                for (glyph, label, online, info) in [
                    (Icon::Monitor, "SteamVR", s.steamvr_connected, bridge_info),
                    (
                        Icon::Glasses,
                        "Headset",
                        s.hmd_connected,
                        headset_info.as_str(),
                    ),
                ] {
                    let color = if online { TEAL } else { MUTED };
                    let text = format!("{label} {}", if online { "online" } else { "offline" });
                    ui.label(
                        RichText::new(text)
                            .size(if big { 19. } else { 15. })
                            .color(color),
                    )
                    .on_hover_text(info);
                    ui.label(icon(glyph, if big { 23. } else { 20. }, color));
                    ui.add_space(if big { 14. } else { 6. });
                }
            });
        });
        ui.add_space(if big { 14. } else { 4. });
    }

    fn screen(&mut self, ui: &mut Ui, s: &Snapshot, status: &WorkerStatus) {
        if *status != WorkerStatus::Running {
            // Never repeat a stale positive status, observe a stale candidate
            // or enqueue edits to be applied after the worker wakes up.
            self.assignment = Assignment::default();
            self.height = HeightEdit::default();
            self.manual_observed = None;
            self.prediction_lead_dirty = false;
            self.confirmation = None;
            egui::Frame::new().inner_margin(24).show(ui, |ui| {
                heading(ui, "Tracking unavailable");
                worker_banner(ui, status);
                if ui.button("Exit ChadFBT").clicked() {
                    self.quit(ui.ctx());
                }
            });
            return;
        }
        self.observe(s, ui.input(|input| input.time));
        if large(ui) {
            ui.style_mut()
                .text_styles
                .insert(egui::TextStyle::Button, medium(17.));
            ui.style_mut()
                .text_styles
                .insert(egui::TextStyle::Body, FontId::proportional(17.));
        }
        let rect = ui.available_rect_before_wrap();
        let rail = if compact(ui) {
            148.
        } else if large(ui) {
            (rect.width() * 0.16).clamp(226., 274.).round()
        } else {
            176.
        };
        let rail_edge = rect.left() + rail;
        ui.painter()
            .vline(rail_edge, rect.y_range(), Stroke::new(1., LINE));
        let mut nav = region(
            ui,
            "nav",
            Rect::from_min_max(
                rect.min + vec2(9., 6.),
                egui::pos2(rail_edge - 9., rect.bottom() - 8.),
            ),
        );
        // A hardware gesture can start a countdown between pointer-down
        // and pointer-up. Block underlying actions on that very first frame.
        let modal = calibration_active(s) || self.confirmation.is_some();
        if modal {
            nav.disable();
            nav.set_opacity(1.);
        }
        self.navigation(&mut nav, s);

        let pad = gap(ui);
        let mut body = region(
            ui,
            "workspace",
            Rect::from_min_max(
                egui::pos2(rail_edge + pad, rect.top() + pad * 0.75),
                rect.max - vec2(pad, pad),
            ),
        );
        if modal {
            body.disable();
            body.set_opacity(1.);
        }
        self.header(&mut body, s);
        if s.profile_locked {
            hint(
                &mut body,
                "Profile protected. Changes work for this session only. See Diagnostics for details.",
                AMBER,
            );
        }
        if self.tray_error.is_some() {
            hint(
                &mut body,
                "System tray unavailable. Closing this window will exit ChadFBT.",
                AMBER,
            );
        }
        if !s.profile_path.is_empty() && !s.receiver_available {
            hint(
                &mut body,
                "Tracker receiver unavailable. Close other apps using UDP 6969 and restart ChadFBT. See Diagnostics for details.",
                RED,
            );
        }
        if !calibration_active(s)
            && (self.page != Page::Overview || self.expanded)
            && self.show_result(s)
        {
            self.result_notice(&mut body, s, true);
        }
        body.push_id(self.page.title(), |ui| match self.page {
            Page::Overview => self.overview(ui, s),
            Page::Trackers => self.trackers(ui, s),
            Page::Settings => self.settings(ui, s),
            Page::Diagnostics => self.diagnostics(ui, s),
        });
        self.dialogs(ui.ctx(), s);
    }

    fn render(&mut self, ui: &mut Ui, snapshot: &Snapshot, status: &WorkerStatus) {
        egui::CentralPanel::default()
            .frame(egui::Frame::new().fill(BG))
            .show(ui, |ui| self.screen(ui, snapshot, status));
    }
}

struct OutputStatus {
    label: &'static str,
    color: Color32,
    detail: String,
}

/// A selected transport can still be publishing invalidation messages.
/// Only claim full tracking when all requested poses are actually valid.
fn output_status(s: &Snapshot) -> OutputStatus {
    if calibration_active(s) {
        return OutputStatus {
            label: "Paused",
            color: AMBER,
            detail: "Tracking output is paused during capture.".into(),
        };
    }
    let sink = match s.output_sink {
        OutputSink::Off => {
            return OutputStatus {
                label: "Output off",
                color: MUTED,
                detail: s.mode_status.clone(),
            };
        }
        OutputSink::SteamVr => "SteamVR",
        OutputSink::Osc => "VRChat OSC",
    };
    if let Some(error) = &s.output_error {
        return OutputStatus {
            label: "Output error",
            color: RED,
            detail: format!("{sink} · {error}"),
        };
    }
    let total = s.targets.len();
    let valid = s.targets.iter().filter(|target| target.valid).count();
    if valid == 0 {
        return OutputStatus {
            label: "No valid poses",
            color: AMBER,
            detail: format!("{sink} · No valid poses. Check the headset and tracker readings."),
        };
    }
    if valid < total {
        return OutputStatus {
            label: "Partial output",
            color: AMBER,
            detail: format!(
                "{sink} · {valid} of {total} poses valid. See Diagnostics for each target."
            ),
        };
    }
    OutputStatus {
        label: if s.output_sink == OutputSink::SteamVr {
            "SteamVR ready"
        } else {
            "OSC ready"
        },
        color: TEAL,
        detail: format!(
            "{sink} · All {total} poses valid. The receiving app does not confirm delivery."
        ),
    }
}

fn restore(ctx: &egui::Context) {
    ctx.send_viewport_cmd(egui::ViewportCommand::Visible(true));
    ctx.send_viewport_cmd(egui::ViewportCommand::Minimized(false));
    ctx.send_viewport_cmd(egui::ViewportCommand::Focus);
}

impl eframe::App for ChadApp {
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        if crate::single_instance::take_show_request() {
            restore(ctx);
        }
        while let Ok(action) = self.tray_events.try_recv() {
            match action {
                TrayAction::Show => restore(ctx),
                TrayAction::Recover => {
                    // A tray click never asserts a pose.
                    self.navigate(Page::Overview);
                    self.confirmation = Some(Confirmation::Recover);
                    restore(ctx);
                }
                TrayAction::Exit => self.quit(ctx),
            }
        }
        if ctx.input(|i| i.viewport().close_requested()) && !self.quitting {
            if self.tray.is_some() {
                ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
                ctx.send_viewport_cmd(egui::ViewportCommand::Visible(false));
            } else {
                self.handle.send(Command::Shutdown);
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        let snapshot = self.handle.snapshot();
        let status = self.handle.worker_status();
        self.render(ui, &snapshot, &status);
        ui.ctx().request_repaint_after(Duration::from_millis(33));
    }
}

/// The snapshot below a stopped or stalled worker is frozen; say so loudly.
fn worker_banner(ui: &mut egui::Ui, status: &WorkerStatus) {
    let text = match status {
        WorkerStatus::Running => return,
        WorkerStatus::Stalled(seconds) => format!(
            "TRACKING WORKER NOT RESPONDING for {seconds:.0} s. Status is frozen. Check the worker before relying on output."
        ),
        WorkerStatus::Stopped(Some(reason)) => {
            format!("TRACKING WORKER CRASHED: {reason}. Tracking has stopped. Restart ChadFBT.")
        }
        WorkerStatus::Stopped(None) => {
            "TRACKING WORKER STOPPED. Tracking has stopped. Restart ChadFBT.".to_owned()
        }
    };
    egui::Frame::new()
        .fill(Color32::from_rgb(120, 24, 32))
        .corner_radius(8)
        .inner_margin(12)
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.label(RichText::new(text).strong().color(Color32::WHITE));
        });
    ui.add_space(8.);
}

impl Drop for ChadApp {
    fn drop(&mut self) {
        self.handle.send(Command::Shutdown);
    }
}

fn create_tray(
    ctx: &egui::Context,
    tx: mpsc::Sender<TrayAction>,
) -> Result<TrayIcon, Box<dyn std::error::Error>> {
    let menu = Menu::new();
    let show = MenuItem::new("Show ChadFBT", true, None);
    let recovery = MenuItem::new("Open heading recovery...", true, None);
    let exit = MenuItem::new("Exit ChadFBT", true, None);
    menu.append_items(&[&show, &recovery, &PredefinedMenuItem::separator(), &exit])?;
    let show_id = show.id().clone();
    let recovery_id = recovery.id().clone();
    let exit_id = exit.id().clone();
    let menu_ctx = ctx.clone();
    let menu_tx = tx.clone();
    MenuEvent::set_event_handler(Some(move |event: MenuEvent| {
        let action = if event.id == show_id {
            Some(TrayAction::Show)
        } else if event.id == recovery_id {
            Some(TrayAction::Recover)
        } else if event.id == exit_id {
            Some(TrayAction::Exit)
        } else {
            None
        };
        if let Some(action) = action {
            let _ = menu_tx.send(action);
            menu_ctx.request_repaint();
        }
    }));
    let tray_ctx = ctx.clone();
    TrayIconEvent::set_event_handler(Some(move |event: TrayIconEvent| {
        if matches!(
            event,
            TrayIconEvent::DoubleClick { .. }
                | TrayIconEvent::Click {
                    button: tray_icon::MouseButton::Left,
                    button_state: tray_icon::MouseButtonState::Up,
                    ..
                }
        ) {
            let _ = tx.send(TrayAction::Show);
            tray_ctx.request_repaint();
        }
    }));

    let icon = tray_icon::Icon::from_rgba(window_icon().rgba, 32, 32)?;
    Ok(TrayIconBuilder::new()
        .with_menu(Box::new(menu))
        .with_tooltip("ChadFBT · click to open")
        .with_icon(icon)
        .build()?)
}

fn window_icon() -> egui::IconData {
    let mut rgba = vec![0u8; 32 * 32 * 4];
    for y in 0..32 {
        for x in 0..32 {
            let index = (y * 32 + x) * 4;
            let dx = x as f32 - 15.5;
            let dy = y as f32 - 15.5;
            let inside = dx * dx + dy * dy < 220.;
            let glyph = ((8..=11).contains(&x) && (8..=23).contains(&y))
                || ((8..=11).contains(&y) && (8..=23).contains(&x))
                || ((20..=23).contains(&y) && (8..=23).contains(&x));
            let color = if glyph { ACCENT } else { BG };
            rgba[index..index + 4].copy_from_slice(&[
                color.r(),
                color.g(),
                color.b(),
                if inside { 255 } else { 0 },
            ]);
        }
    }
    egui::IconData {
        rgba,
        width: 32,
        height: 32,
    }
}

fn connected(tracker: &TrackerView) -> bool {
    tracker
        .device_packet_age_seconds
        .is_some_and(|age| (0.0..1.5).contains(&age))
}

fn usable_reading(s: &Snapshot, t: &TrackerView) -> bool {
    s.receiver_available && connected(t) && !t.transport_invalidated && t.eligible_for_calibration
}

fn measured_reading(s: &Snapshot, t: &TrackerView) -> bool {
    usable_reading(s, t) && !t.estimated_held
}

fn calibration_active(snapshot: &Snapshot) -> bool {
    matches!(
        snapshot.calibration_request.phase,
        CalibrationRequestPhase::Countdown
            | CalibrationRequestPhase::WaitingStable
            | CalibrationRequestPhase::Moving
    )
}

fn body_role_label(role: &str) -> &'static str {
    ROLES
        .iter()
        .find(|(id, _)| *id == role)
        .map_or("selected location", |(_, label)| *label)
}

#[cfg(test)]
mod tests;

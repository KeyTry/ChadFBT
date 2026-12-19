//! Shared native typography, surfaces and controls. Icons are the pinned
//! Lucide font. Windows supplies its own UI fonts at run time.
use super::*;
use egui::{Align2, FontFamily, Pos2, Rect, Response, Ui, vec2};

pub(super) const BG: Color32 = Color32::from_rgb(16, 17, 25);
pub(super) const PANEL: Color32 = Color32::from_rgb(26, 28, 40);
pub(super) const CARD: Color32 = Color32::from_rgb(34, 36, 52);
pub(super) const WELL: Color32 = Color32::from_rgb(19, 20, 32);
pub(super) const LINE: Color32 = Color32::from_rgb(56, 59, 78);
pub(super) const OUTLINE: Color32 = Color32::from_rgb(85, 89, 116);
pub(super) const TEXT: Color32 = Color32::from_rgb(246, 246, 252);
pub(super) const MUTED: Color32 = Color32::from_rgb(186, 187, 209);
pub(super) const ACCENT: Color32 = Color32::from_rgb(182, 152, 255);
pub(super) const LINK: Color32 = Color32::from_rgb(209, 190, 255);
pub(super) const SELECTION: Color32 = Color32::from_rgb(63, 56, 92);
pub(super) const HOVER: Color32 = Color32::from_rgb(47, 47, 69);
pub(super) const TEAL: Color32 = Color32::from_rgb(104, 239, 171);
pub(super) const AMBER: Color32 = Color32::from_rgb(255, 199, 114);
pub(super) const RED: Color32 = Color32::from_rgb(255, 143, 150);

fn family(name: &'static str) -> FontFamily {
    FontFamily::Name(name.into())
}

pub(super) fn install(ctx: &egui::Context) {
    let mut fonts = egui::FontDefinitions::default();
    let system =
        std::path::PathBuf::from(std::env::var_os("WINDIR").unwrap_or_default()).join("Fonts");
    for (kind, name) in [
        (FontFamily::Proportional, "segoeui.ttf"),
        (family("Medium"), "seguisb.ttf"),
        (family("Bold"), "segoeuib.ttf"),
    ] {
        let mut fallback = fonts.families[&FontFamily::Proportional].clone();
        if system.is_absolute()
            && let Ok(data) = std::fs::read(system.join(name))
        {
            fonts
                .font_data
                .insert(name.into(), egui::FontData::from_owned(data).into());
            fallback.insert(0, name.into());
        }
        fonts.families.insert(kind, fallback);
    }
    fonts.font_data.insert(
        "Lucide".into(),
        egui::FontData::from_static(lucide_icons::LUCIDE_FONT_BYTES).into(),
    );
    fonts
        .families
        .insert(family("Icons"), vec!["Lucide".into()]);
    ctx.set_fonts(fonts);
    let mut style = (*ctx.style_of(egui::Theme::Dark)).clone();
    let mut visuals = egui::Visuals::dark();
    visuals.panel_fill = BG;
    visuals.window_fill = PANEL;
    visuals.extreme_bg_color = WELL;
    visuals.faint_bg_color = CARD;
    visuals.override_text_color = Some(TEXT);
    visuals.hyperlink_color = LINK;
    visuals.interact_cursor = Some(egui::CursorIcon::PointingHand);
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1., LINE);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1., MUTED);
    for (v, bg, border) in [
        (&mut visuals.widgets.inactive, CARD, OUTLINE),
        (&mut visuals.widgets.hovered, HOVER, ACCENT),
        (&mut visuals.widgets.active, SELECTION, ACCENT),
        (&mut visuals.widgets.open, SELECTION, ACCENT),
    ] {
        v.bg_fill = bg;
        v.weak_bg_fill = bg;
        v.bg_stroke = Stroke::new(1., border);
        v.fg_stroke = Stroke::new(1.5, TEXT);
        v.corner_radius = 8.into();
        v.expansion = 0.;
    }
    visuals.selection.bg_fill = SELECTION;
    visuals.selection.stroke = Stroke::new(1.5, ACCENT);
    style.visuals = visuals;
    style.spacing.item_spacing = vec2(9., 8.);
    style.spacing.interact_size = vec2(36., 30.);
    style.spacing.button_padding = vec2(12., 7.);
    style.spacing.icon_width = 17.;
    style.spacing.icon_width_inner = 10.;
    style.spacing.icon_spacing = 8.;
    style.drag_value_text_style = egui::TextStyle::Button;
    for (kind, font) in [
        (egui::TextStyle::Heading, bold(22.)),
        (egui::TextStyle::Button, medium(15.)),
        (egui::TextStyle::Body, FontId::proportional(15.)),
        (egui::TextStyle::Small, FontId::proportional(13.)),
    ] {
        style.text_styles.insert(kind, font);
    }
    ctx.set_style_of(egui::Theme::Dark, style);
    ctx.set_theme(egui::Theme::Dark);
}

pub(super) fn medium(size: f32) -> FontId {
    FontId::new(size, family("Medium"))
}
pub(super) fn bold(size: f32) -> FontId {
    FontId::new(size, family("Bold"))
}
pub(super) fn icon_font(size: f32) -> FontId {
    FontId::new(size, family("Icons"))
}

pub(super) fn icon(glyph: Icon, size: f32, color: Color32) -> RichText {
    RichText::new(char::from(glyph))
        .font(icon_font(size))
        .color(color)
}

pub(super) fn paint_icon(ui: &Ui, center: Pos2, glyph: Icon, size: f32, color: Color32) {
    ui.painter().text(
        center,
        Align2::CENTER_CENTER,
        char::from(glyph),
        icon_font(size),
        color,
    );
}

pub(super) fn large(ui: &Ui) -> bool {
    let rect = ui.ctx().content_rect();
    rect.width() >= 1430. && rect.height() >= 820.
}
pub(super) fn compact(ui: &Ui) -> bool {
    let rect = ui.ctx().content_rect();
    rect.width() < 1080. || rect.height() < 680.
}
pub(super) fn gap(ui: &Ui) -> f32 {
    if compact(ui) { 10. } else { 16. }
}

pub(super) fn text_width(ui: &Ui, text: &str, font: FontId) -> f32 {
    ui.painter()
        .layout_no_wrap(text.to_owned(), font, TEXT)
        .size()
        .x
}

pub(super) fn heading(ui: &mut Ui, text: &str) -> Response {
    ui.label(RichText::new(text).font(bold(if large(ui) { 27. } else { 20. })))
}

pub(super) fn small(ui: &mut Ui, text: &str) {
    ui.label(
        RichText::new(text)
            .size(if large(ui) { 16. } else { 13. })
            .color(MUTED),
    );
}

pub(super) fn hint(ui: &mut Ui, text: &str, color: Color32) {
    egui::Frame::new()
        .fill(color.gamma_multiply(0.075))
        .corner_radius(8)
        .inner_margin(10)
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.label(RichText::new(text).size(14.).color(color));
        });
}

fn panel_margin(ui: &Ui) -> i8 {
    if large(ui) {
        23
    } else if compact(ui) {
        13
    } else {
        17
    }
}

/// Subtract the panel's padding and its one-point stroke on both edges.
pub(super) fn fill_panel(ui: &mut Ui, available: f32) {
    ui.set_min_height((available - 2. * (f32::from(panel_margin(ui)) + 1.)).max(0.));
}

/// Use stable margins inside and outside the scroll area. A vertical content
/// layout keeps nested panels independent of the surrounding horizontal row.
pub(super) fn panel(ui: &mut Ui, body: impl FnOnce(&mut Ui)) -> Response {
    panel_frame(panel_margin(ui))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            body(ui);
        })
        .response
}

pub(super) fn panel_frame(margin: i8) -> egui::Frame {
    egui::Frame::new()
        .fill(PANEL)
        .stroke(Stroke::new(1., LINE))
        .corner_radius(14)
        .inner_margin(margin)
}

pub(super) fn divider(ui: &mut Ui) {
    let (r, _) = ui.allocate_exact_size(vec2(ui.available_width(), 1.), Sense::hover());
    ui.painter()
        .hline(r.x_range(), r.center().y, Stroke::new(1., LINE));
}

pub(super) fn dot(ui: &mut Ui, color: Color32) {
    let (r, _) = ui.allocate_exact_size(vec2(11., 11.), Sense::hover());
    ui.painter().circle_filled(r.center(), 5., color);
}

pub(super) fn end<R>(ui: &mut Ui, body: impl FnOnce(&mut Ui) -> R) -> R {
    ui.with_layout(Layout::right_to_left(Align::Center), body)
        .inner
}

pub(super) fn scroller(ui: &mut Ui, id: &str, body: impl FnOnce(&mut Ui)) {
    egui::ScrollArea::vertical()
        .id_salt(id)
        .auto_shrink([false, false])
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            body(ui);
        });
}

/// Fill a non-scrolling column, with its own stable IDs and clipping. In
/// particular scrolling over the preview must only zoom the camera.
pub(super) fn region(ui: &mut Ui, id: &str, rect: Rect) -> Ui {
    let mut child = ui.new_child(
        egui::UiBuilder::new()
            .id_salt(id)
            .max_rect(rect)
            .layout(Layout::top_down(Align::Min)),
    );
    child.set_clip_rect(rect.intersect(ui.clip_rect()));
    child.set_width(rect.width());
    child
}

pub(super) fn split(ui: &mut Ui, fraction: f32) -> (Ui, Ui) {
    let rect = ui.available_rect_before_wrap();
    let pad = gap(ui);
    let boundary = rect.left() + ((rect.width() - pad) * fraction).round();
    let left = Rect::from_min_max(rect.min, egui::pos2(boundary, rect.bottom()));
    let right = Rect::from_min_max(egui::pos2(boundary + pad, rect.top()), rect.max);
    ui.advance_cursor_after_rect(rect);
    (region(ui, "left", left), region(ui, "right", right))
}

pub(super) fn link(ui: &mut Ui, label: &str) -> Response {
    ui.add(
        egui::Button::new(RichText::new(label).font(medium(15.)).color(LINK))
            .frame_when_inactive(false),
    )
}

pub(super) fn choice(ui: &mut Ui, label: &str, selected: bool) -> Response {
    ui.add(
        egui::Button::new(RichText::new(label).color(if selected { TEXT } else { MUTED }))
            .selected(selected)
            .min_size(vec2(0., 34.)),
    )
}

/// A single accessible hit target for a composite row or icon. Use keyboard
/// focus as well as hover, and paint disabled content through the disabled Ui.
pub(super) fn hit(
    ui: &mut Ui,
    size: Vec2,
    label: &str,
    selected: Option<bool>,
) -> (Rect, Response) {
    let (rect, response) = ui.allocate_exact_size(size, Sense::click());
    response.widget_info(|| match selected {
        Some(active) => {
            egui::WidgetInfo::selected(egui::Role::Button, ui.is_enabled(), active, label)
        }
        None => egui::WidgetInfo::labeled(egui::Role::Button, ui.is_enabled(), label),
    });
    (
        rect,
        response.on_hover_cursor(egui::CursorIcon::PointingHand),
    )
}

pub(super) fn outline(ui: &Ui, rect: Rect, response: &Response, active: bool, framed: bool) {
    let hot = response.hovered() || response.has_focus();
    let fill = if active || response.is_pointer_button_down_on() {
        SELECTION
    } else if hot {
        HOVER
    } else {
        Color32::TRANSPARENT
    };
    let border = if hot {
        ACCENT
    } else if active && framed {
        LINK
    } else if framed {
        OUTLINE
    } else {
        Color32::TRANSPARENT
    };
    ui.painter().rect(
        rect,
        8,
        fill,
        Stroke::new(1., border),
        egui::StrokeKind::Inside,
    );
}

pub(super) fn icon_button(
    ui: &mut Ui,
    glyph: Icon,
    label: &str,
    selected: Option<bool>,
) -> Response {
    let edge = if large(ui) {
        44.
    } else if compact(ui) {
        30.
    } else {
        34.
    };
    let (rect, response) = hit(ui, Vec2::splat(edge), label, selected);
    outline(ui, rect, &response, selected == Some(true), true);
    paint_icon(ui, rect.center(), glyph, edge * 0.54, TEXT);
    response.on_hover_text(label)
}

pub(super) fn primary(ui: &mut Ui, label: &str, enabled: bool) -> Response {
    action(ui, label, enabled, None)
}

pub(super) fn action(
    ui: &mut Ui,
    label: &str,
    enabled: bool,
    timed_icon: Option<Icon>,
) -> Response {
    let size = vec2(ui.available_width(), if large(ui) { 60. } else { 46. });
    let parent_opacity = ui.opacity();
    ui.add_enabled_ui(enabled, |ui| {
        // A muted, readable label on a darker surface communicates the next
        // step even when the tracker or calibration prerequisites are missing.
        let ink = if enabled {
            BG
        } else {
            ui.set_opacity(parent_opacity);
            MUTED
        };
        let accessible = if timed_icon.is_some() {
            format!("{label}, 3 seconds")
        } else {
            label.into()
        };
        let (rect, response) = hit(ui, size, &accessible, None);
        let fill = if !enabled {
            SELECTION
        } else if response.is_pointer_button_down_on() {
            Color32::from_rgb(157, 124, 234)
        } else if response.hovered() {
            LINK
        } else {
            ACCENT
        };
        let focus = if response.has_focus() {
            Stroke::new(2., TEXT)
        } else {
            Stroke::NONE
        };
        ui.painter()
            .rect(rect, 9, fill, focus, egui::StrokeKind::Inside);
        let size = if large(ui) {
            21.
        } else if rect.width() < 335. {
            15.
        } else {
            17.
        };
        let (anchor, align) = if let Some(glyph) = timed_icon {
            paint_icon(
                ui,
                rect.left_center() + vec2(if large(ui) { 31. } else { 25. }, 0.),
                glyph,
                size + 7.,
                ink,
            );
            ui.painter().text(
                rect.right_center() - vec2(18., 0.),
                Align2::RIGHT_CENTER,
                "3 s",
                medium(size - 1.),
                ink,
            );
            (
                rect.left_center() + vec2(if large(ui) { 59. } else { 48. }, 0.),
                Align2::LEFT_CENTER,
            )
        } else {
            (rect.center(), Align2::CENTER_CENTER)
        };
        ui.painter().text(anchor, align, label, bold(size), ink);
        response
    })
    .inner
}

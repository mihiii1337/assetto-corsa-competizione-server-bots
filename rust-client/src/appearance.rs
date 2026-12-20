//! Controls for the Windows applications.
use eframe::egui::{self, Color32, FontId, RichText, Stroke, Vec2};

pub(super) const INK: Color32 = Color32::from_rgb(20, 37, 44);
pub(super) const PAPER: Color32 = Color32::from_rgb(244, 247, 245);
pub(super) const MUTED: Color32 = Color32::from_rgb(79, 100, 101);
pub(super) const LINE: Color32 = Color32::from_rgb(209, 221, 217);
pub(super) const MINT: Color32 = Color32::from_rgb(113, 239, 186);
pub(super) const GREEN: Color32 = Color32::from_rgb(20, 97, 74);
pub(super) const ALERT: Color32 = Color32::from_rgb(148, 60, 28);

pub(super) fn apply_style(ctx: &egui::Context) {
    let mut style = (*ctx.style()).clone();
    style.visuals = egui::Visuals::light();
    style.visuals.override_text_color = Some(INK);
    style.visuals.panel_fill = PAPER;
    style.visuals.extreme_bg_color = Color32::from_rgb(240, 245, 242);
    style
        .text_styles
        .insert(egui::TextStyle::Body, FontId::proportional(14.5));
    style
        .text_styles
        .insert(egui::TextStyle::Button, FontId::proportional(14.5));
    style.visuals.widgets.inactive.weak_bg_fill = Color32::from_rgb(234, 241, 237);
    style.visuals.widgets.inactive.bg_stroke = Stroke::new(1.0_f32, LINE);
    style.visuals.selection.bg_fill = MINT;
    style.spacing.item_spacing = Vec2::new(9., 7.);
    style.spacing.button_padding = Vec2::new(11., 5.);
    ctx.set_style(style);
}
pub(super) fn frame(fill: Color32, pad: i8) -> egui::Frame {
    egui::Frame::new()
        .fill(fill)
        .corner_radius(12)
        .inner_margin(pad)
}
pub(super) fn title(ui: &mut egui::Ui, s: &str) {
    ui.label(RichText::new(s).size(22.).strong().color(INK));
}
pub(super) fn caption(ui: &mut egui::Ui, s: &str) {
    ui.label(RichText::new(s).size(13.).color(MUTED));
}
pub(super) fn primary(ui: &mut egui::Ui, s: &str) -> bool {
    ui.add(
        egui::Button::new(RichText::new(s).size(15.).strong().color(INK))
            .fill(MINT)
            .stroke(Stroke::NONE)
            .corner_radius(6)
            .min_size(Vec2::new(130., 37.)),
    )
    .clicked()
}
pub(super) fn edit(ui: &mut egui::Ui, label: &str, value: &mut String, width: f32) -> bool {
    caption(ui, label);
    ui.add(
        egui::TextEdit::singleline(value)
            .desired_width(width)
            .margin(egui::Margin::symmetric(9, 6)),
    )
    .changed()
}
pub(super) fn smallbtn(ui: &mut egui::Ui, s: &str) -> bool {
    ui.add(
        egui::Button::new(s)
            .min_size(Vec2::new(0., 30.))
            .corner_radius(5),
    )
    .clicked()
}

pub(super) fn lap_time(ms: i64) -> String {
    format!("{}:{:02}.{:03}", ms / 60000, (ms / 1000) % 60, ms % 1000)
}

#[test]
fn measured_time_is_in_milliseconds() {
    assert_eq!(lap_time(108106), "1:48.106");
}

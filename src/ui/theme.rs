// Material 3 Expressive, for its own widgets and for egui's

use eframe::egui::{Color32, Context, CornerRadius, Stroke, Theme, Visuals};
use egui_material3::color::Variant;
use egui_material3::color::scheme::SpecVersion;
use egui_material3::tokens::MotionScheme;
use egui_material3::{ColorRole, ColorScheme, MaterialTheme};

// The moats of the playmat
const SEED: Color32 = Color32::from_rgb(44, 90, 160);
const STANDARD_CONTRAST: f64 = 0.0;

// On the playmat, that has every other hue: what the PAMI is going to do, and what it did
pub const PLAN: Color32 = Color32::from_rgb(255, 60, 170);
pub const TRAIL: Color32 = Color32::from_rgb(120, 40, 220);
// What a PAMI takes for an opposing PAMI
pub const OPPONENT: Color32 = Color32::from_rgb(0, 190, 255);

pub const GOOD: Color32 = Color32::from_rgb(10, 172, 35);
pub const WARNING: Color32 = Color32::from_rgb(251, 179, 21);
pub const BAD: Color32 = Color32::from_rgb(220, 60, 61);
pub const NEUTRAL: Color32 = Color32::from_rgb(140, 145, 155);

pub fn install(ctx: &Context) {
    egui_material3::fonts::install(ctx);
}

pub fn apply(ctx: &Context, is_dark: bool) {
    let colors = ColorScheme::from_seed_with_spec(
        SEED,
        Variant::TonalSpot,
        is_dark,
        STANDARD_CONTRAST,
        SpecVersion::Spec2025,
    );
    let motion = MotionScheme::Expressive;
    ctx.set_visuals_of(if is_dark { Theme::Dark } else { Theme::Light }, visuals(&colors, is_dark));
    ctx.set_theme(if is_dark { Theme::Dark } else { Theme::Light });
    MaterialTheme::set(ctx, MaterialTheme { colors, is_dark, motion, ..Default::default() });
}

fn visuals(colors: &ColorScheme, is_dark: bool) -> Visuals {
    let color = |role| colors.get(role);
    let mut visuals = if is_dark { Visuals::dark() } else { Visuals::light() };
    visuals.override_text_color = Some(color(ColorRole::OnSurface));
    visuals.panel_fill = color(ColorRole::Surface);
    visuals.window_fill = color(ColorRole::SurfaceContainerHigh);
    visuals.extreme_bg_color = color(ColorRole::SurfaceContainerLowest);
    visuals.faint_bg_color = color(ColorRole::SurfaceContainer);
    visuals.weak_text_color = Some(color(ColorRole::OnSurfaceVariant));
    visuals.selection.bg_fill = color(ColorRole::PrimaryContainer);
    visuals.selection.stroke = Stroke::new(1.0, color(ColorRole::OnPrimaryContainer));
    let widgets = &mut visuals.widgets;
    for (widget, fill, text) in [
        (&mut widgets.noninteractive, ColorRole::SurfaceContainer, ColorRole::OnSurfaceVariant),
        (&mut widgets.inactive, ColorRole::SurfaceContainerHighest, ColorRole::OnSurface),
        (&mut widgets.hovered, ColorRole::SecondaryContainer, ColorRole::OnSecondaryContainer),
        (&mut widgets.active, ColorRole::PrimaryContainer, ColorRole::OnPrimaryContainer),
    ] {
        widget.bg_fill = color(fill);
        widget.weak_bg_fill = color(fill);
        widget.fg_stroke.color = color(text);
        widget.corner_radius = CornerRadius::same(8);
        widget.expansion = 0.0;
    }
    visuals.widgets.noninteractive.bg_stroke.color = color(ColorRole::OutlineVariant);
    visuals
}

pub fn color(ctx: &Context, role: ColorRole) -> Color32 {
    MaterialTheme::of(ctx).color(role)
}

// Plot lines, in this order: told apart by colour-blind readers too
pub fn series(ctx: &Context) -> [Color32; 3] {
    if MaterialTheme::of(ctx).is_dark {
        [
            Color32::from_rgb(51, 140, 237),
            Color32::from_rgb(231, 102, 36),
            Color32::from_rgb(0, 168, 136),
        ]
    } else {
        [
            Color32::from_rgb(37, 125, 224),
            Color32::from_rgb(244, 114, 48),
            Color32::from_rgb(0, 184, 148),
        ]
    }
}

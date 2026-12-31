//! Visual language for the studio: a dark, data-first palette, typography and
//! perceptual waterfall colormaps.

use egui::{Color32, CornerRadius, FontFamily, FontId, Stroke, TextStyle, Visuals};

pub const BG: Color32 = Color32::from_rgb(0x0B, 0x0F, 0x14);
pub const PANEL: Color32 = Color32::from_rgb(0x10, 0x16, 0x1D);
pub const ELEVATED: Color32 = Color32::from_rgb(0x16, 0x1F, 0x2A);
pub const ELEVATED_HOVER: Color32 = Color32::from_rgb(0x1D, 0x29, 0x36);
pub const BORDER: Color32 = Color32::from_rgb(0x22, 0x30, 0x3D);
pub const TEXT: Color32 = Color32::from_rgb(0xE6, 0xED, 0xF3);
pub const MUTED: Color32 = Color32::from_rgb(0x8F, 0xA1, 0xB3);
pub const FAINT: Color32 = Color32::from_rgb(0x5B, 0x6B, 0x7C);
pub const ACCENT: Color32 = Color32::from_rgb(0x4C, 0xC9, 0xF0);
pub const ACCENT_DIM: Color32 = Color32::from_rgb(0x1F, 0x5F, 0x76);
pub const GREEN: Color32 = Color32::from_rgb(0x34, 0xD3, 0x99);
pub const AMBER: Color32 = Color32::from_rgb(0xFB, 0xBF, 0x24);
pub const RED: Color32 = Color32::from_rgb(0xF8, 0x71, 0x71);
pub const PURPLE: Color32 = Color32::from_rgb(0xC0, 0x84, 0xFC);
pub const BLUE: Color32 = Color32::from_rgb(0x60, 0xA5, 0xFA);

pub fn apply(ctx: &egui::Context) {
    let mut visuals = Visuals::dark();
    visuals.panel_fill = BG;
    visuals.window_fill = PANEL;
    visuals.extreme_bg_color = Color32::from_rgb(0x07, 0x0A, 0x0E);
    visuals.faint_bg_color = ELEVATED;
    visuals.code.bg_color = ELEVATED;
    visuals.override_text_color = Some(TEXT);
    visuals.hyperlink_color = ACCENT;
    visuals.selection.bg_fill = ACCENT_DIM;
    visuals.selection.stroke = Stroke::new(1.0, ACCENT);
    visuals.window_stroke = Stroke::new(1.0, BORDER);
    visuals.widgets.noninteractive.bg_fill = PANEL;
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0, BORDER);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0, MUTED);
    visuals.widgets.inactive.bg_fill = ELEVATED;
    visuals.widgets.inactive.weak_bg_fill = ELEVATED;
    visuals.widgets.inactive.bg_stroke = Stroke::new(1.0, BORDER);
    visuals.widgets.inactive.fg_stroke = Stroke::new(1.0, TEXT);
    visuals.widgets.hovered.bg_fill = ELEVATED_HOVER;
    visuals.widgets.hovered.weak_bg_fill = ELEVATED_HOVER;
    visuals.widgets.hovered.bg_stroke = Stroke::new(1.0, ACCENT_DIM);
    visuals.widgets.hovered.fg_stroke = Stroke::new(1.0, TEXT);
    visuals.widgets.active.bg_fill = ACCENT_DIM;
    visuals.widgets.active.weak_bg_fill = ACCENT_DIM;
    visuals.widgets.active.bg_stroke = Stroke::new(1.0, ACCENT);
    visuals.widgets.active.fg_stroke = Stroke::new(1.0, Color32::WHITE);
    visuals.widgets.open.bg_fill = ELEVATED_HOVER;
    visuals.widgets.open.bg_stroke = Stroke::new(1.0, BORDER);
    visuals.window_corner_radius = CornerRadius::same(10);
    visuals.menu_corner_radius = CornerRadius::same(8);
    ctx.set_visuals(visuals);

    ctx.all_styles_mut(|style| {
        style.spacing.item_spacing = egui::vec2(8.0, 6.0);
        style.spacing.button_padding = egui::vec2(10.0, 5.0);
        style.spacing.interact_size.y = 24.0;
        style.spacing.slider_width = 130.0;
        style.text_styles.insert(
            TextStyle::Heading,
            FontId::new(18.0, FontFamily::Proportional),
        );
        style.text_styles.insert(
            TextStyle::Body,
            FontId::new(13.5, FontFamily::Proportional),
        );
        style.text_styles.insert(
            TextStyle::Button,
            FontId::new(13.0, FontFamily::Proportional),
        );
        style.text_styles.insert(
            TextStyle::Small,
            FontId::new(11.5, FontFamily::Proportional),
        );
        style.text_styles.insert(
            TextStyle::Monospace,
            FontId::new(12.5, FontFamily::Monospace),
        );
    });
}

pub fn panel_frame() -> egui::Frame {
    egui::Frame::NONE
        .fill(PANEL)
        .inner_margin(egui::Margin::symmetric(12, 10))
}

pub fn card_frame() -> egui::Frame {
    egui::Frame::NONE
        .fill(ELEVATED)
        .stroke(Stroke::new(1.0, BORDER))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(egui::Margin::same(10))
}

pub fn mono(text: impl Into<String>, size: f32, color: Color32) -> egui::RichText {
    egui::RichText::new(text).font(FontId::new(size, FontFamily::Monospace)).color(color)
}

pub fn label(text: impl Into<String>) -> egui::RichText {
    egui::RichText::new(text).color(MUTED).size(11.5)
}

pub fn heading(text: impl Into<String>) -> egui::RichText {
    egui::RichText::new(text).color(TEXT).size(15.0).strong()
}

pub fn status_color(snr_db: f32) -> Color32 {
    if snr_db >= 15.0 {
        GREEN
    } else if snr_db >= 8.0 {
        AMBER
    } else if snr_db > -20.0 {
        RED
    } else {
        FAINT
    }
}

pub fn freq_label(hz: f64) -> String {
    format!("{:.6} MHz", hz / 1e6)
}

pub fn freq_short(hz: f64) -> String {
    if hz >= 1e6 {
        format!("{:.4}", hz / 1e6)
    } else if hz >= 1e3 {
        format!("{:.1}k", hz / 1e3)
    } else {
        format!("{hz:.0}")
    }
}

pub fn db_label(db: f32) -> String {
    format!("{db:.1} dB")
}

// ---------------------------------------------------------------------------
// Colour maps
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Colormap {
    Inferno,
    Viridis,
    Turbo,
    Ice,
    Grey,
}

impl Colormap {
    pub fn label(self) -> &'static str {
        match self {
            Self::Inferno => "Inferno",
            Self::Viridis => "Viridis",
            Self::Turbo => "Turbo",
            Self::Ice => "Ice",
            Self::Grey => "Grey",
        }
    }

    pub fn all() -> [Self; 5] {
        [Self::Inferno, Self::Viridis, Self::Turbo, Self::Ice, Self::Grey]
    }

    pub fn lut(self) -> &'static [[u8; 3]; 256] {
        use std::sync::OnceLock;
        static LUTS: [OnceLock<[[u8; 3]; 256]>; 5] = [
            OnceLock::new(),
            OnceLock::new(),
            OnceLock::new(),
            OnceLock::new(),
            OnceLock::new(),
        ];
        let idx = match self {
            Self::Inferno => 0,
            Self::Viridis => 1,
            Self::Turbo => 2,
            Self::Ice => 3,
            Self::Grey => 4,
        };
        LUTS[idx].get_or_init(|| build_lut(self))
    }

    pub fn sample(self, t: f32) -> Color32 {
        let lut = self.lut();
        let i = (t.clamp(0.0, 1.0) * 255.0) as usize;
        let [r, g, b] = lut[i];
        Color32::from_rgb(r, g, b)
    }
}

fn build_lut(kind: Colormap) -> [[u8; 3]; 256] {
    let stops: &[(f32, u8, u8, u8)] = match kind {
        Colormap::Inferno => &[
            (0.00, 0, 0, 4),
            (0.13, 31, 12, 72),
            (0.25, 85, 15, 109),
            (0.38, 136, 34, 106),
            (0.50, 186, 54, 85),
            (0.63, 227, 89, 51),
            (0.75, 249, 140, 10),
            (0.88, 249, 201, 50),
            (1.00, 252, 255, 164),
        ],
        Colormap::Viridis => &[
            (0.00, 68, 1, 84),
            (0.25, 59, 82, 139),
            (0.50, 33, 145, 140),
            (0.75, 94, 201, 98),
            (1.00, 253, 231, 37),
        ],
        Colormap::Turbo => &[
            (0.00, 48, 18, 59),
            (0.13, 70, 107, 227),
            (0.25, 39, 187, 235),
            (0.38, 37, 231, 155),
            (0.50, 116, 249, 66),
            (0.63, 217, 213, 38),
            (0.75, 251, 136, 33),
            (0.88, 213, 55, 10),
            (1.00, 122, 4, 3),
        ],
        Colormap::Ice => &[
            (0.00, 2, 6, 16),
            (0.30, 8, 32, 64),
            (0.55, 12, 92, 140),
            (0.75, 40, 180, 210),
            (0.90, 150, 235, 245),
            (1.00, 245, 255, 255),
        ],
        Colormap::Grey => &[(0.0, 4, 6, 8), (1.0, 255, 255, 255)],
    };
    let mut lut = [[0u8; 3]; 256];
    for (i, slot) in lut.iter_mut().enumerate() {
        let t = i as f32 / 255.0;
        let mut a = stops[0];
        let mut b = stops[stops.len() - 1];
        for pair in stops.windows(2) {
            if t >= pair[0].0 && t <= pair[1].0 {
                a = pair[0];
                b = pair[1];
                break;
            }
        }
        let span = (b.0 - a.0).max(1e-6);
        let u = ((t - a.0) / span).clamp(0.0, 1.0);
        // Smoothstep between stops keeps the ramps free of banding.
        let u = u * u * (3.0 - 2.0 * u);
        *slot = [
            (a.1 as f32 + (b.1 as f32 - a.1 as f32) * u) as u8,
            (a.2 as f32 + (b.2 as f32 - a.2 as f32) * u) as u8,
            (a.3 as f32 + (b.3 as f32 - a.3 as f32) * u) as u8,
        ];
    }
    lut
}

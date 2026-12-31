//! APRS map: Web Mercator projection, optional OpenStreetMap tiles, station
//! markers, tracks, the home QTH and the selected packet's path.
//!
//! Tiles are requested only for the visible area (see [`crate::tiles`]); with
//! tiles disabled the same Mercator grid is drawn on the dark background.

use egui::{
    Align2, Color32, CornerRadius, FontId, Pos2, Rect, Sense, Shape, Stroke, StrokeKind, Vec2,
};

use super::theme::*;
use crate::tiles::{
    TileCache, TileKey, lat_from_world_y, lon_from_world_x, nice_tile_zoom, world_x, world_y,
};

pub struct MapStation<'a> {
    pub call: &'a str,
    pub lat: f64,
    pub lon: f64,
    pub label: &'a str,
    /// Latest packet SNR for station markers, shown in the hover tooltip.
    pub snr_db: Option<f32>,
    pub color: Color32,
    pub selected: bool,
    pub track: &'a [(f64, f64)],
}

pub struct MapInteraction {
    pub clicked: Option<String>,
}

/// Manual pan/zoom for the map.  `manual == false` auto-fits home and every
/// positioned station; a drag or scroll switches to the saved centre/zoom,
/// and a double-click returns to auto-fit.  `center` and `base` are
/// normalised Web Mercator `(x, y)` coordinates in `0..1`.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct MapView {
    pub manual: bool,
    pub center: Option<(f64, f64)>,
    pub zoom: f64,
    /// Half extents captured when manual view started, so new stations do
    /// not rescale a view the user has set.
    pub base: Option<(f64, f64)>,
}

impl Default for MapView {
    fn default() -> Self {
        Self {
            manual: false,
            center: None,
            zoom: 1.0,
            base: None,
        }
    }
}

impl MapView {
    /// Switch to manual view centred on a latitude/longitude at `zoom`.
    pub fn center_on(&mut self, lat: f64, lon: f64, zoom: f64) {
        self.manual = true;
        self.center = Some((world_x(lon), world_y(lat)));
        self.zoom = zoom.clamp(0.25, 64.0);
    }

    /// Multiply the manual zoom by `factor` (clamped to the map range).
    pub fn zoom_by(&mut self, factor: f64) {
        self.manual = true;
        self.zoom = (self.zoom * factor).clamp(0.25, 64.0);
    }
}

/// Pan the normalised Web Mercator centre by a pointer delta in pixels.
/// The scale is the map's own pixels-per-world-unit, so the map follows the
/// pointer 1:1.  Dragging right/down pulls the map right/down, moving the
/// centre left/up.
pub fn drag_pan_center(
    center: (f64, f64),
    delta: Vec2,
    size: Vec2,
    half: (f64, f64),
) -> (f64, f64) {
    if size.x <= 0.0 || size.y <= 0.0 || half.0 <= 0.0 || half.1 <= 0.0 {
        return center;
    }
    let cx = center.0 - f64::from(delta.x) / (f64::from(size.x) / (2.0 * half.0));
    let cy = center.1 - f64::from(delta.y) / (f64::from(size.y) / (2.0 * half.1));
    (cx.clamp(0.0, 1.0), cy.clamp(0.0, 1.0))
}

#[allow(clippy::too_many_arguments)]
pub fn show(
    ui: &mut egui::Ui,
    size: Vec2,
    home: (f64, f64),
    stations: &[MapStation<'_>],
    path: &[(f64, f64)],
    show_labels: bool,
    view: &mut MapView,
    tiles: &mut TileCache,
) -> MapInteraction {
    let mut out = MapInteraction { clicked: None };
    let (rect, response) = ui.allocate_exact_size(size, Sense::click_and_drag());
    let painter = ui.painter_at(rect);
    painter.rect_filled(
        rect,
        CornerRadius::same(8),
        Color32::from_rgb(0x08, 0x0D, 0x12),
    );
    painter.rect_stroke(
        rect,
        CornerRadius::same(8),
        Stroke::new(1.0, BORDER),
        StrokeKind::Inside,
    );

    // Bounds in Web Mercator, including home and every positioned station.
    let mut min_x = world_x(home.1);
    let mut max_x = min_x;
    let mut min_y = world_y(home.0);
    let mut max_y = min_y;
    let mut any = false;
    for s in stations {
        if !(-90.0..=90.0).contains(&s.lat) || !(-180.0..=180.0).contains(&s.lon) {
            continue;
        }
        any = true;
        let x = world_x(s.lon);
        let y = world_y(s.lat);
        min_x = min_x.min(x);
        max_x = max_x.max(x);
        min_y = min_y.min(y);
        max_y = max_y.max(y);
    }
    if !any {
        painter.text(
            rect.center(),
            Align2::CENTER_CENTER,
            "No APRS positions yet",
            FontId::proportional(12.0),
            FAINT,
        );
        return out;
    }
    let margin = 0.15;
    let span_x = ((max_x - min_x).max(0.0015)) * (1.0 + margin * 2.0);
    let span_y = ((max_y - min_y).max(0.0015)) * (1.0 + margin * 2.0);
    let mid_x = (min_x + max_x) / 2.0;
    let mid_y = (min_y + max_y) / 2.0;
    let fit_scale = (f64::from(rect.width()) / span_x).min(f64::from(rect.height()) / span_y);
    let fit_half_x = f64::from(rect.width()) / fit_scale / 2.0;
    let fit_half_y = f64::from(rect.height()) / fit_scale / 2.0;

    // Manual pan/zoom: the fit extents divided by the zoom factor.
    let mut zoom = view.zoom.clamp(0.25, 64.0);
    let (mut center_x, mut center_y) = if view.manual {
        view.center.unwrap_or((mid_x, mid_y))
    } else {
        (mid_x, mid_y)
    };
    if !view.manual {
        zoom = 1.0;
        view.base = None;
    } else if view.base.is_none() {
        view.base = Some((fit_half_x, fit_half_y));
    }
    let (base_x, base_y) = view.base.unwrap_or((fit_half_x, fit_half_y));

    // Drag pans, scroll zooms around the pointer, double-click refits.
    if response.double_clicked() {
        view.manual = false;
        view.center = None;
        view.zoom = 1.0;
        view.base = None;
        zoom = 1.0;
        center_x = mid_x;
        center_y = mid_y;
    } else {
        let half_x_now = base_x / zoom;
        let half_y_now = base_y / zoom;
        if response.dragged_by(egui::PointerButton::Primary) {
            // Press, hold and drag anywhere on the map to pan it.  The map
            // follows the pointer 1:1: the pixel delta is divided by the
            // current pixels-per-Mercator-unit scale.
            let delta = response.drag_delta();
            if delta != Vec2::ZERO {
                let (nx, ny) = drag_pan_center(
                    (center_x, center_y),
                    delta,
                    rect.size(),
                    (half_x_now, half_y_now),
                );
                center_x = nx;
                center_y = ny;
                view.manual = true;
                if view.base.is_none() {
                    view.base = Some((fit_half_x, fit_half_y));
                }
            }
        }
        let scroll = ui.input(|input| input.smooth_scroll_delta.y) as f64;
        if response.hovered() && scroll.abs() > 0.0 {
            let new_zoom = (zoom * (scroll * 0.0015).exp()).clamp(0.25, 64.0);
            if let Some(pointer) = response.hover_pos() {
                let fx = f64::from((pointer.x - rect.center().x) / rect.width());
                let fy = f64::from((pointer.y - rect.center().y) / rect.height());
                let anchor_x = center_x + fx * 2.0 * half_x_now;
                let anchor_y = center_y + fy * 2.0 * half_y_now;
                let new_half_x = base_x / new_zoom;
                let new_half_y = base_y / new_zoom;
                center_x = (anchor_x - fx * 2.0 * new_half_x).clamp(0.0, 1.0);
                center_y = (anchor_y - fy * 2.0 * new_half_y).clamp(0.0, 1.0);
            }
            zoom = new_zoom;
            view.manual = true;
            if view.base.is_none() {
                view.base = Some((fit_half_x, fit_half_y));
            }
        }
    }
    view.center = Some((center_x, center_y));
    view.zoom = zoom;

    let half_x = base_x / zoom;
    let half_y = base_y / zoom;
    let x0 = center_x - half_x;
    let y0 = center_y - half_y;
    let to_screen = |wx: f64, wy: f64| -> Pos2 {
        Pos2::new(
            rect.left() + ((wx - x0) / (2.0 * half_x)) as f32 * rect.width(),
            rect.top() + ((wy - y0) / (2.0 * half_y)) as f32 * rect.height(),
        )
    };
    let project = |lat: f64, lon: f64| to_screen(world_x(lon), world_y(lat));

    if response.dragged() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
    } else if response.hovered() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
    }

    // Tiles, under the grid and markers.  Only the visible tiles are asked
    // for; the worker thread fetches and caches them.
    let tiles_enabled = tiles.enabled();
    if tiles_enabled {
        let px_per_world = f64::from(rect.width()) / (2.0 * half_x);
        let z = nice_tile_zoom(px_per_world);
        let n = 2f64.powi(i32::from(z));
        let tx0 = ((x0 * n).floor() as i64).max(0);
        let tx1 = (((x0 + 2.0 * half_x) * n).ceil() as i64).min(n as i64);
        let ty0 = ((y0 * n).floor() as i64).max(0);
        let ty1 = (((y0 + 2.0 * half_y) * n).ceil() as i64).min(n as i64);
        let count = (tx1 - tx0).max(0).saturating_mul((ty1 - ty0).max(0));
        if count <= 64 {
            let mut drawn = 0usize;
            for ty in ty0..ty1 {
                for tx in tx0..tx1 {
                    let tile = TileKey {
                        z,
                        x: tx as u32,
                        y: ty as u32,
                    };
                    let min = to_screen(tx as f64 / n, ty as f64 / n);
                    let max = to_screen((tx + 1) as f64 / n, (ty + 1) as f64 / n);
                    let tile_rect = Rect::from_min_max(min, max);
                    if let Some(texture) = tiles.texture(ui.ctx(), tile) {
                        painter.image(
                            texture,
                            tile_rect,
                            Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)),
                            Color32::WHITE,
                        );
                        drawn += 1;
                    }
                }
            }
            if drawn > 0 {
                // Keep the dark theme readable over light map tiles.
                painter.rect_filled(
                    rect,
                    CornerRadius::same(8),
                    Color32::from_rgba_unmultiplied(0, 0, 0, 90),
                );
            }
        }
    }

    // Grid.
    let top_lat = lat_from_world_y(y0);
    let bottom_lat = lat_from_world_y(y0 + 2.0 * half_y);
    let lat_span = (top_lat - bottom_lat).abs().max(0.001);
    let lat_step = nice_step(lat_span / 5.0);
    let mut lat = (bottom_lat / lat_step).ceil() * lat_step;
    while lat <= top_lat {
        let y = to_screen(0.5, world_y(lat)).y;
        painter.line_segment(
            [Pos2::new(rect.left(), y), Pos2::new(rect.right(), y)],
            Stroke::new(1.0, Color32::from_rgba_unmultiplied(0x22, 0x30, 0x3D, 120)),
        );
        painter.text(
            Pos2::new(rect.left() + 4.0, y - 2.0),
            Align2::LEFT_BOTTOM,
            format!("{lat:.3}"),
            FontId::monospace(8.5),
            FAINT,
        );
        lat += lat_step;
    }
    let left_lon = lon_from_world_x(x0);
    let right_lon = lon_from_world_x(x0 + 2.0 * half_x);
    let lon_span = (right_lon - left_lon).abs().max(0.001);
    let lon_step = nice_step(lon_span / 5.0);
    let mut lon = (left_lon / lon_step).ceil() * lon_step;
    while lon <= right_lon {
        let x = to_screen(world_x(lon), 0.5).x;
        painter.line_segment(
            [Pos2::new(x, rect.top()), Pos2::new(x, rect.bottom())],
            Stroke::new(1.0, Color32::from_rgba_unmultiplied(0x22, 0x30, 0x3D, 120)),
        );
        painter.text(
            Pos2::new(x + 2.0, rect.top() + 12.0),
            Align2::LEFT_TOP,
            format!("{lon:.3}"),
            FontId::monospace(8.5),
            FAINT,
        );
        lon += lon_step;
    }

    // Home marker.
    let home_pos = project(home.0, home.1);
    painter.line_segment(
        [
            home_pos + Vec2::new(-6.0, 0.0),
            home_pos + Vec2::new(6.0, 0.0),
        ],
        Stroke::new(1.5, AMBER),
    );
    painter.line_segment(
        [
            home_pos + Vec2::new(0.0, -6.0),
            home_pos + Vec2::new(0.0, 6.0),
        ],
        Stroke::new(1.5, AMBER),
    );

    // Selected packet's known-digipeater path.
    let mut legend_y = rect.bottom() - 20.0;
    if path.len() > 1 {
        let pts: Vec<Pos2> = path.iter().map(|&(la, lo)| project(la, lo)).collect();
        painter.add(Shape::line(
            pts.clone(),
            Stroke::new(1.8, Color32::from_rgb(0x2D, 0xD4, 0xBF)),
        ));
        for (i, p) in pts.iter().enumerate() {
            painter.circle_filled(*p, 3.0, Color32::from_rgb(0x2D, 0xD4, 0xBF));
            painter.text(
                *p + Vec2::new(5.0, 8.0),
                Align2::LEFT_TOP,
                format!("{}", i + 1),
                FontId::monospace(8.0),
                Color32::from_rgb(0x2D, 0xD4, 0xBF),
            );
        }
        painter.text(
            Pos2::new(rect.left() + 6.0, legend_y),
            Align2::LEFT_BOTTOM,
            "selected packet path",
            FontId::monospace(8.5),
            Color32::from_rgb(0x2D, 0xD4, 0xBF),
        );
        legend_y -= 12.0;
    }

    // Final RF hop from the last known node to our QTH (the "+" marker).
    if let Some(&(lat, lon)) = path.last() {
        let home_set = home.0 != 0.0 || home.1 != 0.0;
        let from = project(lat, lon);
        if home_set && from.distance(home_pos) > 2.0 {
            painter.extend(Shape::dashed_line(
                &[from, home_pos],
                Stroke::new(1.5, AMBER),
                5.0,
                4.0,
            ));
            painter.text(
                Pos2::new(rect.left() + 6.0, legend_y),
                Align2::LEFT_BOTTOM,
                "final hop to us",
                FontId::monospace(8.5),
                AMBER,
            );
        }
    }

    // Tracks sit below every marker.
    for s in stations {
        if !(-90.0..=90.0).contains(&s.lat) || s.track.len() <= 1 {
            continue;
        }
        let pts: Vec<Pos2> = s.track.iter().map(|&(la, lo)| project(la, lo)).collect();
        painter.add(Shape::line(
            pts,
            Stroke::new(
                1.0,
                Color32::from_rgba_unmultiplied(s.color.r(), s.color.g(), s.color.b(), 90),
            ),
        ));
    }

    // Markers: unselected first, then the selected marker so its ring and
    // dot stay visible when nodes overlap.
    let mut hovered: Option<(String, Pos2)> = None;
    for selected_pass in [false, true] {
        for s in stations {
            if s.selected != selected_pass || !(-90.0..=90.0).contains(&s.lat) {
                continue;
            }
            let pos = project(s.lat, s.lon);
            if !rect.expand(20.0).contains(pos) {
                continue;
            }
            if s.selected {
                painter.circle_stroke(pos, 9.0, Stroke::new(1.5, ACCENT));
            }
            painter.circle_filled(pos, 3.5, s.color);
            if let Some(pointer) = response.hover_pos() {
                if pointer.distance(pos) < 12.0 {
                    let text = match s.snr_db {
                        Some(snr) => format!("{}  {}  · SNR {snr:.0} dB", s.call, s.label),
                        None => format!("{}  {}", s.call, s.label),
                    };
                    hovered = Some((text, pos));
                }
            }
        }
    }

    // Labels sit above every marker.  Non-selected labels come first and the
    // selected label is painted last, so another node's circle cannot cover
    // it.
    for selected_pass in [false, true] {
        for s in stations {
            if s.selected != selected_pass
                || !(show_labels || s.selected)
                || !(-90.0..=90.0).contains(&s.lat)
            {
                continue;
            }
            let pos = project(s.lat, s.lon);
            if !rect.expand(20.0).contains(pos) {
                continue;
            }
            draw_station_label(
                &painter,
                pos + Vec2::new(7.0, -7.0),
                s.call,
                s.selected,
                tiles_enabled,
            );
        }
    }

    if let Some((text, pos)) = hovered {
        // Wrap to the map width; a long station summary must not be clipped by
        // the panel edge.
        let wrap = (rect.width() - 28.0).max(120.0);
        let galley = painter.layout(text, FontId::monospace(10.0), TEXT, wrap);
        let size = galley.size() + Vec2::new(10.0, 6.0);
        let mut origin = pos + Vec2::new(12.0, -size.y - 8.0);
        origin.x = origin
            .x
            .min(rect.right() - size.x - 2.0)
            .max(rect.left() + 2.0);
        origin.y = origin
            .y
            .min(rect.bottom() - size.y - 2.0)
            .max(rect.top() + 2.0);
        let box_rect = Rect::from_min_size(origin, size);
        painter.rect_filled(
            box_rect,
            CornerRadius::same(4),
            Color32::from_rgba_unmultiplied(0x10, 0x16, 0x1D, 240),
        );
        painter.rect_stroke(
            box_rect,
            CornerRadius::same(4),
            Stroke::new(1.0, BORDER),
            StrokeKind::Inside,
        );
        painter.galley(origin + Vec2::new(5.0, 3.0), galley, TEXT);
    }

    if response.clicked() {
        if let Some(pointer) = response.interact_pointer_pos() {
            let mut best: Option<(&str, f32)> = None;
            for s in stations {
                let pos = project(s.lat, s.lon);
                let d = pointer.distance(pos);
                if d < 14.0 && best.is_none_or(|(_, bd)| d < bd) {
                    best = Some((s.call, d));
                }
            }
            if let Some((call, _)) = best {
                out.clicked = Some(call.to_owned());
            }
        }
    }

    // Scale bar (approximate, at the centre latitude).
    let center_lat = lat_from_world_y(center_y);
    let km_per_world_x = 40_075.0 * center_lat.to_radians().cos().abs().max(0.05);
    let km_per_px = (2.0 * half_x) * km_per_world_x / f64::from(rect.width()).max(1.0);
    let bar_km = nice_step(km_per_px * 120.0);
    let bar_px = (bar_km / km_per_px) as f32;
    let bar_y = rect.bottom() - 8.0;
    painter.line_segment(
        [
            Pos2::new(rect.left() + 6.0, bar_y),
            Pos2::new(rect.left() + 6.0 + bar_px, bar_y),
        ],
        Stroke::new(2.0, MUTED),
    );
    painter.text(
        Pos2::new(rect.left() + 6.0, bar_y - 2.0),
        Align2::LEFT_BOTTOM,
        format!("{bar_km:.0} km"),
        FontId::monospace(8.5),
        MUTED,
    );

    // Hint at the top right, attribution at the bottom right (only shown
    // while tiles are in use, as OSM requires).
    painter.text(
        Pos2::new(rect.right() - 6.0, rect.top() + 6.0),
        Align2::RIGHT_TOP,
        "drag · scroll · dbl-click to fit",
        FontId::monospace(8.0),
        FAINT,
    );
    if tiles.enabled() {
        painter.text(
            Pos2::new(rect.right() - 6.0, rect.bottom() - 6.0),
            Align2::RIGHT_BOTTOM,
            "© OpenStreetMap contributors",
            FontId::monospace(8.0),
            FAINT,
        );
    }

    out
}

/// Station labels use the bright text colour over map tiles (where muted grey
/// disappears against map detail) and keep the gentler muted tone on the plain
/// dark background.
fn station_label_color(selected: bool, tiles_enabled: bool) -> Color32 {
    if selected || tiles_enabled {
        TEXT
    } else {
        MUTED
    }
}

/// Draw a station callsign label anchored at its bottom-left corner.  Over
/// tiles the label is backed by a dark translucent chip so it remains legible
/// on both light and dark map imagery.
fn draw_station_label(
    painter: &egui::Painter,
    anchor: Pos2,
    call: &str,
    selected: bool,
    tiles_enabled: bool,
) {
    let color = station_label_color(selected, tiles_enabled);
    let font = FontId::monospace(9.5);
    if tiles_enabled {
        let galley = painter.layout_no_wrap(call.to_owned(), font, color);
        // Match Align2::LEFT_BOTTOM: `anchor` is the bottom-left of the text.
        let text_pos = anchor - Vec2::new(0.0, galley.size().y);
        let padding = Vec2::new(3.0, 1.5);
        let chip = Rect::from_min_size(text_pos - padding, galley.size() + padding * 2.0);
        painter.rect_filled(
            chip,
            CornerRadius::same(3),
            Color32::from_rgba_unmultiplied(0x08, 0x0D, 0x12, 220),
        );
        painter.galley(text_pos, galley, color);
    } else {
        painter.text(anchor, Align2::LEFT_BOTTOM, call, font, color);
    }
}

fn nice_step(target: f64) -> f64 {
    let target = target.max(1e-6);
    let exp = target.log10().floor();
    let base = 10f64.powf(exp);
    let mantissa = target / base;
    let nice = if mantissa <= 1.5 {
        1.0
    } else if mantissa <= 3.5 {
        2.0
    } else if mantissa <= 7.5 {
        5.0
    } else {
        10.0
    };
    nice * base
}

#[cfg(test)]
mod tests {
    use super::*;

    fn station(call: &'static str, lat: f64, lon: f64) -> MapStation<'static> {
        MapStation {
            call,
            lat,
            lon,
            label: "test station",
            snr_db: None,
            color: Color32::LIGHT_BLUE,
            selected: false,
            track: &[],
        }
    }

    #[test]
    fn selected_label_is_drawn_after_every_marker() {
        let ctx = egui::Context::default();
        let mut view = MapView::default();
        let mut tiles = TileCache::in_dir(std::env::temp_dir().join("sdrstudio-test-tiles"));
        tiles.set_enabled(false);
        let mut selected = station("SELECTED", 51.5, -0.12);
        selected.selected = true;
        // The selected station is first while the other nodes overlap it.
        let stations = [
            selected,
            station("G4ABC", 51.5, -0.12),
            station("M0XYZ", 51.5005, -0.1195),
        ];
        let mut output = ctx.run_ui(Default::default(), |ui| {
            egui::CentralPanel::default().show(ui, |ui| {
                show(
                    ui,
                    Vec2::new(640.0, 400.0),
                    (51.5, -0.12),
                    &stations,
                    &[],
                    true,
                    &mut view,
                    &mut tiles,
                );
            });
        });
        output.textures_delta.clear();

        let mut last_circle = None;
        let mut selected_label = None;
        let mut other_label = None;
        for (i, clipped) in output.shapes.iter().enumerate() {
            match &clipped.shape {
                Shape::Circle(_) => last_circle = Some(i),
                Shape::Text(text) if text.galley.text() == "SELECTED" => selected_label = Some(i),
                Shape::Text(text) if text.galley.text() == "G4ABC" => other_label = Some(i),
                _ => {}
            }
        }
        let selected_label = selected_label.expect("selected label drawn");
        assert!(
            last_circle.is_none_or(|i| i < selected_label),
            "selected label must paint after every node circle"
        );
        assert!(
            other_label.is_some_and(|i| i < selected_label),
            "selected label must paint after other labels too"
        );
    }

    #[test]
    fn labels_over_tiles_use_bright_text_and_dark_chip() {
        assert_eq!(station_label_color(false, false), MUTED);
        assert_eq!(station_label_color(true, false), TEXT);
        assert_eq!(station_label_color(false, true), TEXT);

        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(Default::default(), |ui| {
            egui::CentralPanel::default().show(ui, |ui| {
                draw_station_label(ui.painter(), Pos2::new(100.0, 100.0), "G4ABC", false, true);
            });
        });
        output.textures_delta.clear();
        let label_idx = output
            .shapes
            .iter()
            .position(|clipped| {
                matches!(&clipped.shape, Shape::Text(text) if text.galley.text() == "G4ABC")
            })
            .expect("label drawn");
        let Shape::Text(text) = &output.shapes[label_idx].shape else {
            unreachable!();
        };
        assert_eq!(text.fallback_color, TEXT);
        assert!(label_idx > 0, "tile label needs a backing chip");
        assert!(
            matches!(
                &output.shapes[label_idx - 1].shape,
                Shape::Rect(rect)
                    if rect.fill == Color32::from_rgba_unmultiplied(0x08, 0x0D, 0x12, 220)
            ),
            "tile label should sit on a dark chip"
        );
    }

    #[test]
    fn map_renders_auto_and_manual_views_without_tiles() {
        let ctx = egui::Context::default();
        let mut view = MapView::default();
        let mut tiles = TileCache::in_dir(std::env::temp_dir().join("sdrstudio-test-tiles"));
        tiles.set_enabled(false);
        let stations = [station("G4ABC", 51.5, -0.12), station("M0XYZ", 52.0, 0.5)];
        let path = [(51.5, -0.12), (52.0, 0.5)];
        // Two frames: the first creates textures/layout, the second exercises
        // the steady state.
        for _ in 0..2 {
            let mut output = ctx.run_ui(Default::default(), |ui| {
                egui::CentralPanel::default().show(ui, |ui| {
                    let response = show(
                        ui,
                        Vec2::new(640.0, 400.0),
                        (51.5, -0.12),
                        &stations,
                        &path,
                        true,
                        &mut view,
                        &mut tiles,
                    );
                    assert!(response.clicked.is_none());
                });
            });
            output.textures_delta.clear();
        }
        assert!(!view.manual);

        view.manual = true;
        view.center = Some((0.35, 0.35));
        view.zoom = 4.0;
        let mut output = ctx.run_ui(Default::default(), |ui| {
            egui::CentralPanel::default().show(ui, |ui| {
                show(
                    ui,
                    Vec2::new(640.0, 400.0),
                    (51.5, -0.12),
                    &stations,
                    &path,
                    true,
                    &mut view,
                    &mut tiles,
                );
            });
        });
        output.textures_delta.clear();
        assert!(view.manual);
        assert!((view.zoom - 4.0).abs() < 1e-9);

        view.center_on(51.5, -0.12, 4.0);
        assert!(view.manual);
        assert_eq!(view.center, Some((world_x(-0.12), world_y(51.5))));
        assert!((view.zoom - 4.0).abs() < 1e-9);
        view.center_on(0.0, 0.0, 999.0);
        assert!((view.zoom - 64.0).abs() < 1e-9);
        view.zoom_by(0.5);
        assert!((view.zoom - 32.0).abs() < 1e-9);
        view.zoom_by(0.0001);
        assert!((view.zoom - 0.25).abs() < 1e-9);

        // Labels off still renders markers and hit-testing.
        let mut output = ctx.run_ui(Default::default(), |ui| {
            egui::CentralPanel::default().show(ui, |ui| {
                let response = show(
                    ui,
                    Vec2::new(640.0, 400.0),
                    (51.5, -0.12),
                    &stations,
                    &path,
                    false,
                    &mut view,
                    &mut tiles,
                );
                assert!(response.clicked.is_none());
            });
        });
        output.textures_delta.clear();
    }
}

#[cfg(test)]
mod drag_tests {
    use super::*;

    #[test]
    fn drag_follows_pointer_one_to_one() {
        // A map 400x300 px showing 2*half = 0.2 world units wide.
        let size = Vec2::new(400.0, 300.0);
        let half = (0.1, 0.075);
        // Moving the pointer right by half the map width moves the visible
        // area by half the visible width: 1:1 tracking.
        let (cx, cy) = drag_pan_center((0.5, 0.5), Vec2::new(200.0, 0.0), size, half);
        assert!((cx - 0.4).abs() < 1e-9, "cx={cx}");
        assert!((cy - 0.5).abs() < 1e-9);
        // Moving down by half the height moves the centre up by half_y.
        let (cx, cy) = drag_pan_center((0.5, 0.5), Vec2::new(0.0, 150.0), size, half);
        assert!((cx - 0.5).abs() < 1e-9);
        assert!((cy - 0.425).abs() < 1e-9, "cy={cy}");
        // The centre stays inside the Mercator world.
        let (cx, cy) = drag_pan_center((0.01, 0.99), Vec2::new(100_000.0, -100_000.0), size, half);
        assert_eq!((cx, cy), (0.0, 1.0));
    }
}

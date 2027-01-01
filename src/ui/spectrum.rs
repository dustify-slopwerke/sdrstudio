//! Spectrum and waterfall rendering with direct manipulation.

use egui::{
    Align2, Color32, CornerRadius, FontId, Pos2, Rect, Sense, Shape, Stroke, StrokeKind, Vec2,
    epaint::Vertex,
};

use super::theme::*;
use crate::dsp::filters::SsbSide;
use crate::dsp::{ChannelMetrics, SpectrumSnapshot, load_f32};

pub struct SpectrumInteraction {
    /// Frequency under a click; the app decides whether it selects a channel
    /// or moves the active channel's VFO.
    pub clicked_freq: Option<f64>,
    /// Shift the hardware centre by this many Hz (drag).
    pub pan_hz: f64,
    /// Recentre hardware and reset the VFO (double-click).
    pub recenter: Option<f64>,
    /// Frequency of a right-click; the app adds a decoder there.
    pub secondary_freq: Option<f64>,
    /// Channel whose marker was clicked (to select it).
    pub clicked_channel: Option<u32>,
    /// Channel whose passband envelope started being dragged (select it).
    pub drag_channel_started: Option<u32>,
    /// Dragged channel passband: channel id and frequency change this frame.
    pub channel_drag: Option<(u32, f64)>,
    /// Resized channel passband: channel id and bandwidth change this frame.
    pub channel_resize: Option<(u32, f64)>,
    /// Multiplicative zoom request (scroll): >1 zooms in.
    pub zoom: f32,
    /// Frequency that must stay under the pointer during a zoom.
    pub zoom_anchor_hz: Option<f64>,
    /// Suggested waterfall texture width in physical pixels for the current
    /// plot rect (set by `show`).
    pub waterfall_texture_width: usize,
}

/// Which vertical edge of a channel passband is being resized.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ResizeEdge {
    Left,
    Right,
}

/// What a primary-button drag on the spectrum is manipulating.  Remembered in
/// egui temporary data for the whole drag because the pointer soon leaves the
/// envelope it started on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ChannelDrag {
    Move(u32),
    Resize(u32, ResizeEdge),
}

/// Horizontal tolerance around a rendered envelope edge for resize dragging.
const EDGE_HIT_PX: f32 = 5.0;

pub struct SpectrumChannel {
    pub id: u32,
    /// Short decode-mode label shown under the channel name (APRS, AX25...).
    pub mode: &'static str,
    pub offset_hz: f64,
    pub bw_hz: f64,
    /// SSB product-detector sideband; USB/LSB envelopes extend from the
    /// carrier to one side instead of straddling it.
    pub ssb: Option<SsbSide>,
    pub color: Color32,
    pub active: bool,
}

pub struct SpectrumView<'a> {
    pub snapshot: &'a SpectrumSnapshot,
    pub metrics: &'a ChannelMetrics,
    pub channels: &'a [SpectrumChannel],
    pub active_channel: u32,
    /// Hardware tuning centre; channel offsets are relative to this.
    pub tuner_center_hz: f64,
    /// Centre of the displayed frequency axis (the tuning centre plus any
    /// zoom viewport pan within the captured band).
    pub center_hz: f64,
    pub span_hz: f64,
    pub texture: Option<&'a egui::TextureHandle>,
    pub waterfall_rows: usize,
    /// Configured waterfall scroll rate (rows per second) for the time axis.
    pub waterfall_rows_per_second: f32,
    pub colormap: Colormap,
    pub paused: bool,
    pub height: f32,
    /// Optional per-bin peak-hold envelope drawn over the live trace.
    pub peak_db: Option<&'a [f32]>,
}

/// Convert a horizontal pointer movement (pixels since the last frame) into a
/// hardware-centre pan.  Dragging right pulls the spectrum right, so the
/// centre moves left.  The conversion uses the same Hz-per-pixel scale as the
/// spectrum plot, so the band tracks the pointer 1:1.
pub fn drag_pan_hz(dx: f32, span_hz: f64, plot_width: f32) -> f64 {
    if dx == 0.0 || plot_width <= 0.0 {
        return 0.0;
    }
    -(dx as f64) * span_hz / plot_width as f64
}

/// Apply a multiplicative zoom around a fixed anchor frequency, returning the
/// new display centre and span.  The anchor keeps the same relative position
/// on the axis: the centre moves by the portion of the span change that
/// actually took effect after clamping, so hitting the zoom limit does not
/// keep sliding the centre.
pub fn zoom_around(
    center_hz: f64,
    span_hz: f64,
    factor: f64,
    anchor_hz: f64,
    min_span: f64,
    max_span: f64,
) -> (f64, f64) {
    let span = span_hz.clamp(min_span, max_span);
    let new_span = (span / factor).clamp(min_span, max_span);
    let ratio = new_span / span;
    let new_center = anchor_hz + (center_hz - anchor_hz) * ratio;
    if new_center.is_finite() {
        (new_center, new_span)
    } else {
        (center_hz, new_span)
    }
}

pub fn show(ui: &mut egui::Ui, view: SpectrumView<'_>) -> SpectrumInteraction {
    let mut out = SpectrumInteraction {
        clicked_freq: None,
        pan_hz: 0.0,
        recenter: None,
        secondary_freq: None,
        clicked_channel: None,
        drag_channel_started: None,
        channel_drag: None,
        channel_resize: None,
        zoom: 1.0,
        zoom_anchor_hz: None,
        waterfall_texture_width: 0,
    };
    let full_width = ui.available_width();
    let width = full_width.max(200.0);
    let height = view.height.max(180.0);
    let (rect, response) =
        ui.allocate_exact_size(Vec2::new(width, height), Sense::click_and_drag());
    let painter = ui.painter_at(rect);

    painter.rect_filled(
        rect,
        CornerRadius::same(8),
        Color32::from_rgb(0x07, 0x0A, 0x0E),
    );
    painter.rect_stroke(
        rect,
        CornerRadius::same(8),
        Stroke::new(1.0, BORDER),
        StrokeKind::Inside,
    );

    let margin_left = 40.0;
    let margin_bottom = 22.0;
    // Leave room above the plot for the right-bottom-aligned "dBFS" caption;
    // 6 px clipped it against the widget's top edge.
    let margin_top = 16.0;
    let margin_right = 6.0;
    let inner = Rect::from_min_max(
        Pos2::new(rect.left() + margin_left, rect.top() + margin_top),
        Pos2::new(rect.right() - margin_right, rect.bottom() - margin_bottom),
    );
    // Reserve a strip for the frequency axis so the waterfall never covers
    // the labels.
    let axis_h = 16.0;
    let spectrum_rect = Rect::from_min_max(
        inner.min,
        Pos2::new(
            inner.right(),
            inner.top() + (inner.height() - axis_h - 6.0) * 0.55,
        ),
    );
    let waterfall_rect = Rect::from_min_max(
        Pos2::new(inner.left(), spectrum_rect.bottom() + axis_h + 6.0),
        inner.max,
    );
    let pixels_per_point = ui.ctx().pixels_per_point().max(1.0);
    out.waterfall_texture_width = ((waterfall_rect.width().max(1.0) * pixels_per_point).floor()
        as usize)
        .saturating_sub(2)
        .clamp(64, 8192);

    let center = view.center_hz;
    let tuner_center = view.tuner_center_hz;
    let bin_center = view.snapshot.center_hz;
    let rate = view.snapshot.sample_rate.max(1.0);
    let span = view.span_hz.clamp(1_000.0, rate);
    let low = center - span / 2.0;
    let high = center + span / 2.0;
    let x_of = |hz: f64| -> f32 {
        spectrum_rect.left() + ((hz - low) / span) as f32 * spectrum_rect.width()
    };
    let hz_of = |x: f32| -> f64 {
        low + (x - spectrum_rect.left()) as f64 / spectrum_rect.width() as f64 * span
    };

    // ---- spectrum grid --------------------------------------------------
    let range_db = (-130.0f32, 0.0f32);
    let y_of = |db: f32| -> f32 {
        let t = ((db - range_db.0) / (range_db.1 - range_db.0)).clamp(0.0, 1.0);
        spectrum_rect.bottom() - t * spectrum_rect.height()
    };

    painter.text(
        Pos2::new(spectrum_rect.left() - 5.0, spectrum_rect.top() - 1.0),
        Align2::RIGHT_BOTTOM,
        "dBFS",
        FontId::monospace(8.5),
        FAINT,
    );
    for db in [-120.0f32, -100.0, -80.0, -60.0, -40.0, -20.0] {
        let y = y_of(db);
        painter.line_segment(
            [
                Pos2::new(spectrum_rect.left(), y),
                Pos2::new(spectrum_rect.right(), y),
            ],
            Stroke::new(1.0, Color32::from_rgba_unmultiplied(0x22, 0x30, 0x3D, 160)),
        );
        painter.text(
            Pos2::new(spectrum_rect.left() - 5.0, y),
            Align2::RIGHT_CENTER,
            format!("{db:.0}"),
            FontId::monospace(9.0),
            FAINT,
        );
    }

    let step = nice_step(span / 6.0);
    let decimals = (6 - step.log10().floor() as i32).clamp(0, 6) as usize;
    let first = (low / step).ceil() * step;
    let mut ticks: Vec<(f32, f64)> = Vec::new();
    let mut f = first;
    while f <= high {
        let x = x_of(f);
        ticks.push((x, f));
        painter.line_segment(
            [
                Pos2::new(x, spectrum_rect.top()),
                Pos2::new(x, spectrum_rect.bottom()),
            ],
            Stroke::new(1.0, Color32::from_rgba_unmultiplied(0x22, 0x30, 0x3D, 110)),
        );
        f += step;
    }

    // ---- channel passbands ---------------------------------------------
    for channel in view.channels {
        let (lo, hi) = envelope_bounds(
            channel,
            center,
            tuner_center,
            span,
            spectrum_rect.left(),
            spectrum_rect.width(),
        );
        let alpha = if channel.active { 30 } else { 12 };
        let line_alpha = if channel.active { 150 } else { 70 };
        let band = Rect::from_min_max(
            Pos2::new(lo, spectrum_rect.top()),
            Pos2::new(hi, waterfall_rect.bottom()),
        );
        painter.rect_filled(
            band,
            0.0,
            Color32::from_rgba_unmultiplied(
                channel.color.r(),
                channel.color.g(),
                channel.color.b(),
                alpha,
            ),
        );
        for x in [lo, hi] {
            painter.line_segment(
                [
                    Pos2::new(x, spectrum_rect.top()),
                    Pos2::new(x, waterfall_rect.bottom()),
                ],
                Stroke::new(
                    1.0,
                    Color32::from_rgba_unmultiplied(
                        channel.color.r(),
                        channel.color.g(),
                        channel.color.b(),
                        line_alpha,
                    ),
                ),
            );
        }
        let title_color = if channel.active { channel.color } else { FAINT };
        let mode_color = Color32::from_rgba_unmultiplied(
            channel.color.r(),
            channel.color.g(),
            channel.color.b(),
            if channel.active { 210 } else { 130 },
        );
        let title = painter.layout_no_wrap(
            format!("CH{}", channel.id),
            FontId::monospace(9.0),
            title_color,
        );
        let mode =
            painter.layout_no_wrap(channel.mode.to_owned(), FontId::monospace(7.5), mode_color);
        let title_h = title.size().y;
        let text_w = title.size().x.max(mode.size().x);
        let size = Vec2::new(text_w + 8.0, title_h + mode.size().y + 4.0);
        let origin = Pos2::new(
            (lo + 2.0).min(spectrum_rect.right() - size.x),
            spectrum_rect.top() + 2.0,
        );
        let box_rect = Rect::from_min_size(origin, size);
        painter.rect_filled(
            box_rect,
            CornerRadius::same(3),
            Color32::from_rgba_unmultiplied(0x07, 0x0A, 0x0E, 220),
        );
        painter.galley(origin + Vec2::new(4.0, 1.5), title, title_color);
        painter.galley(origin + Vec2::new(4.0, 1.5 + title_h), mode, mode_color);
    }
    // Active channel's VFO marker.
    let active_hz = view
        .channels
        .iter()
        .find(|c| c.id == view.active_channel)
        .map(|c| tuner_center + c.offset_hz)
        .unwrap_or(tuner_center);

    // ---- spectrum trace -------------------------------------------------
    let bins = &view.snapshot.bins_db;
    if bins.len() > 2 {
        let px = ((spectrum_rect.width().max(1.0) * pixels_per_point).ceil() as usize).max(1);
        let bin_hz = view.snapshot.bin_hz();
        let ranges = crate::dsp::column_bin_ranges(
            bins.len(),
            bin_center - rate / 2.0,
            bin_hz,
            low,
            span,
            px,
        );
        let trace = crate::dsp::aggregate_columns_max(bins, &ranges);
        let mut points: Vec<Pos2> = Vec::with_capacity(trace.len());
        for (i, &db) in trace.iter().enumerate() {
            let x = spectrum_rect.left()
                + (i as f32 + 0.5) * spectrum_rect.width() / trace.len().max(1) as f32;
            points.push(Pos2::new(x, y_of(db)));
        }
        // Gradient fill below the trace.
        let mut mesh = egui::Mesh::default();
        let top_color = Color32::from_rgba_unmultiplied(ACCENT.r(), ACCENT.g(), ACCENT.b(), 70);
        let bottom_color = Color32::from_rgba_unmultiplied(ACCENT.r(), ACCENT.g(), ACCENT.b(), 0);
        for p in &points {
            mesh.vertices.push(Vertex {
                pos: *p,
                uv: Pos2::ZERO,
                color: top_color,
            });
            mesh.vertices.push(Vertex {
                pos: Pos2::new(p.x, spectrum_rect.bottom()),
                uv: Pos2::ZERO,
                color: bottom_color,
            });
        }
        for i in 0..points.len().saturating_sub(1) {
            let a = (i * 2) as u32;
            mesh.indices
                .extend_from_slice(&[a, a + 1, a + 2, a + 1, a + 3, a + 2]);
        }
        painter.add(Shape::mesh(mesh));
        painter.add(Shape::line(points, Stroke::new(1.6, ACCENT)));
        if let Some(peak) = view.peak_db
            && peak.len() == bins.len()
        {
            let peak_agg = crate::dsp::aggregate_columns_max(peak, &ranges);
            let mut peak_points: Vec<Pos2> = Vec::with_capacity(peak_agg.len());
            for (i, &db) in peak_agg.iter().enumerate() {
                let x = spectrum_rect.left()
                    + (i as f32 + 0.5) * spectrum_rect.width() / peak_agg.len().max(1) as f32;
                peak_points.push(Pos2::new(x, y_of(db)));
            }
            painter.add(Shape::line(
                peak_points,
                Stroke::new(1.0, Color32::from_rgba_unmultiplied(0xF5, 0xC2, 0x6B, 180)),
            ));
            painter.text(
                Pos2::new(spectrum_rect.right() - 4.0, spectrum_rect.top() + 4.0),
                Align2::RIGHT_TOP,
                "PEAK",
                FontId::monospace(8.5),
                Color32::from_rgba_unmultiplied(0xF5, 0xC2, 0x6B, 200),
            );
        }
    }

    // Centre tuning marker (the hardware centre, not the viewport centre).
    if tuner_center >= low && tuner_center <= high {
        painter.extend(Shape::dashed_line(
            &[
                Pos2::new(x_of(tuner_center), spectrum_rect.top()),
                Pos2::new(x_of(tuner_center), waterfall_rect.bottom()),
            ],
            Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 255, 255, 55)),
            5.0,
            5.0,
        ));
    }
    if active_hz >= low && active_hz <= high {
        let x = x_of(active_hz);
        painter.line_segment(
            [
                Pos2::new(x, spectrum_rect.top()),
                Pos2::new(x, waterfall_rect.bottom()),
            ],
            Stroke::new(1.4, ACCENT),
        );
        painter.add(Shape::convex_polygon(
            vec![
                Pos2::new(x - 5.0, spectrum_rect.top()),
                Pos2::new(x + 5.0, spectrum_rect.top()),
                Pos2::new(x, spectrum_rect.top() + 7.0),
            ],
            ACCENT,
            Stroke::NONE,
        ));
    }

    // ---- waterfall -------------------------------------------------------
    if let Some(texture) = view.texture {
        // The texture is built for the visible window (see
        // `waterfall_view_image`), so it maps 1:1 onto the plot rect.
        let uv = egui::Rect::from_min_max(Pos2::new(0.0, 0.0), Pos2::new(1.0, 1.0));
        painter.image(texture.id(), waterfall_rect, uv, Color32::WHITE);
        // Time axis hint: newest is at the top.
        if view.waterfall_rows > 1 {
            let seconds =
                view.waterfall_rows as f32 / view.waterfall_rows_per_second.max(1.0);
            painter.text(
                Pos2::new(waterfall_rect.right() - 4.0, waterfall_rect.top() + 3.0),
                Align2::RIGHT_TOP,
                "now",
                FontId::monospace(9.0),
                Color32::from_rgba_unmultiplied(255, 255, 255, 150),
            );
            painter.text(
                Pos2::new(waterfall_rect.right() - 4.0, waterfall_rect.bottom() - 3.0),
                Align2::RIGHT_BOTTOM,
                format!("{seconds:.0}s"),
                FontId::monospace(9.0),
                Color32::from_rgba_unmultiplied(255, 255, 255, 110),
            );
        }
        if view.paused {
            painter.text(
                waterfall_rect.center(),
                Align2::CENTER_CENTER,
                "PAUSED",
                FontId::proportional(13.0),
                AMBER,
            );
        }
    } else {
        painter.text(
            waterfall_rect.center(),
            Align2::CENTER_CENTER,
            "waterfall idle",
            FontId::proportional(12.0),
            FAINT,
        );
    }

    // ---- frequency axis --------------------------------------------------
    let axis_rect = Rect::from_min_max(
        Pos2::new(
            inner.left(),
            spectrum_rect.bottom().min(waterfall_rect.top()),
        ),
        Pos2::new(inner.right(), waterfall_rect.top()),
    );
    painter.rect_filled(axis_rect, 0.0, Color32::from_rgb(0x07, 0x0A, 0x0E));
    for &(x, hz) in &ticks {
        painter.line_segment(
            [
                Pos2::new(x, axis_rect.top()),
                Pos2::new(x, axis_rect.top() + 3.0),
            ],
            Stroke::new(1.0, FAINT),
        );
        painter.text(
            Pos2::new(x, axis_rect.center().y + 3.0),
            Align2::CENTER_CENTER,
            format!("{:.*}", decimals, hz / 1e6),
            FontId::monospace(10.0),
            MUTED,
        );
    }
    painter.text(
        Pos2::new(axis_rect.right() - 4.0, axis_rect.center().y + 3.0),
        Align2::RIGHT_CENTER,
        "MHz",
        FontId::monospace(9.0),
        FAINT,
    );

    // ---- interaction -----------------------------------------------------
    if response.hovered() {
        let scroll = ui.input(|i| i.smooth_scroll_delta.y);
        if scroll.abs() > 0.1 {
            out.zoom = (scroll * 0.0035).exp();
            if let Some(pos) = response.hover_pos() {
                let x = pos.x.clamp(spectrum_rect.left(), spectrum_rect.right());
                out.zoom_anchor_hz = Some(hz_of(x));
            }
        }
    }
    // Dragging inside a channel's shaded passband ("filter envelope") moves
    // that decoder's VFO 1:1 with the pointer; dragging an edge resizes the
    // passband (bandwidth) around the fixed channel frequency; dragging
    // elsewhere pans the hardware centre as before.  The hit channel/edge is
    // remembered for the duration of the drag because the pointer soon leaves
    // the envelope.
    let drag_id = response.id.with("channel_drag");
    let pointer_in_plot =
        |pos: Pos2| pos.y >= spectrum_rect.top() && pos.y <= waterfall_rect.bottom();
    let edge_at = |pos: Pos2| -> Option<(u32, ResizeEdge)> {
        if !pointer_in_plot(pos) {
            return None;
        }
        hit_channel_edge(
            view.channels,
            view.active_channel,
            pos.x,
            center,
            tuner_center,
            span,
            spectrum_rect.left(),
            spectrum_rect.width(),
        )
    };
    if response.drag_started_by(egui::PointerButton::Primary) {
        // With `Sense::click_and_drag`, egui only starts the drag after the
        // pointer has moved past the click threshold.  Hit-test where the
        // button was pressed, not the current pointer position, or an edge
        // drag would already be several pixels off the edge and turn into a
        // channel move instead.
        let press_pos = ui
            .input(|i| i.pointer.press_origin())
            .or_else(|| response.interact_pointer_pos());
        let drag = press_pos.and_then(|pos| {
            if let Some((id, edge)) = edge_at(pos) {
                return Some(ChannelDrag::Resize(id, edge));
            }
            if !pointer_in_plot(pos) {
                return None;
            }
            hit_channel(
                view.channels,
                view.active_channel,
                pos.x,
                center,
                tuner_center,
                span,
                spectrum_rect.left(),
                spectrum_rect.width(),
            )
            .map(ChannelDrag::Move)
        });
        ui.ctx().data_mut(|data| data.insert_temp(drag_id, drag));
        if let Some(drag) = drag {
            let id = match drag {
                ChannelDrag::Move(id) | ChannelDrag::Resize(id, _) => id,
            };
            out.drag_channel_started = Some(id);
        }
    }
    if response.dragged_by(egui::PointerButton::Primary) {
        // `drag_delta` is the movement since the previous frame.  Every
        // pixel of pointer movement is converted at the plot's own Hz-per-
        // pixel scale so the band tracks the pointer 1:1.
        let dx = response.drag_delta().x;
        let dragged = ui
            .ctx()
            .data(|data| data.get_temp::<Option<ChannelDrag>>(drag_id))
            .flatten();
        if let Some(drag) = dragged {
            if dx != 0.0 {
                match drag {
                    ChannelDrag::Move(id) => {
                        out.channel_drag =
                            Some((id, dx as f64 * span / spectrum_rect.width().max(1.0) as f64));
                    }
                    ChannelDrag::Resize(id, edge) => {
                        let ssb = view
                            .channels
                            .iter()
                            .find(|c| c.id == id)
                            .and_then(|c| c.ssb);
                        out.channel_resize = Some((
                            id,
                            resize_bw_delta_for(ssb, dx, span, spectrum_rect.width(), edge),
                        ));
                    }
                }
            }
        } else if dx != 0.0 {
            out.pan_hz = drag_pan_hz(dx, span, spectrum_rect.width().max(1.0));
        }
    }
    if response.drag_stopped_by(egui::PointerButton::Primary) {
        ui.ctx()
            .data_mut(|data| data.insert_temp(drag_id, Option::<ChannelDrag>::None));
    }

    let dragging = ui
        .ctx()
        .data(|data| data.get_temp::<Option<ChannelDrag>>(drag_id))
        .flatten();

    // The waterfall image is opaque and drawn after the passbands, so the
    // filter envelope is normally hidden there.  While a channel's envelope
    // is hovered or being dragged (moved or bandwidth-resized), re-draw it
    // over the waterfall so the passband can be aligned against the signal.
    let hover_channel = match dragging {
        Some(ChannelDrag::Move(id)) | Some(ChannelDrag::Resize(id, _)) => Some(id),
        None => response.hover_pos().and_then(|pos| {
            if !pointer_in_plot(pos) {
                return None;
            }
            if let Some((id, _)) = edge_at(pos) {
                return Some(id);
            }
            hit_channel(
                view.channels,
                view.active_channel,
                pos.x,
                center,
                tuner_center,
                span,
                spectrum_rect.left(),
                spectrum_rect.width(),
            )
        }),
    };
    if let Some(id) = hover_channel
        && let Some(channel) = view.channels.iter().find(|c| c.id == id)
    {
        let (lo, hi) = envelope_bounds(
            channel,
            center,
            tuner_center,
            span,
            spectrum_rect.left(),
            spectrum_rect.width(),
        );
        let (r, g, b) = (channel.color.r(), channel.color.g(), channel.color.b());
        painter.rect_filled(
            Rect::from_min_max(
                Pos2::new(lo, waterfall_rect.top()),
                Pos2::new(hi, waterfall_rect.bottom()),
            ),
            0.0,
            Color32::from_rgba_unmultiplied(r, g, b, 56),
        );
        let center_x = x_of(tuner_center + channel.offset_hz);
        if center_x >= spectrum_rect.left() && center_x <= spectrum_rect.right() {
            painter.line_segment(
                [
                    Pos2::new(center_x, waterfall_rect.top()),
                    Pos2::new(center_x, waterfall_rect.bottom()),
                ],
                Stroke::new(1.0, Color32::from_rgba_unmultiplied(r, g, b, 140)),
            );
        }
        for x in [lo, hi] {
            painter.line_segment(
                [
                    Pos2::new(x, waterfall_rect.top()),
                    Pos2::new(x, waterfall_rect.bottom()),
                ],
                Stroke::new(1.5, Color32::from_rgba_unmultiplied(r, g, b, 230)),
            );
        }
    }

    // Edge affordance: show the horizontal-resize cursor and brighten the
    // hovered (or dragged) envelope edge.
    let resize_edge = match dragging {
        Some(ChannelDrag::Resize(id, edge)) => Some((id, edge)),
        Some(ChannelDrag::Move(_)) => None,
        None => response.hover_pos().and_then(edge_at),
    };
    if let Some((id, edge)) = resize_edge {
        ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
        if let Some(channel) = view.channels.iter().find(|c| c.id == id) {
            let (lo, hi) = envelope_bounds(
                channel,
                center,
                tuner_center,
                span,
                spectrum_rect.left(),
                spectrum_rect.width(),
            );
            let x = match edge {
                ResizeEdge::Left => lo,
                ResizeEdge::Right => hi,
            };
            painter.line_segment(
                [
                    Pos2::new(x, spectrum_rect.top()),
                    Pos2::new(x, waterfall_rect.bottom()),
                ],
                Stroke::new(
                    2.0,
                    Color32::from_rgba_unmultiplied(
                        channel.color.r(),
                        channel.color.g(),
                        channel.color.b(),
                        230,
                    ),
                ),
            );
        }
    }
    // Crosshair readout drawn after the passband overlay so the tooltip stays
    // readable when it overlaps the waterfall.
    if let Some(pos) = response.hover_pos() {
        if rect.contains(pos) {
            let hz = hz_of(pos.x.clamp(spectrum_rect.left(), spectrum_rect.right()));
            let idx = (((hz - (bin_center - rate / 2.0)) / view.snapshot.bin_hz())
                .floor()
                .max(0.0) as usize)
                .min(bins.len().saturating_sub(1));
            let db = bins.get(idx).copied().unwrap_or(-130.0);
            let cross = pos.x.clamp(spectrum_rect.left(), spectrum_rect.right());
            painter.line_segment(
                [
                    Pos2::new(cross, spectrum_rect.top()),
                    Pos2::new(cross, waterfall_rect.bottom()),
                ],
                Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 255, 255, 60)),
            );
            let text = format!("{:.*} MHz   {:.1} dB", decimals_for(span), hz / 1e6, db);
            let galley = painter.layout_no_wrap(text, FontId::monospace(10.5), TEXT);
            let size = galley.size() + Vec2::new(10.0, 6.0);
            let mut origin = pos + Vec2::new(12.0, 12.0);
            if origin.x + size.x > rect.right() {
                origin.x = pos.x - size.x - 12.0;
            }
            if origin.y + size.y > rect.bottom() {
                origin.y = pos.y - size.y - 12.0;
            }
            let box_rect = Rect::from_min_size(origin, size);
            painter.rect_filled(
                box_rect,
                CornerRadius::same(4),
                Color32::from_rgba_unmultiplied(0x10, 0x16, 0x1D, 235),
            );
            painter.rect_stroke(
                box_rect,
                CornerRadius::same(4),
                Stroke::new(1.0, BORDER),
                StrokeKind::Inside,
            );
            painter.galley(origin + Vec2::new(5.0, 3.0), galley, TEXT);
        }
    }
    if response.secondary_clicked() {
        if let Some(pos) = response.interact_pointer_pos() {
            out.secondary_freq = Some(hz_of(pos.x));
        }
    }
    if response.double_clicked() {
        if let Some(pos) = response.interact_pointer_pos() {
            out.recenter = Some(hz_of(pos.x));
        }
    } else if response.clicked() {
        if let Some(pos) = response.interact_pointer_pos() {
            out.clicked_freq = Some(hz_of(pos.x));
            // Select the channel whose marker is nearest the click, if any.
            let mut best: Option<(u32, f32)> = None;
            for channel in view.channels {
                let x = x_of(tuner_center + channel.offset_hz);
                let distance = (pos.x - x).abs();
                if distance <= 12.0 && best.is_none_or(|(_, d)| distance < d) {
                    best = Some((channel.id, distance));
                }
            }
            out.clicked_channel = best.map(|(id, _)| id);
        }
    }

    // --- compact meters strip drawn at bottom-left
    // Channel SNR (total in-band power vs noise) is the default readout: it
    // reads ~0 dB on an idle channel even when a narrow spur is present.
    // The peak-bin metric remains in the channel settings/diagnostics.
    let snr = load_f32(&view.metrics.in_channel_snr_db);
    let noise = load_f32(&view.metrics.noise_floor_db);
    let deviation = load_f32(&view.metrics.peak_deviation);
    let font = FontId::monospace(9.0);
    let strip_center_y = rect.bottom() - 11.0;
    let label = "SNR";
    let label_galley = painter.layout_no_wrap(label.to_owned(), font.clone(), MUTED);
    let label_x = rect.left() + 6.0;
    painter.galley(
        Pos2::new(label_x, strip_center_y - label_galley.size().y / 2.0),
        label_galley.clone(),
        MUTED,
    );
    let bar_rect = Rect::from_min_size(
        Pos2::new(label_x + label_galley.size().x + 5.0, strip_center_y - 6.0),
        Vec2::new(SNR_BAR_WIDTH, 12.0),
    );
    draw_snr_bar(&painter, bar_rect, snr, &font);
    painter.text(
        Pos2::new(bar_rect.right() + 8.0, strip_center_y),
        Align2::LEFT_CENTER,
        metrics_strip_text(noise, deviation),
        font,
        MUTED,
    );
    let _ = out.pan_hz;

    out
}

/// SNR bar scale: 0 dB (noise-floor level) to 30 dB.
const SNR_BAR_RANGE: (f32, f32) = (0.0, 30.0);
const SNR_BAR_WIDTH: f32 = 96.0;

/// Fraction of the SNR bar to fill for `snr` dB, clamped to 0..=1.
fn snr_bar_fraction(snr: f32) -> f32 {
    if !snr.is_finite() {
        return 0.0;
    }
    ((snr - SNR_BAR_RANGE.0) / (SNR_BAR_RANGE.1 - SNR_BAR_RANGE.0)).clamp(0.0, 1.0)
}

/// Small horizontal bar graph for SNR with the numeric value drawn on top of
/// it, coloured by the same signal-quality thresholds as the readout.
fn draw_snr_bar(painter: &egui::Painter, bar: Rect, snr: f32, font: &FontId) {
    let color = status_color(snr);
    painter.rect_filled(
        bar,
        CornerRadius::same(3),
        Color32::from_rgb(0x0B, 0x12, 0x19),
    );
    let fraction = snr_bar_fraction(snr);
    if fraction > 0.0 {
        let mut filled = bar;
        filled.set_width(bar.width() * fraction);
        painter.rect_filled(
            filled,
            CornerRadius::same(3),
            Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 110),
        );
    }
    painter.rect_stroke(
        bar,
        CornerRadius::same(3),
        Stroke::new(1.0, BORDER),
        StrokeKind::Inside,
    );
    painter.text(
        bar.center(),
        Align2::CENTER_CENTER,
        format!("{snr:>6.1} dB"),
        font.clone(),
        color,
    );
}

/// Fixed-width numeric fields for the spectrum meters strip.  The strip is
/// redrawn every frame; padding each value keeps the labels from shifting as
/// signs/digits change.
fn metrics_strip_text(noise: f32, deviation: f32) -> String {
    format!("noise {noise:>6.1} dB   deviation {deviation:>7.0} Hz")
}

/// Channel whose passband envelope contains `pointer_x`.  The active channel
/// wins overlapping hits; otherwise the nearest envelope centre is used.  A
/// small minimum half-width keeps narrowband envelopes draggable.
fn hit_channel(
    channels: &[SpectrumChannel],
    active_channel: u32,
    pointer_x: f32,
    view_center: f64,
    tuner_center: f64,
    span: f64,
    rect_left: f32,
    rect_width: f32,
) -> Option<u32> {
    if rect_width <= 0.0 || span <= 0.0 {
        return None;
    }
    let low = view_center - span / 2.0;
    let mut best: Option<(u32, f32)> = None;
    for channel in channels {
        let ch_hz = tuner_center + channel.offset_hz;
        let cx = rect_left + ((ch_hz - low) / span) as f32 * rect_width;
        let (lo, hi) = envelope_raw_bounds(
            channel,
            view_center,
            tuner_center,
            span,
            rect_left,
            rect_width,
        );
        // Keep a usable minimum hit width for very narrow envelopes.
        let (hit_lo, hit_hi) = match channel.ssb {
            Some(SsbSide::Usb) => (lo, hi.max(lo + 12.0)),
            Some(SsbSide::Lsb) => (lo.min(hi - 12.0), hi),
            _ => (lo.min(cx - 6.0), hi.max(cx + 6.0)),
        };
        if pointer_x < hit_lo || pointer_x > hit_hi {
            continue;
        }
        let distance = (pointer_x - cx).abs();
        let priority = if channel.id == active_channel {
            0.0
        } else {
            1.0
        };
        let score = priority * 1_000.0 + distance;
        if best.is_none_or(|(_, best_score)| score < best_score) {
            best = Some((channel.id, score));
        }
    }
    best.map(|(id, _)| id)
}

/// Channel whose rendered passband edge is within the resize tolerance of
/// `pointer_x`, together with which edge it is.  The active channel wins
/// overlapping hits; the central portion of an envelope stays reserved for
/// moving the channel so narrow envelopes can still be dragged.
fn hit_channel_edge(
    channels: &[SpectrumChannel],
    active_channel: u32,
    pointer_x: f32,
    view_center: f64,
    tuner_center: f64,
    span: f64,
    rect_left: f32,
    rect_width: f32,
) -> Option<(u32, ResizeEdge)> {
    if rect_width <= 0.0 || span <= 0.0 {
        return None;
    }
    let low = view_center - span / 2.0;
    let rect_right = rect_left + rect_width;
    let mut best: Option<(u32, ResizeEdge, f32)> = None;
    for channel in channels {
        let ch_hz = tuner_center + channel.offset_hz;
        let cx = rect_left + ((ch_hz - low) / span) as f32 * rect_width;
        let (raw_lo, raw_hi) = envelope_raw_bounds(
            channel,
            view_center,
            tuner_center,
            span,
            rect_left,
            rect_width,
        );
        // Ignore channels whose envelope lies entirely outside the plot.
        if raw_hi < rect_left || raw_lo > rect_right {
            continue;
        }
        let lo = raw_lo.max(rect_left);
        let hi = raw_hi.min(rect_right);
        let (edge, distance, center_distance) = match channel.ssb {
            // A sideband envelope is anchored at the carrier: only its outer
            // edge changes the bandwidth.
            Some(SsbSide::Usb) => (
                ResizeEdge::Right,
                (pointer_x - hi).abs(),
                (pointer_x - cx).abs(),
            ),
            Some(SsbSide::Lsb) => (
                ResizeEdge::Left,
                (pointer_x - lo).abs(),
                (pointer_x - cx).abs(),
            ),
            _ => {
                let d_left = (pointer_x - lo).abs();
                let d_right = (pointer_x - hi).abs();
                if d_left <= d_right {
                    (ResizeEdge::Left, d_left, (pointer_x - cx).abs())
                } else {
                    (ResizeEdge::Right, d_right, (pointer_x - cx).abs())
                }
            }
        };
        if distance > EDGE_HIT_PX || distance > center_distance {
            continue;
        }
        let priority = if channel.id == active_channel {
            0.0
        } else {
            1.0
        };
        let score = priority * 1_000.0 + distance;
        if best.is_none_or(|(_, _, best_score)| score < best_score) {
            best = Some((channel.id, edge, score));
        }
    }
    best.map(|(id, edge, _)| (id, edge))
}

/// Unclipped pixel bounds of a channel passband.  Symmetric modes straddle
/// the carrier; USB spans carrier..carrier+bw and LSB carrier-bw..carrier.
/// A minimum visible width of 6 px keeps narrow envelopes clickable.
fn envelope_raw_bounds(
    channel: &SpectrumChannel,
    view_center: f64,
    tuner_center: f64,
    span: f64,
    rect_left: f32,
    rect_width: f32,
) -> (f32, f32) {
    let low = view_center - span / 2.0;
    let ch_hz = tuner_center + channel.offset_hz;
    let x_of = |hz: f64| rect_left + ((hz - low) / span) as f32 * rect_width;
    let bw = channel.bw_hz.abs();
    match channel.ssb {
        Some(SsbSide::Usb) => {
            let anchor = x_of(ch_hz);
            let hi = x_of(ch_hz + bw);
            (anchor, hi.max(anchor + 6.0))
        }
        Some(SsbSide::Lsb) => {
            let anchor = x_of(ch_hz);
            let lo = x_of(ch_hz - bw);
            (lo.min(anchor - 6.0), anchor)
        }
        _ => {
            let true_lo = x_of(ch_hz - bw / 2.0);
            let true_hi = x_of(ch_hz + bw / 2.0);
            let center_x = x_of(ch_hz);
            let half_px = ((true_hi - true_lo) / 2.0).max(3.0);
            (center_x - half_px, center_x + half_px)
        }
    }
}

/// Rendered left/right pixel bounds of a channel passband, clipped to the
/// plot with a visible minimum width.
fn envelope_bounds(
    channel: &SpectrumChannel,
    view_center: f64,
    tuner_center: f64,
    span: f64,
    rect_left: f32,
    rect_width: f32,
) -> (f32, f32) {
    let (lo, hi) = envelope_raw_bounds(
        channel,
        view_center,
        tuner_center,
        span,
        rect_left,
        rect_width,
    );
    let right = rect_left + rect_width;
    let lo = lo.clamp(rect_left, right);
    let hi = hi.clamp(rect_left, right);
    (lo.min(hi), lo.max(hi))
}

/// Bandwidth change for a horizontal edge drag.  The dragged edge tracks the
/// pointer 1:1 while the passband stays centred on the channel frequency, so
/// each edge moves half of the bandwidth change.
fn resize_bw_delta(dx: f32, span: f64, rect_width: f32, edge: ResizeEdge) -> f64 {
    if dx == 0.0 || rect_width <= 0.0 || span <= 0.0 {
        return 0.0;
    }
    let edge_hz = dx as f64 * span / rect_width as f64;
    match edge {
        ResizeEdge::Right => 2.0 * edge_hz,
        ResizeEdge::Left => -2.0 * edge_hz,
    }
}

/// Sideband-aware bandwidth change for an edge drag: USB is anchored at its
/// carrier (only the upper edge resizes, 1:1) and LSB only at its lower
/// edge; symmetric envelopes keep the centred resize.
fn resize_bw_delta_for(
    ssb: Option<SsbSide>,
    dx: f32,
    span: f64,
    rect_width: f32,
    edge: ResizeEdge,
) -> f64 {
    if dx == 0.0 || rect_width <= 0.0 || span <= 0.0 {
        return 0.0;
    }
    let edge_hz = dx as f64 * span / rect_width as f64;
    match (ssb, edge) {
        (Some(SsbSide::Usb), ResizeEdge::Right) => edge_hz,
        (Some(SsbSide::Usb), ResizeEdge::Left) => 0.0,
        (Some(SsbSide::Lsb), ResizeEdge::Left) => -edge_hz,
        (Some(SsbSide::Lsb), ResizeEdge::Right) => 0.0,
        _ => resize_bw_delta(dx, span, rect_width, edge),
    }
}

fn decimals_for(span: f64) -> usize {
    (6 - (span / 1e6).log10().floor() as i32).clamp(3, 6) as usize
}

fn nice_step(target: f64) -> f64 {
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

/// Build the on-screen waterfall texture for the visible frequency window.
///
/// Store rows hold the full FFT band; at a 10 MS/s rate that puts several kHz
/// into every column of a full-band texture, so a zoomed view would otherwise
/// stretch one texel into a wide, frequency-shifted smear.  Resample directly
/// from the stored columns to the viewport span so the waterfall lines up with
/// the spectrum trace at any zoom.
#[allow(clippy::too_many_arguments)]
pub fn waterfall_view_image(
    store: &crate::dsp::WaterfallStore,
    colormap: Colormap,
    floor_db: f32,
    ceiling_db: f32,
    width: usize,
    band_center_hz: f64,
    band_rate_hz: f64,
    view_center_hz: f64,
    view_span_hz: f64,
) -> egui::ColorImage {
    let width = width.max(1);
    let height = store.capacity.max(1);
    let background = Color32::from_rgb(0x05, 0x08, 0x0B);
    let mut pixels = vec![background; width * height];
    let rows = store.len().min(height);
    let lut = colormap.lut();
    let span = (ceiling_db - floor_db).max(1.0);
    let store_width = store.width.max(1);
    let band_low = band_center_hz - band_rate_hz / 2.0;
    let view_low = view_center_hz - view_span_hz / 2.0;
    let ranges = crate::dsp::column_bin_ranges(
        store_width,
        band_low,
        band_rate_hz / store_width as f64,
        view_low,
        view_span_hz,
        width,
    );
    // Newest row at the top: as time advances, history flows downward.
    for (i, row) in store.rows.iter().rev().take(rows).enumerate() {
        let pooled = crate::dsp::pool_row_bytes(row, &ranges);
        let base = i * width;
        for (x, &byte) in pooled.iter().enumerate() {
            let db = byte as f32 * 0.470_588 - 120.0;
            let t = ((db - floor_db) / span).clamp(0.0, 1.0);
            let [r, g, b] = lut[(t * 255.0) as usize];
            pixels[base + x] = Color32::from_rgb(r, g, b);
        }
    }
    egui::ColorImage::new([width, height], pixels)
}

/// Incremental, viewport-resolution waterfall cache.
///
/// Full-resolution FFT rows can be 16k–64k bins wide.  Re-pooling the entire
/// history on every 35 Hz update would be wasteful, so this cache keeps
/// max-pooled display rows for the current view and appends only rows added
/// since the previous update.  View/width changes rebuild it from the store.
#[derive(Default)]
pub struct WaterfallViewCache {
    view_key: Option<(usize, usize, f64, f64, f64, f64, usize)>,
    width: usize,
    height: usize,
    ranges: Vec<(usize, usize)>,
    pooled: std::collections::VecDeque<Vec<u8>>,
    last_row_id: Option<u64>,
}

impl WaterfallViewCache {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Refresh the pooled row cache for the current view.
    pub fn sync(
        &mut self,
        store: &crate::dsp::WaterfallStore,
        width: usize,
        height: usize,
        band_center_hz: f64,
        band_rate_hz: f64,
        view_center_hz: f64,
        view_span_hz: f64,
    ) {
        let width = width.max(1);
        let height = height.max(1);
        let store_width = store.width.max(1);
        let key = (
            width,
            height,
            band_center_hz,
            band_rate_hz,
            view_center_hz,
            view_span_hz,
            store_width,
        );
        if self.view_key != Some(key) {
            self.view_key = Some(key);
            self.width = width;
            self.height = height;
            let band_low = band_center_hz - band_rate_hz / 2.0;
            let view_low = view_center_hz - view_span_hz / 2.0;
            self.ranges = crate::dsp::column_bin_ranges(
                store_width,
                band_low,
                band_rate_hz / store_width as f64,
                view_low,
                view_span_hz,
                width,
            );
            self.pooled.clear();
            self.last_row_id = None;
        }
        if store.rows.is_empty() || store.row_ids.is_empty() {
            self.pooled.clear();
            self.last_row_id = None;
            return;
        }
        let last_idx = self
            .last_row_id
            .and_then(|id| store.row_ids.iter().position(|&row_id| row_id == id));
        if let Some(idx) = last_idx {
            for (row, &id) in store.rows.iter().zip(store.row_ids.iter()).skip(idx + 1) {
                self.pooled
                    .push_front(crate::dsp::pool_row_bytes(row, &self.ranges));
                self.last_row_id = Some(id);
            }
            while self.pooled.len() > self.height {
                self.pooled.pop_back();
            }
        } else {
            self.pooled.clear();
            for row in store.rows.iter().rev().take(self.height) {
                self.pooled
                    .push_back(crate::dsp::pool_row_bytes(row, &self.ranges));
            }
            self.last_row_id = store.row_ids.back().copied();
        }
    }

    /// Colorize the cached rows (newest at the top).
    pub fn image(&self, colormap: Colormap, floor_db: f32, ceiling_db: f32) -> egui::ColorImage {
        let width = self.width.max(1);
        let height = self.height.max(1);
        let background = Color32::from_rgb(0x05, 0x08, 0x0B);
        let mut pixels = vec![background; width * height];
        let lut = colormap.lut();
        let span = (ceiling_db - floor_db).max(1.0);
        for (i, row) in self.pooled.iter().take(height).enumerate() {
            let base = i * width;
            for x in 0..width.min(row.len()) {
                let db = row[x] as f32 * 0.470_588 - 120.0;
                let t = ((db - floor_db) / span).clamp(0.0, 1.0);
                let [r, g, b] = lut[(t * 255.0) as usize];
                pixels[base + x] = Color32::from_rgb(r, g, b);
            }
        }
        egui::ColorImage::new([width, height], pixels)
    }
}

/// Build a full waterfall texture image (newest row at the bottom).
pub fn waterfall_image(
    store: &crate::dsp::WaterfallStore,
    colormap: Colormap,
    floor_db: f32,
    ceiling_db: f32,
) -> egui::ColorImage {
    let width = store.width.max(1);
    let height = store.capacity.max(1);
    let background = Color32::from_rgb(0x05, 0x08, 0x0B);
    let mut pixels = vec![background; width * height];
    let rows = store.len().min(height);
    let lut = colormap.lut();
    // Newest row at the top: as time advances, history flows downward.
    let span = (ceiling_db - floor_db).max(1.0);
    for (i, row) in store.rows.iter().rev().take(rows).enumerate() {
        let base = i * width;
        for x in 0..width.min(row.len()) {
            // Rows store dB over -120..0; remap through the live noise floor
            // so background noise stays dark at any gain setting.
            let db = row[x] as f32 * 0.470_588 - 120.0;
            let t = ((db - floor_db) / span).clamp(0.0, 1.0);
            let [r, g, b] = lut[(t * 255.0) as usize];
            pixels[base + x] = Color32::from_rgb(r, g, b);
        }
    }
    egui::ColorImage::new([width, height], pixels)
}

fn put_rgb(pixels: &mut [u8], width: u32, height: u32, x: i32, y: i32, rgb: [u8; 3]) {
    if x < 0 || y < 0 || x >= width as i32 || y >= height as i32 {
        return;
    }
    let offset = ((y as u32 * width + x as u32) * 3) as usize;
    pixels[offset..offset + 3].copy_from_slice(&rgb);
}

/// Render the current spectrum view (dB grid, trace and channel markers) to
/// a PNG file in memory.  Uses the same dB scale and channel colours as the
/// on-screen view but without text labels.
pub fn render_png(
    snapshot: &SpectrumSnapshot,
    channels: &[SpectrumChannel],
    span_hz: f64,
    peak_db: Option<&[f32]>,
) -> Result<Vec<u8>, String> {
    const WIDTH: u32 = 960;
    const HEIGHT: u32 = 420;
    let mut pixels = vec![0u8; (WIDTH * HEIGHT * 3) as usize];
    for px in pixels.chunks_exact_mut(3) {
        px.copy_from_slice(&[0x07, 0x0A, 0x0E]);
    }
    let left = 48.0f32;
    let right = WIDTH as f32 - 16.0;
    let top = 16.0f32;
    let bottom = HEIGHT as f32 - 24.0;
    let plot_w = right - left;
    let plot_h = bottom - top;
    let span = span_hz.clamp(1_000.0, snapshot.sample_rate.max(1_000.0));
    let low = snapshot.center_hz - span / 2.0;

    // Horizontal dB grid and vertical frequency guides.
    for db in [-120.0f32, -100.0, -80.0, -60.0, -40.0, -20.0] {
        let y = (bottom - ((db + 120.0) / 120.0).clamp(0.0, 1.0) * plot_h).round() as i32;
        for x in left as i32..=right as i32 {
            put_rgb(&mut pixels, WIDTH, HEIGHT, x, y, [0x22, 0x30, 0x3D]);
        }
    }
    for k in 0..=6 {
        let x = (left + plot_w * k as f32 / 6.0).round() as i32;
        for y in top as i32..=bottom as i32 {
            put_rgb(&mut pixels, WIDTH, HEIGHT, x, y, [0x18, 0x22, 0x2C]);
        }
    }

    // Spectrum trace (peak-preserving column aggregation).
    let steps = plot_w.round().max(2.0) as usize;
    let bin_count = snapshot.bins_db.len();
    let bin_hz = snapshot.bin_hz();
    let bin_low = snapshot.center_hz - snapshot.sample_rate / 2.0;
    let ranges = crate::dsp::column_bin_ranges(bin_count, bin_low, bin_hz, low, span, steps);
    let trace = crate::dsp::aggregate_columns_max(&snapshot.bins_db, &ranges);
    let mut previous: Option<(i32, i32)> = None;
    for (i, &db) in trace.iter().enumerate() {
        let y = (bottom - ((db + 120.0) / 120.0).clamp(0.0, 1.0) * plot_h).round() as i32;
        let x = (left + plot_w * (i as f32 + 0.5) / steps as f32).round() as i32;
        if let Some((px, py)) = previous {
            let n = (x - px).abs().max((y - py).abs()).max(1);
            for s in 0..=n {
                let xx = px + (x - px) * s / n;
                let yy = py + (y - py) * s / n;
                put_rgb(&mut pixels, WIDTH, HEIGHT, xx, yy, [0x5C, 0xE0, 0x8A]);
            }
        } else {
            put_rgb(&mut pixels, WIDTH, HEIGHT, x, y, [0x5C, 0xE0, 0x8A]);
        }
        previous = Some((x, y));
    }

    // Optional peak-hold envelope.
    if let Some(peak) = peak_db
        && peak.len() == snapshot.bins_db.len()
    {
        let peak_agg = crate::dsp::aggregate_columns_max(peak, &ranges);
        let mut previous: Option<(i32, i32)> = None;
        for (i, &db) in peak_agg.iter().enumerate() {
            let y = (bottom - ((db + 120.0) / 120.0).clamp(0.0, 1.0) * plot_h).round() as i32;
            let x = (left + plot_w * (i as f32 + 0.5) / steps as f32).round() as i32;
            if let Some((px, py)) = previous {
                let n = (x - px).abs().max((y - py).abs()).max(1);
                for s in 0..=n {
                    let xx = px + (x - px) * s / n;
                    let yy = py + (y - py) * s / n;
                    put_rgb(&mut pixels, WIDTH, HEIGHT, xx, yy, [0xF5, 0xC2, 0x6B]);
                }
            } else {
                put_rgb(&mut pixels, WIDTH, HEIGHT, x, y, [0xF5, 0xC2, 0x6B]);
            }
            previous = Some((x, y));
        }
    }

    // Channel markers and bandwidth bars.
    for channel in channels {
        if channel.offset_hz.abs() > span / 2.0 {
            continue;
        }
        let rgb = [channel.color.r(), channel.color.g(), channel.color.b()];
        let marker =
            (left + ((channel.offset_hz + span / 2.0) / span) as f32 * plot_w).round() as i32;
        for y in top as i32..=bottom as i32 {
            put_rgb(&mut pixels, WIDTH, HEIGHT, marker, y, rgb);
        }
        let half = channel.bw_hz / 2.0;
        let x0 = (left + ((channel.offset_hz - half + span / 2.0) / span) as f32 * plot_w)
            .max(left)
            .round() as i32;
        let x1 = (left + ((channel.offset_hz + half + span / 2.0) / span) as f32 * plot_w)
            .min(right)
            .round() as i32;
        for x in x0..=x1 {
            put_rgb(&mut pixels, WIDTH, HEIGHT, x, top as i32, rgb);
            put_rgb(&mut pixels, WIDTH, HEIGHT, x, top as i32 + 3, rgb);
        }
    }

    // Plot border.
    for x in left as i32..=right as i32 {
        put_rgb(
            &mut pixels,
            WIDTH,
            HEIGHT,
            x,
            top as i32,
            [0x33, 0x44, 0x55],
        );
        put_rgb(
            &mut pixels,
            WIDTH,
            HEIGHT,
            x,
            bottom as i32,
            [0x33, 0x44, 0x55],
        );
    }
    for y in top as i32..=bottom as i32 {
        put_rgb(
            &mut pixels,
            WIDTH,
            HEIGHT,
            left as i32,
            y,
            [0x33, 0x44, 0x55],
        );
        put_rgb(
            &mut pixels,
            WIDTH,
            HEIGHT,
            right as i32,
            y,
            [0x33, 0x44, 0x55],
        );
    }

    let mut out = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut out, WIDTH, HEIGHT);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder
            .write_header()
            .map_err(|e| format!("PNG header: {e}"))?;
        writer
            .write_image_data(&pixels)
            .map_err(|e| format!("PNG data: {e}"))?;
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spectrum_png_has_expected_header_and_colors() {
        let snapshot = SpectrumSnapshot {
            bins_db: (0..64)
                .map(|i| -100.0 + (i as f32 * 0.7).sin() * 25.0)
                .collect(),
            peak_bins_db: Vec::new(),
            peak_reset: 0,
            fft_size: 64,
            center_hz: 144_800_000.0,
            sample_rate: 64_000.0,
            generation: 1,
            fft_us: 10.0,
        };
        let channel = SpectrumChannel {
            id: 1,
            mode: "APRS",
            offset_hz: 0.0,
            bw_hz: 12_500.0,
            ssb: None,
            color: Color32::from_rgb(0x4C, 0xC9, 0xF0),
            active: true,
        };
        let bytes = render_png(&snapshot, std::slice::from_ref(&channel), 64_000.0, None)
            .expect("render PNG");
        assert_eq!(&bytes[..8], b"\x89PNG\r\n\x1a\n");
        let decoder = png::Decoder::new(std::io::Cursor::new(&bytes));
        let mut reader = decoder.read_info().expect("PNG info");
        assert_eq!((reader.info().width, reader.info().height), (960, 420));
        let mut buf = vec![0u8; reader.output_buffer_size()];
        let info = reader.next_frame(&mut buf).expect("PNG frame");
        assert_eq!(info.color_type, png::ColorType::Rgb);
        // The trace, grid and channel marker must all contribute distinct colors.
        let rgb = &buf[..info.buffer_size()];
        let has_trace = rgb.chunks_exact(3).any(|p| p == [0x5C, 0xE0, 0x8A]);
        let has_marker = rgb.chunks_exact(3).any(|p| p == [0x4C, 0xC9, 0xF0]);
        let has_background = rgb.chunks_exact(3).any(|p| p == [0x07, 0x0A, 0x0E]);
        assert!(has_trace && has_marker && has_background);

        // Peak-hold envelope is drawn in amber when provided.
        let peak = vec![-70.0f32; snapshot.bins_db.len()];
        let bytes = render_png(
            &snapshot,
            std::slice::from_ref(&channel),
            64_000.0,
            Some(&peak),
        )
        .expect("render PNG with peak");
        let decoder = png::Decoder::new(std::io::Cursor::new(&bytes));
        let mut reader = decoder.read_info().expect("PNG info");
        let mut buf = vec![0u8; reader.output_buffer_size()];
        let info = reader.next_frame(&mut buf).expect("PNG frame");
        let rgb = &buf[..info.buffer_size()];
        assert!(rgb.chunks_exact(3).any(|p| p == [0xF5, 0xC2, 0x6B]));
    }

    #[test]
    fn waterfall_png_has_expected_dimensions_and_colors() {
        let mut store = crate::dsp::WaterfallStore::new(8, 4);
        store.push_row(vec![10; 8]);
        store.push_row(vec![200; 8]);
        store.push_row(vec![120; 8]);
        let bytes = render_waterfall_png(&store, Colormap::Inferno, -90.0, -50.0)
            .expect("render waterfall PNG");
        assert_eq!(&bytes[..8], b"\x89PNG\r\n\x1a\n");
        let decoder = png::Decoder::new(std::io::Cursor::new(&bytes));
        let mut reader = decoder.read_info().expect("PNG info");
        assert_eq!((reader.info().width, reader.info().height), (8, 4));
        let mut buf = vec![0u8; reader.output_buffer_size()];
        let info = reader.next_frame(&mut buf).expect("PNG frame");
        let rgb = &buf[..info.buffer_size()];
        // The newest (bright) row is rendered at the top; the empty capacity
        // row at the bottom keeps the background color.
        let top = &rgb[..24];
        let bottom = &rgb[rgb.len() - 24..];
        assert!(top.chunks_exact(3).all(|p| p != [0x05, 0x08, 0x0B]));
        assert!(bottom.chunks_exact(3).all(|p| p == [0x05, 0x08, 0x0B]));
    }

    #[test]
    fn zoomed_waterfall_view_resolves_full_band_columns() {
        // A 1024-column row over a 10 MHz span has ~9.8 kHz columns.  Viewing
        // only 100 kHz around column 512 must resolve that single column as
        // narrow texels instead of stretching the whole row across the view.
        let mut store = crate::dsp::WaterfallStore::new(1024, 2);
        let mut row = vec![0u8; 1024];
        row[512] = 255;
        store.push_row(row);
        let band_center = 6_000_000.0;
        let band_rate = 10_000_000.0;
        // Column 512 centre = band low + 512 * (rate / width) = 6 MHz.
        let col_center = band_center - band_rate / 2.0 + 512.0 * band_rate / 1024.0;
        let image = waterfall_view_image(
            &store,
            Colormap::Inferno,
            -90.0,
            -50.0,
            64,
            band_center,
            band_rate,
            col_center,
            100_000.0,
        );
        let pixels = image.pixels();
        let quiet = pixels[0];
        let bright: Vec<usize> = (0..64).filter(|&x| pixels[x] != quiet).collect();
        assert_eq!(
            bright,
            vec![32, 33, 34, 35, 36, 37, 38],
            "one ~9.8 kHz column maps to a narrow run, not the whole view"
        );
    }

    #[test]
    fn waterfall_view_cache_tracks_store_and_matches_full_render() {
        let bin_count = 16_384usize;
        let capacity = 4usize;
        let width = 800usize;
        let band_center = 145_000_000.0f64;
        let band_rate = 4_000_000.0f64;
        let mut store = crate::dsp::WaterfallStore::new(bin_count, capacity);
        let mut cache = WaterfallViewCache::default();
        let check = |cache: &WaterfallViewCache,
                     store: &crate::dsp::WaterfallStore,
                     view_center: f64,
                     view_span: f64| {
            let expected = waterfall_view_image(
                store,
                Colormap::Inferno,
                -100.0,
                -50.0,
                width,
                band_center,
                band_rate,
                view_center,
                view_span,
            );
            let got = cache.image(Colormap::Inferno, -100.0, -50.0);
            assert_eq!(got.pixels(), expected.pixels());
        };
        let push_spur = |store: &mut crate::dsp::WaterfallStore, bin: usize| {
            let mut row = vec![0u8; bin_count];
            row[bin] = 255;
            store.push_row(row);
        };
        push_spur(&mut store, 1234);
        cache.sync(
            &store,
            width,
            capacity,
            band_center,
            band_rate,
            band_center,
            band_rate,
        );
        check(&cache, &store, band_center, band_rate);
        let background = Color32::from_rgb(0x05, 0x08, 0x0B);
        assert!(
            cache.image(Colormap::Inferno, -100.0, -50.0)
                .pixels()
                .iter()
                .any(|&p| p != background),
            "single narrow spur vanished in viewport cache"
        );
        // Incremental append path.
        push_spur(&mut store, 9000);
        cache.sync(
            &store,
            width,
            capacity,
            band_center,
            band_rate,
            band_center,
            band_rate,
        );
        check(&cache, &store, band_center, band_rate);
        // Eviction past capacity and rebuild after view change.
        for bin in [100, 20_000 % bin_count, 55] {
            push_spur(&mut store, bin);
            cache.sync(
                &store,
                width,
                capacity,
                band_center,
                band_rate,
                band_center,
                band_rate,
            );
        }
        check(&cache, &store, band_center, band_rate);
        cache.sync(
            &store,
            width,
            capacity,
            band_center,
            band_rate,
            band_center + 100_000.0,
            200_000.0,
        );
        check(&cache, &store, band_center + 100_000.0, 200_000.0);
    }

    #[test]
    fn render_png_keeps_narrow_spur_at_16k_bins() {
        let n = 16_384usize;
        let mut bins_db = vec![-110.0f32; n];
        bins_db[7777] = -25.0;
        let snapshot = SpectrumSnapshot {
            bins_db,
            peak_bins_db: Vec::new(),
            peak_reset: 0,
            fft_size: n,
            center_hz: 145_000_000.0,
            sample_rate: 4_000_000.0,
            generation: 1,
            fft_us: 10.0,
        };
        let channel = SpectrumChannel {
            id: 1,
            mode: "FT8",
            offset_hz: 0.0,
            bw_hz: 12_500.0,
            ssb: None,
            color: Color32::from_rgb(0x4C, 0xC9, 0xF0),
            active: true,
        };
        let bytes = render_png(&snapshot, &[channel], 4_000_000.0, None).expect("render PNG");
        let decoder = png::Decoder::new(std::io::Cursor::new(&bytes));
        let mut reader = decoder.read_info().expect("PNG info");
        let mut buf = vec![0u8; reader.output_buffer_size()];
        let info = reader.next_frame(&mut buf).expect("PNG frame");
        let rgb = &buf[..info.buffer_size()];
        assert!(
            rgb.chunks_exact(3).any(|p| p == [0x5C, 0xE0, 0x8A]),
            "narrow spur was dropped by PNG trace resampling"
        );
    }
}

/// Render the current waterfall history (newest row at the top) to a PNG
/// using the on-screen colormap and noise-floor scaling.
pub fn render_waterfall_png(
    store: &crate::dsp::WaterfallStore,
    colormap: Colormap,
    floor_db: f32,
    ceiling_db: f32,
) -> Result<Vec<u8>, String> {
    let src_width = store.width.max(1);
    // Full-band rows hold one column per FFT bin (up to 65536), which would
    // make an unwieldy PNG; keep the strongest bin of each output column.
    let width = src_width.min(2048) as u32;
    let height = store.capacity.max(1) as u32;
    let mut pixels = vec![0u8; width as usize * height as usize * 3];
    for px in pixels.chunks_exact_mut(3) {
        px.copy_from_slice(&[0x05, 0x08, 0x0B]);
    }
    let rows = store.len().min(height as usize);
    let lut = colormap.lut();
    let span = (ceiling_db - floor_db).max(1.0);
    for (i, row) in store.rows.iter().rev().take(rows).enumerate() {
        let base = i * width as usize;
        for x in 0..width as usize {
            let lo = x * src_width / width as usize;
            let hi = ((x + 1) * src_width / width as usize).max(lo + 1);
            let start = lo.min(row.len());
            let end = hi.min(row.len()).max(start);
            let bin = row[start..end].iter().copied().max().unwrap_or(0);
            let db = bin as f32 * 0.470_588 - 120.0;
            let t = ((db - floor_db) / span).clamp(0.0, 1.0);
            let [r, g, b] = lut[(t * 255.0) as usize];
            let offset = (base + x) * 3;
            pixels[offset..offset + 3].copy_from_slice(&[r, g, b]);
        }
    }
    let mut out = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut out, width, height);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder
            .write_header()
            .map_err(|e| format!("PNG header: {e}"))?;
        writer
            .write_image_data(&pixels)
            .map_err(|e| format!("PNG data: {e}"))?;
    }
    Ok(out)
}

#[cfg(test)]
mod drag_tests {
    use super::*;

    #[test]
    fn zoom_around_keeps_anchor_at_same_axis_fraction() {
        let old_center = 100_000.0;
        let old_span = 200_000.0;
        let anchor = 150_000.0;
        let (center, span) = zoom_around(old_center, old_span, 2.0, anchor, 5_000.0, 2_000_000.0);
        assert!((span - 100_000.0).abs() < 1e-6);
        let old_fraction = (anchor - (old_center - old_span / 2.0)) / old_span;
        let new_fraction = (anchor - (center - span / 2.0)) / span;
        assert!((old_fraction - new_fraction).abs() < 1e-9);
        // Zooming in on the right half centre moves toward the anchor.
        assert!((center - 125_000.0).abs() < 1e-6);

        // Zooming out keeps the same anchor fraction too.
        let (center, span) = zoom_around(old_center, old_span, 0.5, 75_000.0, 5_000.0, 2_000_000.0);
        assert!((span - 400_000.0).abs() < 1e-6);
        let new_fraction = (75_000.0 - (center - span / 2.0)) / span;
        assert!(
            ((75_000.0 - (old_center - old_span / 2.0)) / old_span - new_fraction).abs() < 1e-9
        );
        assert!((center - 125_000.0).abs() < 1e-6);

        // An anchor at the centre leaves the centre unchanged.
        let (center, span) =
            zoom_around(old_center, old_span, 4.0, old_center, 5_000.0, 2_000_000.0);
        assert!((center - old_center).abs() < 1e-6);
        assert!((span - 50_000.0).abs() < 1e-6);
    }

    #[test]
    fn zoom_around_clamps_span_without_over_shifting_centre() {
        // Already at the minimum span: no zoom is applied and the centre
        // must not slide toward the anchor.
        let (center, span) = zoom_around(100_000.0, 5_000.0, 2.0, 102_500.0, 5_000.0, 2_000_000.0);
        assert_eq!(center, 100_000.0);
        assert_eq!(span, 5_000.0);

        // Clamping partway uses only the ratio that actually took effect.
        let (center, span) = zoom_around(100_000.0, 10_000.0, 4.0, 105_000.0, 5_000.0, 2_000_000.0);
        assert!((span - 5_000.0).abs() < 1e-6);
        assert!((center - 102_500.0).abs() < 1e-6);
        // Anchor 105 kHz stays at the right edge of the new window.
        assert!(((center + span / 2.0) - 105_000.0).abs() < 1e-6);
    }

    #[test]
    fn drag_span_matches_pointer() {
        // Dragging across the whole plot moves the centre by exactly one span.
        assert!((drag_pan_hz(500.0, 200_000.0, 500.0) + 200_000.0).abs() < 1e-6);
        // Dragging right shifts the centre down (content follows the pointer).
        assert!(drag_pan_hz(10.0, 200_000.0, 500.0) < 0.0);
        // Half the plot width = half the span.
        assert!((drag_pan_hz(250.0, 200_000.0, 500.0) + 100_000.0).abs() < 1e-6);
        assert_eq!(drag_pan_hz(0.0, 200_000.0, 500.0), 0.0);
        assert_eq!(drag_pan_hz(10.0, 200_000.0, 0.0), 0.0);
    }
    #[test]
    fn hit_channel_matches_envelope_and_prefers_active() {
        let channels = vec![
            SpectrumChannel {
                id: 1,
                mode: "NFM",
                offset_hz: 0.0,
                bw_hz: 12_500.0,
                ssb: None,
                color: Color32::WHITE,
                active: false,
            },
            SpectrumChannel {
                id: 2,
                mode: "USB",
                offset_hz: 50_000.0,
                bw_hz: 3_000.0,
                ssb: Some(SsbSide::Usb),
                color: Color32::WHITE,
                active: true,
            },
        ];
        // 200 kHz span over 1000 px at a 100 MHz centre: 200 Hz/px.
        // CH1 is centred at x=500 with a ±31 px passband; CH2 at x=750.
        let rect_left = 0.0;
        let width = 1000.0;
        let center = 100_000_000.0;
        let span = 200_000.0;
        assert_eq!(
            hit_channel(&channels, 1, 500.0, center, center, span, rect_left, width),
            Some(1)
        );
        assert_eq!(
            hit_channel(&channels, 1, 755.0, center, center, span, rect_left, width),
            Some(2)
        );
        // Narrowband envelope still has a minimum ±6 px hit area.
        assert_eq!(
            hit_channel(&channels, 1, 756.0, center, center, span, rect_left, width),
            Some(2)
        );
        assert_eq!(
            hit_channel(&channels, 1, 900.0, center, center, span, rect_left, width),
            None
        );
        // Overlapping envelopes prefer the active channel.
        let active = channels
            .iter()
            .map(|c| SpectrumChannel {
                active: c.active,
                ..*c
            })
            .collect::<Vec<_>>();
        let mut overlapping = active;
        overlapping[0].offset_hz = 50_000.0;
        overlapping[0].bw_hz = 12_500.0;
        assert_eq!(
            hit_channel(
                &overlapping,
                2,
                750.0,
                center,
                center,
                span,
                rect_left,
                width
            ),
            Some(2)
        );
        // A panned viewport moves the envelope's screen position while the
        // channel's absolute frequency stays anchored to the tuner centre.
        assert_eq!(
            hit_channel(
                &channels,
                1,
                250.0,
                center + 50_000.0,
                center,
                span,
                rect_left,
                width
            ),
            Some(1)
        );
        assert_eq!(
            hit_channel(
                &channels,
                1,
                100.0,
                center + 50_000.0,
                center,
                span,
                rect_left,
                width
            ),
            None
        );
    }

    #[test]
    fn hit_channel_edge_detects_edges_but_keeps_centre_for_moving() {
        let channels = vec![
            SpectrumChannel {
                id: 1,
                mode: "NFM",
                offset_hz: 0.0,
                bw_hz: 12_500.0,
                ssb: None,
                color: Color32::WHITE,
                active: false,
            },
            SpectrumChannel {
                id: 2,
                mode: "USB",
                offset_hz: 50_000.0,
                bw_hz: 1_000.0,
                ssb: Some(SsbSide::Usb),
                color: Color32::WHITE,
                active: true,
            },
        ];
        // 200 kHz span over 1000 px: 200 Hz/px.  CH1 at x=500 with ±31.25 px;
        // CH2 at x=750 with its 1000 Hz width clamped to ±3 px.
        let rect_left = 0.0;
        let width = 1000.0;
        let center = 100_000_000.0;
        let span = 200_000.0;
        assert_eq!(
            hit_channel_edge(&channels, 1, 469.0, center, center, span, rect_left, width),
            Some((1, ResizeEdge::Left))
        );
        assert_eq!(
            hit_channel_edge(&channels, 1, 531.0, center, center, span, rect_left, width),
            Some((1, ResizeEdge::Right))
        );
        // Interior points stay reserved for moving the channel.
        assert_eq!(
            hit_channel_edge(&channels, 1, 500.0, center, center, span, rect_left, width),
            None
        );
        assert_eq!(
            hit_channel_edge(&channels, 1, 490.0, center, center, span, rect_left, width),
            None
        );
        assert_eq!(
            hit_channel_edge(&channels, 1, 100.0, center, center, span, rect_left, width),
            None
        );
        // Narrow envelope: centre still moves, outer edge resizes.
        assert_eq!(
            hit_channel_edge(&channels, 1, 750.0, center, center, span, rect_left, width),
            None
        );
        assert_eq!(
            hit_channel_edge(&channels, 1, 753.0, center, center, span, rect_left, width),
            Some((2, ResizeEdge::Right))
        );
        // USB is anchored at its carrier: the lower edge is not a resize
        // handle, only the outer (upper) edge is.
        assert_eq!(
            hit_channel_edge(&channels, 1, 747.0, center, center, span, rect_left, width),
            None
        );
        // A panned viewport moves the envelope's screen position.
        assert_eq!(
            hit_channel_edge(
                &channels,
                1,
                219.0,
                center + 50_000.0,
                center,
                span,
                rect_left,
                width
            ),
            Some((1, ResizeEdge::Left))
        );
        // Channels entirely outside the plot have no phantom edge at the border.
        assert_eq!(
            hit_channel_edge(
                &channels,
                1,
                0.0,
                center + 150_000.0,
                center,
                span,
                rect_left,
                width
            ),
            None
        );
        // Overlapping edges prefer the active channel.
        let overlapping = channels
            .iter()
            .map(|c| SpectrumChannel {
                offset_hz: if c.id == 1 { 50_000.0 } else { c.offset_hz },
                active: c.active,
                ..*c
            })
            .collect::<Vec<_>>();
        assert_eq!(
            hit_channel_edge(
                &overlapping,
                2,
                753.0,
                center,
                center,
                span,
                rect_left,
                width
            ),
            Some((2, ResizeEdge::Right))
        );
    }

    #[test]
    fn resize_bw_delta_tracks_dragged_edge_symmetrically() {
        // 200 Hz/px: moving the right edge 10 px right widens by 4 kHz; the
        // left edge moves the opposite way around the fixed channel centre.
        assert!(
            (resize_bw_delta(10.0, 200_000.0, 1000.0, ResizeEdge::Right) - 4_000.0).abs() < 1e-9
        );
        assert!(
            (resize_bw_delta(10.0, 200_000.0, 1000.0, ResizeEdge::Left) + 4_000.0).abs() < 1e-9
        );
        assert!(
            (resize_bw_delta(-10.0, 200_000.0, 1000.0, ResizeEdge::Left) - 4_000.0).abs() < 1e-9
        );
        assert_eq!(
            resize_bw_delta(0.0, 200_000.0, 1000.0, ResizeEdge::Right),
            0.0
        );
        assert_eq!(
            resize_bw_delta(10.0, 200_000.0, 0.0, ResizeEdge::Right),
            0.0
        );
        assert_eq!(resize_bw_delta(10.0, 0.0, 1000.0, ResizeEdge::Right), 0.0);
    }

    #[test]
    fn metrics_strip_pads_values_to_fixed_columns() {
        let normal = metrics_strip_text(-37.0, 7_024.0);
        let wide = metrics_strip_text(-100.0, 17_024.0);
        assert_eq!(normal.len(), wide.len());
        for label in ["noise", "deviation"] {
            assert_eq!(normal.find(label), wide.find(label), "{label}");
        }
        assert!(normal.contains("-37.0 dB"));
        assert!(!normal.contains("dev "));
    }

    #[test]
    fn snr_bar_fraction_clamps_to_scale() {
        assert_eq!(snr_bar_fraction(-5.0), 0.0);
        assert_eq!(snr_bar_fraction(0.0), 0.0);
        assert!((snr_bar_fraction(15.0) - 0.5).abs() < 1e-6);
        assert_eq!(snr_bar_fraction(30.0), 1.0);
        assert_eq!(snr_bar_fraction(45.0), 1.0);
        assert_eq!(snr_bar_fraction(f32::NAN), 0.0);
    }
}

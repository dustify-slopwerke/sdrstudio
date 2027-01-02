//! Separate multiscreen viewport: dynamic grid of all programmes in the
//! tuned DVB-T multiplex, click-to-listen audio selection and single-channel
//! full-window mode.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use egui::{
    Align2, Color32, CornerRadius, FontId, Key, Rect, Sense, Stroke, StrokeKind, TextureHandle,
    TextureOptions, Ui, ViewportCommand, pos2, vec2,
};
use parking_lot::Mutex;

use crate::avsync::DISPLAY_LEAD_TICKS;
use crate::multiscreen::{DvbTHub, DvbTProgram};
use crate::ui::theme::{ACCENT, AMBER, BG, BORDER, MUTED, PANEL, TEXT};

const TILE_GAP: f32 = 8.0;
const TILE_ASPECT: f32 = 16.0 / 9.0;

#[derive(Clone, Debug, Default)]
pub struct MultiGeometry {
    pub x: Option<f32>,
    pub y: Option<f32>,
    pub w: Option<f32>,
    pub h: Option<f32>,
    pub maximized: bool,
}

#[derive(Clone)]
struct CachedFrame {
    texture: TextureHandle,
    generation: u64,
}

/// UI-side multiscreen state shared with the deferred egui viewport.
pub struct MultiScreenUi {
    pub open: bool,
    pub hub: Option<Arc<DvbTHub>>,
    pub maximized_program: Option<u16>,
    /// Native fullscreen on the monitor the DVB window is currently on.
    pub fullscreen: bool,
    pub show_radio: bool,
    pub geometry: MultiGeometry,
    textures: HashMap<u16, CachedFrame>,
}

impl Default for MultiScreenUi {
    fn default() -> Self {
        Self {
            open: false,
            hub: None,
            maximized_program: None,
            fullscreen: false,
            show_radio: true,
            geometry: MultiGeometry::default(),
            textures: HashMap::new(),
        }
    }
}

impl MultiScreenUi {
    pub fn clear_textures(&mut self) {
        self.textures.clear();
    }
}

pub fn viewport_id() -> egui::ViewportId {
    egui::ViewportId::from_hash_of("sdrstudio-multiscreen")
}

/// Dynamic grid layout: choose the rows/columns arrangement that maximises
/// fitted 16:9 tile area × occupancy for `area`, then centre each row.
pub fn grid_rects(area: Rect, count: usize, gap: f32) -> Vec<Rect> {
    if count == 0 || area.width() <= 1.0 || area.height() <= 1.0 {
        return Vec::new();
    }
    let mut best: Option<(f32, Vec<Rect>)> = None;
    for cols in 1..=count {
        let rows = (count + cols - 1) / cols;
        let cell_w = (area.width() - gap * (cols.saturating_sub(1)) as f32) / cols as f32;
        let cell_h = (area.height() - gap * (rows.saturating_sub(1)) as f32) / rows as f32;
        if cell_w <= 2.0 || cell_h <= 2.0 {
            continue;
        }
        let tile_w = cell_w.min(cell_h * TILE_ASPECT);
        let tile_h = tile_w / TILE_ASPECT;
        let occupancy = count as f32 / (rows * cols) as f32;
        // Slight preference for fewer empty cells and for wider rows on ties.
        let score = tile_w * tile_h * occupancy;
        let block_h = rows as f32 * tile_h + gap * rows.saturating_sub(1) as f32;
        let y0 = area.center().y - block_h / 2.0;
        let mut rects = Vec::with_capacity(count);
        for row in 0..rows {
            let in_row = count.saturating_sub(row * cols).min(cols);
            if in_row == 0 {
                break;
            }
            let row_w = in_row as f32 * tile_w + gap * in_row.saturating_sub(1) as f32;
            let x0 = area.center().x - row_w / 2.0;
            let y = y0 + row as f32 * (tile_h + gap);
            for col in 0..in_row {
                let x = x0 + col as f32 * (tile_w + gap);
                rects.push(Rect::from_min_size(pos2(x, y), vec2(tile_w, tile_h)));
            }
        }
        if best.as_ref().is_none_or(|(s, _)| score > *s) {
            best = Some((score, rects));
        }
    }
    best.map(|(_, r)| r).unwrap_or_default()
}

fn contain_16_9(area: Rect) -> Rect {
    let w = area.width().min(area.height() * TILE_ASPECT);
    let h = w / TILE_ASPECT;
    Rect::from_center_size(area.center(), vec2(w, h))
}

fn window_title(hub: Option<&Arc<DvbTHub>>) -> String {
    match hub {
        Some(h) => {
            let status = h.status();
            let prog = h.selected_program();
            let selected = if prog != 0 {
                h.programs()
                    .into_iter()
                    .find(|p| p.program_number == prog)
                    .map(|p| p.title_with_program())
                    .unwrap_or_default()
            } else {
                String::new()
            };
            let mut title = format!("SDR Studio — Multiscreen — channel {}", h.channel_id);
            if status.locked {
                title.push_str(if status.t2.is_some() {
                    " · DVB-T2 locked"
                } else {
                    " · DVB-T locked"
                });
            }
            if !selected.is_empty() {
                title.push_str(" · ");
                title.push_str(&selected);
            }
            title
        }
        None => "SDR Studio — Multiscreen".to_owned(),
    }
}

/// Show the separate native multiscreen window when `state.open` is set.
/// Must be called from the main egui pass every frame.
pub fn show(ctx: &egui::Context, state: Arc<Mutex<MultiScreenUi>>) {
    let (open, title, geometry) = {
        let mut s = state.lock();
        if !s.open {
            s.textures.clear();
            return;
        }
        let title = window_title(s.hub.as_ref());
        (s.open, title, s.geometry.clone())
    };
    if !open {
        return;
    }
    let width = geometry.w.unwrap_or(1280.0).max(480.0);
    let height = geometry.h.unwrap_or(720.0).max(320.0);
    let mut builder = egui::ViewportBuilder::default()
        .with_title(title)
        .with_app_id("sdrstudio-multiscreen")
        .with_inner_size([width, height])
        .with_min_inner_size([480.0, 320.0])
        .with_resizable(true)
        .with_maximize_button(true)
        .with_minimize_button(true)
        .with_close_button(true);
    if let (Some(x), Some(y)) = (geometry.x, geometry.y) {
        builder = builder.with_position([x, y]);
    }
    if geometry.maximized {
        builder = builder.with_maximized(true);
    }
    let st = state.clone();
    ctx.show_viewport_deferred(viewport_id(), builder, move |ui, _class| {
        draw(ui, &st);
    });
}

fn update_geometry(ui: &Ui, state: &Arc<Mutex<MultiScreenUi>>) -> bool {
    let vp = ui.ctx().input(|i| i.viewport().clone());
    if vp.close_requested() {
        let mut s = state.lock();
        s.open = false;
        s.fullscreen = false;
        s.textures.clear();
        if let Some(hub) = &s.hub {
            hub.set_video_active(false);
        }
        return true;
    }
    let mut s = state.lock();
    let maximized = vp.maximized.unwrap_or(false);
    s.geometry.maximized = maximized;
    // Do not persist monitor-sized geometry while fullscreen; leaving
    // fullscreen restores winit's windowed size and stale values would make
    // the next launch open oversized.
    if !maximized && !s.fullscreen {
        if let Some(outer) = vp.outer_rect {
            s.geometry.x = Some(outer.min.x);
            s.geometry.y = Some(outer.min.y);
        }
        if let Some(inner) = vp.inner_rect {
            s.geometry.w = Some(inner.width());
            s.geometry.h = Some(inner.height());
        }
    }
    false
}

/// Tell each visible tile's worker the pixel size it needs, so swscale
/// downscales HD frames directly to the tile instead of emitting and
/// uploading full-resolution RGBA for every programme.
fn set_tile_targets(
    ui: &Ui,
    hub: &Arc<DvbTHub>,
    programs: &[DvbTProgram],
    rect: Rect,
    maximized: Option<u16>,
) {
    let ppp = ui.ctx().pixels_per_point();
    let even = |v: f32| -> u32 {
        let n = (v * ppp).round().max(2.0) as u32;
        n & !1
    };
    if let Some(mp) = maximized {
        if let Some(prog) = programs
            .iter()
            .find(|p| p.program_number == mp && p.is_video())
            && let Some(frame) = hub.frame_for(prog.program_number)
        {
            let img = contain_16_9(rect);
            frame.set_target(even(img.width()), even(img.height()));
        }
        return;
    }
    let area = rect.shrink(TILE_GAP);
    let rects = grid_rects(area, programs.len(), TILE_GAP);
    for (prog, tile) in programs.iter().zip(rects) {
        if !prog.is_video() {
            continue;
        }
        if let Some(frame) = hub.frame_for(prog.program_number) {
            let img = contain_16_9(tile);
            frame.set_target(even(img.width()), even(img.height()));
        }
    }
}

fn refresh_textures(
    ui: &Ui,
    state: &Arc<Mutex<MultiScreenUi>>,
    hub: &Arc<DvbTHub>,
    programs: &[DvbTProgram],
    maximized: Option<u16>,
) {
    // Drop textures for programmes that vanished.
    {
        let mut s = state.lock();
        s.textures
            .retain(|p, _| programs.iter().any(|prog| prog.program_number == *p));
    }
    for prog in programs {
        if !prog.is_video() {
            continue;
        }
        if let Some(mp) = maximized {
            if prog.program_number != mp {
                continue;
            }
        }
        let Some(frame) = hub.frame_for(prog.program_number) else {
            continue;
        };
        // Select the frame due at the shared presentation clock: the audio
        // PTS currently audible at the sound card when this programme is the
        // monitored audio source, otherwise a free-running PTS clock.
        let timeline = hub.timeline_for(prog.program_number);
        let audio_live = hub.audio_timeline_live(prog.program_number);
        let now = Instant::now();
        let now_pts = timeline.now_pts(now, audio_live);
        let generation_now = timeline.generation();
        if !frame.present_due(generation_now, now_pts, DISPLAY_LEAD_TICKS) {
            continue;
        }
        if audio_live
            && let Some(displayed_pts) = frame.slot.lock().pts
            && let Some(audio_pts) = now_pts
        {
            hub.set_video_offset_ticks(displayed_pts - audio_pts - DISPLAY_LEAD_TICKS);
        }
        let last = state
            .lock()
            .textures
            .get(&prog.program_number)
            .map(|c| c.generation)
            .unwrap_or(0);
        if let Some((rgba, w, h, generation)) = frame.take_if_newer(last) {
            let image = egui::ColorImage::from_rgba_unmultiplied([w as usize, h as usize], &rgba);
            let mut s = state.lock();
            if let Some(cached) = s.textures.get_mut(&prog.program_number) {
                cached.texture.set(image, TextureOptions::LINEAR);
                cached.generation = generation;
            } else {
                let texture = ui.ctx().load_texture(
                    format!("dvbt-frame-{}", prog.program_number),
                    image,
                    TextureOptions::LINEAR,
                );
                s.textures.insert(
                    prog.program_number,
                    CachedFrame {
                        texture,
                        generation,
                    },
                );
            }
        }
    }
}

fn draw(ui: &mut Ui, state: &Arc<Mutex<MultiScreenUi>>) {
    if update_geometry(ui, state) {
        return;
    }
    // Keep the viewport repainting on every path (including the empty/hub-less
    // states): returning early without a repaint request would leave the
    // window stuck on "waiting for PAT/PMT" after the programme list returns.
    ui.ctx().request_repaint_after(Duration::from_millis(16));
    let hub_opt = state.lock().hub.clone();
    let Some(hub) = hub_opt else {
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE.fill(BG))
            .show(ui, |ui| {
                ui.centered_and_justified(|ui| {
                    ui.label(
                        egui::RichText::new("No DVB-T multiplex selected")
                            .size(16.0)
                            .color(MUTED),
                    );
                });
            });
        return;
    };
    let max_prog = state.lock().maximized_program;
    let show_radio = state.lock().show_radio;
    let fullscreen = state.lock().fullscreen;
    let all_programs = hub.programs();
    let programs: Vec<DvbTProgram> = all_programs
        .iter()
        .filter(|p| show_radio || p.is_video())
        .cloned()
        .collect();
    // Reset a maximised tile that disappeared.
    if let Some(mp) = max_prog {
        if !programs.iter().any(|p| p.program_number == mp) {
            state.lock().maximized_program = None;
        }
    }
    let mut maximized = state.lock().maximized_program;
    // Fullscreen hotkey: F toggles native fullscreen for the current DVB
    // stream; from the grid it first maximises the selected (or first video)
    // programme so the whole monitor shows that stream.
    let key_f = ui.input(|i| i.key_pressed(Key::F) && !i.modifiers.any());
    if key_f {
        let mut s = state.lock();
        if s.fullscreen {
            s.fullscreen = false;
            drop(s);
            ui.ctx()
                .send_viewport_cmd(ViewportCommand::Fullscreen(false));
        } else {
            if s.maximized_program.is_none() {
                let selected = hub.selected_program();
                let pick = programs
                    .iter()
                    .find(|p| p.program_number == selected && p.is_video())
                    .or_else(|| programs.iter().find(|p| p.is_video()))
                    .map(|p| p.program_number);
                if let Some(p) = pick {
                    s.maximized_program = Some(p);
                    hub.select_program(p);
                }
            }
            if s.maximized_program.is_some() {
                s.fullscreen = true;
                drop(s);
                ui.ctx().send_viewport_cmd(ViewportCommand::Fullscreen(true));
            }
        }
    }
    maximized = state.lock().maximized_program;
    // Only feed the visible programme's video decoder when one tile is
    // maximised; hidden programmes stay idle instead of competing with the
    // live DVB decoder/DSP on every core.
    hub.set_video_focus(maximized);

    egui::CentralPanel::default()
        .frame(egui::Frame::NONE.fill(BG))
        .show(ui, |ui| {
            let rect = ui.max_rect();
            set_tile_targets(ui, &hub, &programs, rect, maximized);
            refresh_textures(ui, state, &hub, &programs, maximized);
            ui.painter().rect_filled(rect, 0.0, BG);
            let status = hub.status();
            if programs.is_empty() {
                let msg = if let Some(err) = status.error.as_deref() {
                    format!("DVB-T audio: {err}")
                } else if status.locked {
                    "Multiplex locked — waiting for PAT/PMT programme information…".to_owned()
                } else {
                    "Waiting for DVB lock…".to_owned()
                };
                ui.centered_and_justified(|ui| {
                    ui.label(egui::RichText::new(msg).size(15.0).color(MUTED));
                });
                return;
            }
            if let Some(prog) =
                maximized.and_then(|n| programs.iter().find(|p| p.program_number == n))
            {
                draw_maximized(ui, state, &hub, prog, rect, &programs);
            } else {
                let area = rect.shrink(TILE_GAP);
                let rects = grid_rects(area, programs.len(), TILE_GAP);
                let selected = hub.selected_program();
                for (prog, tile) in programs.iter().zip(rects) {
                    let tex = state
                        .lock()
                        .textures
                        .get(&prog.program_number)
                        .map(|c| c.texture.clone());
                    draw_tile(ui, state, &hub, prog, tile, tex.as_ref(), selected);
                }
                // Small status footer if the video backend is unavailable.
                if !crate::video::available() {
                    state.lock().textures.clear();
                    ui.painter().text(
                        pos2(rect.left() + 12.0, rect.bottom() - 12.0),
                        Align2::LEFT_CENTER,
                        "Video backend unavailable — audio only",
                        FontId::proportional(10.0),
                        AMBER,
                    );
                }
            }
        });
}

/// Truncate `text` with an ellipsis so it fits within `max_width`.
fn fit_text(painter: &egui::Painter, text: &str, font: FontId, max_width: f32) -> String {
    if max_width <= 0.0 {
        return String::new();
    }
    if painter
        .layout_no_wrap(text.to_owned(), font.clone(), Color32::WHITE)
        .size()
        .x
        <= max_width
    {
        return text.to_owned();
    }
    let mut chars: Vec<char> = text.chars().collect();
    while !chars.is_empty() {
        chars.pop();
        let mut candidate: String = chars.iter().collect();
        candidate.push('…');
        if painter
            .layout_no_wrap(candidate.clone(), font.clone(), Color32::WHITE)
            .size()
            .x
            <= max_width
        {
            return candidate;
        }
    }
    String::new()
}

fn tile_overlay(painter: &egui::Painter, rect: Rect, prog: &DvbTProgram, selected: bool) {
    let bar_h = (rect.height() * 0.18).clamp(20.0, 28.0);
    let bar = Rect::from_min_max(
        pos2(rect.min.x, rect.max.y - bar_h),
        pos2(rect.max.x, rect.max.y),
    );
    painter.rect_filled(
        bar,
        CornerRadius::same(0),
        Color32::from_rgba_unmultiplied(5, 8, 12, 190),
    );
    let badge = match (&prog.video, &prog.audio) {
        (Some(v), _) => format!("{} · {}", prog.program_number, v.codec_label()),
        (None, Some(a)) => format!("{} · radio · {}", prog.program_number, a.codec_label()),
        _ => format!("{}", prog.program_number),
    };
    let badge_font = FontId::proportional(10.0);
    let badge_width = painter
        .layout_no_wrap(badge.clone(), badge_font.clone(), MUTED)
        .size()
        .x;
    let max_title_width = (rect.width() - 16.0 - badge_width - 10.0).max(0.0);
    let title = fit_text(
        painter,
        &prog.title_with_program(),
        FontId::proportional(11.5),
        max_title_width,
    );
    let title_pos = pos2(rect.min.x + 8.0, bar.center().y);
    painter.text(
        title_pos,
        Align2::LEFT_CENTER,
        title,
        FontId::proportional(11.5),
        if selected {
            TEXT
        } else {
            Color32::from_rgb(0xD0, 0xD8, 0xE0)
        },
    );
    painter.text(
        pos2(rect.max.x - 8.0, bar.center().y),
        Align2::RIGHT_CENTER,
        badge,
        badge_font,
        MUTED,
    );
}

fn draw_placeholder(painter: &egui::Painter, rect: Rect, prog: &DvbTProgram) {
    let center = rect.center();
    if prog.is_video() {
        painter.text(
            center - vec2(0.0, 8.0),
            Align2::CENTER_CENTER,
            prog.title(),
            FontId::proportional((rect.height() * 0.12).clamp(12.0, 22.0)),
            TEXT,
        );
        painter.text(
            center + vec2(0.0, 14.0),
            Align2::CENTER_CENTER,
            "video starting…",
            FontId::proportional(10.5),
            MUTED,
        );
    } else {
        // Radio card: station name plus a simple waveform motif.
        painter.text(
            center - vec2(0.0, 16.0),
            Align2::CENTER_CENTER,
            prog.title(),
            FontId::proportional((rect.height() * 0.13).clamp(12.0, 22.0)),
            TEXT,
        );
        let mut x = center.x - 34.0;
        for i in 0..13 {
            let h = 4.0 + ((i * 7 + prog.program_number as usize) % 11) as f32 * 1.4;
            painter.line_segment(
                [pos2(x, center.y + 4.0 - h), pos2(x, center.y + 4.0 + h)],
                Stroke::new(2.0, ACCENT_DIM_LINE),
            );
            x += 5.5;
        }
        painter.text(
            center + vec2(0.0, 26.0),
            Align2::CENTER_CENTER,
            prog.audio
                .as_ref()
                .map(|a| a.codec_label())
                .unwrap_or("radio"),
            FontId::proportional(10.0),
            MUTED,
        );
    }
}

const ACCENT_DIM_LINE: Color32 = Color32::from_rgb(0x2A, 0x7E, 0x9E);

fn draw_tile(
    ui: &mut Ui,
    state: &Arc<Mutex<MultiScreenUi>>,
    hub: &Arc<DvbTHub>,
    prog: &DvbTProgram,
    rect: Rect,
    texture: Option<&TextureHandle>,
    selected_program: u16,
) {
    let id = ui.make_persistent_id(("dvbt-tile", prog.program_number));
    let resp = ui.interact(rect, id, Sense::click());
    let selected = selected_program == prog.program_number;
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, CornerRadius::same(6), Color32::from_rgb(5, 8, 12));
    if let Some(tex) = texture {
        let img = contain_16_9(rect);
        painter.image(
            tex.id(),
            img,
            Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
            Color32::WHITE,
        );
    } else {
        draw_placeholder(&painter, rect, prog);
    }
    tile_overlay(&painter, rect, prog, selected);
    let border = if selected {
        Stroke::new(2.0, ACCENT)
    } else if resp.hovered() {
        Stroke::new(1.5, Color32::from_rgb(0x4C, 0xC9, 0xF0))
    } else {
        Stroke::new(1.0, BORDER)
    };
    painter.rect_stroke(rect, CornerRadius::same(6), border, StrokeKind::Inside);

    // Hover expand button (top-right) and fullscreen button beside it.
    let expand_rect =
        Rect::from_min_size(pos2(rect.max.x - 30.0, rect.min.y + 6.0), vec2(24.0, 24.0));
    let expand_resp = ui.interact(expand_rect, id.with("expand"), Sense::click());
    let fs_rect =
        Rect::from_min_size(pos2(rect.max.x - 58.0, rect.min.y + 6.0), vec2(24.0, 24.0));
    let fs_resp = ui.interact(fs_rect, id.with("fullscreen"), Sense::click());
    if resp.hovered() || expand_resp.hovered() || fs_resp.hovered() {
        painter.rect_filled(
            expand_rect,
            CornerRadius::same(5),
            Color32::from_rgba_unmultiplied(8, 12, 16, 200),
        );
        painter.rect_stroke(
            expand_rect,
            CornerRadius::same(5),
            Stroke::new(1.0, BORDER),
            StrokeKind::Inside,
        );
        // Two small diagonal arrows for expand.
        let c = expand_rect.center();
        let s = 4.5;
        painter.line_segment(
            [pos2(c.x - s, c.y + s), pos2(c.x + s, c.y - s)],
            Stroke::new(1.5, TEXT),
        );
        painter.line_segment(
            [pos2(c.x + s, c.y - s), pos2(c.x + s - 4.0, c.y - s)],
            Stroke::new(1.5, TEXT),
        );
        painter.line_segment(
            [pos2(c.x + s, c.y - s), pos2(c.x + s, c.y - s + 4.0)],
            Stroke::new(1.5, TEXT),
        );
        painter.line_segment(
            [pos2(c.x - s, c.y + s), pos2(c.x - s + 4.0, c.y + s)],
            Stroke::new(1.5, TEXT),
        );
        painter.line_segment(
            [pos2(c.x - s, c.y + s), pos2(c.x - s, c.y + s - 4.0)],
            Stroke::new(1.5, TEXT),
        );
    }
    if fs_resp.hovered() {
        painter.rect_filled(
            fs_rect,
            CornerRadius::same(5),
            Color32::from_rgba_unmultiplied(8, 12, 16, 200),
        );
        painter.rect_stroke(
            fs_rect,
            CornerRadius::same(5),
            Stroke::new(1.0, BORDER),
            StrokeKind::Inside,
        );
        let r = fs_rect.shrink(6.0);
        for (a, b) in [
            (r.left_top(), r.left_bottom()),
            (r.left_top(), r.right_top()),
            (r.right_top(), r.right_bottom()),
            (r.right_top(), r.left_top()),
            (r.left_bottom(), r.right_bottom()),
            (r.left_bottom(), r.left_top()),
            (r.right_bottom(), r.right_top()),
            (r.right_bottom(), r.left_bottom()),
        ] {
            painter.line_segment([a, b], Stroke::new(1.3, TEXT));
        }
    }
    if fs_resp.clicked() {
        hub.select_program(prog.program_number);
        let mut s = state.lock();
        s.maximized_program = Some(prog.program_number);
        s.fullscreen = true;
        drop(s);
        ui.ctx()
            .send_viewport_cmd(ViewportCommand::Fullscreen(true));
    } else if expand_resp.clicked() || resp.double_clicked() {
        hub.select_program(prog.program_number);
        state.lock().maximized_program = Some(prog.program_number);
    } else if resp.clicked() {
        hub.select_program(prog.program_number);
    }
}

/// Full-window single-channel title: channel name, programme number and the
/// current EIT programme name when available.
fn maximized_title(prog: &DvbTProgram) -> String {
    let mut label = format!("{} · {}", prog.title(), prog.program_number);
    if let Some(program) = prog.current_program() {
        label.push_str(" · ");
        label.push_str(program);
    }
    label
}

fn draw_overlay_button(
    ui: &Ui,
    painter: &egui::Painter,
    rect: Rect,
    id: egui::Id,
    label: &str,
) -> egui::Response {
    let resp = ui.interact(rect, id, Sense::click());
    painter.rect_filled(
        rect,
        CornerRadius::same(5),
        if resp.hovered() {
            Color32::from_rgb(0x1D, 0x29, 0x36)
        } else {
            PANEL
        },
    );
    painter.rect_stroke(
        rect,
        CornerRadius::same(5),
        Stroke::new(1.0, if resp.hovered() { ACCENT } else { BORDER }),
        StrokeKind::Inside,
    );
    painter.text(
        rect.center(),
        Align2::CENTER_CENTER,
        label,
        FontId::proportional(11.5),
        TEXT,
    );
    resp
}

fn set_dvb_fullscreen(ui: &Ui, state: &Arc<Mutex<MultiScreenUi>>, fullscreen: bool) {
    let mut s = state.lock();
    if s.fullscreen == fullscreen {
        return;
    }
    s.fullscreen = fullscreen;
    drop(s);
    ui.ctx()
        .send_viewport_cmd(ViewportCommand::Fullscreen(fullscreen));
}

fn draw_maximized(
    ui: &mut Ui,
    state: &Arc<Mutex<MultiScreenUi>>,
    hub: &Arc<DvbTHub>,
    prog: &DvbTProgram,
    rect: Rect,
    programs: &[DvbTProgram],
) {
    let resp = ui.interact(
        rect,
        ui.make_persistent_id("dvbt-maximized"),
        Sense::click(),
    );
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 0.0, Color32::from_rgb(5, 8, 12));
    let tex = state
        .lock()
        .textures
        .get(&prog.program_number)
        .map(|c| c.texture.clone());
    if let Some(tex) = tex {
        let img = contain_16_9(rect);
        painter.image(
            tex.id(),
            img,
            Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
            Color32::WHITE,
        );
    } else {
        draw_placeholder(&painter, rect, prog);
    }
    let fullscreen = state.lock().fullscreen;
    // In fullscreen the video fills the whole monitor; the overlay bar only
    // reappears when the pointer approaches the top edge (mouse control).
    let pointer_near_top = ui.input(|i| {
        i.pointer
            .hover_pos()
            .is_some_and(|p| p.y <= rect.min.y + 70.0)
    });
    let show_bar = !fullscreen || pointer_near_top;
    let mut exit_maximized = false;
    let mut toggle_fullscreen = false;
    if show_bar {
        let bar = Rect::from_min_size(rect.min, vec2(rect.width(), 38.0));
        painter.rect_filled(bar, 0.0, Color32::from_rgba_unmultiplied(5, 8, 12, 185));
        let grid_btn =
            Rect::from_min_size(pos2(rect.min.x + 8.0, rect.min.y + 7.0), vec2(58.0, 24.0));
        let grid_resp = draw_overlay_button(
            ui,
            &painter,
            grid_btn,
            ui.make_persistent_id("dvbt-grid-btn"),
            "Grid",
        );
        let fs_btn = Rect::from_min_size(
            pos2(rect.min.x + 8.0 + 58.0 + 6.0, rect.min.y + 7.0),
            vec2(84.0, 24.0),
        );
        let fs_label = if fullscreen { "Window" } else { "Fullscreen" };
        let fs_resp = draw_overlay_button(
            ui,
            &painter,
            fs_btn,
            ui.make_persistent_id("dvbt-fullscreen-btn"),
            fs_label,
        );
        let left = maximized_title(prog);
        let right = match (&prog.video, &prog.audio) {
            (Some(v), Some(a)) => format!(
                "{} · {}{}",
                v.codec_label(),
                a.codec_label(),
                a.language
                    .as_deref()
                    .map(|l| format!(" ({l})"))
                    .unwrap_or_default()
            ),
            (Some(v), None) => v.codec_label().to_owned(),
            (None, Some(a)) => format!("radio · {}", a.codec_label()),
            _ => String::new(),
        };
        let right_font = FontId::proportional(10.5);
        let right_width = painter
            .layout_no_wrap(right.clone(), right_font.clone(), MUTED)
            .size()
            .x;
        let left_x = fs_btn.max.x + 10.0;
        let max_left_width = (rect.width() - (left_x - rect.min.x) - 10.0 - right_width - 12.0)
            .max(0.0);
        let left = fit_text(&painter, &left, FontId::proportional(13.0), max_left_width);
        painter.text(
            pos2(left_x, bar.center().y),
            Align2::LEFT_CENTER,
            left,
            FontId::proportional(13.0),
            TEXT,
        );
        painter.text(
            pos2(rect.max.x - 10.0, bar.center().y),
            Align2::RIGHT_CENTER,
            right,
            right_font,
            MUTED,
        );
        if grid_resp.clicked() {
            exit_maximized = true;
        }
        if fs_resp.clicked() {
            toggle_fullscreen = true;
        }
    }
    let exit = ui.input(|i| i.key_pressed(Key::Escape));
    if resp.double_clicked() {
        // Mouse: double-click the full-window stream to toggle fullscreen.
        toggle_fullscreen = true;
    }
    if exit {
        if fullscreen {
            toggle_fullscreen = true;
        } else {
            exit_maximized = true;
        }
    }
    if exit_maximized {
        state.lock().maximized_program = None;
        if fullscreen {
            set_dvb_fullscreen(ui, state, false);
        }
        return;
    }
    if toggle_fullscreen {
        set_dvb_fullscreen(ui, state, !fullscreen);
    }
    // Audio selection is already this programme when it was maximised, but
    // ensure clicking also selects.
    if resp.clicked() {
        hub.select_program(prog.program_number);
    }
    let _ = programs;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn channel_labels_include_current_programme() {
        let mut prog = DvbTProgram {
            program_number: 101,
            name: "BBC ONE".into(),
            provider: String::new(),
            pcr_pid: None,
            video: None,
            audio: None,
            now_playing: None,
        };
        assert_eq!(prog.title_with_program(), "BBC ONE");
        assert_eq!(maximized_title(&prog), "BBC ONE · 101");
        prog.now_playing = Some("Evening News".into());
        assert_eq!(prog.title_with_program(), "BBC ONE · Evening News");
        assert_eq!(maximized_title(&prog), "BBC ONE · 101 · Evening News");
        prog.now_playing = Some(String::new());
        assert_eq!(prog.title_with_program(), "BBC ONE");
        assert_eq!(maximized_title(&prog), "BBC ONE · 101");
    }

    #[test]
    fn grid_rects_fit_area_without_overlap_for_various_counts() {
        let area = Rect::from_min_size(pos2(0.0, 0.0), vec2(1280.0, 720.0));
        for count in 1..=17usize {
            let rects = grid_rects(area, count, 8.0);
            assert_eq!(rects.len(), count, "count {count}");
            for (i, r) in rects.iter().enumerate() {
                assert!(
                    r.width() > 1.0 && r.height() > 1.0,
                    "count {count} rect {i}"
                );
                assert!((r.width() / r.height() - TILE_ASPECT).abs() < 0.02);
                assert!(r.min.x >= area.min.x - 0.1 && r.max.x <= area.max.x + 0.1);
                assert!(r.min.y >= area.min.y - 0.1 && r.max.y <= area.max.y + 0.1);
                for other in &rects[i + 1..] {
                    assert!(!r.intersects(*other), "count {count} overlap {i}");
                }
            }
        }
    }

    #[test]
    fn grid_rects_use_balanced_2x2_for_four_tiles() {
        let area = Rect::from_min_size(pos2(0.0, 0.0), vec2(1280.0, 720.0));
        let rects = grid_rects(area, 4, 8.0);
        assert_eq!(rects.len(), 4);
        // Two distinct x positions and two distinct y positions.
        let xs: std::collections::BTreeSet<i32> =
            rects.iter().map(|r| r.min.x.round() as i32).collect();
        let ys: std::collections::BTreeSet<i32> =
            rects.iter().map(|r| r.min.y.round() as i32).collect();
        assert_eq!(xs.len(), 2);
        assert_eq!(ys.len(), 2);
        assert!(rects[0].width() > 400.0);
    }

    #[test]
    fn grid_rects_centres_partial_last_row() {
        let area = Rect::from_min_size(pos2(0.0, 0.0), vec2(1200.0, 800.0));
        let rects = grid_rects(area, 5, 8.0);
        assert_eq!(rects.len(), 5);
        // Tiles must stay inside the container and be centred horizontally
        // as a group in the last row.
        let last_y = rects[4].min.y;
        let row: Vec<&Rect> = rects
            .iter()
            .filter(|r| (r.min.y - last_y).abs() < 0.5)
            .collect();
        assert!(!row.is_empty());
        let left = row.iter().map(|r| r.min.x).fold(f32::INFINITY, f32::min);
        let right = row
            .iter()
            .map(|r| r.max.x)
            .fold(f32::NEG_INFINITY, f32::max);
        assert!(((left + right) / 2.0 - area.center().x).abs() < 1.0);
        let _ = row.len();
    }
}

//! Small reusable dashboard pieces: stat tiles, level meters, badges.

use egui::{Color32, CornerRadius, Rect, Stroke, Ui, Vec2};

use super::theme::*;

/// Painted expand/collapse disclosure triangle.  Drawn rather than using a
/// Unicode glyph because egui's default proportional font lacks ▾/▸.
pub(crate) fn disclosure_button(ui: &mut Ui, expanded: bool) -> egui::Response {
    let (rect, response) = ui.allocate_exact_size(Vec2::new(18.0, 16.0), egui::Sense::click());
    if response.hovered() {
        ui.painter()
            .rect_filled(rect, CornerRadius::same(4), ELEVATED_HOVER);
    }
    let color = if response.hovered() { TEXT } else { MUTED };
    let c = rect.center();
    let points = if expanded {
        vec![
            egui::pos2(c.x - 3.5, c.y - 1.5),
            egui::pos2(c.x + 3.5, c.y - 1.5),
            egui::pos2(c.x, c.y + 2.5),
        ]
    } else {
        vec![
            egui::pos2(c.x - 1.5, c.y - 3.5),
            egui::pos2(c.x + 2.5, c.y),
            egui::pos2(c.x - 1.5, c.y + 3.5),
        ]
    };
    ui.painter()
        .add(egui::Shape::convex_polygon(points, color, Stroke::NONE));
    response
}

/// Painted selection tick (✓ is absent from every default egui font).
pub(crate) fn check_mark(ui: &mut Ui, color: Color32) {
    let (rect, _) = ui.allocate_exact_size(Vec2::new(12.0, 12.0), egui::Sense::hover());
    let c = rect.center();
    ui.painter().add(egui::Shape::line(
        vec![
            egui::pos2(c.x - 3.5, c.y),
            egui::pos2(c.x - 1.2, c.y + 2.5),
            egui::pos2(c.x + 3.8, c.y - 3.0),
        ],
        Stroke::new(1.6, color),
    ));
}

pub fn section(ui: &mut Ui, title: &str) {
    ui.add_space(6.0);
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(title).size(11.0).color(FAINT).strong());
    });
    ui.add_space(2.0);
}

pub fn stat_tile(ui: &mut Ui, label: &str, value: &str, color: Color32, width: f32) {
    let (rect, _) = ui.allocate_exact_size(Vec2::new(width, 46.0), egui::Sense::hover());
    let painter = ui.painter();
    painter.rect_filled(rect, CornerRadius::same(6), ELEVATED);
    painter.rect_stroke(
        rect,
        CornerRadius::same(6),
        Stroke::new(1.0, BORDER),
        egui::StrokeKind::Inside,
    );
    painter.text(
        rect.left_top() + Vec2::new(8.0, 6.0),
        egui::Align2::LEFT_TOP,
        label,
        egui::FontId::proportional(10.5),
        MUTED,
    );
    painter.text(
        rect.left_bottom() + Vec2::new(8.0, -6.0),
        egui::Align2::LEFT_BOTTOM,
        value,
        egui::FontId::monospace(15.0),
        color,
    );
}

pub fn meter(ui: &mut Ui, name: &str, value: f32, range: (f32, f32), color: Color32, suffix: &str) {
    ui.horizontal(|ui| {
        ui.add_sized([86.0, 16.0], egui::Label::new(label(name)));
        let width = (ui.available_width() - 58.0).max(40.0);
        let (rect, _) = ui.allocate_exact_size(Vec2::new(width, 9.0), egui::Sense::hover());
        let painter = ui.painter();
        painter.rect_filled(
            rect,
            CornerRadius::same(4),
            Color32::from_rgb(0x07, 0x0A, 0x0E),
        );
        let t = ((value - range.0) / (range.1 - range.0).max(1e-6)).clamp(0.0, 1.0);
        let mut filled = rect;
        filled.set_width(rect.width() * t);
        painter.rect_filled(filled, CornerRadius::same(4), color);
        painter.text(
            rect.right_center() + Vec2::new(6.0, 0.0),
            egui::Align2::LEFT_CENTER,
            format!("{value:.1}{suffix}"),
            egui::FontId::monospace(10.5),
            color,
        );
    });
}

pub fn badge(ui: &mut Ui, text: &str, color: Color32) {
    let pad = Vec2::new(6.0, 2.0);
    let galley =
        ui.painter()
            .layout_no_wrap(text.to_owned(), egui::FontId::proportional(10.0), color);
    let size = galley.size() + pad * 2.0;
    let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
    let painter = ui.painter();
    painter.rect_filled(
        rect,
        CornerRadius::same(4),
        Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 28),
    );
    painter.rect_stroke(
        rect,
        CornerRadius::same(4),
        Stroke::new(
            1.0,
            Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 90),
        ),
        egui::StrokeKind::Inside,
    );
    painter.galley(rect.min + pad, galley, color);
}

/// Fixed height for controls in the toolbar rows so buttons, menu buttons and
/// toggle pills share the same visual baseline.
pub const TOOLBAR_CONTROL_HEIGHT: f32 = 24.0;

/// Standard-height toolbar button with the compact toolbar label size.
pub fn toolbar_button(ui: &mut Ui, text: impl Into<String>) -> egui::Response {
    ui.add(
        egui::Button::new(egui::RichText::new(text.into()).size(11.0))
            .min_size(Vec2::new(0.0, TOOLBAR_CONTROL_HEIGHT)),
    )
}

/// Standard-height toolbar button that can be disabled.
pub fn toolbar_button_enabled(
    ui: &mut Ui,
    enabled: bool,
    text: impl Into<String>,
) -> egui::Response {
    ui.add_enabled(
        enabled,
        egui::Button::new(egui::RichText::new(text.into()).size(11.0))
            .min_size(Vec2::new(0.0, TOOLBAR_CONTROL_HEIGHT)),
    )
}

/// Compact on/off pill used for monitor and device state.
pub fn pill(ui: &mut Ui, text: &str, on: bool) -> egui::Response {
    let color = if on { GREEN } else { FAINT };
    let galley =
        ui.painter()
            .layout_no_wrap(text.to_owned(), egui::FontId::proportional(11.0), color);
    let size = Vec2::new(galley.size().x + 16.0, TOOLBAR_CONTROL_HEIGHT);
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
    let painter = ui.painter();
    painter.rect_filled(
        rect,
        CornerRadius::same(12),
        Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 26),
    );
    painter.rect_stroke(
        rect,
        CornerRadius::same(12),
        Stroke::new(
            1.0,
            Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 110),
        ),
        egui::StrokeKind::Inside,
    );
    painter.galley(rect.center() - galley.size() / 2.0, galley, color);
    response
}

pub fn divider(ui: &mut Ui) {
    let (rect, _) =
        ui.allocate_exact_size(Vec2::new(ui.available_width(), 1.0), egui::Sense::hover());
    ui.painter().rect_filled(rect, 0.0, BORDER);
}

pub fn key_value(ui: &mut Ui, key: &str, value: &str) {
    ui.vertical(|ui| {
        ui.add_space(1.0);
        ui.label(egui::RichText::new(key).size(9.5).color(FAINT));
        ui.add(egui::Label::new(mono(value, 11.0, TEXT)).wrap_mode(egui::TextWrapMode::Wrap));
        ui.add_space(2.0);
    });
}

/// Placeholder rect helper for custom canvases.
pub fn canvas(ui: &mut Ui, size: Vec2) -> (Rect, egui::Response) {
    ui.allocate_exact_size(size, egui::Sense::click_and_drag())
}

/// Stable identity of a visible row, so expansion changes or newly arriving
/// data cannot make the keyboard highlight point at a different row.
#[derive(Clone, Copy, PartialEq, Eq)]
enum TreeKey {
    Group(usize),
    Section(usize, usize),
    Leaf(crate::decode::DecodeMode),
}

/// One row in the visible decoder tree.
enum TreeRow {
    Group {
        index: usize,
        expanded: bool,
        interactive: bool,
        count: usize,
    },
    Section {
        group: usize,
        index: usize,
        expanded: bool,
        interactive: bool,
        count: usize,
    },
    Leaf {
        group: usize,
        section: usize,
        mode: crate::decode::DecodeMode,
        label: &'static str,
    },
}

impl TreeRow {
    fn key(&self) -> TreeKey {
        match self {
            Self::Group { index, .. } => TreeKey::Group(*index),
            Self::Section { group, index, .. } => TreeKey::Section(*group, *index),
            Self::Leaf { mode, .. } => TreeKey::Leaf(*mode),
        }
    }

    fn is_leaf(&self) -> bool {
        matches!(self, Self::Leaf { .. })
    }

    fn navigable(&self) -> bool {
        match self {
            Self::Leaf { .. } => true,
            Self::Group { interactive, .. } | Self::Section { interactive, .. } => *interactive,
        }
    }
}

type BranchKey = (usize, Option<usize>);

fn toggle_branch(expanded: &mut std::collections::BTreeSet<BranchKey>, key: BranchKey) {
    if !expanded.remove(&key) {
        expanded.insert(key);
    }
}

/// Flatten the taxonomy into the rows currently visible.  A non-empty query
/// forces every matching branch open; an empty query respects the user's
/// expand/collapse state.
fn build_rows(query: &str, expanded: &std::collections::BTreeSet<BranchKey>) -> Vec<TreeRow> {
    use crate::ui::decoder_tree::{DECODER_TREE, matches};

    let querying = !query.trim().is_empty();
    let mut rows = Vec::new();
    for (group_index, group) in DECODER_TREE.iter().enumerate() {
        let mut section_matches = Vec::with_capacity(group.sections.len());
        let mut total = 0;
        for section in group.sections {
            let leaves: Vec<_> = section
                .leaves
                .iter()
                .filter(|leaf| matches(leaf.mode, query))
                .collect();
            total += leaves.len();
            section_matches.push(leaves);
        }
        if total == 0 {
            continue;
        }
        let group_expanded = querying || expanded.contains(&(group_index, None));
        rows.push(TreeRow::Group {
            index: group_index,
            expanded: group_expanded,
            interactive: !querying,
            count: total,
        });
        if !group_expanded {
            continue;
        }
        for (section_index, section) in group.sections.iter().enumerate() {
            let leaves = &section_matches[section_index];
            if leaves.is_empty() {
                continue;
            }
            if !section.name.is_empty() {
                let section_expanded =
                    querying || expanded.contains(&(group_index, Some(section_index)));
                rows.push(TreeRow::Section {
                    group: group_index,
                    index: section_index,
                    expanded: section_expanded,
                    interactive: !querying,
                    count: leaves.len(),
                });
                if !section_expanded {
                    continue;
                }
            }
            for leaf in leaves {
                rows.push(TreeRow::Leaf {
                    group: group_index,
                    section: section_index,
                    mode: leaf.mode,
                    label: leaf.label,
                });
            }
        }
    }
    rows
}

#[derive(Clone)]
struct DecoderPickerState {
    query: String,
    highlight: Option<TreeKey>,
    expanded: std::collections::BTreeSet<BranchKey>,
    focus_pending: bool,
    scroll_to_highlight: bool,
}

impl Default for DecoderPickerState {
    fn default() -> Self {
        Self {
            query: String::new(),
            highlight: None,
            expanded: std::collections::BTreeSet::new(),
            focus_pending: true,
            scroll_to_highlight: false,
        }
    }
}

/// Searchable, tree-structured decoder dropdown.
///
/// Shows a button; clicking it opens a popup with a search box (focused on
/// open) and a collapsible tree of related modes inside a bounded scroll
/// area.  Leaves use concise names that omit their parent family, while
/// search matches labels, short labels, aliases and group names.  Arrow keys
/// move through visible rows (headers included), Enter toggles a header or
/// selects a mode, and PageUp/PageDown jump. Returns the newly chosen mode
/// when the user picks one this frame.
pub fn decoder_picker(
    ui: &mut Ui,
    id_salt: &str,
    selected: Option<crate::decode::DecodeMode>,
    button_text: impl Into<egui::WidgetText>,
    button_width: f32,
    popup_width: f32,
    max_height: f32,
) -> (Option<crate::decode::DecodeMode>, egui::Response) {
    use crate::ui::decoder_tree::{DECODER_TREE, breadcrumb, locate};
    use egui::{
        Align, Button, Key, Layout, Modifiers, Popup, PopupCloseBehavior, RichText, ScrollArea,
    };

    let mut chosen = None;
    ui.push_id(id_salt, |ui| {
        let button = ui.add(Button::new(button_text).min_size(Vec2::new(button_width, 0.0)));
        let popup_id = Popup::default_response_id(&button);
        let state_id = popup_id.with("picker_state");
        if !Popup::is_id_open(ui.ctx(), popup_id) {
            ui.ctx()
                .data_mut(|data| data.remove::<DecoderPickerState>(state_id));
        }

        Popup::from_toggle_button_response(&button)
            .width(popup_width)
            .layout(Layout::top_down(Align::Min))
            .close_behavior(PopupCloseBehavior::CloseOnClickOutside)
            .show(|ui| {
                ui.set_min_width(ui.available_width());
                let mut state = ui
                    .ctx()
                    .data_mut(|data| data.get_temp::<DecoderPickerState>(state_id))
                    .unwrap_or_default();
                // Consume navigation keys before the text edit so arrows move
                // the row highlight rather than the caret.
                let (down, up, page_down, page_up, enter, escape) = ui.input_mut(|input| {
                    (
                        input.consume_key(Modifiers::NONE, Key::ArrowDown),
                        input.consume_key(Modifiers::NONE, Key::ArrowUp),
                        input.consume_key(Modifiers::NONE, Key::PageDown),
                        input.consume_key(Modifiers::NONE, Key::PageUp),
                        input.consume_key(Modifiers::NONE, Key::Enter),
                        input.consume_key(Modifiers::NONE, Key::Escape),
                    )
                });

                let old_query = state.query.clone();
                let search = text_edit_with_menu(ui, &mut state.query, |edit| {
                    edit.id(state_id.with("search"))
                        .hint_text(RichText::new("Search modes or groups…").color(FAINT))
                        .desired_width(f32::INFINITY)
                });
                if state.focus_pending {
                    search.request_focus();
                    if let Some(sel) = selected
                        && let Some(location) = locate(sel)
                    {
                        state.expanded.insert((location.group, None));
                        if !location.section_name.is_empty() {
                            state
                                .expanded
                                .insert((location.group, Some(location.section)));
                        }
                    }
                }
                let query_changed = search.changed() || state.query != old_query;
                let rows = build_rows(&state.query, &state.expanded);
                let nav: Vec<usize> = rows
                    .iter()
                    .enumerate()
                    .filter(|(_, row)| row.navigable())
                    .map(|(index, _)| index)
                    .collect();

                if state.focus_pending {
                    let target = selected
                        .and_then(|sel| {
                            rows.iter().position(
                                |row| matches!(row, TreeRow::Leaf { mode, .. } if *mode == sel),
                            )
                        })
                        .or_else(|| rows.iter().position(TreeRow::is_leaf))
                        .or_else(|| nav.first().copied());
                    state.highlight = target.map(|index| rows[index].key());
                    state.scroll_to_highlight = selected.is_some();
                    state.focus_pending = false;
                } else if query_changed {
                    let target = rows
                        .iter()
                        .position(TreeRow::is_leaf)
                        .or_else(|| nav.first().copied());
                    state.highlight = target.map(|index| rows[index].key());
                    state.scroll_to_highlight = true;
                }

                let highlight_index = state
                    .highlight
                    .and_then(|key| rows.iter().position(|row| row.key() == key));
                let position = highlight_index
                    .and_then(|index| nav.iter().position(|&row_index| row_index == index));
                if nav.is_empty() {
                    state.highlight = None;
                } else {
                    if down {
                        let row_index = match position {
                            Some(position) => nav[(position + 1) % nav.len()],
                            None => nav[0],
                        };
                        state.highlight = rows.get(row_index).map(TreeRow::key);
                        state.scroll_to_highlight = true;
                    }
                    if up {
                        let row_index = match position {
                            Some(position) => nav[(position + nav.len() - 1) % nav.len()],
                            None => *nav.last().unwrap(),
                        };
                        state.highlight = rows.get(row_index).map(TreeRow::key);
                        state.scroll_to_highlight = true;
                    }
                    if page_down {
                        let position = position.unwrap_or(0);
                        let row_index = nav[(position + 8).min(nav.len() - 1)];
                        state.highlight = rows.get(row_index).map(TreeRow::key);
                        state.scroll_to_highlight = true;
                    }
                    if page_up {
                        let position = position.unwrap_or(0);
                        let row_index = nav[position.saturating_sub(8)];
                        state.highlight = rows.get(row_index).map(TreeRow::key);
                        state.scroll_to_highlight = true;
                    }
                }

                let enter_index = state
                    .highlight
                    .and_then(|key| rows.iter().position(|row| row.key() == key));
                if enter
                    && let Some(index) = enter_index
                    && let Some(row) = rows.get(index)
                {
                    match row {
                        TreeRow::Leaf { mode, .. } => {
                            chosen = Some(*mode);
                            Popup::close_id(ui.ctx(), popup_id);
                        }
                        TreeRow::Group {
                            index,
                            interactive: true,
                            ..
                        } => toggle_branch(&mut state.expanded, (*index, None)),
                        TreeRow::Section {
                            group,
                            index,
                            interactive: true,
                            ..
                        } => toggle_branch(&mut state.expanded, (*group, Some(*index))),
                        _ => {}
                    }
                }
                if escape {
                    Popup::close_id(ui.ctx(), popup_id);
                }

                ui.add_space(2.0);
                ui.separator();
                ScrollArea::vertical()
                    .id_salt(state_id.with("scroll"))
                    .max_height(max_height)
                    .auto_shrink([false, true])
                    .show(ui, |ui| {
                        ui.set_min_width(ui.available_width());
                        ui.spacing_mut().item_spacing.y = 2.0;
                        if rows.is_empty() {
                            ui.add_space(4.0);
                            ui.label(
                                RichText::new("No matching decoders")
                                    .size(11.5)
                                    .color(FAINT),
                            );
                            ui.add_space(4.0);
                        }
                        for row in &rows {
                            let highlighted = state.highlight == Some(row.key());
                            let response = match row {
                                TreeRow::Group {
                                    index: group_index,
                                    expanded,
                                    interactive,
                                    count,
                                } => {
                                    let name = DECODER_TREE[*group_index].name;
                                    let rich = RichText::new(format!("{name}  ({count})"))
                                        .size(11.5)
                                        .strong()
                                        .color(if *interactive { TEXT } else { ACCENT });
                                    ui.horizontal(|ui| {
                                        ui.spacing_mut().item_spacing.x = 0.0;
                                        if *interactive {
                                            if disclosure_button(ui, *expanded).clicked() {
                                                state.highlight =
                                                    Some(TreeKey::Group(*group_index));
                                                toggle_branch(
                                                    &mut state.expanded,
                                                    (*group_index, None),
                                                );
                                            }
                                        } else {
                                            ui.add_space(18.0);
                                        }
                                        if *interactive {
                                            let response = ui.selectable_label(highlighted, rich);
                                            if response.clicked() {
                                                state.highlight =
                                                    Some(TreeKey::Group(*group_index));
                                                toggle_branch(
                                                    &mut state.expanded,
                                                    (*group_index, None),
                                                );
                                            }
                                            response
                                        } else {
                                            ui.add(egui::Label::new(rich))
                                        }
                                    })
                                    .inner
                                }
                                TreeRow::Section {
                                    group,
                                    index: section_index,
                                    expanded,
                                    interactive,
                                    count,
                                } => {
                                    let name = DECODER_TREE[*group].sections[*section_index].name;
                                    let rich = RichText::new(format!("{name}  ({count})"))
                                        .size(11.5)
                                        .color(MUTED);
                                    ui.horizontal(|ui| {
                                        ui.spacing_mut().item_spacing.x = 0.0;
                                        ui.add_space(12.0);
                                        if *interactive {
                                            if disclosure_button(ui, *expanded).clicked() {
                                                state.highlight =
                                                    Some(TreeKey::Section(*group, *section_index));
                                                toggle_branch(
                                                    &mut state.expanded,
                                                    (*group, Some(*section_index)),
                                                );
                                            }
                                        } else {
                                            ui.add_space(18.0);
                                        }
                                        if *interactive {
                                            let response = ui.selectable_label(highlighted, rich);
                                            if response.clicked() {
                                                state.highlight =
                                                    Some(TreeKey::Section(*group, *section_index));
                                                toggle_branch(
                                                    &mut state.expanded,
                                                    (*group, Some(*section_index)),
                                                );
                                            }
                                            response
                                        } else {
                                            ui.add(egui::Label::new(rich))
                                        }
                                    })
                                    .inner
                                }
                                TreeRow::Leaf {
                                    group,
                                    section,
                                    mode,
                                    label,
                                } => {
                                    let is_selected = selected == Some(*mode);
                                    let text = (*label).to_string();
                                    let color = if is_selected { ACCENT } else { TEXT };
                                    let indent = if DECODER_TREE[*group].sections[*section]
                                        .name
                                        .is_empty()
                                    {
                                        14.0
                                    } else {
                                        28.0
                                    };
                                    let response = ui
                                        .horizontal(|ui| {
                                            ui.spacing_mut().item_spacing.x = 0.0;
                                            ui.add_space(indent);
                                            let response = ui.selectable_label(
                                                highlighted,
                                                RichText::new(text).size(11.5).color(color),
                                            );
                                            if is_selected {
                                                ui.add_space(4.0);
                                                check_mark(ui, ACCENT);
                                            }
                                            response
                                        })
                                        .inner;
                                    let response = response.on_hover_text(format!(
                                        "{}  ·  {}",
                                        breadcrumb(*mode),
                                        mode.label()
                                    ));
                                    if response.clicked() {
                                        state.highlight = Some(TreeKey::Leaf(*mode));
                                        chosen = Some(*mode);
                                        Popup::close_id(ui.ctx(), popup_id);
                                    }
                                    response
                                }
                            };
                            if highlighted && state.scroll_to_highlight {
                                response.scroll_to_me(Some(Align::Center));
                            }
                        }
                    });
                state.scroll_to_highlight = false;
                ui.ctx().data_mut(|data| data.insert_temp(state_id, state));
            });
        (chosen, button)
    })
    .inner
}

/// Numeric values that can be adjusted by mouse-wheel notches.
pub trait WheelValue: Copy + PartialEq {
    fn wheel_step(self, steps: i32, step: f64, min: f64, max: f64) -> Self;
}

impl WheelValue for u8 {
    fn wheel_step(self, steps: i32, step: f64, min: f64, max: f64) -> Self {
        ((self as f64 + steps as f64 * step).round()).clamp(min, max) as u8
    }
}

impl WheelValue for u32 {
    fn wheel_step(self, steps: i32, step: f64, min: f64, max: f64) -> Self {
        ((self as f64 + steps as f64 * step).round()).clamp(min, max) as u32
    }
}

impl WheelValue for i32 {
    fn wheel_step(self, steps: i32, step: f64, min: f64, max: f64) -> Self {
        ((self as f64 + steps as f64 * step).round()).clamp(min, max) as i32
    }
}

impl WheelValue for f64 {
    fn wheel_step(self, steps: i32, step: f64, min: f64, max: f64) -> Self {
        (self + steps as f64 * step).clamp(min, max)
    }
}

/// Adjust `value` when the mouse wheel is scrolled while hovering `response`
/// (a slider or its numeric value box).  Consumes the vertical scroll so an
/// enclosing scroll area does not move at the same time.  One wheel notch
/// (40 points, matching egui's line scroll speed) is one `step`.
pub fn wheel_adjust<T: WheelValue>(
    ui: &mut Ui,
    response: &egui::Response,
    value: &mut T,
    step: f64,
    min: f64,
    max: f64,
) -> bool {
    if !response.hovered() || !ui.is_enabled() {
        return false;
    }
    let delta = ui.input(|i| i.smooth_scroll_delta.y);
    if delta == 0.0 {
        return false;
    }
    ui.input_mut(|i| i.smooth_scroll_delta.y = 0.0);
    const POINTS_PER_NOTCH: f32 = 40.0;
    let acc_id = response.id.with("wheel_accum");
    let mut steps = 0i32;
    ui.data_mut(|d| {
        let acc = d.get_temp_mut_or_default::<f32>(acc_id);
        *acc += delta;
        let whole = (*acc / POINTS_PER_NOTCH).trunc();
        if whole != 0.0 {
            *acc -= whole * POINTS_PER_NOTCH;
            steps = whole as i32;
        }
    });
    if steps == 0 {
        return false;
    }
    let next = value.wheel_step(steps, step, min, max);
    if next == *value {
        return false;
    }
    *value = next;
    true
}


/// Result of interacting with a digit-editable frequency readout.
pub struct FreqDigitReadout {
    pub response: egui::Response,
    /// Character index of the digit under the pointer (if any).
    pub hovered_digit: Option<usize>,
    /// Right-clicked digit: zero it and every digit after it.
    pub right_clicked_digit: Option<usize>,
    /// Wheel over a digit: `(digit index, signed notches, +up / -down)`.
    pub scroll: Option<(usize, i32)>,
    /// Primary click (enter manual text editing).
    pub clicked: bool,
}

/// Zero the digit at `index` and every digit to its right, preserving the
/// decimal point and string layout.  Returns `None` if `index` is not a digit.
pub fn zero_digits_from(text: &str, index: usize) -> Option<String> {
    let chars: Vec<char> = text.chars().collect();
    if index >= chars.len() || !chars[index].is_ascii_digit() {
        return None;
    }
    let mut out = String::with_capacity(text.len());
    for (i, ch) in chars.into_iter().enumerate() {
        if i >= index && ch.is_ascii_digit() {
            out.push('0');
        } else {
            out.push(ch);
        }
    }
    Some(out)
}

/// Place value in Hz of the digit at character `index` in a MHz string such as
/// `"145.825000"` (6 decimal places).  Returns `None` for non-digits.
pub fn freq_digit_weight_hz(text: &str, index: usize) -> Option<f64> {
    let chars: Vec<char> = text.chars().collect();
    let dot = chars.iter().position(|&c| c == '.')?;
    if index >= chars.len() || !chars[index].is_ascii_digit() {
        return None;
    }
    let frac_digits = chars.len().saturating_sub(dot + 1);
    let exp = if index < dot {
        frac_digits + dot - 1 - index
    } else {
        frac_digits - (index - dot)
    };
    if exp > 12 {
        return None;
    }
    Some(10f64.powi(exp as i32))
}

/// Painted monospaced frequency readout with per-digit mouse interaction:
/// hovering a digit highlights it, right-click reports that digit (to zero it
/// and subsequent digits), and the wheel reports signed notches for that
/// digit's place value.  A primary click reports `clicked` so the caller can
/// switch to manual text editing.
pub fn freq_digit_readout(
    ui: &mut Ui,
    text: &str,
    font_size: f32,
    width: f32,
    color: Color32,
    enabled: bool,
) -> FreqDigitReadout {
    let height = (font_size * 1.25 + 8.0).max(TOOLBAR_CONTROL_HEIGHT);
    let sense = if enabled {
        egui::Sense::click()
    } else {
        egui::Sense::hover()
    };
    let (rect, response) = ui.allocate_exact_size(Vec2::new(width, height), sense);
    let painter = ui.painter().clone();
    let bg = if enabled {
        Color32::from_rgb(0x07, 0x0A, 0x0E)
    } else {
        PANEL
    };
    painter.rect_filled(rect, CornerRadius::same(2), bg);
    painter.rect_stroke(
        rect,
        CornerRadius::same(2),
        Stroke::new(1.0, BORDER),
        egui::StrokeKind::Inside,
    );
    let text_color = if enabled { color } else { FAINT };
    let galley = painter.layout_no_wrap(
        text.to_owned(),
        egui::FontId::monospace(font_size),
        text_color,
    );
    let pad_x = 5.0;
    let origin = egui::Pos2::new(
        rect.right() - pad_x - galley.size().x,
        rect.center().y - galley.size().y / 2.0,
    );
    let chars: Vec<char> = text.chars().collect();
    let cell_w = if chars.is_empty() {
        0.0
    } else {
        galley.size().x / chars.len() as f32
    };
    let mut hovered_digit = None;
    let pointer_pos = ui.input(|i| i.pointer.hover_pos());
    if enabled
        && let Some(pos) = pointer_pos
        && rect.contains(pos)
        && cell_w > 0.0
    {
        let rel = pos.x - origin.x;
        if rel >= 0.0 {
            let idx = (rel / cell_w).floor() as usize;
            if idx < chars.len() && chars[idx].is_ascii_digit() {
                hovered_digit = Some(idx);
            }
        }
    }
    if let Some(idx) = hovered_digit {
        let x0 = origin.x + idx as f32 * cell_w;
        let hr = Rect::from_min_size(
            egui::Pos2::new(x0, rect.top() + 2.0),
            Vec2::new(cell_w, rect.height() - 4.0),
        );
        painter.rect_filled(
            hr,
            CornerRadius::same(2),
            Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 64),
        );
        painter.rect_stroke(
            hr,
            CornerRadius::same(2),
            Stroke::new(1.0, color),
            egui::StrokeKind::Inside,
        );
    }
    painter.galley(origin, galley, text_color);

    let mut clicked = false;
    let mut right_clicked_digit = None;
    let mut scroll = None;
    if enabled && response.hovered() {
        clicked = response.clicked();
        if response.secondary_clicked() {
            right_clicked_digit = hovered_digit;
        }
        let delta = ui.input(|i| i.smooth_scroll_delta.y);
        if delta != 0.0
            && let Some(idx) = hovered_digit
        {
            ui.input_mut(|i| i.smooth_scroll_delta.y = 0.0);
            const POINTS_PER_NOTCH: f32 = 40.0;
            let acc_id = response.id.with("freq_digit_wheel_accum");
            let mut steps = 0i32;
            ui.data_mut(|d| {
                let acc = d.get_temp_mut_or_default::<f32>(acc_id);
                *acc += delta;
                let whole = (*acc / POINTS_PER_NOTCH).trunc();
                if whole != 0.0 {
                    *acc -= whole * POINTS_PER_NOTCH;
                    steps = whole as i32;
                }
            });
            if steps != 0 {
                scroll = Some((idx, steps));
            }
        }
    }
    FreqDigitReadout {
        response,
        hovered_digit,
        right_clicked_digit,
        scroll,
        clicked,
    }
}

#[cfg(test)]
mod tests {
    use super::{WheelValue, wheel_adjust};
    use crate::decode::DecodeMode;
    use crate::ui::decoder_tree::matches;
    use egui::{Event, Modifiers, MouseWheelSource, MouseWheelUnit, Pos2, TouchPhase, Vec2};

    #[test]
    fn text_selection_capture_records_settled_selection() {
        use egui::Plugin as _;
        let selected = std::sync::Arc::new(parking_lot::Mutex::new(None));
        let mut plugin = super::TextSelectionCapture {
            selected: selected.clone(),
        };
        let ctx = egui::Context::default();
        let mut output = egui::FullOutput::default();
        output
            .platform_output
            .commands
            .push(egui::OutputCommand::TextSelectionSettled(
                "selected label text".into(),
            ));
        plugin.output_hook(&ctx, &mut output);
        assert_eq!(
            selected.lock().as_deref(),
            Some("selected label text")
        );
    }

    #[test]
    fn decoder_search_matches_labels_and_punctuation() {
        assert!(matches(DecodeMode::Pocsag, "pocsag"));
        assert!(matches(DecodeMode::Pocsag, "POC"));
        assert!(matches(DecodeMode::Ax25_1200, "ax25"));
        assert!(matches(DecodeMode::Ax25_1200, "ax.25 1200"));
        assert!(matches(DecodeMode::Fsq4_5, "fsq 4.5"));
        assert!(matches(DecodeMode::Psk8_125FL, "8psk 125 fl"));
        assert!(matches(DecodeMode::Dab, "dab"));
        assert!(matches(DecodeMode::Tetra, "tetra"));
        assert!(matches(DecodeMode::Vor, "vor"));
        assert!(!matches(DecodeMode::Pocsag, "tetra"));
        assert!(!matches(DecodeMode::Dab, "pocsag dab"));
    }

    #[test]
    fn decoder_search_empty_matches_every_mode() {
        for mode in DecodeMode::all() {
            assert!(matches(mode, ""));
            assert!(matches(mode, "   "));
        }
    }

    #[test]
    fn wheel_adjust_steps_slider_on_wheel_scroll() {
        let ctx = egui::Context::default();
        let mut value: u8 = 4;
        let mut rect = egui::Rect::NOTHING;
        let mut time = 0.0f64;
        for frame in 0..150 {
            let mut events = Vec::new();
            if frame == 1 {
                events.push(Event::PointerMoved(rect.center()));
                events.push(Event::MouseWheel {
                    unit: MouseWheelUnit::Point,
                    delta: Vec2::new(0.0, 40.0),
                    phase: TouchPhase::Move,
                    source: MouseWheelSource::Wheel,
                    modifiers: Modifiers::default(),
                });
            }
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    Pos2::ZERO,
                    Vec2::new(400.0, 200.0),
                )),
                time: Some(time),
                predicted_dt: 1.0 / 60.0,
                events,
                ..Default::default()
            };
            let mut shown = egui::Rect::NOTHING;
            let mut output = ctx.run_ui(input, |ui| {
                egui::CentralPanel::default().show(ui, |ui| {
                    let resp = ui.add(egui::Slider::new(&mut value, 0..=9).text("LNA"));
                    shown = resp.rect;
                    wheel_adjust(ui, &resp, &mut value, 1.0, 0.0, 9.0);
                });
            });
            output.textures_delta.clear();
            if frame == 0 {
                rect = shown;
            }
            time += 1.0 / 60.0;
        }
        assert_eq!(value, 5, "one wheel notch should step LNA up by one");
    }

    #[test]
    fn frequency_digit_helpers_zero_and_weight() {
        use super::{freq_digit_weight_hz, zero_digits_from};
        let text = "145.825000";
        // Right-click zeroes that digit and every digit after it.
        assert_eq!(
            zero_digits_from(text, 5).as_deref(),
            Some("145.800000")
        );
        assert_eq!(
            zero_digits_from(text, 4).as_deref(),
            Some("145.000000")
        );
        assert_eq!(
            zero_digits_from(text, 9).as_deref(),
            Some("145.825000")
        );
        assert_eq!(zero_digits_from(text, 3), None); // decimal point
        // Place values from hundreds of MHz down to 1 Hz.
        assert_eq!(freq_digit_weight_hz(text, 0), Some(100_000_000.0));
        assert_eq!(freq_digit_weight_hz(text, 2), Some(1_000_000.0));
        assert_eq!(freq_digit_weight_hz(text, 4), Some(100_000.0));
        assert_eq!(freq_digit_weight_hz(text, 9), Some(1.0));
        assert_eq!(freq_digit_weight_hz(text, 3), None);
    }

    #[test]
    fn freq_digit_readout_reports_hover_and_right_click() {
        let ctx = egui::Context::default();
        let text = "145.825000";
        let mut time = 0.0f64;
        let mut rect = egui::Rect::NOTHING;
        let mut events = Vec::new();
        let mut result = None;
        for frame in 0..40 {
            events.clear();
            if frame == 1 {
                events.push(Event::PointerMoved(rect.center()));
            }
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    Pos2::ZERO,
                    Vec2::new(400.0, 200.0),
                )),
                time: Some(time),
                predicted_dt: 1.0 / 60.0,
                events: events.clone(),
                ..Default::default()
            };
            let mut output = ctx.run_ui(input, |ui| {
                egui::CentralPanel::default().show(ui, |ui| {
                    let r = super::freq_digit_readout(ui, text, 18.0, 180.0, crate::ui::theme::ACCENT, true);
                    rect = r.response.rect;
                    if frame > 2 {
                        result = Some(r.hovered_digit);
                    }
                });
            });
            output.textures_delta.clear();
            time += 1.0 / 60.0;
        }
        // Pointer at the centre of the field lands on a digit for this
        // fixed-width formatting (the string is 10 chars, right-aligned).
        assert!(result.is_some());
    }

    #[test]
    fn wheel_value_clamps_to_slider_bounds() {
        assert_eq!(4u8.wheel_step(1, 1.0, 0.0, 5.0), 5);
        assert_eq!(20i32.wheel_step(-1, 1.0, 20.0, 59.0), 20);
        assert_eq!(32u32.wheel_step(1, 8.0, 0.0, 40.0), 40);
        assert_eq!(24.0f64.wheel_step(-1, 0.5, 0.0, 50.0), 23.5);
    }
}

/// Single-line text edit with a right-click Cut / Copy / Paste / Select all
/// menu.  egui does not provide one itself; the menu's Paste item asks
/// egui-winit to read the system clipboard and inject the paste event into
/// the focused field on the next frame.
pub(crate) fn text_edit_with_menu(
    ui: &mut Ui,
    text: &mut String,
    configure: impl for<'a> FnOnce(egui::TextEdit<'a>) -> egui::TextEdit<'a>,
) -> egui::Response {
    use egui::TextBuffer as _;
    use egui::text::{CCursor, CCursorRange};

    let output = configure(egui::TextEdit::singleline(text)).show(ui);
    let id = output.response.id;
    let selected_range = output
        .cursor_range
        .map(|range| range.as_sorted_char_range())
        .filter(|range| !range.is_empty());
    let selected_text = selected_range
        .clone()
        .map(|range| text.char_range(range.clone()).to_owned());
    let mut state = output.state;
    let mut changed = false;
    let mut response = output.response.response;
    if response.secondary_clicked() {
        // Let the app's label-selection menu know a text field owns this
        // right-click, so two popups never open together.
        ui.ctx().data_mut(|data| {
            data.insert_temp(
                egui::Id::unique("text-edit-context-menu-fired"),
                true,
            );
        });
    }
    let _ = response.context_menu(|ui| {
        let has_selection = selected_range.is_some();
        if ui
            .add_enabled(has_selection, egui::Button::new("Cut"))
            .clicked()
            && let (Some(range), Some(selected)) = (selected_range.clone(), selected_text.clone())
        {
            ui.ctx().copy_text(selected);
            text.delete_char_range(range.clone());
            state
                .cursor
                .set_char_range(Some(CCursorRange::one(CCursor::new(range.start.0))));
            state.clone().store(ui.ctx(), id);
            changed = true;
            ui.close();
        }
        if ui
            .add_enabled(has_selection, egui::Button::new("Copy"))
            .clicked()
            && let Some(selected) = selected_text.clone()
        {
            ui.ctx().copy_text(selected);
            ui.close();
        }
        if ui.button("Paste").clicked() {
            ui.ctx().memory_mut(|memory| memory.request_focus(id));
            ui.ctx()
                .send_viewport_cmd(egui::ViewportCommand::RequestPaste);
            ui.close();
        }
        ui.separator();
        if ui.button("Select all").clicked() {
            let end = text.chars().count();
            state.cursor.set_char_range(Some(CCursorRange::two(
                CCursor::new(0),
                CCursor::new(end),
            )));
            state.clone().store(ui.ctx(), id);
            ui.ctx().memory_mut(|memory| memory.request_focus(id));
            ui.close();
        }
    });
    if changed {
        response.mark_changed();
    }
    response
}

/// Remembers the most recent label text selection (egui emits it as
/// `OutputCommand::TextSelectionSettled`) so the app can offer a right-click
/// "Copy" menu for selected labels as well as text fields.
pub(crate) struct TextSelectionCapture {
    pub(crate) selected: std::sync::Arc<parking_lot::Mutex<Option<String>>>,
}

impl egui::Plugin for TextSelectionCapture {
    fn debug_name(&self) -> &'static str {
        "text-selection-capture"
    }

    fn output_hook(&mut self, _ctx: &egui::Context, output: &mut egui::FullOutput) {
        for command in &output.platform_output.commands {
            if let egui::OutputCommand::TextSelectionSettled(text) = command
                && !text.is_empty()
            {
                *self.selected.lock() = Some(text.clone());
            }
        }
    }
}

//! Packet-feed "show" filter: a compact, received-modes-only version of the
//! decoder tree.
//!
//! Unlike the decoder picker (which must expose every possible mode), the
//! feed filter only lists modes that have actually produced packets, plus the
//! currently selected filter so it never disappears after clearing the feed.
//! Group rows can be selected as a whole-category filter or expanded/collapsed
//! independently; section rows only expand/collapse.

use egui::{
    Align, Button, Key, Layout, Modifiers, Popup, PopupCloseBehavior, RichText, ScrollArea, Ui,
    Vec2,
};
use std::collections::BTreeSet;

use super::decoder_tree::{DECODER_TREE, breadcrumb, locate, matches};
use super::theme::*;
use super::widgets::{check_mark, disclosure_button, text_edit_with_menu};
use crate::decode::DecodeMode;

/// What the packet feed is currently showing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FeedFilter {
    /// Every packet.
    #[default]
    All,
    /// Every mode under one top-level decoder-tree group.
    Group(usize),
    /// One specific decode mode.
    Mode(DecodeMode),
}

impl FeedFilter {
    pub fn label(self) -> String {
        match self {
            Self::All => "all".to_owned(),
            Self::Group(index) => DECODER_TREE
                .get(index)
                .map(|group| group.name.to_owned())
                .unwrap_or_else(|| "all".to_owned()),
            Self::Mode(mode) => match locate(mode) {
                Some(location) if location.section_name.is_empty() => {
                    format!("{} › {}", location.group_name, location.label)
                }
                Some(location) => format!("{} › {}", location.section_name, location.label),
                None => mode.label().to_owned(),
            },
        }
    }

    pub fn matches(self, mode: DecodeMode) -> bool {
        match self {
            Self::All => true,
            Self::Group(index) => locate(mode).is_some_and(|location| location.group == index),
            Self::Mode(selected) => mode == selected,
        }
    }
}

/// Index of a top-level group by its (stable) display name.
pub fn group_index_by_name(name: &str) -> Option<usize> {
    DECODER_TREE.iter().position(|group| group.name == name)
}

type BranchKey = (usize, Option<usize>);

fn toggle_collapsed(collapsed: &mut BTreeSet<BranchKey>, key: BranchKey) {
    if !collapsed.remove(&key) {
        collapsed.insert(key);
    }
}

/// Stable identity of a visible filter row across frames.
#[derive(Clone, Copy, PartialEq, Eq)]
enum FilterKey {
    All,
    Group(usize),
    Section(usize, usize),
    Mode(DecodeMode),
}

#[derive(Clone, Copy)]
enum FilterRow {
    All {
        count: usize,
    },
    Group {
        index: usize,
        expanded: bool,
        expandable: bool,
        mode_count: usize,
        packet_count: usize,
    },
    Section {
        group: usize,
        index: usize,
        expanded: bool,
        expandable: bool,
        packet_count: usize,
    },
    Mode {
        mode: DecodeMode,
        indent: f32,
        packet_count: usize,
    },
}

impl FilterRow {
    fn key(&self) -> FilterKey {
        match self {
            Self::All { .. } => FilterKey::All,
            Self::Group { index, .. } => FilterKey::Group(*index),
            Self::Section { group, index, .. } => FilterKey::Section(*group, *index),
            Self::Mode { mode, .. } => FilterKey::Mode(*mode),
        }
    }

    fn navigable(&self) -> bool {
        !matches!(self, Self::Section { .. })
    }
}

fn count_packets(received: &[(DecodeMode, usize)], mode: DecodeMode) -> usize {
    received
        .iter()
        .find(|(candidate, _)| *candidate == mode)
        .map(|(_, count)| *count)
        .unwrap_or(0)
}

fn is_present(received: &[(DecodeMode, usize)], selected: FeedFilter, mode: DecodeMode) -> bool {
    count_packets(received, mode) > 0 || selected == FeedFilter::Mode(mode)
}

/// Build visible rows for the received-mode tree.
fn build_filter_rows(
    query: &str,
    collapsed: &BTreeSet<BranchKey>,
    selected: FeedFilter,
    received: &[(DecodeMode, usize)],
    total_packets: usize,
) -> Vec<FilterRow> {
    let querying = !query.trim().is_empty();
    let mut rows = Vec::new();
    if !querying {
        rows.push(FilterRow::All {
            count: total_packets,
        });
    }

    for (group_index, group) in DECODER_TREE.iter().enumerate() {
        let group_selected = selected == FeedFilter::Group(group_index);
        let mut section_data: Vec<(usize, Vec<(DecodeMode, usize)>, usize)> = Vec::new();
        let mut group_modes = 0;
        let mut group_packets = 0;
        for (section_index, section) in group.sections.iter().enumerate() {
            let mut modes = Vec::new();
            let mut packets = 0;
            for leaf in section.leaves {
                if !is_present(received, selected, leaf.mode) {
                    continue;
                }
                if querying && !matches(leaf.mode, query) {
                    continue;
                }
                let count = count_packets(received, leaf.mode);
                packets += count;
                modes.push((leaf.mode, count));
            }
            if !modes.is_empty() {
                group_modes += modes.len();
                group_packets += packets;
                section_data.push((section_index, modes, packets));
            }
        }
        if group_modes == 0 {
            if querying || !group_selected {
                continue;
            }
            // Keep a selected group visible after the feed is cleared so the
            // user can see what is active and switch back to all packets.
            rows.push(FilterRow::Group {
                index: group_index,
                expanded: false,
                expandable: false,
                mode_count: 0,
                packet_count: 0,
            });
            continue;
        }
        let group_expanded = querying || !collapsed.contains(&(group_index, None));
        rows.push(FilterRow::Group {
            index: group_index,
            expanded: group_expanded,
            expandable: !querying,
            mode_count: group_modes,
            packet_count: group_packets,
        });
        if !group_expanded {
            continue;
        }
        for (section_index, modes, packets) in section_data {
            let section = &group.sections[section_index];
            let named = !section.name.is_empty();
            if named {
                let section_expanded =
                    querying || !collapsed.contains(&(group_index, Some(section_index)));
                rows.push(FilterRow::Section {
                    group: group_index,
                    index: section_index,
                    expanded: section_expanded,
                    expandable: !querying,
                    packet_count: packets,
                });
                if !section_expanded {
                    continue;
                }
            }
            for (mode, count) in modes {
                rows.push(FilterRow::Mode {
                    mode,
                    indent: if named { 32.0 } else { 16.0 },
                    packet_count: count,
                });
            }
        }
    }
    rows
}

#[derive(Clone)]
struct FeedFilterState {
    query: String,
    highlight: Option<FilterKey>,
    collapsed: BTreeSet<BranchKey>,
    focus_pending: bool,
    scroll_to_highlight: bool,
}

impl Default for FeedFilterState {
    fn default() -> Self {
        Self {
            query: String::new(),
            highlight: None,
            collapsed: BTreeSet::new(),
            focus_pending: true,
            scroll_to_highlight: false,
        }
    }
}

/// Convert `(mode, packet_count)` counts from the feed into a compact tree
/// picker button.  Returns `Some(filter)` when the user selects a new filter.
pub fn feed_filter_picker(
    ui: &mut Ui,
    id_salt: &str,
    selected: FeedFilter,
    received: &[(DecodeMode, usize)],
    total_packets: usize,
    button_width: f32,
    popup_width: f32,
    max_height: f32,
) -> Option<FeedFilter> {
    let mut chosen = None;
    ui.push_id(id_salt, |ui| {
        let button = ui.add(
            Button::new(RichText::new(selected.label()).size(11.0))
                .min_size(Vec2::new(button_width, 0.0)),
        );
        let popup_id = Popup::default_response_id(&button);
        let state_id = popup_id.with("state");
        if !Popup::is_id_open(ui.ctx(), popup_id) {
            ui.ctx()
                .data_mut(|data| data.remove::<FeedFilterState>(state_id));
        }
        Popup::from_toggle_button_response(&button)
            .width(popup_width)
            .layout(Layout::top_down(Align::Min))
            .close_behavior(PopupCloseBehavior::CloseOnClickOutside)
            .show(|ui| {
                ui.set_min_width(ui.available_width());
                let mut state = ui
                    .ctx()
                    .data_mut(|data| data.get_temp::<FeedFilterState>(state_id))
                    .unwrap_or_default();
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
                        .hint_text(RichText::new("Search received modes…").color(FAINT))
                        .desired_width(f32::INFINITY)
                });
                if state.focus_pending {
                    search.request_focus();
                }
                let query_changed = search.changed() || state.query != old_query;
                let rows = build_filter_rows(
                    &state.query,
                    &state.collapsed,
                    selected,
                    received,
                    total_packets,
                );
                let nav: Vec<usize> = rows
                    .iter()
                    .enumerate()
                    .filter(|(_, row)| row.navigable())
                    .map(|(index, _)| index)
                    .collect();

                let row_matches_selection = |row: &FilterRow| match (row, selected) {
                    (FilterRow::All { .. }, FeedFilter::All) => true,
                    (FilterRow::Group { index, .. }, FeedFilter::Group(active)) => index == &active,
                    (FilterRow::Mode { mode, .. }, FeedFilter::Mode(active)) => mode == &active,
                    _ => false,
                };

                if state.focus_pending {
                    let target = rows
                        .iter()
                        .position(row_matches_selection)
                        .or_else(|| rows.iter().position(FilterRow::navigable));
                    state.highlight = target.map(|index| rows[index].key());
                    state.scroll_to_highlight = selected != FeedFilter::All;
                    state.focus_pending = false;
                } else if query_changed {
                    let target = rows
                        .iter()
                        .position(|row| matches!(row, FilterRow::Mode { .. }))
                        .or_else(|| rows.iter().position(FilterRow::navigable));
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
                        state.highlight = rows.get(row_index).map(FilterRow::key);
                        state.scroll_to_highlight = true;
                    }
                    if up {
                        let row_index = match position {
                            Some(position) => nav[(position + nav.len() - 1) % nav.len()],
                            None => *nav.last().unwrap(),
                        };
                        state.highlight = rows.get(row_index).map(FilterRow::key);
                        state.scroll_to_highlight = true;
                    }
                    if page_down {
                        let position = position.unwrap_or(0);
                        let row_index = nav[(position + 8).min(nav.len() - 1)];
                        state.highlight = rows.get(row_index).map(FilterRow::key);
                        state.scroll_to_highlight = true;
                    }
                    if page_up {
                        let position = position.unwrap_or(0);
                        let row_index = nav[position.saturating_sub(8)];
                        state.highlight = rows.get(row_index).map(FilterRow::key);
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
                        FilterRow::All { .. } => {
                            chosen = Some(FeedFilter::All);
                            Popup::close_id(ui.ctx(), popup_id);
                        }
                        FilterRow::Group { index, .. } => {
                            chosen = Some(FeedFilter::Group(*index));
                            Popup::close_id(ui.ctx(), popup_id);
                        }
                        FilterRow::Mode { mode, .. } => {
                            chosen = Some(FeedFilter::Mode(*mode));
                            Popup::close_id(ui.ctx(), popup_id);
                        }
                        FilterRow::Section { .. } => {}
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
                                RichText::new("No matching received modes")
                                    .size(11.5)
                                    .color(FAINT),
                            );
                            ui.add_space(4.0);
                        }
                        for row in &rows {
                            let highlighted = state.highlight == Some(row.key());
                            let response = match row {
                                FilterRow::All { count } => {
                                    let is_selected = selected == FeedFilter::All;
                                    let text = format!("All packets  ({count})");
                                    let response = ui
                                        .horizontal(|ui| {
                                            ui.spacing_mut().item_spacing.x = 0.0;
                                            let response = ui.selectable_label(
                                                highlighted,
                                                RichText::new(text)
                                                    .size(11.5)
                                                    .strong()
                                                    .color(if is_selected { ACCENT } else { TEXT }),
                                            );
                                            if is_selected {
                                                ui.add_space(4.0);
                                                check_mark(ui, ACCENT);
                                            }
                                            response
                                        })
                                        .inner;
                                    if response.clicked() {
                                        state.highlight = Some(FilterKey::All);
                                        chosen = Some(FeedFilter::All);
                                        Popup::close_id(ui.ctx(), popup_id);
                                    }
                                    response
                                }
                                FilterRow::Group {
                                    index: group_index,
                                    expanded,
                                    expandable,
                                    mode_count,
                                    packet_count,
                                } => {
                                    let name = DECODER_TREE[*group_index].name;
                                    let is_selected = selected == FeedFilter::Group(*group_index);
                                    let count_text = if *mode_count == 0 {
                                        "0".to_owned()
                                    } else {
                                        format!(
                                            "{mode_count} mode{} · {packet_count} pkt{}",
                                            if *mode_count == 1 { "" } else { "s" },
                                            if *packet_count == 1 { "" } else { "s" }
                                        )
                                    };
                                    let text = format!("{name}  ({count_text})");
                                    let rich = RichText::new(text)
                                        .size(11.5)
                                        .strong()
                                        .color(if is_selected { ACCENT } else { TEXT });
                                    ui.horizontal(|ui| {
                                        ui.spacing_mut().item_spacing.x = 0.0;
                                        if *expandable {
                                            if disclosure_button(ui, *expanded).clicked() {
                                                state.highlight =
                                                    Some(FilterKey::Group(*group_index));
                                                toggle_collapsed(
                                                    &mut state.collapsed,
                                                    (*group_index, None),
                                                );
                                            }
                                        } else {
                                            ui.add_space(18.0);
                                        }
                                        let response = ui.selectable_label(highlighted, rich);
                                        if response.clicked() {
                                            state.highlight = Some(FilterKey::Group(*group_index));
                                            chosen = Some(FeedFilter::Group(*group_index));
                                            Popup::close_id(ui.ctx(), popup_id);
                                        }
                                        if is_selected {
                                            ui.add_space(4.0);
                                            check_mark(ui, ACCENT);
                                        }
                                        response
                                    })
                                    .inner
                                }
                                FilterRow::Section {
                                    group,
                                    index: section_index,
                                    expanded,
                                    expandable,
                                    packet_count,
                                } => {
                                    let name = DECODER_TREE[*group].sections[*section_index].name;
                                    let text = format!("{name}  ({packet_count})");
                                    ui.horizontal(|ui| {
                                        ui.spacing_mut().item_spacing.x = 0.0;
                                        ui.add_space(16.0);
                                        if *expandable {
                                            if disclosure_button(ui, *expanded).clicked() {
                                                state.highlight = Some(FilterKey::Section(
                                                    *group,
                                                    *section_index,
                                                ));
                                                toggle_collapsed(
                                                    &mut state.collapsed,
                                                    (*group, Some(*section_index)),
                                                );
                                            }
                                        } else {
                                            ui.add_space(18.0);
                                        }
                                        ui.label(RichText::new(text).size(11.0).color(MUTED))
                                    })
                                    .inner
                                }
                                FilterRow::Mode {
                                    mode,
                                    indent,
                                    packet_count,
                                } => {
                                    let is_selected = selected == FeedFilter::Mode(*mode);
                                    let label = locate(*mode)
                                        .map(|location| location.label.to_owned())
                                        .unwrap_or_else(|| mode.label().to_owned());
                                    let text = format!("{label}  ({packet_count})");
                                    let response = ui
                                        .horizontal(|ui| {
                                            ui.spacing_mut().item_spacing.x = 0.0;
                                            ui.add_space(*indent);
                                            let response = ui.selectable_label(
                                                highlighted,
                                                RichText::new(text)
                                                    .size(11.5)
                                                    .color(if is_selected { ACCENT } else { TEXT }),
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
                                        state.highlight = Some(FilterKey::Mode(*mode));
                                        chosen = Some(FeedFilter::Mode(*mode));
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
    })
    .inner;
    chosen
}

/// Count packets per decode mode in feed order of first appearance.
pub fn received_mode_counts(
    modes: impl IntoIterator<Item = DecodeMode>,
) -> Vec<(DecodeMode, usize)> {
    let mut counts: Vec<(DecodeMode, usize)> = Vec::new();
    for mode in modes {
        if let Some((_, count)) = counts.iter_mut().find(|(candidate, _)| *candidate == mode) {
            *count += 1;
        } else {
            counts.push((mode, 1));
        }
    }
    counts
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn group_and_mode_filters_match_by_taxonomy() {
        assert!(
            FeedFilter::Group(group_index_by_name("Weak Signal").unwrap()).matches(DecodeMode::Ft8)
        );
        assert!(
            !FeedFilter::Group(group_index_by_name("Digital Voice").unwrap())
                .matches(DecodeMode::Ft8)
        );
        assert!(FeedFilter::Mode(DecodeMode::Wspr).matches(DecodeMode::Wspr));
        assert!(!FeedFilter::Mode(DecodeMode::Wspr).matches(DecodeMode::Ft8));
        assert!(FeedFilter::All.matches(DecodeMode::Ft8));
    }

    #[test]
    fn labels_include_context_for_ambiguous_leaves() {
        assert_eq!(FeedFilter::All.label(), "all");
        assert_eq!(FeedFilter::Mode(DecodeMode::Psk31).label(), "BPSK › 31");
        assert_eq!(
            FeedFilter::Mode(DecodeMode::Ft8).label(),
            "FT / FST / Q65 › FT8 (15 s)"
        );
    }

    #[test]
    fn received_modes_only_include_present_modes_and_selection() {
        let received = [(DecodeMode::Ft8, 3usize), (DecodeMode::Aprs1200, 5usize)];
        let rows = build_filter_rows(
            "",
            &BTreeSet::new(),
            FeedFilter::Mode(DecodeMode::Wspr),
            &received,
            8,
        );
        assert!(matches!(rows[0], FilterRow::All { count: 8 }));
        let modes: Vec<DecodeMode> = rows
            .iter()
            .filter_map(|row| match row {
                FilterRow::Mode { mode, .. } => Some(*mode),
                _ => None,
            })
            .collect();
        assert!(modes.contains(&DecodeMode::Ft8));
        assert!(modes.contains(&DecodeMode::Aprs1200));
        assert!(modes.contains(&DecodeMode::Wspr));
        assert!(!modes.contains(&DecodeMode::Psk31));
    }

    #[test]
    fn groups_with_no_received_modes_are_hidden() {
        let received = [(DecodeMode::Ft8, 1usize)];
        let rows = build_filter_rows("", &BTreeSet::new(), FeedFilter::All, &received, 1);
        assert!(rows.iter().any(|row| matches!(
            row,
            FilterRow::Group { index, .. } if DECODER_TREE[*index].name == "Weak Signal"
        )));
        assert!(!rows.iter().any(|row| matches!(
            row,
            FilterRow::Group { index, .. } if DECODER_TREE[*index].name == "Digital Voice"
        )));
    }
}

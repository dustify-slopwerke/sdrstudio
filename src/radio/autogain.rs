//! Automatic SDRplay gain control.
//!
//! SDRplay receivers have two gain controls: a coarse LNA state and a 1 dB
//! IF gain-reduction (`IFGR`) setting.  The controller here keeps gain as high
//! as it safely can by watching the tuner's power-overload events: an overload
//! immediately adds attenuation, and after a quiet period the gain is walked
//! back up only down to a remembered safe ceiling.  The ceiling relaxes slowly
//! so a genuinely weaker band/antenna eventually regains sensitivity without
//! repeatedly stumbling into overload.
//!
//! The module is a pure state machine so the behaviour can be unit-tested
//! without hardware.

/// Normal minimum IF gain reduction in dB (`sdrplay_api_NORMAL_MIN_GR`).
pub const IF_GR_MIN: i32 = 20;
/// Maximum IF gain reduction in dB (`MAX_BB_GR`).
pub const IF_GR_MAX: i32 = 59;

/// How much IF gain reduction to add per overload response.
const IF_GR_STEP_DOWN: i32 = 6;
/// How much IF gain reduction to remove per recovery step.
const IF_GR_STEP_UP: i32 = 2;
/// Approximate attenuation per LNA state, used only to rank gain settings.
const LNA_SCORE_DB: f32 = 6.0;
/// Minimum spacing between overload-driven gain reductions.
const DOWN_INTERVAL_S: f64 = 0.4;
/// Spacing between gradual gain-recovery steps.
const UP_INTERVAL_S: f64 = 0.75;
/// Quiet time required after an overload before trying to raise the gain.
const QUIET_AFTER_OVERLOAD_S: f64 = 2.0;
/// Extra attenuation kept above the setting where overload was last seen.
const SAFETY_MARGIN_DB: f32 = 3.0;
/// Initial time before relaxing the remembered overload ceiling.
const RELAX_INTERVAL_S: f64 = 30.0;
/// Largest interval between ceiling relaxations.
const RELAX_MAX_S: f64 = 480.0;
/// Amount the ceiling relaxes by when a quiet period passes.
const RELAX_STEP_DB: f32 = 1.0;
/// An overload this soon after a recovery step is treated as a failed probe.
const PROBE_WINDOW_S: f64 = 15.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SdrplayGain {
    pub lna_state: u8,
    pub if_gr_db: i32,
}

impl SdrplayGain {
    pub fn clamped(self, max_lna_state: u8) -> Self {
        Self {
            lna_state: self.lna_state.min(max_lna_state),
            if_gr_db: self.if_gr_db.clamp(IF_GR_MIN, IF_GR_MAX),
        }
    }

    /// A higher score means more attenuation (less gain).  It is only used to
    /// compare settings; the LNA term is a rough dB equivalent.
    fn score(self) -> f32 {
        (self.if_gr_db - IF_GR_MIN) as f32 + self.lna_state as f32 * LNA_SCORE_DB
    }
}

fn max_score(max_lna_state: u8) -> f32 {
    SdrplayGain {
        lna_state: max_lna_state,
        if_gr_db: IF_GR_MAX,
    }
    .score()
}

/// Convert an attenuation score back to a concrete setting, preferring the
/// IF gain-reduction knob (it has fine 1 dB steps) while respecting the
/// current setting.
fn decrease_gain(current: SdrplayGain, max_lna_state: u8) -> Option<SdrplayGain> {
    let current = current.clamped(max_lna_state);
    let mut next = current;
    if next.if_gr_db < IF_GR_MAX {
        next.if_gr_db = (next.if_gr_db + IF_GR_STEP_DOWN).min(IF_GR_MAX);
    } else if next.lna_state < max_lna_state {
        next.lna_state += 1;
    } else {
        return None;
    }
    (next != current).then_some(next)
}

fn increase_gain(current: SdrplayGain, max_lna_state: u8) -> Option<SdrplayGain> {
    let current = current.clamped(max_lna_state);
    let mut next = current;
    if next.if_gr_db > IF_GR_MIN {
        next.if_gr_db = (next.if_gr_db - IF_GR_STEP_UP).max(IF_GR_MIN);
    } else if next.lna_state > 0 {
        next.lna_state -= 1;
    } else {
        return None;
    }
    (next != current).then_some(next)
}

#[derive(Clone, Debug)]
pub struct AutoGain {
    armed: bool,
    last_overloads: u32,
    last_down_at: Option<f64>,
    last_up_at: Option<f64>,
    last_overload_at: Option<f64>,
    was_overload_active: bool,
    /// Minimum attenuation score allowed.  Zero means no overload ceiling.
    min_score: f32,
    relax_interval_s: f64,
    next_relax_at: Option<f64>,
}

impl Default for AutoGain {
    fn default() -> Self {
        Self {
            armed: false,
            last_overloads: 0,
            last_down_at: None,
            last_up_at: None,
            last_overload_at: None,
            was_overload_active: false,
            min_score: 0.0,
            relax_interval_s: RELAX_INTERVAL_S,
            next_relax_at: None,
        }
    }
}

impl AutoGain {
    /// Arm the controller, ignoring overloads that happened before now.
    pub fn arm(&mut self, overload_total: u32) {
        *self = Self {
            armed: true,
            last_overloads: overload_total,
            ..Self::default()
        };
    }

    /// Forget the learned overload ceiling and probe timers, e.g. after
    /// retuning to a different band or restarting the stream.  The current
    /// gain settings are kept and overloads up to `overload_total` ignored.
    /// `overload_active` is the current latched overload state, so a reset
    /// during an ongoing overload does not look like a fresh overload edge
    /// and step the gain down again.
    pub fn reset_environment(&mut self, overload_total: u32, overload_active: bool) {
        self.armed = true;
        self.last_overloads = overload_total;
        self.last_down_at = None;
        self.last_up_at = None;
        self.last_overload_at = None;
        self.was_overload_active = overload_active;
        self.min_score = 0.0;
        self.relax_interval_s = RELAX_INTERVAL_S;
        self.next_relax_at = None;
    }

    /// Lowest attenuation score (highest gain) currently allowed by the
    /// learned ceiling.  Zero means no ceiling is active.
    pub fn min_score(&self) -> f32 {
        self.min_score
    }

    /// Advance the controller.  `now_s` is a monotonic timestamp in seconds.
    /// Returns new gain settings when they should be applied.
    pub fn tick(
        &mut self,
        now_s: f64,
        current: SdrplayGain,
        max_lna_state: u8,
        overload_active: bool,
        overload_total: u32,
    ) -> Option<SdrplayGain> {
        if !self.armed {
            self.arm(overload_total);
        }
        let current = current.clamped(max_lna_state);
        let score = current.score();
        let cap = max_score(max_lna_state);

        // React to each reported overload event (or the active edge), not to
        // an active flag that may stay latched after the condition clears.
        let new_event = overload_total > self.last_overloads;
        let active_edge = overload_active && !self.was_overload_active;
        let event = new_event || active_edge;
        self.was_overload_active = overload_active;
        // A restarted stream resets its cumulative counter; resync quietly.
        self.last_overloads = overload_total;

        if event {
            self.last_overload_at = Some(now_s);
            self.min_score = self.min_score.max((score + SAFETY_MARGIN_DB).min(cap));
            self.next_relax_at = None;
            if self
                .last_up_at
                .is_some_and(|up| now_s - up <= PROBE_WINDOW_S)
            {
                self.relax_interval_s = (self.relax_interval_s * 2.0).min(RELAX_MAX_S);
            }
            let due = self
                .last_down_at
                .is_none_or(|down| now_s - down >= DOWN_INTERVAL_S);
            if due && let Some(next) = decrease_gain(current, max_lna_state) {
                self.last_down_at = Some(now_s);
                self.next_relax_at = Some(now_s + self.relax_interval_s);
                return Some(next);
            }
            if self.next_relax_at.is_none() {
                self.next_relax_at = Some(now_s + self.relax_interval_s);
            }
            return None;
        }
        if overload_active {
            // Still latched: hold the current gain and do not recover until
            // the tuner reports the overload is corrected.
            return None;
        }

        // No overload: let the learned ceiling slowly relax so a band that
        // has become quieter can eventually use more gain.
        if self.min_score > 0.0 {
            let due = self.next_relax_at.is_none_or(|at| now_s >= at);
            if due
                && self
                    .last_overload_at
                    .is_none_or(|at| now_s - at >= QUIET_AFTER_OVERLOAD_S)
            {
                self.min_score = (self.min_score - RELAX_STEP_DB).max(0.0);
                self.next_relax_at = Some(now_s + self.relax_interval_s);
            }
        }

        let quiet = self
            .last_overload_at
            .is_none_or(|at| now_s - at >= QUIET_AFTER_OVERLOAD_S);
        let up_due = self.last_up_at.is_none_or(|up| now_s - up >= UP_INTERVAL_S)
            && self
                .last_down_at
                .is_none_or(|down| now_s - down >= UP_INTERVAL_S);
        if !quiet || !up_due {
            return None;
        }
        if let Some(next) = increase_gain(current, max_lna_state) {
            if next.score() + 1e-3 < self.min_score {
                return None;
            }
            self.last_up_at = Some(now_s);
            return Some(next);
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MAX_LNA: u8 = 9;

    fn gain(lna: u8, if_gr: i32) -> SdrplayGain {
        SdrplayGain {
            lna_state: lna,
            if_gr_db: if_gr,
        }
    }

    #[test]
    fn ignores_history_until_new_overload() {
        let mut ag = AutoGain::default();
        ag.arm(5);
        let current = gain(4, 40);
        // The caller keeps reporting the old cumulative count: no overload
        // event, so the quiet gain-recovery path runs instead.
        assert_eq!(ag.tick(0.0, current, MAX_LNA, false, 5), Some(gain(4, 38)));
        // A new count starts with a downward step.
        let next = ag.tick(1.0, current, MAX_LNA, false, 6).unwrap();
        assert_eq!(next, gain(4, 46));
    }

    #[test]
    fn overload_steps_ifgr_then_lna_to_minimum() {
        let mut ag = AutoGain::default();
        ag.arm(0);
        // Avoid an unrelated recovery step before the overload ticks.
        ag.reset_environment(0, false);
        let mut current = gain(0, 50);
        assert_eq!(ag.tick(0.0, current, MAX_LNA, true, 1), Some(gain(0, 56)));
        current = gain(0, 56);
        // Active overload is stepped, but rate-limited to one step per 0.4 s.
        assert_eq!(ag.tick(0.1, current, MAX_LNA, true, 1), None);
        let next = ag.tick(0.5, current, MAX_LNA, true, 2).unwrap();
        assert_eq!(next, gain(0, 59));
        current = next;
        let next = ag.tick(1.0, current, MAX_LNA, true, 3).unwrap();
        assert_eq!(next, gain(1, 59));
        // Walking all the way down clamps at the hardware limits.
        current = gain(MAX_LNA, 59);
        assert_eq!(ag.tick(2.0, current, MAX_LNA, true, 4), None);
    }

    #[test]
    fn latched_overload_holds_gain_without_ratcheting_down() {
        let mut ag = AutoGain::default();
        ag.arm(0);
        let down = ag.tick(0.0, gain(4, 40), MAX_LNA, true, 1).unwrap();
        assert_eq!(down, gain(4, 46));
        // The active bit stays latched but no new event arrives: hold the
        // safe setting instead of stepping all the way to minimum gain, and
        // do not try to recover while overload is still active.
        for step in 1..200 {
            let now = step as f64 * 0.5;
            assert_eq!(ag.tick(now, down, MAX_LNA, true, 1), None);
        }
        // Once the corrected edge arrives, normal recovery resumes.
        assert_eq!(ag.tick(101.0, down, MAX_LNA, false, 1), Some(gain(4, 44)));
    }

    #[test]
    fn recovery_waits_for_quiet_and_stops_at_safe_ceiling() {
        let mut ag = AutoGain::default();
        ag.arm(0);
        let overloaded = gain(4, 40);
        let down = ag.tick(0.0, overloaded, MAX_LNA, true, 1).unwrap();
        assert_eq!(down, gain(4, 46));
        // Still within quiet period: no recovery.
        assert_eq!(ag.tick(1.0, down, MAX_LNA, false, 1), None);
        // Overload at (LNA 4, IFGR 40) has score 44, so the safe floor is 47:
        // IFGR 44 (score 48) is allowed, IFGR 42 (score 46) is not.
        let next = ag.tick(3.0, down, MAX_LNA, false, 1).unwrap();
        assert_eq!(next, gain(4, 44));
        assert_eq!(ag.tick(4.0, next, MAX_LNA, false, 1), None);
    }

    #[test]
    fn ceiling_relaxes_slowly_and_rearms_on_overload() {
        let mut ag = AutoGain::default();
        ag.arm(0);
        let down = ag.tick(0.0, gain(4, 40), MAX_LNA, true, 1).unwrap();
        assert_eq!(down, gain(4, 46));
        let floor = ag.min_score();
        // Quiet recovery climbs to the ceiling but no further.
        let up = ag.tick(10.0, down, MAX_LNA, false, 1).unwrap();
        assert_eq!(up, gain(4, 44));
        assert_eq!(ag.tick(11.0, up, MAX_LNA, false, 1), None);
        assert_eq!(ag.min_score(), floor);
        // Past the relaxation deadline the ceiling gives way a little.
        let _ = ag.tick(30.5, up, MAX_LNA, false, 1);
        assert!(ag.min_score() < floor);
    }

    #[test]
    fn reset_environment_forgets_ceiling_but_not_current_gain() {
        let mut ag = AutoGain::default();
        ag.arm(0);
        let _ = ag.tick(0.0, gain(4, 40), MAX_LNA, true, 1);
        assert!(ag.min_score() > 0.0);
        ag.reset_environment(3, false);
        assert_eq!(ag.min_score(), 0.0);
        // With no ceiling the next recovery tick may raise the gain again.
        assert_eq!(
            ag.tick(0.1, gain(4, 46), MAX_LNA, false, 3),
            Some(gain(4, 44))
        );
    }

    /// A spectrum drag retunes continuously.  Resetting the environment
    /// mid-drag while the tuner still reports a latched overload must not
    /// manufacture a new overload edge and ratchet the gain to minimum.
    #[test]
    fn repeated_environment_resets_do_not_ratchet_on_latched_overload() {
        let mut ag = AutoGain::default();
        ag.arm(0);
        let down = ag.tick(0.0, gain(4, 40), MAX_LNA, true, 1).unwrap();
        assert_eq!(down, gain(4, 46));
        for step in 1..80 {
            ag.reset_environment(1, true);
            let now = step as f64 * 0.03;
            assert_eq!(
                ag.tick(now, down, MAX_LNA, true, 1),
                None,
                "reset at step {step} stepped gain down again"
            );
        }
        // Once the corrected edge arrives, recovery resumes normally.
        let next = ag.tick(3.0, down, MAX_LNA, false, 1).unwrap();
        assert_eq!(next, gain(4, 44));
    }

    #[test]
    fn clamps_settings_to_hardware_limits() {
        let mut ag = AutoGain::default();
        ag.arm(0);
        // Already at minimum gain: overload cannot step any further.
        assert_eq!(ag.tick(0.0, gain(255, 255), 27, true, 1), None);
        // Recovery is blocked by the ceiling learned at the overload point.
        assert_eq!(ag.tick(0.1, gain(255, 255), 27, false, 1), None);
        // One relaxation is not yet enough for a 2 dB recovery step.
        assert_eq!(ag.tick(31.0, gain(255, 255), 27, false, 1), None);
        // A second relaxation allows the clamped setting to step up.
        let next = ag.tick(61.5, gain(255, 255), 27, false, 1);
        assert_eq!(next, Some(gain(27, 57)));
    }
}

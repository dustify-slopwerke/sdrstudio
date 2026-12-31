//! Receive-side AX.25 connected-mode session grouping.
//!
//! The packet feed shows frames; a BBS or keyboard-to-keyboard exchange is
//! easier to read as a conversation.  This groups connected-mode frames by
//! the unordered station pair, tracks the link state from SABM/UA/DM/DISC
//! signalling, and keeps the frames in order for a transcript.  It is
//! receive-only: nothing here transmits or acknowledges.

use crate::decode::DecodedPacket;

/// How many frames one session keeps (the oldest are dropped).
const MAX_SESSION_FRAMES: usize = 500;

/// How many distinct station pairs the tracker keeps; beyond this the least
/// recently active session is dropped so long-running monitoring stays
/// memory-bounded.
const MAX_SESSIONS: usize = 256;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SessionState {
    /// Frames seen, but no connect/disconnect signalling yet.
    #[default]
    Idle,
    Connecting,
    Connected,
    Disconnecting,
    Disconnected,
}

impl SessionState {
    pub fn label(self) -> &'static str {
        match self {
            Self::Idle => "active",
            Self::Connecting => "connecting",
            Self::Connected => "connected",
            Self::Disconnecting => "disconnecting",
            Self::Disconnected => "disconnected",
        }
    }
}

/// One connected-mode frame, in the form the tracker needs.
#[derive(Clone, Debug, PartialEq)]
pub struct SessionFrameInput {
    pub id: u64,
    pub received_at: String,
    pub stream_time_s: f64,
    pub source: String,
    pub dest: String,
    pub frame_type: String,
    pub ns: Option<u8>,
    pub nr: Option<u8>,
    pub poll_final: bool,
    pub pid: Option<u8>,
    /// Printable payload or hex preview as the packet feed shows it.
    pub text: String,
}

impl SessionFrameInput {
    /// A connected-mode AX.25 frame, or `None` for UI/APRS and non-AX.25.
    pub fn from_packet(packet: &DecodedPacket) -> Option<Self> {
        if !packet.protocol.is_ax25()
            || packet.frame_type == "UI"
            || packet.source.is_empty()
            || packet.dest.is_empty()
        {
            return None;
        }
        Some(Self {
            id: packet.id,
            received_at: packet.received_at.clone(),
            stream_time_s: packet.stream_time_s,
            source: packet.source.clone(),
            dest: packet.dest.clone(),
            frame_type: packet.frame_type.clone(),
            ns: packet.ns,
            nr: packet.nr,
            poll_final: packet.poll_final,
            pid: packet.pid,
            text: packet.payload.clone(),
        })
    }

    /// Sequence/acknowledgement suffix for the transcript.
    pub fn describe(&self) -> String {
        let mut text = self.frame_type.clone();
        if let Some(ns) = self.ns {
            text.push_str(&format!(" N(S)={ns}"));
        }
        if let Some(nr) = self.nr {
            text.push_str(&format!(" N(R)={nr}"));
        }
        if self.poll_final {
            text.push_str(" P/F");
        }
        if let Some(pid) = self.pid {
            text.push_str(&format!(" pid=0x{pid:02X}"));
        }
        text
    }
}

#[derive(Clone, Debug)]
pub struct SessionFrame {
    pub id: u64,
    pub received_at: String,
    pub stream_time_s: f64,
    pub from: String,
    pub to: String,
    pub frame_type: String,
    pub ns: Option<u8>,
    pub nr: Option<u8>,
    pub poll_final: bool,
    pub pid: Option<u8>,
    pub text: String,
}

impl SessionFrame {
    pub fn describe(&self) -> String {
        let mut text = self.frame_type.clone();
        if let Some(ns) = self.ns {
            text.push_str(&format!(" N(S)={ns}"));
        }
        if let Some(nr) = self.nr {
            text.push_str(&format!(" N(R)={nr}"));
        }
        if self.poll_final {
            text.push_str(" P/F");
        }
        if let Some(pid) = self.pid {
            text.push_str(&format!(" pid=0x{pid:02X}"));
        }
        text
    }
}

/// One conversation between two stations.
#[derive(Clone, Debug)]
pub struct Session {
    /// Unordered endpoint pair, sorted (the map key).
    pub key: (String, String),
    /// Display order: the first station heard, then the other.
    pub first: String,
    pub second: String,
    pub state: SessionState,
    /// Station that sent the last SABM/SABME or DISC.
    pub initiator: Option<String>,
    pub frames: Vec<SessionFrame>,
    pub first_id: u64,
    pub last_id: u64,
    pub last_time: String,
    pub last_stream_time_s: f64,
    pub info_frames: u64,
    pub bytes: u64,
}

impl Session {
    fn apply(&mut self, frame: &SessionFrame) {
        match frame.frame_type.as_str() {
            "SABM" | "SABME" => {
                self.initiator = Some(frame.from.clone());
                self.state = SessionState::Connecting;
            }
            "UA" => {
                self.state = match self.state {
                    SessionState::Disconnecting => SessionState::Disconnected,
                    // A UA with no SABM heard still means a link exists.
                    SessionState::Idle | SessionState::Connecting => SessionState::Connected,
                    other => other,
                };
            }
            "DM" | "FRMR" => self.state = SessionState::Disconnected,
            "DISC" => {
                self.initiator = Some(frame.from.clone());
                self.state = SessionState::Disconnecting;
            }
            "I" => {
                if matches!(self.state, SessionState::Idle | SessionState::Connecting) {
                    self.state = SessionState::Connected;
                    if self.initiator.is_none() {
                        self.initiator = Some(frame.from.clone());
                    }
                }
            }
            _ => {}
        }
    }
}

/// All sessions heard so far.
#[derive(Debug, Default)]
pub struct SessionTracker {
    sessions: Vec<Session>,
}

impl SessionTracker {
    pub fn rebuild(&mut self, packets: &[DecodedPacket]) {
        self.sessions.clear();
        for packet in packets {
            self.push_packet(packet);
        }
    }

    pub fn push_packet(&mut self, packet: &DecodedPacket) {
        if let Some(input) = SessionFrameInput::from_packet(packet) {
            self.push(input);
        }
    }

    pub fn push(&mut self, input: SessionFrameInput) {
        if input.source.is_empty() || input.dest.is_empty() {
            return;
        }
        let key = if input.source <= input.dest {
            (input.source.clone(), input.dest.clone())
        } else {
            (input.dest.clone(), input.source.clone())
        };
        let frame = SessionFrame {
            id: input.id,
            received_at: input.received_at,
            stream_time_s: input.stream_time_s,
            from: input.source,
            to: input.dest,
            frame_type: input.frame_type,
            ns: input.ns,
            nr: input.nr,
            poll_final: input.poll_final,
            pid: input.pid,
            text: input.text,
        };
        let index = match self.sessions.iter().position(|session| session.key == key) {
            Some(index) => index,
            None => {
                if self.sessions.len() >= MAX_SESSIONS {
                    if let Some((oldest, _)) =
                        self.sessions.iter().enumerate().min_by(|(_, a), (_, b)| {
                            a.last_stream_time_s
                                .total_cmp(&b.last_stream_time_s)
                                .then_with(|| a.first_id.cmp(&b.first_id))
                        })
                    {
                        self.sessions.remove(oldest);
                    }
                }
                self.sessions.push(Session {
                    key: key.clone(),
                    first: key.0.clone(),
                    second: key.1.clone(),
                    state: SessionState::Idle,
                    initiator: None,
                    frames: Vec::new(),
                    first_id: frame.id,
                    last_id: frame.id,
                    last_time: frame.received_at.clone(),
                    last_stream_time_s: frame.stream_time_s,
                    info_frames: 0,
                    bytes: 0,
                });
                self.sessions.len() - 1
            }
        };
        let session = &mut self.sessions[index];
        if frame.frame_type == "I" {
            session.info_frames += 1;
            session.bytes += frame.text.len() as u64;
        }
        session.last_id = frame.id;
        session.last_time = frame.received_at.clone();
        session.last_stream_time_s = frame.stream_time_s;
        session.apply(&frame);
        session.frames.push(frame);
        if session.frames.len() > MAX_SESSION_FRAMES {
            session.frames.remove(0);
        }
    }

    pub fn sessions(&self) -> &[Session] {
        &self.sessions
    }

    pub fn session(&self, key: &(String, String)) -> Option<&Session> {
        self.sessions.iter().find(|session| &session.key == key)
    }

    pub fn is_empty(&self) -> bool {
        self.sessions.is_empty()
    }

    /// Forget every grouped session (the packet feed is unaffected).
    pub fn clear(&mut self) {
        self.sessions.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(
        id: u64,
        source: &str,
        dest: &str,
        kind: &str,
        ns: Option<u8>,
        nr: Option<u8>,
        text: &str,
    ) -> SessionFrameInput {
        SessionFrameInput {
            id,
            received_at: format!("12:00:{id:02}"),
            stream_time_s: id as f64,
            source: source.into(),
            dest: dest.into(),
            frame_type: kind.into(),
            ns,
            nr,
            poll_final: false,
            pid: None,
            text: text.into(),
        }
    }

    #[test]
    fn connect_data_disconnect_tracks_state() {
        let mut tracker = SessionTracker::default();
        tracker.push(frame(1, "GB7NWL-1", "M0ABC-7", "SABM", None, None, ""));
        tracker.push(frame(2, "M0ABC-7", "GB7NWL-1", "UA", None, None, ""));
        tracker.push(frame(
            3,
            "M0ABC-7",
            "GB7NWL-1",
            "I",
            Some(0),
            Some(0),
            "hello",
        ));
        tracker.push(frame(4, "GB7NWL-1", "M0ABC-7", "RR", None, Some(1), ""));
        tracker.push(frame(5, "M0ABC-7", "GB7NWL-1", "DISC", None, None, ""));
        tracker.push(frame(6, "GB7NWL-1", "M0ABC-7", "UA", None, None, ""));

        let sessions = tracker.sessions();
        assert_eq!(sessions.len(), 1);
        let session = &sessions[0];
        assert_eq!(session.key, ("GB7NWL-1".into(), "M0ABC-7".into()));
        assert_eq!(session.state, SessionState::Disconnected);
        assert_eq!(session.info_frames, 1);
        assert_eq!(session.bytes, 5);
        assert_eq!(session.frames.len(), 6);
        assert_eq!(session.frames[2].text, "hello");
        assert!(session.frames[2].describe().contains("N(S)=0"));
    }

    #[test]
    fn both_directions_share_one_session() {
        let mut tracker = SessionTracker::default();
        tracker.push(frame(1, "M0ABC", "W1AW", "I", Some(0), Some(0), "one"));
        tracker.push(frame(2, "W1AW", "M0ABC", "I", Some(0), Some(1), "two"));
        assert_eq!(tracker.sessions().len(), 1);
        let session = &tracker.sessions()[0];
        assert_eq!(session.frames.len(), 2);
        assert_eq!(session.state, SessionState::Connected);
        assert_eq!(session.first, "M0ABC");
    }

    #[test]
    fn two_pairs_stay_separate_and_dm_reports_disconnected() {
        let mut tracker = SessionTracker::default();
        tracker.push(frame(1, "A", "B", "SABM", None, None, ""));
        tracker.push(frame(2, "B", "A", "DM", None, None, ""));
        tracker.push(frame(3, "C", "D", "SABM", None, None, ""));
        let sessions = tracker.sessions();
        assert_eq!(sessions.len(), 2);
        let ab = tracker.session(&("A".into(), "B".into())).expect("A-B");
        assert_eq!(ab.state, SessionState::Disconnected);
        let cd = tracker.session(&("C".into(), "D".into())).expect("C-D");
        assert_eq!(cd.state, SessionState::Connecting);
    }

    fn packet_from(control: u8, pid: Option<u8>, info: &[u8]) -> DecodedPacket {
        let raw = wavecore::ax25::build_frame(
            ("GB7NWL", 1),
            ("M0ABC", 7),
            &[],
            &[control],
            pid,
            info,
            true,
        );
        let ax = wavecore::ax25::Ax25Frame::parse(&raw).expect("parse");
        crate::decode::packet_from_ax25(
            &ax,
            raw,
            crate::decode::PacketParts {
                id: 1,
                received_at: "12:00:00".into(),
                received_utc: String::new(),
                stream_time_s: 0.0,
                audio_start: 0,
                audio_len: 0,
                corrected: false,
                flips: 0,
                hypothesis: String::new(),
                mean_confidence: 0.0,
                min_confidence: 0.0,
                channel_id: 1,
                snr_db: None,
                replay_valid: false,
                mode: crate::decode::DecodeMode::Ax25_1200,
                center_hz: 0.0,
                channel_offset_hz: 0.0,
            },
        )
    }

    #[test]
    fn ui_frames_stay_out_of_sessions() {
        let mut tracker = SessionTracker::default();
        tracker.push_packet(&packet_from(0x03, Some(0xF0), b">status"));
        assert!(tracker.is_empty());
        tracker.push_packet(&packet_from(0x00, Some(0xF0), b"hello BBS"));
        assert_eq!(tracker.sessions().len(), 1);
        assert_eq!(tracker.sessions()[0].frames[0].text, "hello BBS");
    }

    #[test]
    fn session_count_is_bounded_dropping_least_recent() {
        let mut tracker = SessionTracker::default();
        for i in 0..MAX_SESSIONS as u64 {
            tracker.push(frame(
                i,
                &format!("A{i}"),
                &format!("B{i}"),
                "SABM",
                None,
                None,
                "",
            ));
        }
        assert_eq!(tracker.sessions().len(), MAX_SESSIONS);
        // Touch the oldest session so A1 is now the least recently active.
        tracker.push(frame(1000, "A0", "B0", "I", Some(0), Some(0), "keep"));
        tracker.push(frame(1001, "NEW", "PEER", "SABM", None, None, ""));
        assert_eq!(tracker.sessions().len(), MAX_SESSIONS);
        assert!(tracker.session(&("A0".into(), "B0".into())).is_some());
        assert!(tracker.session(&("A1".into(), "B1".into())).is_none());
        assert!(tracker.session(&("NEW".into(), "PEER".into())).is_some());
        tracker.clear();
        assert!(tracker.is_empty());
    }

    #[test]
    fn repeated_frames_are_capped() {
        let mut tracker = SessionTracker::default();
        for id in 0..(MAX_SESSION_FRAMES as u64 + 20) {
            tracker.push(frame(id, "A", "B", "I", Some(0), Some(0), "x"));
        }
        assert_eq!(tracker.sessions()[0].frames.len(), MAX_SESSION_FRAMES);
        assert_eq!(
            tracker.sessions()[0].info_frames,
            MAX_SESSION_FRAMES as u64 + 20
        );
    }
}

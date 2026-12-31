//! Receive-only KISS monitor server.
//!
//! Decoded AX.25 frames are broadcast to connected KISS clients as
//! `CMD_DATA` frames on port 0, so external APRS/packet programs can attach
//! to SDR Studio as a monitor-only TNC.  Client transmit frames are ignored.

use std::io::{ErrorKind, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::mpsc::{self, RecvTimeoutError, Sender};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use wavecore::kiss::KissFrame;

pub struct KissMonitorServer {
    sender: Option<Sender<Vec<u8>>>,
    stop: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
    /// The bound address (useful when port 0 was requested).
    pub local_addr: SocketAddr,
    clients: Arc<AtomicUsize>,
    broadcasts: Arc<AtomicU64>,
}

impl KissMonitorServer {
    /// Bind on all interfaces and start the background broadcaster.
    pub fn start(port: u16) -> Result<Self, String> {
        Self::start_with(port, false)
    }

    /// Bind to loopback only or all interfaces; `port` 0 selects a free port.
    pub fn start_with(port: u16, localhost_only: bool) -> Result<Self, String> {
        let host = if localhost_only {
            "127.0.0.1"
        } else {
            "0.0.0.0"
        };
        let listener = TcpListener::bind((host, port))
            .map_err(|error| format!("cannot bind {host}:{port}: {error}"))?;
        let local_addr = listener
            .local_addr()
            .map_err(|error| format!("cannot read local address: {error}"))?;
        listener
            .set_nonblocking(true)
            .map_err(|error| format!("cannot configure listener: {error}"))?;
        let (sender, receiver) = mpsc::channel::<Vec<u8>>();
        let stop = Arc::new(AtomicBool::new(false));
        let stop_worker = stop.clone();
        let clients = Arc::new(AtomicUsize::new(0));
        let clients_worker = clients.clone();
        let broadcasts = Arc::new(AtomicU64::new(0));
        let broadcasts_worker = broadcasts.clone();
        let handle = thread::Builder::new()
            .name("sdrstudio-kiss".into())
            .spawn(move || {
                let mut streams: Vec<TcpStream> = Vec::new();
                loop {
                    if stop_worker.load(Ordering::Relaxed) {
                        break;
                    }
                    loop {
                        match listener.accept() {
                            Ok((stream, _)) => {
                                let _ = stream.set_nodelay(true);
                                let _ = stream.set_write_timeout(Some(Duration::from_millis(200)));
                                streams.push(stream);
                                clients_worker.store(streams.len(), Ordering::Relaxed);
                            }
                            Err(error) if error.kind() == ErrorKind::WouldBlock => break,
                            Err(_) => break,
                        }
                    }
                    match receiver.recv_timeout(Duration::from_millis(40)) {
                        Ok(encoded) => {
                            if streams.is_empty() {
                                continue;
                            }
                            let mut delivered = false;
                            streams.retain_mut(|stream| {
                                match stream.write_all(&encoded).and_then(|_| stream.flush()) {
                                    Ok(()) => {
                                        delivered = true;
                                        true
                                    }
                                    Err(_) => false,
                                }
                            });
                            if delivered {
                                broadcasts_worker.fetch_add(1, Ordering::Relaxed);
                            }
                            clients_worker.store(streams.len(), Ordering::Relaxed);
                        }
                        Err(RecvTimeoutError::Timeout) => {}
                        Err(RecvTimeoutError::Disconnected) => break,
                    }
                }
                clients_worker.store(0, Ordering::Relaxed);
            })
            .map_err(|error| format!("cannot start KISS monitor thread: {error}"))?;
        Ok(Self {
            sender: Some(sender),
            stop,
            handle: Some(handle),
            local_addr,
            clients,
            broadcasts,
        })
    }

    /// Broadcast one raw AX.25 frame (without FCS) to every connected client.
    pub fn send_ax25(&self, ax25: &[u8]) {
        if ax25.is_empty() {
            return;
        }
        if let Some(sender) = &self.sender {
            let encoded = KissFrame::data(0, ax25).encode();
            let _ = sender.send(encoded);
        }
    }

    pub fn client_count(&self) -> usize {
        self.clients.load(Ordering::Relaxed)
    }

    /// Frames delivered to at least one connected client.
    pub fn broadcast_count(&self) -> u64 {
        self.broadcasts.load(Ordering::Relaxed)
    }

    pub fn stop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        self.sender.take();
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
        self.clients.store(0, Ordering::Relaxed);
    }
}

impl Drop for KissMonitorServer {
    fn drop(&mut self) {
        self.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;
    use wavecore::kiss::KissDecoder;

    #[test]
    fn broadcasts_ax25_frames_as_kiss() {
        let server = KissMonitorServer::start_with(0, true).expect("start server");
        assert!(server.local_addr.ip().is_loopback());
        let mut client = TcpStream::connect(server.local_addr).expect("connect");
        client
            .set_read_timeout(Some(Duration::from_secs(2)))
            .expect("read timeout");
        let mut connected = false;
        for _ in 0..100 {
            if server.client_count() == 1 {
                connected = true;
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }
        assert!(connected, "client was not accepted");

        let ax25 = vec![
            0x82, 0xA0, 0xA8, 0x40, 0x40, 0x40, 0xE0, 0x03, 0xF0, 0xC0, 0xDB,
        ];
        server.send_ax25(&ax25);
        let mut buf = vec![0u8; 256];
        let mut total = 0;
        let deadline = std::time::Instant::now() + Duration::from_secs(2);
        let mut decoder = KissDecoder::new();
        let frames = loop {
            let n = client.read(&mut buf[total..]).expect("read");
            assert!(n > 0, "connection closed before a KISS frame arrived");
            total += n;
            let frames = decoder.push(&buf[..total]);
            if !frames.is_empty() || std::time::Instant::now() >= deadline {
                break frames;
            }
        };
        assert_eq!(frames.len(), 1, "expected one KISS frame");
        assert_eq!(frames[0].port, 0);
        assert!(frames[0].is_data());
        assert_eq!(frames[0].data, ax25);
        let mut delivered = false;
        for _ in 0..100 {
            if server.broadcast_count() >= 1 {
                delivered = true;
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
        assert!(delivered, "broadcast count did not increment");
        assert_eq!(server.client_count(), 1);

        // Empty frames are ignored and do not increment the counter.
        server.send_ax25(&[]);
        thread::sleep(Duration::from_millis(60));
        assert_eq!(server.broadcast_count(), 1);
        drop(server);
    }

    #[test]
    fn localhost_binding_reports_loopback() {
        let server = KissMonitorServer::start_with(0, true).expect("start loopback server");
        assert_eq!(server.local_addr.ip().to_string(), "127.0.0.1");
        assert_ne!(server.local_addr.port(), 0);
        assert_eq!(server.broadcast_count(), 0);
    }
}

//! Slippy-map tiles for the APRS map.
//!
//! Tiles are fetched from OpenStreetMap in a worker thread, decoded from PNG
//! into egui textures and cached on disk in the user's cache directory.  The
//! map only requests the tiles it is about to draw, so the request rate is
//! bounded by what is on screen.

use std::collections::{HashMap, HashSet};
use std::path::PathBuf;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::time::Duration;

use egui::{ColorImage, Context, TextureHandle, TextureOptions};

pub const TILE_SIZE: u32 = 256;
const USER_AGENT: &str = concat!(
    "sdrstudio/",
    env!("CARGO_PKG_VERSION"),
    " (amateur-radio APRS map viewer)"
);
const MAX_PENDING: usize = 32;
const MAX_TILE_BYTES: u64 = 512 * 1024;

/// A tile in the standard `z/x/y` slippy-map scheme.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct TileKey {
    pub z: u8,
    pub x: u32,
    pub y: u32,
}

/// Fractional tile `x` for a longitude at zoom `z`.
pub fn lon_to_tile_x(lon: f64, z: u8) -> f64 {
    (lon + 180.0) / 360.0 * world_tiles(z)
}

/// Fractional tile `y` (Web Mercator) for a latitude at zoom `z`.
pub fn lat_to_tile_y(lat: f64, z: u8) -> f64 {
    let lat = lat.clamp(-85.051_128_78, 85.051_128_78).to_radians();
    (1.0 - ((lat.tan() + 1.0 / lat.cos()).ln() / std::f64::consts::PI)) / 2.0 * world_tiles(z)
}

/// Longitude at a fractional tile `x`.
pub fn tile_x_to_lon(x: f64, z: u8) -> f64 {
    x / world_tiles(z) * 360.0 - 180.0
}

/// Latitude at a fractional tile `y`.
pub fn tile_y_to_lat(y: f64, z: u8) -> f64 {
    let n = std::f64::consts::PI * (1.0 - 2.0 * y / world_tiles(z));
    n.sinh().atan().to_degrees()
}

/// Zoom level whose 256 px tiles render closest to one tile per 256 screen
/// pixels for the given screen scale.
pub fn nice_tile_zoom(px_per_world: f64) -> u8 {
    if !px_per_world.is_finite() || px_per_world <= 0.0 {
        return 1;
    }
    ((px_per_world / f64::from(TILE_SIZE)).log2().round() as i32).clamp(1, 18) as u8
}

fn world_tiles(z: u8) -> f64 {
    2f64.powi(i32::from(z.min(22)))
}

/// Normalised Web Mercator coordinates in `0..1` (x east, y south).
pub fn world_x(lon: f64) -> f64 {
    (lon + 180.0) / 360.0
}

pub fn world_y(lat: f64) -> f64 {
    let lat = lat.clamp(-85.051_128_78, 85.051_128_78).to_radians();
    0.5 - ((lat.tan() + 1.0 / lat.cos()).ln()) / (2.0 * std::f64::consts::PI)
}

pub fn lon_from_world_x(x: f64) -> f64 {
    x * 360.0 - 180.0
}

pub fn lat_from_world_y(y: f64) -> f64 {
    let n = std::f64::consts::PI * (1.0 - 2.0 * y);
    n.sinh().atan().to_degrees()
}

/// Tile cache with a background fetcher.
pub struct TileCache {
    dir: PathBuf,
    request_tx: Sender<TileKey>,
    result_rx: Receiver<(TileKey, Option<Vec<u8>>)>,
    pending: HashSet<TileKey>,
    failed: HashSet<TileKey>,
    textures: HashMap<TileKey, TextureHandle>,
    enabled: bool,
}

impl TileCache {
    pub fn new() -> Self {
        Self::in_dir(cache_dir())
    }

    pub fn in_dir(dir: PathBuf) -> Self {
        let (request_tx, request_rx) = channel();
        let (result_tx, result_rx) = channel();
        let worker_dir = dir.clone();
        std::thread::Builder::new()
            .name("map-tiles".into())
            .spawn(move || worker(request_rx, result_tx, worker_dir))
            .ok();
        Self {
            dir,
            request_tx,
            result_rx,
            pending: HashSet::new(),
            failed: HashSet::new(),
            textures: HashMap::new(),
            enabled: true,
        }
    }

    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
    }

    pub fn enabled(&self) -> bool {
        self.enabled
    }

    /// Loaded tiles, pending requests and failed tiles, for the UI status.
    pub fn status(&self) -> (usize, usize, usize) {
        (self.textures.len(), self.pending.len(), self.failed.len())
    }

    pub fn cache_dir(&self) -> &PathBuf {
        &self.dir
    }

    /// Drop loaded textures and delete the on-disk tile cache.  Requests
    /// already in flight may bring a few tiles back afterwards.
    pub fn clear(&mut self) -> std::io::Result<()> {
        self.textures.clear();
        self.failed.clear();
        if self.dir.exists() {
            std::fs::remove_dir_all(&self.dir)?;
        }
        Ok(())
    }

    /// Texture for a tile, requesting it when necessary.  Returns `None`
    /// until the tile has arrived (or when tiles are disabled/unavailable).
    pub fn texture(&mut self, ctx: &Context, key: TileKey) -> Option<egui::TextureId> {
        self.poll(ctx);
        if let Some(texture) = self.textures.get(&key) {
            return Some(texture.id());
        }
        if !self.enabled
            || self.pending.contains(&key)
            || self.failed.contains(&key)
            || self.pending.len() >= MAX_PENDING
        {
            return None;
        }
        if self.request_tx.send(key).is_ok() {
            self.pending.insert(key);
        }
        None
    }

    fn poll(&mut self, ctx: &Context) {
        while let Ok((key, bytes)) = self.result_rx.try_recv() {
            self.pending.remove(&key);
            match bytes.as_deref().and_then(decode_png) {
                Some(image) => {
                    let texture = ctx.load_texture(
                        format!("tile-{}-{}-{}", key.z, key.x, key.y),
                        image,
                        TextureOptions::LINEAR,
                    );
                    self.textures.insert(key, texture);
                }
                None => {
                    self.failed.insert(key);
                }
            }
        }
    }
}

impl Default for TileCache {
    fn default() -> Self {
        Self::new()
    }
}

fn cache_dir() -> PathBuf {
    let base = std::env::var_os("XDG_CACHE_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|home| PathBuf::from(home).join(".cache")))
        .or_else(|| std::env::var_os("LOCALAPPDATA").map(PathBuf::from))
        .unwrap_or_else(std::env::temp_dir);
    base.join("sdrstudio").join("tiles")
}

fn worker(requests: Receiver<TileKey>, results: Sender<(TileKey, Option<Vec<u8>>)>, dir: PathBuf) {
    let agent = ureq::AgentBuilder::new()
        .user_agent(USER_AGENT)
        .timeout(Duration::from_secs(8))
        .build();
    while let Ok(key) = requests.recv() {
        let path = dir
            .join(key.z.to_string())
            .join(key.x.to_string())
            .join(format!("{}.png", key.y));
        let bytes = match std::fs::read(&path) {
            Ok(bytes) => Some(bytes),
            Err(_) => fetch(&agent, key).inspect(|bytes| {
                if let Some(parent) = path.parent() {
                    let _ = std::fs::create_dir_all(parent);
                }
                let _ = std::fs::write(&path, bytes);
            }),
        };
        let _ = results.send((key, bytes));
    }
}

fn fetch(agent: &ureq::Agent, key: TileKey) -> Option<Vec<u8>> {
    use std::io::Read;
    let url = format!(
        "https://tile.openstreetmap.org/{}/{}/{}.png",
        key.z, key.x, key.y
    );
    let response = agent.get(&url).call().ok()?;
    let mut bytes = Vec::new();
    response
        .into_reader()
        .take(MAX_TILE_BYTES)
        .read_to_end(&mut bytes)
        .ok()?;
    (!bytes.is_empty()).then_some(bytes)
}

/// Decode a PNG tile into an egui image (8-bit RGB/RGBA/grey, palette
/// expanded).
fn decode_png(bytes: &[u8]) -> Option<ColorImage> {
    let mut decoder = png::Decoder::new(bytes);
    decoder.set_transformations(png::Transformations::EXPAND);
    let mut reader = decoder.read_info().ok()?;
    let mut buffer = vec![0; reader.output_buffer_size()];
    let info = reader.next_frame(&mut buffer).ok()?;
    if info.bit_depth != png::BitDepth::Eight {
        return None;
    }
    let size = [info.width as usize, info.height as usize];
    let pixels = &buffer[..info.buffer_size()];
    let rgba = match info.color_type {
        png::ColorType::Rgba => pixels.to_vec(),
        png::ColorType::Rgb => {
            let mut out = Vec::with_capacity(pixels.len() / 3 * 4);
            for pixel in pixels.as_chunks::<3>().0 {
                out.extend_from_slice(&[pixel[0], pixel[1], pixel[2], 255]);
            }
            out
        }
        png::ColorType::Grayscale => {
            let mut out = Vec::with_capacity(pixels.len() * 4);
            for &shade in pixels {
                out.extend_from_slice(&[shade, shade, shade, 255]);
            }
            out
        }
        png::ColorType::GrayscaleAlpha => {
            let mut out = Vec::with_capacity(pixels.len() / 2 * 4);
            for pixel in pixels.as_chunks::<2>().0 {
                out.extend_from_slice(&[pixel[0], pixel[0], pixel[0], pixel[1]]);
            }
            out
        }
        png::ColorType::Indexed => return None,
    };
    Some(ColorImage::from_rgba_unmultiplied(size, &rgba))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tile_coordinates_round_trip() {
        for z in [1u8, 5, 12, 18] {
            for (lat, lon) in [(51.5, -0.12), (-33.9, 151.2), (0.0, 0.0), (60.2, 24.9)] {
                let x = lon_to_tile_x(lon, z);
                let y = lat_to_tile_y(lat, z);
                assert!((tile_x_to_lon(x, z) - lon).abs() < 1e-9);
                assert!((tile_y_to_lat(y, z) - lat).abs() < 1e-9, "z={z} lat={lat}");
            }
        }
        assert!((world_x(0.0) - 0.5).abs() < 1e-12);
        assert!((world_y(0.0) - 0.5).abs() < 1e-12);
        assert!((lon_from_world_x(world_x(-73.0)) + 73.0).abs() < 1e-9);
        assert!((lat_from_world_y(world_y(45.0)) - 45.0).abs() < 1e-9);
    }

    #[test]
    fn tile_zero_is_the_whole_world() {
        assert!((lon_to_tile_x(-180.0, 0) - 0.0).abs() < 1e-12);
        assert!((lon_to_tile_x(180.0, 0) - 1.0).abs() < 1e-12);
        assert!((lat_to_tile_y(0.0, 0) - 0.5).abs() < 1e-12);
        // London is in the north-west quadrant at zoom 1.
        let x = lon_to_tile_x(-0.12, 1);
        let y = lat_to_tile_y(51.5, 1);
        assert!(x > 0.9 && x < 1.1, "x={x}");
        assert!(y > 0.6 && y < 0.8, "y={y}");
    }

    #[test]
    #[ignore = "requires network access to tile.openstreetmap.org"]
    fn fetches_and_decodes_a_tile() {
        let agent = ureq::AgentBuilder::new()
            .user_agent(USER_AGENT)
            .timeout(Duration::from_secs(8))
            .build();
        let bytes = fetch(&agent, TileKey { z: 0, x: 0, y: 0 }).expect("fetch tile");
        let image = decode_png(&bytes).expect("decode tile");
        assert_eq!(image.resolution(), [256, 256]);
    }

    #[test]
    fn png_decoder_handles_rgb_and_rgba() {
        for alpha in [false, true] {
            let mut bytes = Vec::new();
            {
                let mut encoder = png::Encoder::new(&mut bytes, 2, 2);
                encoder.set_color(if alpha {
                    png::ColorType::Rgba
                } else {
                    png::ColorType::Rgb
                });
                encoder.set_depth(png::BitDepth::Eight);
                let mut writer = encoder.write_header().expect("header");
                let data: Vec<u8> = if alpha {
                    vec![255, 0, 0, 255, 0, 255, 0, 128, 0, 0, 255, 255, 9, 9, 9, 0]
                } else {
                    vec![255, 0, 0, 0, 255, 0, 0, 0, 255, 9, 9, 9]
                };
                writer.write_image_data(&data).expect("image");
            }
            let image = decode_png(&bytes).expect("decode");
            assert_eq!(image.resolution(), [2, 2]);
            assert_eq!(
                image.pixels()[0],
                egui::Color32::from_rgba_unmultiplied(255, 0, 0, 255)
            );
            if alpha {
                assert_eq!(image.pixels()[3].a(), 0);
            }
        }
    }
}

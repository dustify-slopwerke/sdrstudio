use std::path::PathBuf;
use std::process::Command;

fn main() {
    println!("cargo:rustc-check-cfg=cfg(has_ffmpeg)");
    println!("cargo:rerun-if-changed=src/video_shim.c");
    let out_dir = PathBuf::from(std::env::var("OUT_DIR").unwrap());
    let probe = Command::new("pkg-config")
        .args(["--exists", "libavcodec", "libavutil", "libswscale"])
        .status();
    let available = probe.map(|s| s.success()).unwrap_or(false);
    if !available {
        println!("cargo:warning=libavcodec/libswscale not found; video tiles disabled");
        return;
    }
    let has_avfilter = Command::new("pkg-config")
        .args(["--exists", "libavfilter"])
        .status()
        .map(|s| s.success())
        .unwrap_or(false);
    let cc = std::env::var("CC").unwrap_or_else(|_| "cc".into());
    let obj = out_dir.join("video_shim.o");
    let lib = out_dir.join("libvideo_shim.a");
    let define = if has_avfilter {
        "-DHAVE_AVFILTER=1"
    } else {
        "-DHAVE_AVFILTER=0"
    };
    let status = Command::new(&cc)
        .args(["-O2", "-fPIC", define, "-c", "src/video_shim.c", "-o"])
        .arg(&obj)
        .status()
        .expect("run C compiler for video shim");
    if !status.success() {
        panic!("video_shim.c compilation failed");
    }
    let status = Command::new("ar")
        .args(["rcs"])
        .arg(&lib)
        .arg(&obj)
        .status()
        .expect("run ar for video shim");
    if !status.success() {
        panic!("ar failed for video shim");
    }
    println!("cargo:rustc-link-search=native={}", out_dir.display());
    println!("cargo:rustc-link-lib=static=video_shim");
    println!("cargo:rustc-link-lib=avcodec");
    println!("cargo:rustc-link-lib=avutil");
    println!("cargo:rustc-link-lib=swscale");
    if has_avfilter {
        println!("cargo:rustc-link-lib=avfilter");
    }
    println!("cargo:rustc-cfg=has_ffmpeg");
}

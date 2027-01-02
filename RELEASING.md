# Releasing SDR Studio

## Versioning

SDR Studio follows **Semantic Versioning** (`MAJOR.MINOR.PATCH`) with
annotated git tags prefixed with `v` (`vX.Y.Z`). `Cargo.toml` carries the
same version without the `v`; release workflows verify that the tag and
manifest agree.

While pre-1.0:

- **Patch** (`0.1.x` → `0.1.y`): bug fixes, CI/packaging/documentation
  changes, and other backwards-compatible internal changes.
- **Minor** (`0.1.x` → `0.2.0`): new decoders/features, changed defaults or
  config/session formats, or behaviour users should notice.
- **Major** (`1.0.0` onward): incompatible changes, following SemVer.

wavecore and SDR Studio are versioned independently. SDR Studio pins an exact
compatible wavecore tag in `Cargo.toml`/`Cargo.lock` (currently `v0.1.3`) and
notes it in the release.

## Release checklist

1. Ensure `cargo test --release` and the GitHub CI matrix (Linux + Windows)
   pass, and confirm the AppImage workflow passes.
2. Update `CHANGELOG.md` (move Unreleased entries to the new version with the
   date), set `version` in `Cargo.toml`, update the pinned wavecore tag if
   needed, then run `cargo test --release` to refresh `Cargo.lock`.
3. Commit and push `main` to both remotes (`origin` and `github`); wait for CI
   and AppImage workflows to pass.
4. Create and push an annotated tag:
   ```sh
   git tag -a vX.Y.Z -m "SDR Studio X.Y.Z"
   git push origin vX.Y.Z
   git push github vX.Y.Z
   ```
5. Tag-triggered workflows publish the GitHub Release (creating it if absent):
   - `CI` runs Linux tests and the `windows-latest` build, attaching
     `sdrstudio-<version>-x86_64-windows.zip` and its `.sha256`;
   - `AppImage` builds/smoke-tests on Ubuntu 22.04 and attaches
     `sdrstudio-<version>-x86_64.AppImage` and its `.sha256`;
   - GitHub source archives are automatic.
6. Check the Release page, asset names/checksums and notes (note Windows
   experimental status and AppImage FFmpeg/system-library notes).
7. If SDR Studio changes require a new wavecore release, release wavecore
   first and pin the new tag here.

## Asset naming

- Linux AppImage: `sdrstudio-<version>-x86_64.AppImage`
- AppImage checksum: `sdrstudio-<version>-x86_64.AppImage.sha256`
- Windows bundle: `sdrstudio-<version>-x86_64-windows.zip`
- Windows checksum: `sdrstudio-<version>-x86_64-windows.zip.sha256`
- Development CI builds use `<version>-dev.<short-sha>` in filenames.

# xbx-xplane12-macos

Native Apple Silicon (`arm64`) **X-Plane 12** head-tracking plugin (`Track5MacOS.xpl`) supporting **XREAL `xbx a01+`** AR glasses (1 kHz 3DoF IMU, plug-and-play) and optional **TrackIR 5** (120 Hz 6DoF optical tracking).

Built as a monolithic C++17 plugin statically linking [`xbx-driver-macos`](https://github.com/jayrinaldime/xbx-driver-macos) and [`trackir5-driver-macos`](https://github.com/jayrinaldime/trackir5-driver-macos) — zero companion daemons required.

## Features
- Zero-config auto-detect on X-Plane launch (XREAL `xbx` 3DoF out of the box, TrackIR 5 6DoF, or hybrid)
- Smooth 3D cockpit tracking via `sim/graphics/view/pilots_head_*`
- Head-tracked external **Circle (`Shift+4`)** and **Chase (`Shift+8`)** views via `XPLMControlCamera`
- XREAL glasses button bindings: Menu/X click = Recenter, Menu/X hold = 3D Cockpit, `+`/`-` hold = Circle/Chase, `+`/`-` click = Zoom / Camera distance

## Install from Release (`.zip`)
1. Download `Track5MacOS-xplane12-macos-arm64.zip` from Releases and copy `Track5MacOS/` into `<X-Plane 12>/Resources/plugins/`.
2. Clear macOS quarantine:
   ```bash
   xattr -cr "<X-Plane 12>/Resources/plugins/Track5MacOS"
   ```
3. Launch X-Plane 12. *(TrackIR 5 users: run `deps/trackir5-driver-macos/tools/extract_firmware.py` once against your official `TrackIR_5.5.3.exe`.)*

## Build & Test from Source
Requires **Xcode Command Line Tools**, **Homebrew `libusb`** (`brew install libusb`), and **X-Plane 12 SDK 4.x** ([developer.x-plane.com](https://developer.x-plane.com/sdk/plugin-sdk-downloads/)).

```bash
git clone --recursive https://github.com/jayrinaldime/xbx-xplane12-macos.git
cd xbx-xplane12-macos
make test                                  # runs P3P & response-curve C++ unit tests
make XPSDK_DIR=/path/to/XPSDK/SDK          # builds Track5MacOS.xpl
make install XPLANE_DIR="/path/to/X-Plane 12"
make package XPSDK_DIR=/path/to/XPSDK/SDK  # builds dist/Track5MacOS-xplane12-macos-arm64.zip
```

## License
[MIT](./LICENSE). X-Plane is a trademark of Laminar Research. XREAL is a trademark of XREAL, Inc. TrackIR is a trademark of NaturalPoint, Inc.

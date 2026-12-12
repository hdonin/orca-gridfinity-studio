# Changelog — Orca Gridfinity Studio

## v1.1.0 (2026-12-12)
- **Ultrawide & HiDPI Responsive UI (Fixes #1, thanks @TMTYD):** Centered the workspace inside a `max-width: 1120px` responsive container (plus `720px` settings shell), upgraded the 5-studio tab bar to responsive `auto-fit`, and added `devicePixelRatio` + `ResizeObserver` canvas synchronization so the 2D preview maintains a crisp 1:1 aspect ratio without horizontal stretching on 21:9/3440×1440+ ultrawide displays.
- **Studio 5 — Battery & Tech Organizer Bins:** Added `AA`, `AAA`, `AA + AAA Mixed`, `18650`, `CR2032` coin cells, and `SD + MicroSD + USB-A / USB-C` precision slots with authentic Gridfinity stepped base feet, Efficient Bottom, and optional 6×2 mm magnet holes.
- **`rectpack` Multi-Bed Baseplate Auto-Nesting (Studio 4):** Automatically packs split drawer baseplate tiles (accounting for dovetail tab overhangs while preserving `R×C` orientation) onto the minimum number of build plates (`plates_needed`), with deterministic grid fallback.
- **OrcaSlicer 2.5 Pages Compatibility & CI Guards:** Exposed both `get_ui()` and `get_html()`, added `rectpack` to CI workflows, and verified 100% offline / strictly Low-Risk (`0` audit popups).

## v1.0.0
- Initial release with Photo-to-Shadowboard, Smart Bins (42 mm / 21 mm Half-Grid), Multicolor .3MF Labels, and Drawer-to-Bed Auto-Split Baseplates.

# Changelog

## [1.2.1] - 2026-12-25
### Fixed
- **Windows 11 / OrcaSlicer 2.5.4 Activation Reliability**: Replaced the legacy `rectpack` sdist-only dependency with a built-in pure-Python **MaxRects-BSSF** 2D plate nesting engine. The plugin now depends solely on `numpy` with prebuilt wheels on all platforms.

## v1.2.0 (2026-12-21)
- **Interactive 3D Orbit Preview:** Inspect every bin, Shadowboard, Battery/SD organizer, label batch, and baseplate in 3D before exporting — drag to orbit 360°, scroll to zoom, or jump straight to the **Bottom** view to check feet and magnet pockets (thanks to `@TMTYD`, #3).
- **True Efficient Floor:** Smart Bins with *Efficient Bottom* now drop the interior floor directly into the grid foot cavities (`1.6 mm` without magnets, or `3.2 mm` with safe clearance above `6×2 mm` magnet pockets), cutting filament use by ~34% while adding usable internal depth (`@TMTYD`, #3).
- **Fixed `6×2 mm` Magnet Holes with Efficient Bottom:** Resolved an issue where corner magnet pockets were skipped when *Efficient Bottom* was also enabled — all 4 corner `6.24 × 2.2 mm` pockets per cell now generate reliably across Smart Bins, Shadowboards, and Battery/SD organizers (`@TMTYD`, #2).
- **Custom Export Folder Option:** Choose between *Instant Download* (default, zero pop-ups) or *Save to Custom Folder* (right above the Export button or in plugin Settings) to write `.3mf`/`.stl` files directly into your preferred folder (`@TMTYD`, #3).
- **Personalize Bins, Organizers & Labels:** Add raised, support-free multicolor text, workshop icons, or your own uploaded logo/photo (PNG/JPG/SVG) to the front wall of Smart Bins, Battery/SD organizers, Shadowboards, and `.3MF` Labels — complete with automatic silhouette extraction, live preview, and 1-click invert.
- **Full Accent & Diacritic Support:** Real 3D vector rendering for accented characters (`Á É Í Ó Ú Â Ê Ô Ã Õ Ç Ñ`) on both batch labels and front-wall badges.
- **1-Click Quick Start Recipes:** Instant top-bar presets for a *2×2 Efficient Bin*, *1×3 Cullenect Label Bin*, *AA/AAA Battery Organizer*, and *Drawer Dovetail Baseplate*.
- **Zero-Popup Multicolor `.3MF` Export:** Exports 100% in memory with no file-permission dialogs, preserving your active OrcaSlicer printer and process presets while applying your chosen AMS/ACE Pro filament colors cleanly.
- **Sidebar Dock Toggle & Polished 7-Language UI:** Choose whether the right sidebar dock auto-opens in Settings, with crisp Light/Dark mode contrast and complete translations across EN, PT, ES, DE, FR, ZH, and JA.

## v1.1.0 (2026-12-12)
- Added Battery (AA/AAA/18650/CR2032) & SD/MicroSD/USB organizers, automatic multi-plate dovetail baseplate nesting, and Ultrawide/HiDPI responsive UI.

# 📦 Orca Gridfinity Studio — v1.0.0

> **100% Offline · Pure Python + NumPy (No OpenSCAD) · 42 mm / 21 mm Half-Grid / Custom Pitch · Multicolor `.3MF` (AMS / ACE Pro) · 7 Languages · Dark & Light Mode**

Design custom **Photo-to-Shadowboard tool bins**, **Smart Bins** (with **Efficient Bottom**, **45° Angled** & **Cullenect** label rails, and **HSW wall connectors**), **Multicolor `.3MF` Batch Labels**, and **true Drawer-to-Bed Auto-Split Baseplates** with interlocking dovetail joints — directly inside OrcaSlicer `v2.5.0+` on Windows 10/11, macOS, and Linux.

## ⚡ Quick Activation (3 Steps)

Most "plugin not showing up" issues happen when a plugin is subscribed on Orca Cloud but not yet enabled inside OrcaSlicer:

1. Click **Subscribe** here on Orca Cloud and **restart OrcaSlicer** (`v2.5.0+`).
2. Open the top-left **Menu (☰) → Plugins** and **tick the checkbox** next to **Orca Gridfinity Studio**.
3. Open **📦 Gridfinity Studio** from the **Side Panel** (or top tab, configurable in **Plugins → Configure**).

## 🛠️ 4 Built-In Studios

### 1. 📷 Photo-to-Shadowboard Bin (Foto → Custom Tool Cavity)
- Drop a top-down photo (`PNG` / `JPG` / `SVG`) of any tool (pliers, calipers, wrenches, cutters, SD cards), enter its real length in **mm**, and dial in **BG Cut**, **Clearance**, and **Cavity Depth**.
- Automatically adds **Finger Cutouts** and an optional **Multicolor `.3MF` Contrast Cavity Floor** — ready for AMS / ACE Pro with zero manual painting.

### 2. 📦 Smart Bins (42 mm · 21 mm Half-Grid · Custom Pitch)
- **Flexible Grid Pitch:** Switch instantly between **42 mm standard**, **21 mm Half-Grid**, or any **custom pitch (15–60 mm)**.
- **Efficient Bottom:** Lightweight hollowed base underside that saves filament and print time when you don't need solid magnet bottoms.
- **3 Label Slot Styles:** Support-free **45° Angled Tab**, **Cullenect Snap-Fit Rail**, or **Flat Tab**, plus internal dividers, front finger scoop, 6×2 mm magnet holes, and optional **color-coded `.3MF` stacking lip**.
- **Honeycomb Storage Wall (HSW) Connector:** Optional rear hex mounting plugs so your Gridfinity bin snaps onto HSW panels (pairs with **Orca HSW Studio** by `@sevenlabs3d`).

### 3. 🏷️ Multicolor `.3MF` Labels & Batch Plate (AMS / ACE Pro)
- Generate **Cullenect Snap-Fit Tags**, **Standard Tab Inserts**, or **Magnetic Drawer Plates** with crisp vector text and 10 workshop icons (screws, bolts, hex nuts, wrenches, drill bits, SD, USB, batteries, electronics, cutters).
- **Batch Plate Mode:** Type a comma-separated list (e.g., `M2, M2.5, M3, M4, M5, M6`) to generate an entire 2-color `.3MF` label plate in one click.

### 4. 🧩 True Drawer-to-Bed Auto-Split Baseplates
- Enter your **drawer width × depth (mm)** and let the plugin auto-detect your printer's real build plate (or enter it manually).
- Automatically splits oversized drawers into guaranteed bed-fitting sections with **Auto Edge Padding** and **Interlocking Dovetail Joints**, loading every tile as a separate selectable object in one `.3MF`.

## 🔒 Security & Open Source
- **Low-risk compliant:** 100% offline pure Python + NumPy, zero network requests, zero external binaries, cross-platform safe on Windows 10/11, macOS, and Linux.
- **Open source (MIT):** Source code, `LICENSE`, and `SECURITY.md` available at [hdonin/orca-gridfinity-studio](https://github.com/hdonin/orca-gridfinity-studio).

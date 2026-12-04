# 📦 Orca Gridfinity Studio — v1.0.0

> **100% Offline · Pure Python + NumPy (No OpenSCAD) · 42 mm / 21 mm Half-Grid / Custom Pitch · Multicolor `.3MF` (AMS / ACE Pro) · 7 Languages · Dark & Light Mode**

Design custom **Photo-to-Shadowboard tool bins** (up to 4 tools per bin), **Smart Bins** (with **Efficient Bottom**, **45° Angled** & **Cullenect** label rails, and **HSW wall connectors**), **Multicolor `.3MF` Batch Labels**, and **true Drawer-to-Bed Auto-Split Baseplates** with interlocking dovetail joints — directly inside OrcaSlicer `v2.5.0+` on Windows 10/11, macOS, and Linux.

![Orca Gridfinity Studio — Photo-to-Shadowboard & Multicolor .3MF](https://raw.githubusercontent.com/hdonin/orca-gridfinity-studio/main/img/ogs.png)

## ⚡ Quick Activation (3 Steps)

Most "plugin not showing up" issues happen when a plugin is subscribed on Orca Cloud but not yet enabled inside OrcaSlicer:

1. Click **Subscribe** here on Orca Cloud and **restart OrcaSlicer** (`v2.5.0+`).
2. Open the top-left **Menu (☰) → Plugins** and **tick the checkbox** next to **Orca Gridfinity Studio**.
3. Open **📦 Gridfinity Studio** from the **Side Panel** (or top tab, configurable in **Plugins → Configure**).

## 🛠️ 4 Built-In Studios

### 1. 📷 Photo-to-Shadowboard Bin (Up to 4 Tools per Bin)
- Drop 1 to 4 top-down photos (`PNG` / `JPG` / `SVG`) of real tools (pliers, calipers, locking pliers, wrenches, cutters), set each tool's real length in **mm**, rotate, and click **✨ Auto** to pack them with zero overlap.
- Uses a watertight 2D Boolean Union + Marching Squares engine with automatic **PCA-aligned Finger Cutouts** and an optional **2-Color `.3MF` Contrast Cavity Floor** — ready for AMS / ACE Pro with zero manual painting.

![Photo-to-Shadowboard 3D .3MF Preview](https://raw.githubusercontent.com/hdonin/orca-gridfinity-studio/main/img/ogs1.png)

### 2. 📦 Smart Bins (42 mm · 21 mm Half-Grid · Custom Pitch)
- **Flexible Grid Pitch:** Switch instantly between **42 mm standard**, **21 mm Half-Grid**, or any **custom pitch (15–60 mm)**.
- **Efficient Bottom:** Lightweight hollowed underside that saves filament and print time when you don't need solid magnet bottoms.
- **3 Label Slot Styles:** Support-free **45° Angled Tab**, **Cullenect Snap-Fit Rail**, or **Flat Tab**, plus internal dividers, front finger scoop, 6×2 mm magnet pockets, and optional **color-coded `.3MF` stacking lip**.
- **Honeycomb Storage Wall (HSW) Connector:** Optional rear hex mounting plugs so your Gridfinity bin snaps onto HSW panels (pairs with **Orca HSW Studio** by `@sevenlabs3d`).

![Smart Bins — 42mm / 21mm Half-Grid, Cullenect, 45° & HSW Connector](https://raw.githubusercontent.com/hdonin/orca-gridfinity-studio/main/img/ogs2.png)

### 3. 🏷️ Multicolor `.3MF` Labels & Batch Plate (AMS / ACE Pro)
- Generate **Cullenect Snap-Fit Tags**, **Standard Tab Inserts**, or **Magnetic Drawer Plates** with crisp vector text and 10 workshop icons (screws, bolts, hex nuts, wrenches, drill bits, SD, USB, batteries, electronics, cutters).
- **Batch Plate Mode:** Type a comma-separated list (e.g., `M2, M2.5, M3, M4, M5, M6`) to generate an entire 2-color `.3MF` label plate in one click.

![Multicolor .3MF Batch Labels](https://raw.githubusercontent.com/hdonin/orca-gridfinity-studio/main/img/ogs3.png)

### 4. 🧩 True Drawer-to-Bed Auto-Split Baseplates
- Enter your **drawer width × depth (mm)** and let the plugin auto-detect your printer's real build plate (or enter it manually).
- Automatically splits oversized drawers into guaranteed bed-fitting watertight tiles (**Skeleton** or **Solid + 6×2 mm Magnet Pockets**) with **Auto Edge Padding** and **Interlocking Dovetail Joints** — press **`A` (Auto-Arrange)** in OrcaSlicer to distribute across plates in one click.

![Drawer Baseplate Auto-Split](https://raw.githubusercontent.com/hdonin/orca-gridfinity-studio/main/img/ogs4.png)

## 🧩 More Plugins by `@sevenlabs3d`
- **Orca Honeycomb Storage Wall (HSW) Studio:** Modular wall planner for HSW, openGrid (28 mm), Multiboard (25 mm), and IKEA SKÅDIS (40 mm) with Auto-Split, `STL → Wall` converter, and Multicolor `.3MF` Wall Labels ([GitHub](https://github.com/hdonin/orca-hsw-studio)).
- **Orca AI Optimizer Pro:** Offline 3D geometry physics engine + 6 AI providers (including Local AI `Ollama` / `llama.cpp` / LM Studio), G-code Auditor, Filament Doctor, and Pricing Calculator ([GitHub](https://github.com/hdonin/orca-ai-optimizer-pro)).
- **Orca Customizer Studio:** 7 offline parametric studios with multicolor PNG/JPG/SVG image importer — Keychains, Signs, Cake Topper 2.0, Cookie Cutters, Paper Embosser, Lightboxes, and 3D QR Plaques ([GitHub](https://github.com/hdonin/orca-customizer-studio)).

## 🔒 Security & Open Source
- **Low-risk compliant:** 100% offline pure Python + NumPy, zero network requests, zero external binaries, cross-platform safe on Windows 10/11, macOS, and Linux.
- **Open source (MIT):** Source code, `LICENSE`, and `SECURITY.md` available at [hdonin/orca-gridfinity-studio](https://github.com/hdonin/orca-gridfinity-studio).

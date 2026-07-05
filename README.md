# Thermal Runaway Simulator

A physics-based simulator modeling thermal runaway in power transistors (MOSFETs/BJTs).

## Problem
High-power transistors generate heat proportional to I²R losses. As junction
temperature rises, leakage current increases, which increases power dissipation,
which raises temperature further — a positive feedback loop that can destroy
the device if heat dissipation can't keep pace.

## What this models
- Transient thermal response (junction → case → heatsink → ambient)
- Heatsink material/geometry selection (aluminum vs copper, fin area, etc.)
- Time-to-failure prediction given a fixed electrical load
- Visualization of temperature trajectory vs. destruct threshold

## Status
🚧 Early development

## Stack
- **Rust**
- [`eframe`](https://crates.io/crates/eframe) / [`egui`](https://crates.io/crates/egui) — native GUI and application shell
- [`egui_plot`](https://crates.io/crates/egui_plot) — real-time plotting of temperature trajectories
- `std::time::Instant` — simulation timestep tracking

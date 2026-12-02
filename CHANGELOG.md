# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- Dual `MIT OR Apache-2.0` license files (`LICENSE-MIT`, `LICENSE-APACHE`).
- Complete `Cargo.toml` metadata for `crates.io` and `docs.rs`.
- Automated GitHub Release and `crates.io` publishing workflow.

### Fixed
- Resolved Clippy lints in `hal/stm32f1_dma.rs`, `telemetry.rs`, and `lib.rs`.

## [0.7.0] - 2026-09-27

### Added
- High-precision, zero-jitter async SMT160 temperature sensor driver for STM32 (`no_std`).
- `I32F32` fixed-point duty-cycle math, DMA capture support, and jitter diagnostics.

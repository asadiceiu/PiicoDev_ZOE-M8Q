# Changelog

All notable changes to `PiicoDev_ZOE_M8Q` are documented here. This project follows
[Semantic Versioning](https://semver.org/).

## [1.1.0] — 2026-07

### Added
- **Software backup power management** for duty-cycled / battery use:
  - `enter_backup(duration_ms=0)` — sends `UBX-RXM-PMREQ` (v0, `EXTINT0` set as a wakeup
    source) to drop the receiver into software backup (~20–25 mA → ~µA).
  - `wake(pulses=16, gap_ms=40)` — bursts DDC activity to rouse the receiver; returns
    `bytes_available`.
  - Internal UBX transmit helpers (`_ubx_frame()` with Fletcher checksum, `_write_ubx()`).
- Documented the important caveat that waking over I2C is not guaranteed when a `V_BCKP`
  backup domain holds the software-backup state — a hardware **EXTINT** or **RESET_N** pulse
  is the reliable wake.

### Notes
- NMEA parsing, the epoch-aggregation fix logic, and the read path are unchanged from 1.0.0.

## [1.0.0] — 2026-07

### Added
- Initial release: non-blocking `update()` DDC/I2C reader + NMEA parser for the u-blox
  ZOE-M8Q.
- Multi-GNSS **epoch aggregation** — groups a 1 Hz epoch by its UTC time field and commits
  the best result (max GSA fix dimension, OR-ed position validity), so a per-constellation
  "no-fix" sentence can't clobber a good fix.
- Clean API: `has_fix`, `latitude`/`longitude` (signed decimal), `fix_type`, `satellites`,
  `satellites_in_view`, `altitude`, `speed_knots`, `timestamp`, `date`.
- Diagnostic counters: `bytes_read`, `sentences_parsed`, `checksum_errors`, `i2c_errors`.
- Bundles `PiicoDev_Unified.py`; `mip`/`package.json` install support; `examples/read_gps.py`.

[1.1.0]: https://github.com/asadiceiu/PiicoDev_ZOE-M8Q/releases/tag/v1.1.0
[1.0.0]: https://github.com/asadiceiu/PiicoDev_ZOE-M8Q/releases/tag/v1.0.0

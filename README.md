# PiicoDev® ZOE-M8Q GPS — MicroPython

A lightweight, **non-blocking** MicroPython driver for the **u-blox ZOE-M8Q** GNSS
receiver over **I2C (Qwiic / PiicoDev)**. Written in the PiicoDev idiom so the GPS
shares one I2C bus with other PiicoDev modules (TMP117, BME280, LIS3DH, …) — no UART
wiring required.

Runs on the Raspberry Pi Pico / Pico W / **Pico 2 W** and any MicroPython board the
[PiicoDev Unified library](https://piico.dev/unified) supports.

> Not affiliated with Core Electronics. "PiicoDev" is their trademark; this is a
> community driver built on their open Unified I2C layer.

## Features

- **Non-blocking** `update()` — drains the receiver's DDC FIFO and parses complete
  NMEA sentences without blocking your loop.
- **Multi-GNSS aware.** The M8 chip runs GPS + GLONASS + Galileo and emits several
  sentences per epoch. The parser aggregates a whole epoch and commits the *best*
  result, so a single per-constellation "no-fix" sentence can't wipe out a good fix
  (a common bug in naïve NMEA parsers).
- **Clean API** — `has_fix`, decimal `latitude`/`longitude`, `fix_type` (2D/3D),
  `satellites`, `altitude`, UTC `timestamp`/`date`, plus diagnostic counters.
- **Shared bus** — sits on the same Qwiic/PiicoDev I2C bus as your other sensors.

## Hardware & wiring

Plug the ZOE-M8Q into your board's Qwiic/PiicoDev I2C connector — that's the whole
wiring job (SDA, SCL, 3V3, GND). Default I2C address is **0x42**.

On a Raspberry Pi Pico PiicoDev expansion board the default bus is **I2C0
(SDA = GP8, SCL = GP9)**. A clear view of the sky is required for a fix; a cold start
can take **30–90 s**.

> **Tip — keep time across reboots:** if your ZOE-M8Q board has a backup battery /
> supercap on **V_BCKP**, the receiver keeps its RTC and ephemeris while powered off,
> giving near-instant warm starts and valid UTC (`timestamp`/`date`) even before a
> position fix.

## Install

**Files needed on the board:** `PiicoDev_ZOE_M8Q.py` and `PiicoDev_Unified.py`.

### With `mpremote` + `mip` (from GitHub)
```bash
mpremote mip install github:asadiceiu/PiicoDev_ZOE-M8Q
```

### Manually
Copy `PiicoDev_ZOE_M8Q.py` and `PiicoDev_Unified.py` to your board (via
[Thonny](https://thonny.org/) or `mpremote fs cp ...`).

## Quick start

```python
from PiicoDev_ZOE_M8Q import PiicoDev_ZOE_M8Q
from PiicoDev_Unified import sleep_ms

gps = PiicoDev_ZOE_M8Q()          # default bus, address 0x42

while True:
    gps.update()                  # non-blocking read + parse
    if gps.has_fix:
        print(gps.fix_type, "D fix:", gps.latitude, gps.longitude,
              "sats:", gps.satellites)
    else:
        print("acquiring...", gps.satellites_in_view, "sats in view")
    sleep_ms(1000)
```

See [`examples/read_gps.py`](examples/read_gps.py) for a slightly fuller version.

## API

### `PiicoDev_ZOE_M8Q(bus=None, freq=None, sda=None, scl=None, address=0x42)`
Construct on the default (or a specified) I2C bus. Pass `sda`/`scl`/`bus` to use a
non-default bus, or `address=` if you changed the receiver's I2C address.

### `update(max_read=1024) -> int`
Read whatever the receiver has queued, parse any **complete** NMEA sentences, and
refresh the fix state. Non-blocking; returns the number of valid sentences parsed
this call. Call it regularly (e.g. every 100–1000 ms).

### Fix state (attributes, updated by `update()`)
| Attribute | Type | Meaning |
|-----------|------|---------|
| `has_fix` | `bool` | `True` when `fix_type >= 2` |
| `fix_type` | `int` | `0` = none, `2` = 2D, `3` = 3D |
| `latitude` / `longitude` | `float` \| `None` | Signed decimal degrees |
| `satellites` | `int` | Satellites used in the solution |
| `satellites_in_view` | `int` | Satellites the antenna can see |
| `altitude` | `float` \| `None` | Metres above mean sea level |
| `speed_knots` | `float` \| `None` | Speed over ground |
| `timestamp` | `(h, m, s)` \| `None` | UTC time |
| `date` | `(day, month, year)` \| `None` | UTC date |

### Diagnostics (counters, handy for bring-up)
`bytes_read`, `sentences_parsed`, `checksum_errors`, `i2c_errors`.

Typical bring-up progression: `bytes_read` climbs → `sentences_parsed` climbs →
`satellites_in_view` > 0 → `has_fix` becomes `True`. If `i2c_errors` climbs and
`bytes_read` stays 0, check the Qwiic cable, power, and the address (0x42).

### Power management — software backup (for battery / duty-cycled use)

To save power between fixes, put the receiver into u-blox **software backup**
(`UBX-RXM-PMREQ`) — it drops from ~20–25 mA to ~µA — then wake it on demand:

```python
gps.enter_backup()     # -> software backup (~µA); ephemeris/time retained via V_BCKP
# ... sleep your MCU / do other work ...
gps.wake()             # rouse it, then resume update() (warm start ~1–2 s)
```

- **`enter_backup(duration_ms=0)`** — send `UBX-RXM-PMREQ` (v0). `duration_ms=0` = stay in
  backup until woken. Returns `True` if the frame was written (`RXM-PMREQ` is not ACKed, so
  this confirms transmit, not that backup engaged).
- **`wake(pulses=16, gap_ms=40)`** — generate DDC activity (dummy `0xFF` writes + reads) to
  rouse the receiver; returns `bytes_available` after (`0` if still asleep).

> ⚠️ **Waking over I2C is not guaranteed.** In software backup the DDC/I2C interface is
> powered down, and if the board has a **`V_BCKP` backup battery/supercap** the backup state
> survives even a full power cycle. The reliable wakes are a **hardware EXTINT edge** (pulse
> the module's `INT` pin) or a **`RESET_N` pulse** (the `RST` pin, ≥ 10 ms low). `enter_backup()`
> already sets `EXTINT0` as a wakeup source, so a short pulse on `INT` is the intended resume;
> keep `RST` as a deadlock fallback. Confirm success via `bytes_read` climbing after the wake.

## How the fix logic works

Each NMEA field maps as follows: **GGA** gives position, satellites-used and altitude;
**RMC** gives date/time and validity; **GSA** gives the 2D/3D fix dimension; **GSV**
gives satellites-in-view. Because the M8 emits these per-constellation within one 1 Hz
epoch, the driver keys on the UTC time field to group an epoch, then commits the best
result (max GSA dimension, OR-ed position validity). `has_fix`/position therefore lag
real time by ≤ 1 epoch (~1 s) — negligible for typical use.

## Troubleshooting

| Symptom | Likely cause |
|---------|--------------|
| `i2c_errors` climbing, `bytes_read` = 0 | Wiring/power/address — module not responding at 0x42 |
| `bytes_read` climbs, `sentences_parsed` = 0 | Receiving data but no valid NMEA — check module health |
| `sentences_parsed` climbs, `satellites_in_view` = 0 | Need open sky — move outdoors and wait |
| Sats in view but no fix | Normal during acquisition; cold start 30–90 s |

## License

MIT — see [LICENSE](LICENSE). Bundles `PiicoDev_Unified.py` from
[Core Electronics](https://github.com/CoreElectronics/CE-PiicoDev-Unified) (also MIT).

---

### Release

Author: **Asad Asaduzzaman** · Repo: **github.com/asadiceiu/PiicoDev_ZOE-M8Q** ·
Version **1.1.0** (`__version__` in the driver + `package.json`) — see
[`CHANGELOG.md`](CHANGELOG.md). To publish: push to GitHub and tag `v1.1.0`.

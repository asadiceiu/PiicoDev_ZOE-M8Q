"""
PiicoDev_ZOE_M8Q — MicroPython driver for the u-blox ZOE-M8Q GPS over I2C (Qwiic/DDC).

A lightweight, non-blocking driver written in the PiicoDev idiom: it shares the
PiicoDev Unified I2C layer, so the GPS drops onto the same Qwiic/PiicoDev bus as
other modules (TMP117, BME280, LIS3DH, ...). Works on the Raspberry Pi Pico / Pico W
/ Pico 2 W and any MicroPython board the Unified library supports.

Highlights
----------
* Non-blocking `update()` — drains the DDC FIFO and parses complete NMEA sentences.
* Multi-GNSS aware — the M8 chip emits several sentences per epoch (GNGGA + per-
  constellation GxGSA/GxGSV). The parser aggregates a whole epoch and commits the
  best result, so a single "no fix" sentence can't clobber a good fix.
* Clean API: `.has_fix`, `.latitude`, `.longitude`, `.fix_type`, `.satellites`,
  `.altitude`, `.timestamp`, `.date`, plus diagnostic counters.
* Power management: `.enter_backup()` / `.wake()` drive UBX software backup
  (`RXM-PMREQ`) for duty-cycled, battery-powered use (~20-25 mA -> ~uA between fixes).
  Note: waking over I2C isn't guaranteed — see the wake() docstring (EXTINT/RST).

How it talks to the receiver
----------------------------
u-blox calls its I2C interface "DDC". Default 7-bit address is 0x42. The receiver
exposes three registers (u-blox M8 receiver description, "DDC port"):

    0xFD  high byte of "bytes available" count
    0xFE  low  byte of "bytes available" count
    0xFF  data-stream register — read repeatedly to drain the NMEA FIFO

When nothing is pending the receiver returns 0xFF padding bytes, which are skipped.
NMEA sentences are ASCII lines starting with '$' and ending with CRLF.

Wiring
------
Connect the module to the board's Qwiic/PiicoDev I2C connector (SDA/SCL/3V3/GND).
On a Pico expansion board the default bus is I2C0 (SDA=GP8, SCL=GP9). Default
address is 0x42; override via the `address=` argument if you changed it.

Quick start
-----------
    from PiicoDev_ZOE_M8Q import PiicoDev_ZOE_M8Q
    from PiicoDev_Unified import sleep_ms
    gps = PiicoDev_ZOE_M8Q()
    while True:
        gps.update()                 # drains I2C, parses complete sentences
        if gps.has_fix:
            print(gps.latitude, gps.longitude, gps.fix_type, gps.satellites)
        sleep_ms(500)

Dependencies : PiicoDev_Unified.py (https://piico.dev/unified) — bundled in this repo.
Repository   : https://github.com/asadiceiu/PiicoDev_ZOE-M8Q
License      : MIT (see LICENSE)
"""

__version__ = "1.1.0"

from PiicoDev_Unified import *

try:
    import struct
except ImportError:
    import ustruct as struct

compat_str = '\nUnified PiicoDev library out of date.  Get the latest module: https://piico.dev/unified \n'

_I2C_ADDRESS   = 0x42
_REG_BYTES_HI  = 0xFD   # 0xFD/0xFE = 16-bit "bytes available"
_REG_STREAM    = 0xFF   # data-stream register

_MAX_READ      = 1024   # cap bytes pulled per update() (NMEA burst is ~<800 B/s)
_MAX_LINE      = 120    # guard against a runaway partial line

# UBX protocol (used only for power management — see enter_backup/wake).
_UBX_SYNC = b"\xB5\x62"


def _ubx_frame(msg_class, msg_id, payload=b""):
    """Build a UBX frame: sync(2) + class + id + length(2, little-endian) + payload +
    2-byte Fletcher checksum (computed over class..payload)."""
    body = bytes((msg_class, msg_id, len(payload) & 0xFF, (len(payload) >> 8) & 0xFF)) + payload
    ck_a = ck_b = 0
    for b in body:
        ck_a = (ck_a + b) & 0xFF
        ck_b = (ck_b + ck_a) & 0xFF
    return _UBX_SYNC + body + bytes((ck_a, ck_b))


def _nmea_checksum_ok(sentence):
    """Validate the *XX checksum on a raw NMEA sentence (no CRLF, leading '$')."""
    if not sentence.startswith("$") or "*" not in sentence:
        return False
    body, _, checksum = sentence[1:].partition("*")
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    try:
        return calc == int(checksum, 16)
    except ValueError:
        return False


def _to_decimal(value, hemisphere):
    """NMEA ddmm.mmmm / dddmm.mmmm + N/S/E/W  ->  signed decimal degrees."""
    if not value or not hemisphere:
        return None
    try:
        dot = value.index(".")
        deg_len = dot - 2                 # longitude has 3 degree digits, latitude 2
        degrees = float(value[:deg_len])
        minutes = float(value[deg_len:])
    except (ValueError, IndexError):
        return None
    decimal = degrees + minutes / 60.0
    if hemisphere in ("S", "W"):
        decimal = -decimal
    return round(decimal, 6)


def _parse_time(field):
    """HHMMSS(.ss) -> (h, m, s) ints, or None."""
    if not field or len(field) < 6:
        return None
    try:
        return (int(field[0:2]), int(field[2:4]), int(float(field[4:])))
    except ValueError:
        return None


def _parse_date(field):
    """DDMMYY -> (day, month, year4) or None."""
    if not field or len(field) < 6:
        return None
    try:
        return (int(field[0:2]), int(field[2:4]), 2000 + int(field[4:6]))
    except ValueError:
        return None


class PiicoDev_ZOE_M8Q(object):
    def __init__(self, bus=None, freq=None, sda=None, scl=None, address=_I2C_ADDRESS):
        try:
            if compat_ind >= 1:
                pass
            else:
                print(compat_str)
        except:
            print(compat_str)
        self.i2c  = create_unified_i2c(bus=bus, freq=freq, sda=sda, scl=scl)
        self.addr = address

        # --- Committed fix state (None/0 until a full epoch is parsed) ---
        self.latitude           = None    # decimal degrees, signed
        self.longitude          = None    # decimal degrees, signed
        self.fix_type           = 0       # 0 = none, 2 = 2D, 3 = 3D
        self.satellites         = 0       # satellites used in the solution
        self.satellites_in_view = 0       # satellites the antenna can see (GSV)
        self.altitude           = None    # metres above mean sea level
        self.speed_knots        = None
        self.timestamp          = None    # (h, m, s) UTC
        self.date               = None    # (day, month, year)

        # --- Diagnostics (drive field-status logging / LED) ---
        self.bytes_read       = 0
        self.sentences_parsed = 0         # sentences that passed checksum
        self.checksum_errors  = 0
        self.i2c_errors       = 0

        self._buffer = bytearray()

        # --- Epoch aggregation state ---------------------------------------
        # The M8 chip is multi-GNSS: each 1 Hz epoch emits several sentences
        # (GNGGA + several GxGSA + GxGSV...). A single "no fix" sentence in that
        # burst must NOT clobber a good fix set by another. So we accumulate a
        # whole epoch (keyed on the UTC time field) and commit the *best* result
        # only when the next epoch begins. Reset per epoch:
        self._epoch = None                # current epoch's UTC time token
        self._e_gsv = {}                  # per-talker sats-in-view for this epoch
        self._reset_epoch()

    def _reset_epoch(self):
        self._e_posfix = False            # any GGA quality>0 or RMC 'A'
        self._e_lat    = None
        self._e_lon    = None
        self._e_fixdim = 0                # max GSA fix type (2 or 3) this epoch
        self._e_sats   = 0               # max GGA numSats this epoch
        self._e_alt    = None
        self._e_speed  = None
        self._e_time   = None
        self._e_date   = None
        self._e_gsv    = {}

    # ---------------- public ----------------

    @property
    def has_fix(self):
        return self.fix_type >= 2

    def update(self, max_read=_MAX_READ):
        """Non-blocking: pull whatever the receiver has queued, parse any complete
        NMEA sentences, and refresh the fix state. Returns the number of valid
        sentences parsed this call."""
        n = self._bytes_available()
        if n <= 0:
            return 0
        chunk = self._read_stream(min(n, max_read))
        if not chunk:
            return 0
        self.bytes_read += len(chunk)

        parsed = 0
        for byte in chunk:
            if byte == 0xFF:                    # idle padding
                continue
            if byte == 0x0A:                    # LF -> end of line
                line = self._buffer.decode("ascii", "ignore").strip()
                self._buffer = bytearray()
                if line and self._parse_sentence(line):
                    parsed += 1
            elif byte != 0x0D:                  # ignore CR, collect the rest
                if len(self._buffer) < _MAX_LINE:
                    self._buffer.append(byte)
                else:
                    self._buffer = bytearray()  # runaway line -> drop it
        return parsed

    # ---------------- I2C (DDC) ----------------

    def _bytes_available(self):
        try:
            raw = self.i2c.readfrom_mem(self.addr, _REG_BYTES_HI, 2)
            return (raw[0] << 8) | raw[1]
        except Exception:
            self.i2c_errors += 1
            return 0

    def _read_stream(self, count):
        if count <= 0:
            return b""
        try:
            # Point at the stream register and read `count` bytes; the receiver
            # returns successive FIFO bytes from register 0xFF.
            return self.i2c.readfrom_mem(self.addr, _REG_STREAM, count)
        except Exception:
            self.i2c_errors += 1
            return b""

    # ---------------- Power management (UBX-RXM-PMREQ) ----------------
    # The DDC (I2C) port accepts writes to the stream register (0xFF). We use this only
    # to send UBX-RXM-PMREQ so the receiver can enter a low-power "backup" state between
    # duty-cycle windows, then be roused by I2C activity. Requires a UBX build (default).

    def _write_ubx(self, frame):
        """Write a raw UBX frame to the receiver via the DDC stream register (0xFF)."""
        try:
            self.i2c.writeto_mem(self.addr, _REG_STREAM, frame)
            return True
        except Exception:
            self.i2c_errors += 1
            return False

    def enter_backup(self, duration_ms=0):
        """Put the receiver into software backup via UBX-RXM-PMREQ (v0, 16-byte payload).

        duration_ms=0 means "until woken" (see wake()). In backup the module drops from
        ~20-25 mA to ~microamps; ephemeris/almanac + time are retained through its V_BCKP
        backup so the next wake is a fast warm start (~1-2 s). RXM-PMREQ is not ACKed, so
        this returns True if the frame was written, not that backup was confirmed."""
        # version(U1)=0, reserved1(U1[3]), duration(U4 ms), flags(X4), wakeupSources(X4).
        # flags: bit1 backup (0x2) | bit2 force (0x4).
        # wakeupSources: uartrx (0x08) | extint0 (0x20) — DDC activity also rouses it.
        payload = struct.pack("<BxxxIII", 0, duration_ms, 0x02 | 0x04, 0x08 | 0x20)
        return self._write_ubx(_ubx_frame(0x02, 0x41, payload))

    def wake(self, pulses=16, gap_ms=40):
        """Try to rouse the receiver from backup with a burst of DDC activity — the u-blox
        wake trigger is data/edges on the comm port, so we write dummy 0xFF bytes (idle
        padding, ignored by the parser) and read the byte-count register several times.
        Returns bytes_available after the burst (0 if still asleep).

        NOTE: waking a u-blox from SOFTWARE backup over I2C is NOT guaranteed. If the board's
        V_BCKP backup keeps the backup state alive across power cycles, only a hardware EXTINT
        edge (a wake wire) or draining V_BCKP will recover it — I2C activity may not."""
        for _ in range(pulses):
            try:
                self.i2c.writeto_mem(self.addr, _REG_STREAM, b"\xff\xff")
            except Exception:
                self.i2c_errors += 1
            try:
                self.i2c.readfrom_mem(self.addr, _REG_BYTES_HI, 2)
            except Exception:
                self.i2c_errors += 1
            sleep_ms(gap_ms)
        return self._bytes_available()

    # ---------------- NMEA parsing ----------------

    def _parse_sentence(self, sentence):
        if not _nmea_checksum_ok(sentence):
            self.checksum_errors += 1
            return False
        self.sentences_parsed += 1
        fields = sentence[1:].split("*")[0].split(",")
        talker = fields[0][:2]          # GP / GN / GL / GA ...
        kind   = fields[0][-3:]         # 3-char message type
        if   kind == "GGA": self._parse_gga(fields)
        elif kind == "RMC": self._parse_rmc(fields)
        elif kind == "GSA": self._parse_gsa(fields)
        elif kind == "GSV": self._parse_gsv(fields, talker)
        else:               return False
        return True

    def _begin_epoch(self, time_field):
        """A timed sentence (GGA/RMC) starts/continues an epoch. When its UTC time
        differs from the epoch in progress, commit that epoch and start a fresh one."""
        if time_field and time_field != self._epoch:
            if self._epoch is not None:
                self._commit_epoch()
            self._epoch = time_field
            self._reset_epoch()

    def _commit_epoch(self):
        """Publish the best result accumulated over the epoch to the public fields."""
        have = self._e_posfix or self._e_fixdim >= 2
        if have:
            self.fix_type = self._e_fixdim if self._e_fixdim >= 2 else 2
            if self._e_lat is not None:  self.latitude  = self._e_lat
            if self._e_lon is not None:  self.longitude = self._e_lon
            if self._e_alt is not None:  self.altitude  = self._e_alt
        else:
            self.fix_type = 0
        self.satellites = self._e_sats
        if self._e_gsv:                              # only touch when GSV seen this epoch
            self.satellites_in_view = sum(self._e_gsv.values())
        if self._e_time:  self.timestamp = self._e_time
        if self._e_date:  self.date = self._e_date
        if self._e_speed is not None: self.speed_knots = self._e_speed

    def _parse_gga(self, f):
        # $..GGA,time,lat,N,lon,E,quality,numSats,HDOP,alt,M,...
        self._begin_epoch(f[1])
        t = _parse_time(f[1])
        if t: self._e_time = t
        if f[6] in ("", "0"):           # this constellation has no fix — don't clobber
            return
        self._e_posfix = True
        lat = _to_decimal(f[2], f[3]); lon = _to_decimal(f[4], f[5])
        if lat is not None: self._e_lat = lat
        if lon is not None: self._e_lon = lon
        try:
            n = int(f[7]) if f[7] else 0
            if n > self._e_sats: self._e_sats = n
        except ValueError: pass
        try:
            if f[9]: self._e_alt = float(f[9])
        except ValueError: pass

    def _parse_rmc(self, f):
        # $..RMC,time,status,lat,N,lon,E,speed,course,date,...
        self._begin_epoch(f[1])
        t = _parse_time(f[1])
        if t: self._e_time = t
        d = _parse_date(f[9]) if len(f) > 9 else None
        if d: self._e_date = d
        if f[2] != "A":                 # 'A' valid, 'V' void — don't clobber a good epoch
            return
        self._e_posfix = True
        lat = _to_decimal(f[3], f[4]); lon = _to_decimal(f[5], f[6])
        if lat is not None: self._e_lat = lat
        if lon is not None: self._e_lon = lon
        try:
            if f[7]: self._e_speed = float(f[7])
        except ValueError: pass

    def _parse_gsa(self, f):
        # $..GSA,mode1,fixType,sv,sv,...  fixType: 1=none, 2=2D, 3=3D
        # No time field — belongs to the epoch in progress. Keep the BEST dimension
        # across this epoch's per-constellation GSA sentences (never downgrade).
        try:
            ft = int(f[2])
        except (ValueError, IndexError):
            return
        if ft > self._e_fixdim:
            self._e_fixdim = ft

    def _parse_gsv(self, f, talker):
        # $xxGSV,numMsgs,msgNum,satsInView,...  one GSV group per constellation;
        # total in view = sum across talkers (GP + GL + GA...) within the epoch.
        try:
            self._e_gsv[talker] = int(f[3])
        except (ValueError, IndexError):
            pass


if __name__ == "__main__":
    # Minimal on-device smoke test.
    from utime import sleep_ms
    gps = PiicoDev_ZOE_M8Q()
    print("ZOE-M8Q reading on I2C 0x{:02X}...".format(gps.addr))
    while True:
        gps.update()
        if gps.has_fix:
            print("FIX {}D  lat={} lon={}  sats={}  alt={}m".format(
                gps.fix_type, gps.latitude, gps.longitude, gps.satellites, gps.altitude))
        else:
            print("acquiring... bytes={} nmea={} view={} err={}".format(
                gps.bytes_read, gps.sentences_parsed, gps.satellites_in_view, gps.i2c_errors))
        sleep_ms(1000)

"""
read_gps.py — minimal example for PiicoDev_ZOE_M8Q.

Reads the u-blox ZOE-M8Q over I2C and prints a fix once it's acquired. A cold start
with a clear view of the sky can take 30-90 s; keep the antenna outdoors / by a window.

Copy PiicoDev_ZOE_M8Q.py and PiicoDev_Unified.py to your board, then run this file.
"""

from PiicoDev_ZOE_M8Q import PiicoDev_ZOE_M8Q
from PiicoDev_Unified import sleep_ms

gps = PiicoDev_ZOE_M8Q()          # default I2C bus, address 0x42
print("Reading ZOE-M8Q on I2C 0x{:02X} — waiting for a fix...".format(gps.addr))

while True:
    gps.update()                  # non-blocking: read I2C + parse any full sentences

    if gps.has_fix:
        print("FIX {}D  lat={:.6f}  lon={:.6f}  sats={}  alt={}m  UTC={}".format(
            gps.fix_type, gps.latitude, gps.longitude,
            gps.satellites, gps.altitude, gps.timestamp))
    else:
        # Diagnostics while acquiring: bytes read, valid sentences, sats in view.
        print("acquiring...  bytes={}  nmea={}  in_view={}  i2c_err={}".format(
            gps.bytes_read, gps.sentences_parsed,
            gps.satellites_in_view, gps.i2c_errors))

    sleep_ms(1000)

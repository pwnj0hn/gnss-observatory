import argparse
from collections import deque
import math
import os
import sys
import threading
import time
import pynmea2
import serial
from datetime import datetime, timezone
import shutil
import re

RESET = "\033[0m"
BOLD = "\033[1m"
DIM = "\033[2m"

TALKER_INFO = {
    "GP": ("GPS", "G", (80, 175, 255)),
    "GL": ("GLONASS", "R", (255, 95, 95)),
    "GA": ("Galileo", "E", (80, 235, 130)),
    "BD": ("BeiDou", "C", (255, 205, 70)),
    "GB": ("BeiDou", "C", (255, 205, 70)),
    "GQ": ("QZSS", "J", (210, 130, 255)),
    "GI": ("NavIC", "I", (255, 150, 100)),
}
SYS_ID_MAP = {
    "1": "GPS",
    "2": "GLONASS",
    "3": "Galileo",
    "4": "BeiDou",
    "5": "QZSS",
    "6": "NavIC",
}
FIX_LABELS = {
    0: "SEARCHING",
    1: "GNSS FIX",
    2: "DGPS / SBAS",
    4: "RTK FIXED",
    5: "RTK FLOAT",
    6: "DEAD RECKONING",
}
BRAILLE_BITS = (
    (0x01, 0x08),
    (0x02, 0x10),
    (0x04, 0x20),
    (0x40, 0x80),
)
BLOCKS = (" ", "▏", "▎", "▍", "▌", "▋", "▊", "▉", "█")
SPARKS = ("▁", "▂", "▃", "▄", "▅", "▆", "▇", "█")
SPINNER = ("⠋", "⠙", "⠹", "⠸", "⠼", "⠴", "⠦", "⠧", "⠇", "⠏")

lock = threading.Lock()
state = {
    "utc": "--:--:--",
    "fix": 0,
    "lat": None,
    "lon": None,
    "alt": None,
    "spd_kmh": None,
    "sats_total": 0,
    "hdop": "-",
    "pdop": "-",
    "vdop": "-",
    "gst": None,
    "gst_hist": deque(maxlen=34),
    "sats_view": {},
    "sats_used": set(),
    "packets": 0,
    "last_rx": 0.0,
    "error": "Connecting...",
    "used_groups": {},
    "last_fix": 0.0,
    "last_speed": 0.0,
    "last_gst": 0.0,
    "raw": deque(maxlen=300),
    "types": {},
    "bad": 0,
    "clock": None,
    "clock_at": 0.0,
    "positions": deque(maxlen=3600),
    "gsa_at": 0.0,
    "dimension": None,
}


def fg(rgb: tuple[int, int, int]) -> str:
    return f"\033[38;2;{rgb[0]};{rgb[1]};{rgb[2]}m"


def scale_rgb(rgb: tuple[int, int, int], factor: float) -> tuple[int, int, int]:
    f = max(0.0, min(1.0, factor))
    return (int(rgb[0] * f), int(rgb[1] * f), int(rgb[2] * f))


def smooth_bar(value: float, max_value: float, width: int) -> str:
    clamped = max(0.0, min(max_value, value))
    total_eighths = int(round((clamped / max_value) * width * 8))
    full = total_eighths // 8
    rem = total_eighths % 8
    bar = "█" * full
    if full < width:
        bar += BLOCKS[rem] + "░" * (width - full - 1)
    return bar


def sparkline(values: list[float], width: int = 34) -> str:
    if not values:
        return "·" * width
    tail = values[-width:]
    lo = min(tail)
    hi = max(tail)
    span = max(0.05, hi - lo)
    chars = []
    for v in tail:
        idx = int(round((v - lo) / span * (len(SPARKS) - 1)))
        chars.append(SPARKS[max(0, min(len(SPARKS) - 1, idx))])
    return "".join(chars).rjust(width, "·")


def constellation(talker, prn):
    if talker in TALKER_INFO:
        return TALKER_INFO[talker][0]
    if talker == "GN":
        n = int(prn)
        for lo, hi, name in ((1,32,"GPS"),(65,96,"GLONASS"),(193,202,"QZSS"),(203,237,"BeiDou"),(301,336,"Galileo"),(401,463,"BeiDou")):
            if lo <= n <= hi:
                return name
    return "Unknown"


def sat_key(name, prn):
    n = int(prn)
    offset = {"GLONASS":64,"Galileo":300,"BeiDou":200,"QZSS":192}.get(name,0)
    if offset and n > offset and n <= offset + 63:
        n -= offset
    if name == "BeiDou" and 401 <= n <= 463:
        n -= 400
    return name, str(n)


PALETTE = {v[0]: v[1:] for v in TALKER_INFO.values()}
PALETTE["Unknown"] = ("?", (160,160,160))


def ingest(raw, now):
    msg = pynmea2.parse(raw, check=True)
    fields = raw.split("*")[0].split(",")
    stype = msg.sentence_type
    with lock:
        state["packets"] += 1
        state["raw"].append(raw)
        state["types"][stype] = state["types"].get(stype, 0) + 1
        state["last_rx"] = now
        state["error"] = ""
        if stype == "RMC":
            state["spd_kmh"] = float(msg.spd_over_grnd) * 1.852 if msg.status == "A" and msg.spd_over_grnd is not None else None
            state["last_speed"] = now
            if msg.status == "A" and msg.datestamp and msg.timestamp:
                dt = datetime.combine(msg.datestamp, msg.timestamp).replace(tzinfo=timezone.utc)
                state["clock"] = (dt.timestamp(), time.time())
                state["clock_at"] = now
        elif stype == "GGA":
            q = int(msg.gps_qual or 0)
            state.update(utc=msg.timestamp.strftime("%H:%M:%S") if msg.timestamp else "--:--:--", fix=q,
                         lat=msg.latitude if q and msg.lat and msg.lon else None,
                         lon=msg.longitude if q and msg.lat and msg.lon else None,
                         alt=float(msg.altitude) if q and msg.altitude is not None else None,
                         sats_total=int(msg.num_sats or 0), hdop=msg.horizontal_dil or "-", last_fix=now)
            if q in (1,2,3,4,5) and state["lat"] is not None:
                if not state["positions"] or now-state["positions"][-1][0] >= 0.9:
                    state["positions"].append((now,state["lat"],state["lon"],state["alt"]))
        elif stype == "GST" and len(fields) >= 9:
            vals = tuple(float(x) for x in fields[6:9])
            if all(math.isfinite(x) and x >= 0 for x in vals):
                err = math.hypot(*vals)
                state["gst"] = (*vals, err)
                state["gst_hist"].append(err)
                state["last_gst"] = now
        elif stype == "GSA" and len(fields) >= 18:
            state["gsa_at"] = now
            state["dimension"] = fields[2]
            name = SYS_ID_MAP.get(fields[18]) if len(fields) > 18 else None
            name = name or TALKER_INFO.get(msg.talker, (None,))[0]
            keys = {sat_key(name or constellation(msg.talker,p), p) for p in fields[3:15] if p.isdigit()} if fields[2] != "1" else set()
            state["used_groups"][name or msg.talker] = (now, keys)
            for k, v in zip(("pdop","hdop","vdop"),fields[15:18]):
                state[k] = v or "-"
        elif stype == "GSV":
            payload = fields[4:]
            signal = payload.pop() if len(payload) % 4 == 1 else ""
            view = state["sats_view"]
            for i in range(0,len(payload)-3,4):
                p, el, az, snr = payload[i:i+4]
                if not p.isdigit() or not el.isdigit() or not az.isdigit() or not 0 <= int(el) <= 90 or not 0 <= int(az) <= 360:
                    continue
                name = constellation(msg.talker,p)
                key = sat_key(name,p)
                code,rgb = PALETTE[name]
                info = view.get(key, {})
                signals = {k:v for k,v in info.get("signals",{}).items() if now-v[1] < 15}
                signals[signal] = (int(snr) if snr.isdigit() else None,now)
                view[key] = dict(el=int(el),az=int(az)%360,code=code,rgb=rgb,seen=now,signals=signals,snr=max((v[0] for v in signals.values() if v[0] is not None), default=None))


def reader(port, baud, stop):
    while not stop.is_set():
        try:
            with serial.Serial(port, baudrate=baud, timeout=0.5) as ser:
                while not stop.is_set():
                    raw = ser.readline().decode("ascii", errors="ignore").strip()
                    if not raw.startswith("$"):
                        continue
                    try:
                        ingest(raw, time.monotonic())
                    except (pynmea2.ParseError, ValueError, TypeError, AttributeError, IndexError):
                        with lock:
                            state["bad"] += 1
                        continue
        except (serial.SerialException, OSError) as exc:
            with lock:
                state["error"] = str(exc)
                state["last_rx"] = 0.0
            stop.wait(1)


def render_radar(
    sats_view: dict,
    sats_used: set,
    sweep_deg: float,
    phase: float,
    cell_w: int = 39,
    cell_h: int = 19,
    trails=None,
) -> list[str]:
    px_w = cell_w * 2
    px_h = cell_h * 4
    cx = (px_w - 1) / 2.0
    cy = (px_h - 1) / 2.0
    radius = min(cx, cy) - 2.0

    bits = [[0] * cell_w for _ in range(cell_h)]
    colors: list[list[tuple[int, int, int] | None]] = [[None] * cell_w for _ in range(cell_h)]
    overlay: dict[tuple[int, int], tuple[str, str]] = {}

    def plot(x: float, y: float, rgb: tuple[int, int, int]) -> None:
        ix, iy = int(round(x)), int(round(y))
        if 0 <= ix < px_w and 0 <= iy < px_h:
            r, c = iy // 4, ix // 2
            bits[r][c] |= BRAILLE_BITS[iy % 4][ix % 2]
            prev = colors[r][c]
            if prev is None or sum(rgb) > sum(prev):
                colors[r][c] = rgb

    # Radar phosphor trail spanning 55 degrees behind the sweep beam
    trail_span = 55.0
    for step in range(0, 28):
        back = step * (trail_span / 27.0)
        ang = math.radians(sweep_deg - back)
        fade = max(0.0, 1.0 - back / trail_span) ** 1.8
        beam_rgb = scale_rgb((70, 255, 165), 0.14 + 0.86 * fade)
        r_step = 2.0
        while r_step <= radius:
            plot(cx + r_step * math.sin(ang), cy - r_step * math.cos(ang), beam_rgb)
            r_step += 2.2 if step > 2 else 1.2

    # Elevation rings (0, 30, 60 deg) brightened briefly as the beam crosses
    for el in (0, 30, 60):
        ring_r = radius * (90 - el) / 90.0
        steps = max(90, int(2 * math.pi * ring_r * 1.4))
        for s in range(steps):
            deg = 360.0 * s / steps
            delta = (sweep_deg - deg) % 360.0
            glow = max(0.0, 1.0 - delta / 45.0)
            ring_rgb = scale_rgb((65, 155, 120), 0.45 + 0.55 * glow)
            a = math.radians(deg)
            plot(cx + ring_r * math.sin(a), cy - ring_r * math.cos(a), ring_rgb)

    # Crosshair axes
    t = -radius
    while t <= radius:
        plot(cx, cy + t, (32, 85, 68))
        plot(cx + t, cy, (32, 85, 68))
        t += 2.0

    # Recent satellite tracks, subdued so current positions remain prominent.
    for key, track in (trails or {}).items():
        if key not in sats_view: continue
        color = scale_rgb(sats_view[key]['rgb'], .35)
        for az, el in list(track)[::5]:
            r = radius * (90-el)/90
            a = math.radians(az)
            plot(cx+r*math.sin(a),cy-r*math.cos(a),color)

    # Cardinal labels
    overlay[(0, cell_w // 2)] = ("N", f"{BOLD}{fg((140, 255, 200))}")
    overlay[(cell_h - 1, cell_w // 2)] = ("S", fg((75, 145, 115)))
    overlay[(cell_h // 2, 0)] = ("W", fg((75, 145, 115)))
    overlay[(cell_h // 2, cell_w - 1)] = ("E", fg((75, 145, 115)))

    # Satellites with beam-hit flash and active-fix pulse
    for idx, ((cname, prn), info) in enumerate(sorted(sats_view.items())):
        r = radius * (90 - info["el"]) / 90.0
        a = math.radians(info["az"])
        col = int(round((cx + r * math.sin(a)) / 2.0))
        row = int(round((cy - r * math.cos(a)) / 4.0))
        if not (0 <= row < cell_h and 0 <= col < cell_w):
            continue
        is_used = (cname, prn) in sats_used
        delta = (sweep_deg - info["az"]) % 360.0
        flash = max(0.0, 1.0 - delta / 35.0)
        pulse = 0.78 + 0.22 * math.sin(phase * 3.5 + idx * 0.6)
        lit = tuple(min(255,int(ch*(pulse if is_used else .62)+(255-ch)*flash*.65)) for ch in info["rgb"])
        glyph = "●" if is_used else "○"
        if (row,col) in overlay:
            glyph = "◆"
        overlay[row,col] = (glyph, f"{BOLD if is_used else ''}{fg(lit)}")
    return ["".join(f"{overlay[r,c][1]}{overlay[r,c][0]}{RESET}" if (r,c) in overlay else f"{fg(colors[r][c] or (45,110,85))}{chr(0x2800+bits[r][c])}{RESET}" if bits[r][c] else " " for c in range(cell_w)) for r in range(cell_h)]



def snapshot():
    now = time.monotonic()
    with lock:
        d = dict(state)
        alive = bool(d['last_rx']) and now-d['last_rx'] < 5
        view = {}
        for key, info in list(state['sats_view'].items()):
            if now-info['seen'] >= 15:
                del state['sats_view'][key]
                continue
            signals = {k:v for k,v in info['signals'].items() if now-v[1]<15}
            view[key] = dict(info, signals=signals, snr=max((v[0] for v in signals.values() if v[0] is not None),default=None))
        used = set().union(*(keys for ts,keys in state['used_groups'].values() if now-ts<10))
        for k in ('raw','positions','gst_hist'):
            d[k] = list(state[k])
        d['types'] = dict(state['types'])
    d['alive'] = alive
    d['view'] = view if alive else {}
    d['used'] = used if alive else set()
    if not alive or now-d['last_fix']>=5:
        d.update(fix=0,lat=None,lon=None,alt=None,utc='--:--:--',sats_total=None,hdop='-')
    if not alive or now-d['gsa_at']>=10:
        d.update(pdop='-',vdop='-',dimension=None)
    if not d['fix'] or now-d['last_gst']>=5: d['gst']=None
    if not d['fix'] or now-d['last_speed']>=5: d['spd_kmh']=None
    if not alive or now-d['clock_at']>=5: d['clock']=None
    return d

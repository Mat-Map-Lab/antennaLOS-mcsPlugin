# -*- coding: utf-8 -*-
"""
Antenna LOS - GCS-to-aircraft terrain line-of-sight viewer.

Reads an ArduPilot / Mission Planner ".waypoints" mission file plus the SRTM
terrain tiles that Mission Planner has already cached on this machine, and
writes a single self-contained interactive HTML file (no internet needed to
create or view it).

All line-of-sight math runs inside the HTML, so the GCS location, antenna
height, terrain exaggeration, cruise speed and obstruction criterion can be
changed in the browser without re-running this program.

Uses only the Python standard library.

Usage
-----
    antenna_los.py                      (no arguments: opens a form)
    antenna_los.py mission.waypoints --speed 55 --speed-units kt --gcs-agl 15 --gcs-agl-units ft
    antenna_los.py --help
"""

import argparse
import base64
import datetime
import io
import json
import math
import os
import sys
import urllib.error
import urllib.request
import webbrowser
import zipfile
from array import array
from pathlib import Path

APP_NAME = "Antenna LOS"
APP_VERSION = "1.3.1"

FT_TO_M = 0.3048
ALT_UNITS = {"ft": FT_TO_M, "m": 1.0}
SPEED_UNITS = {"kt": 1852.0 / 3600.0, "m/s": 1.0, "km/h": 1.0 / 3.6, "mph": 0.44704}
DIST_UNITS = ("km", "nm", "mi")

SRTM_VOID = -32768
# Same 1 arcsec tiles Mission Planner downloads. A tile that isn't there is open ocean.
TERRAIN_URL = "https://terrain.ardupilot.org/SRTM1/{name}.hgt.zip"

# Default limit on embedded terrain samples. Each sample is 2 bytes
# (~2.7 bytes after base64), so 3.5M samples is roughly 9-10 MB of HTML.
DEFAULT_MAX_TERRAIN_SAMPLES = 3_500_000


# ============================================================
# Resource / default path helpers
# ============================================================

def resource_dir():
    """Folder holding bundled resources (works for PyInstaller builds too)."""
    if getattr(sys, "frozen", False) and hasattr(sys, "_MEIPASS"):
        return Path(sys._MEIPASS)
    return Path(__file__).resolve().parent


def app_dir():
    """Folder containing the script or the .exe."""
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parent


def default_srtm_dirs():
    """Folders where Mission Planner stores its SRTM terrain cache."""
    candidates = []
    program_data = os.environ.get("PROGRAMDATA", r"C:\ProgramData")
    candidates.append(Path(program_data) / "Mission Planner" / "srtm")
    home = Path.home()
    candidates.append(home / "Documents" / "Mission Planner" / "srtm")
    candidates.append(home / "Mission Planner" / "srtm")
    candidates.append(app_dir() / "srtm")
    candidates.append(user_srtm_dir())
    return [p for p in candidates if p.is_dir()]


def user_srtm_dir():
    """This program's own tile folder, for downloads when no Mission Planner folder can be used."""
    return Path(os.environ.get("LOCALAPPDATA") or Path.home()) / "AntennaLOS" / "srtm"


# ============================================================
# Mission file parsing
# ============================================================

MAV_CMD_NAMES = {
    16: "WAYPOINT",
    17: "LOITER_UNLIM",
    18: "LOITER_TURNS",
    19: "LOITER_TIME",
    20: "RETURN_TO_LAUNCH",
    21: "LAND",
    22: "TAKEOFF",
    30: "CONTINUE_AND_CHANGE_ALT",
    31: "LOITER_TO_ALT",
    82: "SPLINE_WAYPOINT",
    84: "VTOL_TAKEOFF",
    85: "VTOL_LAND",
    93: "DELAY",
    112: "CONDITION_DELAY",
    114: "CONDITION_DISTANCE",
    115: "CONDITION_YAW",
    177: "DO_JUMP",
    178: "DO_CHANGE_SPEED",
    179: "DO_SET_HOME",
    183: "DO_SET_SERVO",
    184: "DO_REPEAT_SERVO",
    189: "DO_LAND_START",
    201: "DO_SET_ROI",
    203: "DO_DIGICAM_CONTROL",
    205: "DO_MOUNT_CONTROL",
    206: "DO_SET_CAM_TRIGG_DIST",
    208: "DO_PARACHUTE",
    3000: "DO_VTOL_TRANSITION",
}

# Commands whose lat/lon/alt define a point on the flight path.
NAV_POSITION_CMDS = {16, 17, 18, 19, 21, 22, 31, 82, 84, 85}

FRAME_ABSOLUTE = {0, 5}      # MAV_FRAME_GLOBAL(_INT): altitude is MSL
FRAME_RELATIVE = {3, 6}      # MAV_FRAME_GLOBAL_RELATIVE_ALT(_INT): above home
FRAME_TERRAIN = {10, 11}     # MAV_FRAME_GLOBAL_TERRAIN_ALT(_INT): above terrain

FRAME_LABELS = {"abs": "Absolute (MSL)", "rel": "Relative to home", "agl": "Above terrain",
                "rtl": "Return altitude"}

# How the vehicle flies the mission (loiter circles, splines, the return home) depends on its
# firmware, which a .waypoints file doesn't say. These commands only one of them flies.
COPTER_ONLY_CMDS = {82: "SPLINE_WAYPOINT"}
PLANE_ONLY_CMDS = {30: "CONTINUE_AND_CHANGE_ALT", 31: "LOITER_TO_ALT", 84: "VTOL_TAKEOFF",
                   85: "VTOL_LAND"}
VEHICLES = ("auto", "plane", "copter")

# The firmware defaults MCS assumes until it has read the vehicle's own parameters.
DEFAULT_CAUTION_M = 30.0          # MCS's terrain caution distance (~100 ft)
DEFAULT_LOITER_RAD_M = 60.0       # ArduPlane WP_LOITER_RAD
DEFAULT_PLANE_RTL_ALT_M = 100.0   # ArduPlane ALT_HOLD_RTL (10000 cm)
DEFAULT_COPTER_RTL_ALT_M = 15.0   # ArduCopter RTL_ALT_M
DEFAULT_RTL_CLIMB_MIN_M = 0.0     # ArduCopter RTL_CLIMB_MIN_M
DEFAULT_RTL_CONE_SLOPE = 3.0      # ArduCopter RTL_CONE_SLOPE


class MissionError(Exception):
    pass


def frame_kind(frame):
    if frame in FRAME_ABSOLUTE:
        return "abs"
    if frame in FRAME_TERRAIN:
        return "agl"
    # Relative is Mission Planner's default; treat unknown frames the same way.
    return "rel"


def parse_waypoints_file(path):
    """Parse a QGC WPL 110 mission file into raw rows."""
    path = Path(path)
    try:
        text = path.read_text(encoding="utf-8-sig", errors="replace")
    except OSError as exc:
        raise MissionError(f"Could not read mission file:\n{path}\n\n{exc}")

    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    if not lines or not lines[0].upper().startswith("QGC WPL"):
        raise MissionError(
            f"{path.name} is not a Mission Planner .waypoints file "
            "(first line should be 'QGC WPL 110')."
        )

    rows = []
    for line_no, line in enumerate(lines[1:], start=2):
        parts = line.split()
        if len(parts) < 11:
            raise MissionError(f"{path.name} line {line_no}: expected 12 columns, got {len(parts)}.")
        try:
            rows.append({
                "seq": int(parts[0]),
                "frame": int(parts[2]),
                "cmd": int(parts[3]),
                "p": [float(v) for v in parts[4:8]],
                "lat": float(parts[8]),
                "lon": float(parts[9]),
                "alt": float(parts[10]),
            })
        except ValueError:
            raise MissionError(f"{path.name} line {line_no}: could not read numbers:\n{line}")

    if not rows:
        raise MissionError(f"{path.name} has no mission items.")
    return rows


def build_mission(rows):
    """
    Turn raw mission rows into a home point and an ordered list of path points.

    Path points keep their altitude frame; "rel" altitudes are resolved
    against home later, once the home terrain elevation is known.
    """
    home_row = rows[0]
    notes = []

    home = {"lat": home_row["lat"], "lon": home_row["lon"], "alt": home_row["alt"]}

    nav = []
    prev_lat, prev_lon = home["lat"], home["lon"]
    pending_speed = None
    current_speed = None

    # DO_JUMP loops (ArduPilot: repeat N jumps back N times, 0 never jumps) are drawn
    # once: the loop's first pass, the jump leg back to the target, then a "loop"
    # point at the jump's start where the track resumes. The page adds the time of
    # the repeats there. Repeat -1 (forever) is a holding pattern that the operator
    # ends by sending the aircraft on, so it counts as one repeat.
    items = rows[1:]
    index_of_seq = {}
    for i, row in enumerate(items):
        index_of_seq.setdefault(row["seq"], i)
    nav_at_item = {}  # item index -> index of the first nav point at or after it
    i = 0
    while i < len(items):
        row = items[i]
        nav_at_item.setdefault(i, len(nav))
        i += 1
        cmd = row["cmd"]
        name = MAV_CMD_NAMES.get(cmd, f"CMD {cmd}")
        if cmd == 178:  # DO_CHANGE_SPEED: param2 = speed m/s (-1 = no change)
            spd = row["p"][1]
            if spd > 0:
                pending_speed = spd
            continue

        if cmd in NAV_POSITION_CMDS:
            lat, lon = row["lat"], row["lon"]
            if lat == 0.0 and lon == 0.0:
                # ArduPilot treats 0,0 as "current position" (common on TAKEOFF).
                lat, lon = prev_lat, prev_lon
            if pending_speed is not None:
                current_speed = pending_speed
                pending_speed = None
            nav.append({
                "seq": row["seq"],
                "cmd": cmd,
                "cmdName": name,
                "lat": lat,
                "lon": lon,
                "frame": frame_kind(row["frame"]),
                "alt_raw": row["alt"],
                "p": row["p"],  # loiter radius, exit tangent, hold time: the page reads them
                "speed": current_speed,
            })
            prev_lat, prev_lon = lat, lon
            continue

        if cmd == 20:  # RTL: the page works out the leg home and its altitude
            nav.append({
                "seq": row["seq"],
                "cmd": cmd,
                "cmdName": name,
                "lat": home["lat"],
                "lon": home["lon"],
                "frame": "rtl",
                "alt_raw": 0.0,
                "p": row["p"],
                "speed": current_speed,
            })
            if i < len(items):
                notes.append(f"Item {row['seq']} RETURN_TO_LAUNCH ends the mission: the items after it "
                             "are never flown and are left out.")
            break

        if cmd == 177:  # DO_JUMP: param1 = target item, param2 = repeat count (-1 = forever)
            target, repeat = int(row["p"][0]), int(row["p"][1])
            key = row["seq"]
            if target not in index_of_seq:
                notes.append(f"Item {key} DO_JUMP to item {target}: there is no item {target}; ignored.")
                continue
            if repeat == 0:
                notes.append(f"Item {key} DO_JUMP to item {target} has repeat 0, so it never jumps.")
                continue
            t_index = index_of_seq[target]
            if t_index >= i:
                # Forward jump: the items in between are skipped.
                notes.append(f"Item {key} DO_JUMP forward to item {target}: the items in between are skipped.")
                i = t_index
                continue
            start, end = nav_at_item[t_index], len(nav) - 1
            if start > end:
                notes.append(f"Item {key} DO_JUMP to item {target}: no waypoint in the loop; ignored.")
                continue
            repeats = 1 if repeat < 0 else repeat
            if repeat < 0:
                notes.append(
                    f"Item {key} DO_JUMP to item {target} repeats forever (a holding pattern): the loop "
                    f"is drawn once and counted as one repeat, then the track continues as if the "
                    f"operator sent the aircraft on to the items after the DO_JUMP."
                )
            else:
                notes.append(
                    f"Item {key} DO_JUMP to item {target}, repeat {repeat}: the loop is drawn once; "
                    f"mission time, time obstructed and track length include the {repeat} "
                    f"repeat{'s' if repeat != 1 else ''}."
                )
            # The jump leg back to the loop's first waypoint...
            # ("target": the nav index it goes to, whose loiter circle it reaches.)
            target = {k: v for k, v in nav[start].items() if k not in ("jump", "loop")}
            nav.append(dict(target, cmdName=f"{target['cmdName']} (DO_JUMP {key})",
                            jump={"of": key, "target": start}))
            # ...and where the track resumes after the repeats.
            last = {k: v for k, v in nav[end].items() if k not in ("jump", "loop")}
            nav.append(dict(last, cmdName=f"{last['cmdName']} (leaves loop after {repeats} "
                                          f"repeat{'s' if repeats != 1 else ''})",
                            loop={"start": start, "end": end, "repeats": repeats, "jump": key}))
            prev_lat, prev_lon = last["lat"], last["lon"]
            continue
        elif cmd == 30:
            notes.append(
                f"Item {row['seq']} CONTINUE_AND_CHANGE_ALT has no position and is ignored."
            )

    if any(n["speed"] for n in nav):
        notes.append(
            "Mission contains DO_CHANGE_SPEED commands. They can be applied in the "
            "timing with the 'Use DO_CHANGE_SPEED' option."
        )

    if not nav:
        raise MissionError("The mission has no navigation waypoints to plot.")

    if home["lat"] == 0.0 and home["lon"] == 0.0:
        home["lat"], home["lon"] = nav[0]["lat"], nav[0]["lon"]
        notes.append("Home position in the file was 0,0; using the first waypoint as home.")

    return home, nav, notes


def detect_vehicle(rows, choice="auto"):
    """The vehicle the mission is checked for, "plane" or "copter", and why: `choice` unless it
    is "auto", else what the mission's commands say (a plane when they don't say)."""
    if choice in ("plane", "copter"):
        return choice, "set in the settings"
    cmds = {r["cmd"] for r in rows[1:]}
    copter = sorted(name for cmd, name in COPTER_ONLY_CMDS.items() if cmd in cmds)
    plane = sorted(name for cmd, name in PLANE_ONLY_CMDS.items() if cmd in cmds)
    if copter and not plane:
        return "copter", "the mission has " + ", ".join(copter) + " (Copter only)"
    if plane and not copter:
        return "plane", "the mission has " + ", ".join(plane) + " (Plane only)"
    if plane and copter:
        return "plane", ("the mission has both Copter-only (" + ", ".join(copter) + ") and Plane-only ("
                         + ", ".join(plane) + ") commands; checked as a plane")
    return "plane", "assumed: nothing in the mission says which"


# ============================================================
# SRTM terrain (Mission Planner cache)
# ============================================================

def tile_name(lat_i, lon_i):
    ns = "N" if lat_i >= 0 else "S"
    ew = "E" if lon_i >= 0 else "W"
    return f"{ns}{abs(lat_i):02d}{ew}{abs(lon_i):03d}"


class SrtmCache:
    """Finds and loads .hgt / .hgt.zip tiles from one or more folders."""

    def __init__(self, folders):
        self.folders = [Path(f) for f in folders]
        self._index = {}
        for folder in self.folders:
            if not folder.is_dir():
                continue
            for entry in folder.iterdir():
                lower = entry.name.lower()
                if lower.endswith(".hgt") or lower.endswith(".hgt.zip"):
                    key = lower.split(".")[0].upper()
                    # Prefer the unzipped .hgt if both exist.
                    if key not in self._index or lower.endswith(".hgt"):
                        self._index[key] = entry
        self._loaded = {}

    def path_for(self, lat_i, lon_i):
        return self._index.get(tile_name(lat_i, lon_i))

    def load(self, lat_i, lon_i):
        """Return (size, array('h') big-endian-corrected) or None if missing."""
        key = (lat_i, lon_i)
        if key in self._loaded:
            return self._loaded[key]
        path = self.path_for(lat_i, lon_i)
        if path is None:
            self._loaded[key] = None
            return None

        if path.name.lower().endswith(".zip"):
            with zipfile.ZipFile(path) as zf:
                members = [m for m in zf.namelist() if m.lower().endswith(".hgt")]
                if not members:
                    raise MissionError(f"No .hgt file inside {path}")
                raw = zf.read(members[0])
        else:
            raw = path.read_bytes()

        samples = len(raw) // 2
        size = int(round(math.sqrt(samples)))
        if size * size != samples or size not in (3601, 1201):
            raise MissionError(f"Unrecognised SRTM tile size in {path} ({len(raw)} bytes).")

        data = array("h")
        data.frombytes(raw)
        if sys.byteorder == "little":
            data.byteswap()  # .hgt files are big-endian
        self._loaded[key] = (size, data)
        return self._loaded[key]


def download_tile(name, log):
    """Fetch one tile from the ArduPilot terrain server. Returns the .hgt bytes, or None
    if the server has no such tile (open ocean)."""
    url = TERRAIN_URL.format(name=name)
    req = urllib.request.Request(url, headers={"User-Agent": "AntennaLOS"})
    buf = bytearray()
    try:
        with urllib.request.urlopen(req, timeout=60) as resp:
            total = int(resp.headers.get("Content-Length") or 0)
            while True:
                chunk = resp.read(256 * 1024)
                if not chunk:
                    break
                buf += chunk
                log(f"Downloading terrain {name}: {len(buf) / 1e6:.1f}"
                    + (f" of {total / 1e6:.1f} MB" if total else " MB"))
    except urllib.error.HTTPError as exc:
        if exc.code == 404:
            return None
        raise MissionError(f"Downloading terrain tile {name} failed (HTTP {exc.code}):\n  {url}")
    except OSError as exc:  # no connection, proxy, timeout, certificate
        raise MissionError(f"Could not download terrain tile {name}:\n  {url}\n  "
                           f"{getattr(exc, 'reason', exc)}\n\nCheck the internet connection.")
    try:
        with zipfile.ZipFile(io.BytesIO(buf)) as zf:
            members = [m for m in zf.namelist() if m.lower().endswith(".hgt")]
            raw = zf.read(members[0]) if members else b""
    except zipfile.BadZipFile:
        raw = b""
    if len(raw) not in (3601 * 3601 * 2, 1201 * 1201 * 2):
        raise MissionError(f"The download of terrain tile {name} was not a valid SRTM tile:\n  {url}")
    return raw


def download_missing_tiles(names, folder, log):
    """Download tiles into folder as <name>.hgt, the way Mission Planner stores them,
    or into this program's own folder if that one can't be written. Returns
    (folder written to or None, names the server doesn't have)."""
    targets = list(dict.fromkeys(([folder] if folder else []) + [user_srtm_dir()]))
    used, unavailable = None, []
    for name in names:
        raw = download_tile(name, log)
        if raw is None:
            log(f"  {name} is not on the terrain server (open ocean)")
            unavailable.append(name)
            continue
        for target in targets[targets.index(used) if used else 0:]:
            path = target / f"{name}.hgt"
            part = path.with_name(path.name + ".part")
            try:
                target.mkdir(parents=True, exist_ok=True)
                part.write_bytes(raw)
                os.replace(part, path)
            except OSError as exc:
                log(f"  can't write to {target} ({exc.strerror or exc})")
                continue
            used = target
            log(f"  saved {path}")
            break
        else:
            raise MissionError(f"Could not save downloaded terrain tile {name} to:\n  "
                               + "\n  ".join(str(t) for t in targets))
    return used, unavailable


def build_terrain_grid(cache, south, north, west, east, max_samples, allow_missing, download_tried=False):
    """
    Build a regular lat/lon elevation grid (row 0 = south) covering the
    requested box at the native SRTM resolution, decimated if needed to stay
    under max_samples.
    """
    lat_lo = math.floor(south)
    lat_hi = math.floor(north)
    lon_lo = math.floor(west)
    lon_hi = math.floor(east)

    tiles = {}
    missing = []
    for la in range(lat_lo, lat_hi + 1):
        for lo in range(lon_lo, lon_hi + 1):
            t = cache.load(la, lo)
            if t is None:
                missing.append(tile_name(la, lo))
            tiles[(la, lo)] = t

    if missing and not allow_missing:
        folders = "\n  ".join(str(f) for f in cache.folders) or "(none found)"
        if download_tried:
            advice = ("These tiles are not on the ArduPilot terrain server, which means they are "
                      "open ocean. Use --allow-missing-terrain to treat them as sea level.")
        else:
            advice = ("Check \"Download terrain data if not present in Mission Planner Directory\" "
                      "on the form (or use --download-terrain) while online, or open Mission "
                      "Planner's Flight Plan screen over this area so it downloads the terrain.\n"
                      "(Use --allow-missing-terrain for tiles that are entirely ocean.)")
        raise MissionError(
            "Terrain tiles needed for this mission are not in the Mission Planner "
            "SRTM cache:\n  " + ", ".join(missing) + "\n\nSearched:\n  " + folders +
            "\n\n" + advice
        )

    present = [t for t in tiles.values() if t is not None]
    if not present:
        raise MissionError("No terrain data was found for the mission area.")

    native_arcsec = 1 if any(size == 3601 for size, _ in present) else 3

    # Choose the grid step (whole arcseconds) so the grid fits the sample budget.
    span_lat_as = (north - south) * 3600.0
    span_lon_as = (east - west) * 3600.0
    step = native_arcsec
    while (span_lat_as / step + 2) * (span_lon_as / step + 2) > max_samples:
        step += native_arcsec

    south_as = math.floor(south * 3600.0 / step) * step
    north_as = math.ceil(north * 3600.0 / step) * step
    west_as = math.floor(west * 3600.0 / step) * step
    east_as = math.ceil(east * 3600.0 / step) * step
    nrows = (north_as - south_as) // step + 1
    ncols = (east_as - west_as) // step + 1

    # Per-column tile lookup (same for every row).
    col_spans = []  # (lon_tile, [col index within tile])
    current_tile = None
    for j in range(ncols):
        lon_as = west_as + j * step
        lo = min(max(lon_as // 3600, lon_lo), lon_hi)
        if lo != current_tile:
            col_spans.append((lo, []))
            current_tile = lo
        col_spans[-1][1].append(lon_as - lo * 3600)  # arcsec east of tile west edge

    grid = array("h")
    voids = 0
    for i in range(nrows):
        lat_as = south_as + i * step
        la = min(max(lat_as // 3600, lat_lo), lat_hi)
        north_offset_as = (la + 1) * 3600 - lat_as  # arcsec south of tile north edge
        for lo, offsets in col_spans:
            t = tiles.get((la, lo))
            if t is None:
                grid.extend([0] * len(offsets))
                continue
            size, data = t
            res = 3600 // (size - 1)
            r = min(max(int(round(north_offset_as / res)), 0), size - 1)
            base = r * size
            grid.extend([data[base + min(max(int(round(c / res)), 0), size - 1)] for c in offsets])

    voids = fill_voids(grid, nrows, ncols)

    return {
        "lat0": south_as / 3600.0,
        "lon0": west_as / 3600.0,
        "dlat": step / 3600.0,
        "dlon": step / 3600.0,
        "nrows": nrows,
        "ncols": ncols,
        "data": grid,
        "step_arcsec": step,
        "native_arcsec": native_arcsec,
        "tiles": sorted(tile_name(la, lo) for (la, lo), t in tiles.items() if t is not None),
        "missing_tiles": missing,
        "voids_filled": voids,
    }


def fill_voids(grid, nrows, ncols, max_passes=200):
    """Fill SRTM void cells from their valid neighbours. Returns void count."""
    voids = [k for k in range(len(grid)) if grid[k] == SRTM_VOID]
    count = len(voids)
    passes = 0
    while voids and passes < max_passes:
        passes += 1
        remaining = []
        updates = []
        for k in voids:
            i, j = divmod(k, ncols)
            total = n = 0
            for di, dj in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                ii, jj = i + di, j + dj
                if 0 <= ii < nrows and 0 <= jj < ncols:
                    v = grid[ii * ncols + jj]
                    if v != SRTM_VOID:
                        total += v
                        n += 1
            if n:
                updates.append((k, int(round(total / n))))
            else:
                remaining.append(k)
        for k, v in updates:
            grid[k] = v
        voids = remaining
    for k in voids:
        grid[k] = 0
    return count


def make_sampler(terrain):
    """Bilinear elevation sampler (meters MSL) for the terrain grid."""
    lat0, lon0 = terrain["lat0"], terrain["lon0"]
    dlat, dlon = terrain["dlat"], terrain["dlon"]
    nr, nc = terrain["nrows"], terrain["ncols"]
    z = terrain["data"]

    def sample(lat, lon):
        fy = (lat - lat0) / dlat
        fx = (lon - lon0) / dlon
        if fx < 0 or fy < 0 or fx > nc - 1 or fy > nr - 1:
            return float("nan")
        j = min(int(fx), nc - 2)
        i = min(int(fy), nr - 2)
        u, v = fx - j, fy - i
        k = i * nc + j
        return ((z[k] * (1 - u) + z[k + 1] * u) * (1 - v)
                + (z[k + nc] * (1 - u) + z[k + nc + 1] * u) * v)

    return sample


# ============================================================
# HTML generation
# ============================================================

def build_html(mission_path, home, nav, notes, terrain, settings):
    template_path = resource_dir() / "los_template.html"
    plotly_path = resource_dir() / "vendor" / "plotly.min.js"
    if not template_path.is_file():
        raise MissionError(f"Missing HTML template: {template_path}")
    if not plotly_path.is_file():
        raise MissionError(f"Missing plotly.js: {plotly_path}")

    data = terrain["data"]
    if sys.byteorder != "little":
        data = array("h", data)
        data.byteswap()

    generated = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    payload = {
        "meta": {
            "app": f"{APP_NAME} {APP_VERSION}",
            "mission": Path(mission_path).name,
            "generated": generated,
            "id": f"{Path(mission_path).name}|{generated}",
            "tiles": terrain["tiles"],
            "missingTiles": terrain["missing_tiles"],
            "terrainStepArcsec": terrain["step_arcsec"],
            "nativeArcsec": terrain["native_arcsec"],
            "voidsFilled": terrain["voids_filled"],
        },
        "home": home,
        "nav": nav,
        "notes": notes,
        "defaults": settings,
        "terrain": {
            "lat0": terrain["lat0"],
            "lon0": terrain["lon0"],
            "dlat": terrain["dlat"],
            "dlon": terrain["dlon"],
            "nrows": terrain["nrows"],
            "ncols": terrain["ncols"],
            "b64": base64.b64encode(data.tobytes()).decode("ascii"),
        },
    }
    data_json = json.dumps(payload, separators=(",", ":")).replace("</", "<\\/")

    title = f"LOS - {Path(mission_path).stem}"
    html = template_path.read_text(encoding="utf-8")
    html = html.replace("__TITLE__", title.replace("<", "&lt;"), 1)
    head, sep, tail = html.partition("/*__DATA_JSON__*/")
    html = head + data_json + tail
    head, sep, tail = html.partition("/*__PLOTLY_JS__*/")
    return head + plotly_path.read_text(encoding="utf-8") + tail


def generate(opts, log=print):
    """Run the whole pipeline. Returns the output path."""
    mission_path = Path(opts["waypoints"])
    log(f"Reading mission: {mission_path}")
    rows = parse_waypoints_file(mission_path)
    home, nav, notes = build_mission(rows)
    vehicle, vehicle_why = detect_vehicle(rows, opts.get("vehicle") or "auto")
    log(f"  {len(nav)} path points, home {home['lat']:.6f}, {home['lon']:.6f}, checked as a {vehicle}")

    gcs_lat = opts.get("gcs_lat")
    gcs_lon = opts.get("gcs_lon")
    if gcs_lat is None or gcs_lon is None:
        gcs_lat, gcs_lon = home["lat"], home["lon"]

    # Terrain box: every path point, home and GCS, plus padding so the GCS
    # can be moved around inside the HTML.
    lats = [home["lat"], gcs_lat] + [n["lat"] for n in nav]
    lons = [home["lon"], gcs_lon] + [n["lon"] for n in nav]
    pad_m = opts["pad_km"] * 1000.0
    mid_lat = (min(lats) + max(lats)) / 2.0
    pad_lat = pad_m / 111_320.0
    pad_lon = pad_m / (111_320.0 * max(0.05, math.cos(math.radians(mid_lat))))
    south, north = min(lats) - pad_lat, max(lats) + pad_lat
    west, east = min(lons) - pad_lon, max(lons) + pad_lon

    srtm_dirs = [Path(opts["srtm_dir"])] if opts.get("srtm_dir") else default_srtm_dirs()
    log("Terrain folders: " + (", ".join(str(d) for d in srtm_dirs) or "(none found)"))
    cache = SrtmCache(srtm_dirs)
    download = bool(opts.get("download"))
    if download:
        needed = [(la, lo) for la in range(math.floor(south), math.floor(north) + 1)
                  for lo in range(math.floor(west), math.floor(east) + 1)]
        missing = [tile_name(la, lo) for la, lo in needed if cache.path_for(la, lo) is None]
        if missing:
            # Into the terrain folder in use (Mission Planner's cache), so Mission Planner gets them too.
            used, _ = download_missing_tiles(missing, srtm_dirs[0] if srtm_dirs else None, log)
            if used is not None:
                if used not in srtm_dirs:
                    srtm_dirs.append(used)
                cache = SrtmCache(srtm_dirs)
    terrain = build_terrain_grid(
        cache, south, north, west, east,
        opts.get("max_samples", DEFAULT_MAX_TERRAIN_SAMPLES),
        opts.get("allow_missing", False),
        download,
    )
    log(f"  tiles: {', '.join(terrain['tiles'])}; grid {terrain['ncols']} x {terrain['nrows']} "
        f"at {terrain['step_arcsec']} arcsec")
    if terrain["missing_tiles"]:
        notes.append("Missing terrain tiles filled with sea level (0 m): "
                     + ", ".join(terrain["missing_tiles"]) + ".")
    if terrain["voids_filled"]:
        notes.append(f"{terrain['voids_filled']} void cells in the SRTM data were filled "
                     "from neighbouring elevations.")
    if terrain["step_arcsec"] > terrain["native_arcsec"]:
        notes.append(
            f"Terrain was thinned to every {terrain['step_arcsec']} arcsec "
            f"(native {terrain['native_arcsec']} arcsec) to keep the HTML file size "
            "reasonable. Use --max-terrain-samples to raise the limit."
        )

    sample = make_sampler(terrain)
    home_ground = sample(home["lat"], home["lon"])
    if home["alt"] <= 0.0 or not math.isfinite(home["alt"]):
        home["alt"] = home_ground
    home["ground"] = home_ground

    # Resolve altitudes to MSL meters. Terrain-frame altitudes are resolved in the
    # HTML against the same terrain grid it draws (above ground at the waypoint).
    prev_msl = home["alt"]
    for n in nav:
        ground = sample(n["lat"], n["lon"])
        if n["frame"] == "abs":
            n["altMode"], n["alt"] = "msl", n["alt_raw"]
        elif n["frame"] == "rel":
            n["altMode"], n["alt"] = "msl", home["alt"] + n["alt_raw"]
        elif n["frame"] == "agl":
            n["altMode"], n["alt"] = "agl", n["alt_raw"]
        else:  # RTL: the page works out the return altitude; until then, the one before
            n["altMode"], n["alt"] = "rtl", prev_msl
        n["frameLabel"] = FRAME_LABELS.get(n["frame"], "Hold previous altitude")
        prev_msl = ground + n["alt"] if n["altMode"] == "agl" else n["alt"]

    for n in nav:
        n.pop("alt_raw", None)

    settings = {
        "gcsLat": gcs_lat,
        "gcsLon": gcs_lon,
        "gcsAglM": opts["gcs_agl"] * ALT_UNITS[opts["gcs_agl_units"]],
        "speedMs": opts["speed"] * SPEED_UNITS[opts["speed_units"]],
        "altUnits": opts["alt_units"],
        "speedUnits": opts["speed_units"],
        "distUnits": opts["dist_units"],
        "exaggeration": opts.get("exaggeration"),
        "criterion": opts["criterion"],
        # The terrain check (CFIT): the vehicle and the parameters it flies by.
        "vehicle": vehicle,
        "vehicleWhy": vehicle_why,
        "cautionM": opts.get("caution", DEFAULT_CAUTION_M) * ALT_UNITS[opts.get("caution_units", "m")],
        "loiterRadM": opts.get("loiter_radius", DEFAULT_LOITER_RAD_M),
        "planeRtlAltM": opts.get("plane_rtl_alt", DEFAULT_PLANE_RTL_ALT_M),
        "copterRtlAltM": opts.get("copter_rtl_alt", DEFAULT_COPTER_RTL_ALT_M),
        "rtlClimbMinM": opts.get("rtl_climb_min", DEFAULT_RTL_CLIMB_MIN_M),
        "rtlConeSlope": opts.get("rtl_cone_slope", DEFAULT_RTL_CONE_SLOPE),
    }

    html = build_html(mission_path, home, nav, notes, terrain, settings)

    out = Path(opts["output"]) if opts.get("output") else mission_path.with_name(mission_path.stem + "_LOS.html")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(html, encoding="utf-8")
    log(f"Wrote {out} ({out.stat().st_size / 1e6:.1f} MB)")
    for note in notes:
        log("  note: " + note)
    return out


def open_in_browser(path):
    try:
        if sys.platform == "win32":
            os.startfile(str(path))  # noqa: uses the default browser for .html
        else:
            webbrowser.open(Path(path).resolve().as_uri())
    except Exception:
        webbrowser.open(Path(path).resolve().as_uri())


# ============================================================
# Command line
# ============================================================

def parse_args(argv):
    p = argparse.ArgumentParser(
        description="Plot an ArduPilot/Mission Planner mission over SRTM terrain with "
                    "GCS line-of-sight analysis. Writes an offline interactive HTML file. "
                    "Run with no arguments to open a form instead.",
    )
    p.add_argument("waypoints", nargs="?", help="Mission Planner .waypoints file")
    p.add_argument("-o", "--output", help="Output .html (default: <mission>_LOS.html next to the mission)")
    p.add_argument("--speed", type=float, default=50.0, help="Aircraft cruise speed (default 50)")
    p.add_argument("--speed-units", choices=list(SPEED_UNITS), default="kt", help="Cruise speed units (default kt)")
    p.add_argument("--gcs-lat", type=float, help="GCS antenna latitude (default: mission home)")
    p.add_argument("--gcs-lon", type=float, help="GCS antenna longitude (default: mission home)")
    p.add_argument("--gcs-agl", type=float, default=5.0, help="GCS antenna height above ground (default 5)")
    p.add_argument("--gcs-agl-units", choices=list(ALT_UNITS), default="ft", help="Antenna height units (default ft)")
    p.add_argument("--alt-units", choices=list(ALT_UNITS), default="ft", help="Altitude display units in the HTML (default ft)")
    p.add_argument("--dist-units", choices=DIST_UNITS, default="km", help="Distance display units in the HTML (default km)")
    p.add_argument("--criterion", choices=["geo", "f2400", "f900"], default="geo",
                   help="Initial obstruction criterion: geo (geometric LOS), f2400 (2.4 GHz 60%% F1), "
                        "f900 (900 MHz 30%% F1). Changeable in the HTML.")
    p.add_argument("--exaggeration", type=float, default=3.0,
                   help="Initial vertical exaggeration, 1-10 (default 3). Changeable in the HTML.")
    t = p.add_argument_group(
        "terrain check (CFIT)",
        "How close the flown route comes to the terrain. A .waypoints file doesn't say which vehicle "
        "flies it or hold its parameters, so they are set here (defaults: the firmware's).")
    t.add_argument("--vehicle", choices=VEHICLES, default="auto",
                   help="Fly the mission as a plane or a copter (loiter circles, spline waypoints, the "
                        "return home). auto (default): from the mission's commands, else plane.")
    t.add_argument("--caution", type=float, default=DEFAULT_CAUTION_M,
                   help=f"Closer to the terrain than this is a caution (default {DEFAULT_CAUTION_M:g}). "
                        "Changeable in the HTML.")
    t.add_argument("--caution-units", choices=list(ALT_UNITS), default="m", help="Caution distance units (default m)")
    t.add_argument("--loiter-radius", type=float, default=DEFAULT_LOITER_RAD_M,
                   help=f"Plane: WP_LOITER_RAD, m, flown by loiters with a radius of 1 m or less and every "
                        f"LOITER_TIME (default {DEFAULT_LOITER_RAD_M:g}; negative = counter-clockwise)")
    t.add_argument("--plane-rtl-alt", type=float, default=DEFAULT_PLANE_RTL_ALT_M,
                   help=f"Plane: ALT_HOLD_RTL in m above home, the altitude flown home after "
                        f"RETURN_TO_LAUNCH (default {DEFAULT_PLANE_RTL_ALT_M:g}; negative keeps the altitude)")
    t.add_argument("--copter-rtl-alt", type=float, default=DEFAULT_COPTER_RTL_ALT_M,
                   help=f"Copter: RTL_ALT_M, m above home (default {DEFAULT_COPTER_RTL_ALT_M:g})")
    t.add_argument("--rtl-climb-min", type=float, default=DEFAULT_RTL_CLIMB_MIN_M,
                   help=f"Copter: RTL_CLIMB_MIN_M, m (default {DEFAULT_RTL_CLIMB_MIN_M:g})")
    t.add_argument("--rtl-cone-slope", type=float, default=DEFAULT_RTL_CONE_SLOPE,
                   help=f"Copter: RTL_CONE_SLOPE (default {DEFAULT_RTL_CONE_SLOPE:g}; below 0.5: no cone)")
    p.add_argument("--pad-km", type=float, default=3.0,
                   help="Terrain margin around the mission, km (default 3). The GCS can be moved anywhere inside it.")
    p.add_argument("--srtm-dir", help="Folder with .hgt/.hgt.zip tiles (default: Mission Planner's srtm cache)")
    p.add_argument("--download-terrain", action="store_true",
                   help="Download missing SRTM tiles from terrain.ardupilot.org into the terrain folder")
    p.add_argument("--max-terrain-samples", type=int, default=DEFAULT_MAX_TERRAIN_SAMPLES,
                   help=f"Terrain sample limit for the HTML (default {DEFAULT_MAX_TERRAIN_SAMPLES:,})")
    p.add_argument("--allow-missing-terrain", action="store_true",
                   help="Fill missing SRTM tiles with sea level instead of failing")
    p.add_argument("--no-open", action="store_true", help="Do not open the HTML when finished")
    p.add_argument("--gui", action="store_true", help="Open the form even if a file is given")
    return p.parse_args(argv)


def opts_from_args(a):
    return {
        "waypoints": a.waypoints,
        "output": a.output,
        "speed": a.speed,
        "speed_units": a.speed_units,
        "gcs_lat": a.gcs_lat,
        "gcs_lon": a.gcs_lon,
        "gcs_agl": a.gcs_agl,
        "gcs_agl_units": a.gcs_agl_units,
        "alt_units": a.alt_units,
        "dist_units": a.dist_units,
        "criterion": a.criterion,
        "exaggeration": a.exaggeration,
        "pad_km": a.pad_km,
        "srtm_dir": a.srtm_dir,
        "download": a.download_terrain,
        "max_samples": a.max_terrain_samples,
        "allow_missing": a.allow_missing_terrain,
        "vehicle": a.vehicle,
        "caution": a.caution,
        "caution_units": a.caution_units,
        "loiter_radius": a.loiter_radius,
        "plane_rtl_alt": a.plane_rtl_alt,
        "copter_rtl_alt": a.copter_rtl_alt,
        "rtl_climb_min": a.rtl_climb_min,
        "rtl_cone_slope": a.rtl_cone_slope,
    }


# ============================================================
# Form (no command-line arguments)
# ============================================================

def run_gui(initial):
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk

    root = tk.Tk()
    root.title(f"{APP_NAME} - mission LOS plot")
    root.resizable(False, False)
    try:
        root.iconbitmap(default=str(resource_dir() / "icons" / "antenna_los.ico"))
    except tk.TclError:
        pass  # icon file missing: keep the default window icon
    frm = ttk.Frame(root, padding=12)
    frm.grid(sticky="nsew")

    srtm_default = initial.get("srtm_dir") or (str(default_srtm_dirs()[0]) if default_srtm_dirs() else "")
    v = {
        "waypoints": tk.StringVar(value=initial.get("waypoints") or ""),
        "output": tk.StringVar(value=initial.get("output") or ""),
        "gcs_lat": tk.StringVar(value="" if initial.get("gcs_lat") is None else str(initial["gcs_lat"])),
        "gcs_lon": tk.StringVar(value="" if initial.get("gcs_lon") is None else str(initial["gcs_lon"])),
        "gcs_agl": tk.StringVar(value=str(initial["gcs_agl"])),
        "gcs_agl_units": tk.StringVar(value=initial["gcs_agl_units"]),
        "speed": tk.StringVar(value=str(initial["speed"])),
        "speed_units": tk.StringVar(value=initial["speed_units"]),
        "alt_units": tk.StringVar(value=initial["alt_units"]),
        "vehicle": tk.StringVar(value=initial.get("vehicle") or "auto"),
        "caution": tk.StringVar(value=str(initial.get("caution", DEFAULT_CAUTION_M))),
        "caution_units": tk.StringVar(value=initial.get("caution_units", "m")),
        "pad_km": tk.StringVar(value=str(initial["pad_km"])),
        "srtm_dir": tk.StringVar(value=srtm_default),
        "download": tk.BooleanVar(value=bool(initial.get("download"))),
        "open": tk.BooleanVar(value=True),
    }

    def pick_waypoints():
        f = filedialog.askopenfilename(
            title="Select mission file",
            filetypes=[("Mission Planner waypoints", "*.waypoints *.txt"), ("All files", "*.*")],
        )
        if f:
            v["waypoints"].set(f)
            p = Path(f)
            v["output"].set(str(p.with_name(p.stem + "_LOS.html")))

    def pick_output():
        f = filedialog.asksaveasfilename(
            title="Save HTML as", defaultextension=".html",
            filetypes=[("HTML", "*.html")], initialfile=Path(v["output"].get() or "mission_LOS.html").name,
        )
        if f:
            v["output"].set(f)

    def pick_srtm():
        d = filedialog.askdirectory(title="Folder containing .hgt terrain tiles")
        if d:
            v["srtm_dir"].set(d)

    row = 0

    def add_row(label, widget, button=None, hint=None):
        nonlocal row
        ttk.Label(frm, text=label).grid(row=row, column=0, sticky="w", pady=3, padx=(0, 8))
        widget.grid(row=row, column=1, sticky="we", pady=3)
        if button:
            button.grid(row=row, column=2, sticky="w", padx=(6, 0))
        if hint:
            ttk.Label(frm, text=hint, foreground="#666").grid(row=row, column=2, sticky="w", padx=(6, 0))
        row += 1

    def unit_pair(var, unit_var, units, width=10):
        f = ttk.Frame(frm)
        ttk.Entry(f, textvariable=var, width=width).pack(side="left")
        ttk.Combobox(f, textvariable=unit_var, values=units, width=6, state="readonly").pack(side="left", padx=(6, 0))
        return f

    add_row("Mission file", ttk.Entry(frm, textvariable=v["waypoints"], width=52),
            ttk.Button(frm, text="Browse...", command=pick_waypoints))
    add_row("GCS latitude", ttk.Entry(frm, textvariable=v["gcs_lat"], width=20), hint="blank = mission home")
    add_row("GCS longitude", ttk.Entry(frm, textvariable=v["gcs_lon"], width=20), hint="blank = mission home")
    add_row("Antenna height AGL", unit_pair(v["gcs_agl"], v["gcs_agl_units"], list(ALT_UNITS)))
    add_row("Cruise speed", unit_pair(v["speed"], v["speed_units"], list(SPEED_UNITS)))
    add_row("Altitude display", ttk.Combobox(frm, textvariable=v["alt_units"], values=list(ALT_UNITS),
                                             width=6, state="readonly"))
    add_row("Vehicle", ttk.Combobox(frm, textvariable=v["vehicle"], values=list(VEHICLES), width=8,
                                    state="readonly"), hint="auto = from the mission's commands")
    add_row("Terrain caution distance", unit_pair(v["caution"], v["caution_units"], list(ALT_UNITS)),
            hint="closer to the terrain is marked")
    add_row("Terrain margin (km)", ttk.Entry(frm, textvariable=v["pad_km"], width=10),
            hint="area the GCS can be moved within")
    add_row("Terrain folder", ttk.Entry(frm, textvariable=v["srtm_dir"], width=52),
            ttk.Button(frm, text="Browse...", command=pick_srtm))
    ttk.Checkbutton(frm, text="Download terrain data if not present in Mission Planner Directory",
                    variable=v["download"]).grid(row=row, column=1, columnspan=2, sticky="w", pady=(0, 3))
    row += 1
    add_row("Output HTML", ttk.Entry(frm, textvariable=v["output"], width=52),
            ttk.Button(frm, text="Browse...", command=pick_output))
    ttk.Checkbutton(frm, text="Open in browser when done", variable=v["open"]).grid(
        row=row, column=1, sticky="w", pady=(6, 0))
    row += 1
    ttk.Label(frm, text="Antenna location, height, speed and exaggeration can all be changed later "
                        "inside the HTML.", foreground="#666").grid(row=row, column=0, columnspan=3,
                                                                   sticky="w", pady=(8, 0))
    row += 1

    status = tk.StringVar(value="")
    ttk.Label(frm, textvariable=status, foreground="#245").grid(row=row, column=0, columnspan=3,
                                                                sticky="w", pady=(6, 0))
    row += 1

    def number(name, label, allow_blank=False):
        s = v[name].get().strip()
        if allow_blank and s == "":
            return None
        try:
            return float(s)
        except ValueError:
            raise MissionError(f"{label} must be a number.")

    def on_generate():
        try:
            if not v["waypoints"].get().strip():
                raise MissionError("Choose a mission .waypoints file.")
            opts = dict(initial)
            opts.update({
                "waypoints": v["waypoints"].get().strip(),
                "output": v["output"].get().strip() or None,
                "gcs_lat": number("gcs_lat", "GCS latitude", True),
                "gcs_lon": number("gcs_lon", "GCS longitude", True),
                "gcs_agl": number("gcs_agl", "Antenna height"),
                "gcs_agl_units": v["gcs_agl_units"].get(),
                "speed": number("speed", "Cruise speed"),
                "speed_units": v["speed_units"].get(),
                "alt_units": v["alt_units"].get(),
                "vehicle": v["vehicle"].get(),
                "caution": number("caution", "Terrain caution distance"),
                "caution_units": v["caution_units"].get(),
                "pad_km": number("pad_km", "Terrain margin"),
                "srtm_dir": v["srtm_dir"].get().strip() or None,
                "download": v["download"].get(),
            })
            if (opts["gcs_lat"] is None) != (opts["gcs_lon"] is None):
                raise MissionError("Enter both GCS latitude and longitude, or leave both blank.")
            status.set("Working...")
            root.config(cursor="watch")
            root.update()
            out = generate(opts, log=lambda msg: (status.set(msg.splitlines()[0][:110]), root.update()))
            status.set(f"Saved {out}")
            if v["open"].get():
                open_in_browser(out)
        except MissionError as exc:
            status.set("")
            messagebox.showerror(APP_NAME, str(exc))
        except Exception as exc:  # show anything unexpected rather than vanish
            status.set("")
            messagebox.showerror(APP_NAME, f"Unexpected error:\n{type(exc).__name__}: {exc}")
        finally:
            root.config(cursor="")

    btns = ttk.Frame(frm)
    btns.grid(row=row, column=0, columnspan=3, sticky="e", pady=(10, 0))
    ttk.Button(btns, text="Create HTML", command=on_generate).pack(side="left", padx=4)
    ttk.Button(btns, text="Close", command=root.destroy).pack(side="left")

    root.mainloop()


def hide_own_console():
    """When the .exe is double-clicked, hide the console window it created."""
    if sys.platform != "win32":
        return
    try:
        import ctypes
        kernel32 = ctypes.windll.kernel32
        procs = (ctypes.c_uint * 4)()
        # The one-file .exe is two processes (loader and program). More than that
        # means it was started from a terminal, which must stay visible.
        own = 2 if getattr(sys, "frozen", False) else 1
        if kernel32.GetConsoleProcessList(procs, 4) <= own:
            ctypes.windll.user32.ShowWindow(kernel32.GetConsoleWindow(), 0)
    except Exception:
        pass


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    opts = opts_from_args(args)

    if args.waypoints is None or args.gui:
        hide_own_console()
        run_gui(opts)
        return 0

    progress = [False]

    def console_log(msg):
        # Download progress rewrites one line; anything else starts a new one. Flushed, so a
        # program reading the output through a pipe (MCS) gets each line as it happens.
        if msg.startswith("Downloading "):
            print("\r" + msg.ljust(60), end="", flush=True)
        else:
            print(("\n" if progress[0] else "") + msg, flush=True)
        progress[0] = msg.startswith("Downloading ")

    try:
        out = generate(opts, log=console_log)
    except MissionError as exc:
        print(f"\nERROR: {exc}", file=sys.stderr, flush=True)
        return 1
    if not args.no_open:
        open_in_browser(out)
    return 0


if __name__ == "__main__":
    sys.exit(main())

# Antenna LOS

Plots an ArduPlane / Mission Planner `.waypoints` mission over terrain and shows where the
GCS antenna loses line of sight to the aircraft. The output is one self-contained `.html` file
that opens offline in any browser.

## Running it

**On a machine without Python:** copy `dist\AntennaLOS.exe` over and double-click it. A form asks
for the mission file, GCS position, antenna height and cruise speed.

**With Python 3.9+** (standard library only, no pip installs):

```
python antenna_los.py                         (opens the form)
python antenna_los.py mission.waypoints --speed 55 --speed-units kt --gcs-agl 15 --gcs-agl-units ft
python antenna_los.py --help                  (all options)
```

The HTML is written next to the mission as `<mission>_LOS.html` and opened in the default browser.

## As an MCS plugin

This folder is an MCS plugin: `mcs-plugin.json` tells MCS how to run `dist\AntennaLOS.exe`
(build it first, see below). In MCS, CONFIG > Plugins > **Add plugin folder…** and pick this
folder; the plugin's settings (antenna height, speed, criterion, units…) are set there.
Right-click a tab bar, Plan > **Antenna LOS**, and press **Run**: MCS gives the program the PLAN mission
(unsaved edits included) and the SRTM squares around it, and shows the page in the panel.

In MCS the page:
- takes MCS's theme (light / dark and colours) instead of its own Dark mode button;
- keeps its display choices, and the antenna spot for each mission home position, in MCS (a
  sandboxed page has no storage of its own), so moving the antenna once is remembered for that site;
- can't reach the network or your files;
- with the **Draw on the maps** permission ticked (CONFIG > Plugins > Antenna LOS), puts the GCS
  antenna on MCS's PLAN and DATA maps as a marker you can drag (the page follows), and draws the
  track there coloured by line of sight (green clear, orange Fresnel, red terrain blocked). Both
  go when the last Antenna LOS panel closes.

Edits to `mcs-plugin.json` show in MCS after **Refresh**; edits to `los_template.html` or
`antenna_los.py` need the exe rebuilt.

## Terrain data

Terrain comes from Mission Planner's SRTM cache (`C:\ProgramData\Mission Planner\srtm\*.hgt`).
Mission Planner downloads tiles when you view an area on its Flight Plan screen while online. If a
tile is missing, the program names it and stops. Use `--srtm-dir` to point at another folder of
`.hgt` / `.hgt.zip` files.

To have this program fetch missing tiles itself, check **Download terrain data if not present in
Mission Planner Directory** on the form (or use `--download-terrain`). Tiles come from the same
server Mission Planner uses (`terrain.ardupilot.org`, 1 arcsec, about 7 MB each) and are saved
into the terrain folder as `.hgt`, so Mission Planner can use them too. If that folder can't be
written to, they go to `%LOCALAPPDATA%\AntennaLOS\srtm`, which is also searched. Tiles the server
doesn't have are open ocean (`--allow-missing-terrain` treats them as sea level).

The HTML includes terrain for the mission area plus a 3 km margin (`--pad-km`). The GCS can be
moved anywhere inside that area.

## In the HTML

You can change these in the HTML without re-running the program. Settings are remembered per file
in that browser.

- GCS latitude/longitude (typed, or **Pick on terrain** and click the 3D view) and antenna height AGL
- Cruise speed (and whether to apply the mission's DO_CHANGE_SPEED commands)
- Obstruction criterion: geometric LOS, 2.4 GHz / 60% F1, 900 MHz / 30% F1, or custom Fresnel;
  Earth curvature with k-factor
- Terrain vertical exaggeration, units, LOS line display
- **Terrain follow enabled**: legs between two terrain-frame waypoints follow the ground contour
  instead of a straight line (for aircraft with terrain following on)
- **Dark mode** button at the top of the sidebar (remembered for all files in that browser)

Outputs: track colored by LOS status, the obstruction intervals with time behind terrain, a
clearance-vs-time chart, a terrain profile along any GCS-to-aircraft line (click the track, a
waypoint or a table row), and a waypoint table.

## Assumptions

- Straight legs at constant ground speed; no wind, turns, loiter circles or climb-rate limits.
- Mission altitudes follow their frame: absolute, relative to home, or above terrain at the
  waypoint. Every leg is a straight line between waypoints, unless Terrain follow enabled is checked.
- DO_JUMP is not unrolled. RTL is drawn at the previous waypoint's altitude.
- SRTM is bare-earth terrain only (~30 m): no buildings or trees.

## Rebuilding the exe

Run `build_exe.bat` on an internet-connected machine. It installs PyInstaller and writes
`dist\AntennaLOS.exe`. Rebuild after changing `antenna_los.py` or `los_template.html`, MCS uses the exe too.

## Releasing

1. Set the new version in both `APP_VERSION` (`antenna_los.py`) and `version` (`mcs-plugin.json`), and commit.
2. Tag and push: `git tag v1.2` then `git push origin main v1.2`.

GitHub Actions (`.github/workflows/release.yml`) checks that the tag and both versions agree,
builds the exe with `build_exe.bat`, runs it on the sample mission, and publishes a release with:

- `AntennaLOS-<version>.zip`: a ready plugin folder (`mcs-plugin.json`, `dist\AntennaLOS.exe`,
  README). Unzip it and add the folder in MCS with **Add plugin folder…**.
- `AntennaLOS-<version>.exe`: the program alone.
- `SHA256SUMS.txt`.

To build and test without releasing, run the workflow by hand (Actions > Release > Run workflow);
the files are kept as a workflow artifact.

## Files

- `mcs-plugin.json`: how MCS runs it (args, inputs, settings, page)
- `antenna_los.py`: mission parsing, terrain loading, HTML generation
- `los_template.html`: page layout and in-browser LOS calculation
- `icons/antenna_los.ico`: program icon (redraw with `icons/make_icon.py`)
- `vendor/plotly.min.js`: plotting library embedded in each HTML (offline)
- `samples/sample_mission.waypoints`: example mission (needs tile N29W103)

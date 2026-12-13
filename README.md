# Antenna LOS: MCS plugin

An MCS plugin that shows where terrain blocks the line of sight from the ground antenna to the
aircraft along the PLAN mission, in 3D. It runs in a panel inside MCS, uses the mission
open in PLAN (unsaved edits included), and can draw the GCS antenna and the LOS-coloured track on
MCS's PLAN and DATA maps.

The same program also runs on its own (outside MCS) on an ArduPilot / Mission Planner
`.waypoints` file. In that case it writes one self-contained `.html` file that works offline in
any browser. See [Standalone use](#standalone-use).

![3D terrain view for samples/sample_mission.waypoints: the track is green where the antenna has line of sight and red where the hill blocks it](docs/sample_mission_terrain.png)

*`samples/sample_mission.waypoints` with the antenna at home: the track is green where the
antenna can see the aircraft and red where the hill blocks the line of sight. Item 9 is a DO_JUMP
back to WP 4 (repeat 1): the loop and the jump leg from WP 8 to WP 4 are drawn once, and the
mission time counts both passes before WP 10. Terrain check: the red diamond is where the jump
leg goes into the hill, and the yellow ones are where legs come within the caution distance
(30 m) of the terrain.*

## Installing in MCS

1. **Get the plugin folder.** MCS runs the plugin from this folder, so put it somewhere permanent
   and don't delete or move it afterwards. The folder must contain `mcs-plugin.json` and
   `dist\AntennaLOS.exe`.

   - **From a release (no Python needed):** download `AntennaLOS-<version>.zip` from the
     [Releases page](https://github.com/Mat-Map-Lab/antennaLOS-mcsPlugin/releases) and unzip it. The
     `AntennaLOS-<version>` folder inside is ready to add.
   - **From source** (if there's no release yet, or to run the latest `main`): clone the repository,
     then run `build_exe.bat` in it to create `dist\AntennaLOS.exe`. `dist\` is not in the
     repository. This needs Python 3.9+; see [Building the exe](#building-the-exe).

     ```
     git clone https://github.com/Mat-Map-Lab/antennaLOS-mcsPlugin.git
     cd antennaLOS-mcsPlugin
     build_exe.bat
     ```

2. **Add it to MCS.** In MCS, open **CONFIG > Plugins**, click **Add plugin folder…** and pick the
   folder that contains `mcs-plugin.json`. **Antenna LOS** then appears in the plugin list.

3. **Set it up** in CONFIG > Plugins > Antenna LOS:
   - Antenna height above ground, cruise speed, obstruction criterion, terrain exaggeration,
     units and terrain detail limit (the defaults for each run; most can also be changed in the page).
   - **Terrain caution distance** (use the same value as MCS's SYSTEM > Settings > Mission planning),
     **Vehicle**, and the vehicle parameters the terrain check flies by: WP_LOITER_RAD and
     ALT_HOLD_RTL for a plane, RTL_ALT_M, RTL_CLIMB_MIN_M and RTL_CONE_SLOPE for a copter. MCS
     doesn't give a plugin the vehicle's parameters, so set them to the aircraft's values; the
     defaults are the firmware's.
   - **Treat missing terrain as sea level** for missions over open ocean.
   - Tick the **Draw on the maps** permission if you want the antenna and track on MCS's maps.

## Using it in MCS

1. Plan or open a mission in **PLAN**.
2. Right-click a tab bar and choose **Plan > Antenna LOS** to open the panel.
3. Press **Run**. MCS passes the current PLAN mission and the SRTM terrain around it (3 km margin)
   to the program, shows its progress, and then shows the result in the panel.
4. The antenna starts at the mission's home position. Move it in the page (type a position, or
   **Pick on terrain** and click the 3D view), or drag its marker on the PLAN/DATA map. MCS
   remembers the antenna position for that home position, so you only set it once per site.
5. Press **Run** again after editing the mission.

Inside MCS the page:
- uses MCS's theme (light / dark and colours) instead of its own Dark mode button;
- stores its display choices and the antenna position for each home position in MCS (a sandboxed
  page has no storage of its own);
- can't reach the network or your files;
- with **Draw on the maps** ticked, puts the GCS antenna on MCS's PLAN and DATA maps as a
  draggable marker (the page follows when you drag it), and draws the track coloured by line of
  sight: green clear, orange Fresnel zone obstructed, red terrain blocked. The marker and track
  are removed when the last Antenna LOS panel closes.

### Updating the plugin

- **Release install:** unzip the new release over the old plugin folder, or into a new folder and
  add that one, then press **Refresh** in CONFIG > Plugins.
- **Source install:** after pulling, or after changing `antenna_los.py` or `los_template.html`,
  rebuild the exe with `build_exe.bat`. After changing only `mcs-plugin.json`, **Refresh** is enough.

## What the page shows

- Track coloured by LOS status in a 3D terrain view, flown as the vehicle flies it: loiter
  circles, a copter's spline curves, and the leg home after RETURN_TO_LAUNCH
- Terrain check (CFIT), matching MCS's: a banner, marks in the 3D view and a Terrain column in
  the waypoint table (see [Terrain check](#terrain-check))
- Obstruction intervals, with time spent behind terrain
- Clearance-vs-time chart
- Terrain profile along any GCS-to-aircraft line (click the track, a waypoint, a terrain mark or
  a table row)
- Waypoint table

These can be changed in the page without re-running:

- GCS latitude/longitude and antenna height above ground
- Cruise speed, and whether to apply the mission's DO_CHANGE_SPEED commands
- Terrain caution distance
- Obstruction criterion: geometric LOS, 2.4 GHz / 60% F1, 900 MHz / 30% F1, or custom Fresnel;
  Earth curvature with k-factor
- Terrain vertical exaggeration, units, LOS line display
- **Terrain follow enabled**: legs to terrain-frame waypoints follow the ground contour instead
  of a straight line (for aircraft with terrain following on)

## Terrain check

The page checks the mission against the terrain the way MCS does (MCS pull request
[#124](https://github.com/Mat-Map-Lab/MCS/pull/124)):

- **Marks.** Red where the route goes into the terrain, at the first point of each stretch below
  it ("first", "then again, 2 of 3"), with how deep it goes. Yellow at the lowest point of a leg
  or circle that comes within the caution distance (default 30 m, ~100 ft). Click a mark or a
  banner line to select it.
- **The route as flown.** Each DO_JUMP loop is checked on its repeat too, so a loiter the jump
  comes back to is left from the side it is reached from.
- **Loiter circles** are checked all the way round, at the radius flown. A plane flies
  WP_LOITER_RAD where the item's radius is 1 m or less, and at every LOITER_TIME.
  LOITER_TO_ALT is checked at the lower of the altitude it arrives at and its own, and the leg to
  it at the altitude it starts at. A copter circles only at LOITER_TURNS.
- **Exit tangent** (a plane's loiter with param4 set): the next leg is checked from where it
  leaves the circle.
- **RETURN_TO_LAUNCH:** the leg home is checked. A plane flies to ALT_HOLD_RTL above home, or
  keeps its altitude when that is negative. A copter first climbs to the highest of RTL_ALT_M and
  its own altitude plus RTL_CLIMB_MIN_M, capped near home by RTL_CONE_SLOPE, then flies home
  level. Nothing after the RTL is flown. Rally points aren't in the mission file, so the return is
  always checked to home.
- **Copter splines:** a SPLINE_WAYPOINT leg is checked and drawn along the curve ArduCopter flies.
  A change between terrain and other frames stops the copter (an "i" badge on the waypoint). A
  plane flies spline waypoints as straight legs.
- **Not checked:** the first leg from home (the aircraft takes off first), and legs to a takeoff
  or a LAND. After a takeoff, only going into the terrain is marked. A VTOL_LAND is approached at
  the altitude it starts at. With **Terrain follow enabled**, legs to terrain-frame waypoints are
  not checked (they follow the ground). Turns at waypoints aren't checked.
- A plane's descent of less than 15 m (ArduPlane's default ALT_SLOPE_MIN) is checked at the lower
  altitude for the whole leg, as ArduPlane flies it.

The vehicle comes from the mission's commands: SPLINE_WAYPOINT means a copter; LOITER_TO_ALT,
VTOL_TAKEOFF, VTOL_LAND or CONTINUE_AND_CHANGE_ALT mean a plane. With none of these it is
treated as a plane. Set **Vehicle** to override it.

## Assumptions

- Constant ground speed along the route; no wind or climb-rate limits. Each loiter circle is
  flown once round (LOITER_TURNS turns and LOITER_TIME times aren't added to the mission time).
- Mission altitudes follow their frame: absolute, relative to home, or above terrain at the
  waypoint. Every leg is a straight line between waypoints (or a copter's spline curve), unless
  Terrain follow enabled is checked.
- DO_JUMP loops are drawn once: the loop, the jump leg back to its target, then the items after
  the DO_JUMP. Mission time, time obstructed, longest obstruction and track length count every
  repeat, as ArduPilot flies them (an inner loop repeats again on each pass of an outer loop). The
  clearance chart shows the repeats as a shaded band, and obstruction intervals inside a loop are
  marked with how many times they are flown (×N). Repeat 0 never jumps. Repeat -1 (forever) is
  usually a holding pattern that the operator ends by sending the aircraft on, so it counts as one
  repeat.
- RTL flies home at the vehicle's return altitude (see [Terrain check](#terrain-check)).
- SRTM terrain is about 30 m resolution. It partly includes buildings and tree canopy; towers and
  wires aren't in it.

## Standalone use

**Without Python:** copy `dist\AntennaLOS.exe` to the machine and double-click it. A form asks
for the mission file, GCS position, antenna height, cruise speed, vehicle and terrain caution
distance.

**With Python 3.9+** (standard library only, no pip installs):

```
python antenna_los.py                         (opens the form)
python antenna_los.py mission.waypoints --speed 55 --speed-units kt --gcs-agl 15 --gcs-agl-units ft
python antenna_los.py --help                  (all options)
```

The HTML is written next to the mission as `<mission>_LOS.html` and opened in the default browser.
On its own the page has a **Dark mode** button at the top of the sidebar, and remembers its
settings per file in that browser.

### Terrain data (standalone)

In MCS, terrain is supplied by MCS. On its own, the program reads Mission Planner's SRTM cache
(`C:\ProgramData\Mission Planner\srtm\*.hgt`). Mission Planner downloads tiles when you view an
area on its Flight Plan screen while online. If a tile is missing, the program names it and stops.
Use `--srtm-dir` to point at another folder of `.hgt` / `.hgt.zip` files.

To have the program fetch missing tiles itself, check **Download terrain data if not present in
Mission Planner Directory** on the form (or use `--download-terrain`). Tiles come from the same
server Mission Planner uses (`terrain.ardupilot.org`, 1 arcsec, about 7 MB each) and are saved
into the terrain folder as `.hgt`, so Mission Planner can use them too. If that folder can't be
written to, they go to `%LOCALAPPDATA%\AntennaLOS\srtm`, which is also searched. Tiles the server
doesn't have are open ocean (`--allow-missing-terrain` treats them as sea level).

The HTML includes terrain for the mission area plus a 3 km margin (`--pad-km`). The GCS can be
moved anywhere inside that area.

## Building the exe

Run `build_exe.bat`. It writes `dist\AntennaLOS.exe`. If a `.venv` exists it builds with that
(set one up once with `uv venv .venv` and `uv pip install --python .venv\Scripts\python.exe pyinstaller`);
otherwise it installs PyInstaller into the system Python with pip, which needs internet. Rebuild
after changing `antenna_los.py` or `los_template.html`; MCS runs the exe, not the Python source.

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

- `mcs-plugin.json`: plugin manifest; how MCS runs the exe (args, inputs, settings, page, permissions)
- `antenna_los.py`: mission parsing, terrain loading, HTML generation
- `los_template.html`: page layout, in-browser LOS calculation, and the MCS bridge (theme, storage, maps)
- `build_exe.bat`: builds `dist\AntennaLOS.exe` with PyInstaller
- `icons/antenna_los.ico`: program icon (redraw with `icons/make_icon.py`)
- `vendor/plotly.min.js`: plotting library embedded in each HTML (offline)
- `samples/sample_mission.waypoints`: example mission (needs tile N29W103)
- `docs/sample_mission_terrain.png`: the README screenshot (3D view of the sample mission)

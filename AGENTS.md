# Notes for coding agents

## Releasing

Releases are built and published by GitHub Actions
([.github/workflows/release.yml](.github/workflows/release.yml)) when a `v*` tag is pushed. You never
build or upload the exe by hand. Release only when the user asks for it, and ask them for the
version number if they didn't give one.

### Steps

1. **Start clean.** On `main`, up to date with `origin/main`, nothing uncommitted (`git status`,
   `git fetch`, `git log origin/main..main`). Check that the tag doesn't exist yet: `git tag -l vX.Y`
   and `gh release view vX.Y` (it should say "release not found").
2. **Bump the version in both places, to the same string:**
   - `APP_VERSION = "X.Y"` in [antenna_los.py](antenna_los.py)
   - `"version": "X.Y"` in [mcs-plugin.json](mcs-plugin.json)

   The tag is `v` followed by exactly that string (`1.2` → `v1.2`, not `v1.2.0`). The workflow
   fails if the tag and the two versions don't all agree.
3. **Commit** the bump on its own (`Release X.Y`) and push `main`.
4. **Optional dry run**, if the build or packaging changed since the last release:
   `gh workflow run release.yml --ref main`, then `gh run watch` on that run. It builds, smoke-tests
   and packages but publishes nothing.
5. **Tag and push the tag:** `git tag vX.Y` then `git push origin vX.Y`.
6. **Watch the run:** `gh run list --workflow release.yml --limit 1`, then `gh run watch <id> --exit-status`.
7. **Check the release:** `gh release view vX.Y` should list `AntennaLOS-X.Y.zip`,
   `AntennaLOS-X.Y.exe` and `SHA256SUMS.txt`. Give the user the release URL.

### What the workflow does

On `windows-latest` with Python 3.12: checks the versions, runs `build_exe.bat` (PyInstaller),
runs the exe on `samples/sample_mission.waypoints` against a made-up terrain tile (no network
needed), zips `mcs-plugin.json`, `dist/AntennaLOS.exe` and `README.md` into an `AntennaLOS-X.Y/`
plugin folder, and creates the release with generated notes. A manual run stops before the release
and keeps the files as a workflow artifact.

### If it fails

- **Before the release was created** (version check, build, smoke test): fix the cause on `main`,
  then move the tag to the fixed commit: `git tag -d vX.Y`, `git push origin :refs/tags/vX.Y`,
  `git tag vX.Y`, `git push origin vX.Y`. Read the failing step's log with
  `gh run view <id> --log-failed`.
- **After the release was published**, don't delete it or move its tag: people may already have
  the files. Ship the fix as a new version (`X.Y+1`). Ask the user before deleting any release.
- **"Tag … does not match version"**: the tag and the version strings differ; see step 2.

### Don't

- Don't commit `dist/`, `build/` or `*.spec` (they're in `.gitignore`).
- Don't change `exe` in `mcs-plugin.json` (`dist/AntennaLOS.exe`) without also changing where the
  workflow puts the exe in the zip; MCS runs the exe from that path inside the plugin folder.
- Don't add AI or Claude attribution to commits, tags or release notes.

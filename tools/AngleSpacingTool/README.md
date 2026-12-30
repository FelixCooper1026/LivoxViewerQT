# Livox angular sampling analysis

This tool reports **angular sampling gaps**, not optical resolving power. It uses
stationary, single-lidar recordings in the **sensor coordinate frame**, before
SLAM, deskewing, view filters or voxel downsampling. Keep acquisition, target
coverage and range filters the same for comparisons.

## Windows quick start

Run in the repository root. Use the existing configured MSVC/Qt build:
```powershell
cmake --build build/cmd-msvc-Release --config Release --target AngleSpacingTool
.\tools\AngleSpacingTool\run.ps1 'E:\recordings\sample.db3' --out build/angle-report --windows-ms 100,200,300 --topic /livox/lidar
```

Requires Python with NumPy, SciPy and Matplotlib. The executable reuses the
project's Qt and Npcap dependencies. On Windows, PCAPNG uses the installed
Npcap DLL explicitly even if an older WinPcap is installed beside it. The wrapper reuses the Qt install in CMake's
cache; it does not alter the global PATH. In another build configuration, run
`python tools/AngleSpacingTool/angle_spacing.py INPUT --reader EXE --out OUTPUT`
with your Qt/Npcap runtime available. Plain CSV can be analyzed without a reader
using the same CLI. Run with `--help` for additional options.

## Input / timing

- ROS bag/db3/metadata.yaml/MCAP: select a native sensor topic with `--topic`.
  CustomMsg uses the lidar timebase and point offset. PointCloud2 is accepted
  only for precise windows when the existing parser resolves real point timing.
- Livox PCAP/PCAPNG/CAP: packet lidar timestamp plus encoded sample interval;
  capture time isn't substituted for point timing. Restrict input to one lidar.
- LVX/LVX2: use `--frames 1,2,3` (no point-time interpolation). Time labels use
  the nominal frame duration in the file, so a 50 ms recording needs
  `--frames 2,4,6` for nominal 100/200/300 ms. Playback extrinsics are not applied.
- Timed CSV: header `timestamp_ns,x,y,z`, nonnegative integer nanoseconds and
  XYZ in meters. Mixed, untimed or synthesized data can't produce precise
  time windows. Use frame mode for supported inputs with existing boundaries;
  for PCAP this uses the reader's grouping, not hardware frames.
- `--starts 5 --stride-ms 500` compares multiple origins. Each origin uses
  nested half-open windows. Results mark insufficient recording spans explicitly.
  Look at `max_point_time_gap_ms` to spot missing data within the covered span.

## LivoxViewerQT

Open Tools > Angular Resolution Analysis. The dialog uses the current recording
or a manually selected file. The result includes P50/P95 in both directions and
effective coverage for each accumulation window. Reports use the same backend
as the CLI and are written to a new subdirectory per analysis.

In a development build the Viewer stages the native reader and Python scripts.
On Linux, CMake checks the selected Python 3.8+ interpreter for NumPy, SciPy
and Matplotlib. If needed, the build creates `angle-spacing-venv` in the build
directory and installs wheels from `requirements.txt`. If `venv` or `ensurepip`
is missing, CMake warns and skips this step so the Viewer can still build.
On Debian/Ubuntu, install the matching package (e.g. `sudo apt install python3.8-venv`
for Python 3.8) and rerun `scripts/compile.sh` or reconfigure and build.
To reuse an existing environment, configure
with `-DPython3_EXECUTABLE=/absolute/path/to/bin/python`. The Viewer uses
the configured interpreter even when launched outside the build shell.
On Windows, install the dependencies in the Python environment on PATH.

The Windows portable/installer, Linux DEB, and AppImage packages embed the analysis
worker, so end users do not need Python. Build packages with Python 3.12 and the
dependencies in `requirements-package-build.txt`. For a dedicated environment, set
LIVOX_ANGLE_SPACING_PYTHON to its Python executable before packaging. Npcap is
still required for PCAPNG.

## Output and interpretation

- `report_zh.md`: Chinese process report, including table definitions and window diagnostics.
- `analysis_report_zh.html`: print-ready Chinese technical report with embedded result figures.
- `aggregate.csv`: median and range across origins for key metrics, including
  area_h_gap_p50_median / area_v_gap_p50_median, their P95 counterparts,
  valid_coverage_ratio_median, and max_point_time_gap_ms_median; known
  missing/degenerate windows do not inflate the number of valid samples.
- `spacing_vs_time.png`, `window_*.png`: duration trend and first-origin
  H/V spacing and nearest-return maps on a common grid, plus `settings.json`.
- `triangle_*` uses equal-weight Delaunay triangles and their axis-aligned
  azimuth/elevation widths. Numerical slivers from float32 coordinates are
  excluded. Full azimuth wraps at ±180 degrees.
- `area_*` uses equal-area grid cells **in azimuth/elevation coordinates**
  (not equal solid angle), with each cell assigned its containing triangle's
  widths. It reports only estimable cells. A point being in the triangle
  hull isn't proof of coverage. Cells farther than `--coverage-deg` from any
  return are not used for area stats, and are counted separately.
- Compare devices with explicit common bounds, e.g. `--az-center 0
  --az-span 360 --el-min -10 --el-max 40` (example only; use the actual test
  bounds), and identical `--grid-deg` and `--coverage-deg`. If elevation
  limits are omitted, the observed extent is used and is not rated FOV.

Unit and native input regression tests are in `test_angle_spacing.py`. To include
native tests, set `ANGLE_SPACING_READER` to the compiled absolute EXE path and
make the Qt and Npcap runtime DLLs visible.

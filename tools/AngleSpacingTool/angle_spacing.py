"""Angular sampling gaps in native lidar coordinates. See README.md."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from itertools import islice
import csv
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

import numpy as np
from scipy.spatial import Delaunay, QhullError, cKDTree

from report_zh import chinese_report
from technical_report_zh import technical_report

FRAME = struct.Struct("<qqBI")
POINT = np.dtype([("ns", "<i8"), ("xyz", "<f4", (3,))])
LIMIT = 8_000_000


def read_frames(path):
    frames = []
    total = 0
    with path.open("rb") as file:
        if file.read(4) != b"LVA1":
            raise ValueError("Not an AngleSpacingTool exchange file")
        while header := file.read(FRAME.size):
            if len(header) != FRAME.size:
                raise ValueError("Truncated frame header")
            begin, end, quality, count = FRAME.unpack(header)
            total += count
            if quality not in (0, 1, 2) or count > LIMIT or total > LIMIT or end < begin:
                raise ValueError("Invalid frame or too many points; request a shorter span")
            raw = file.read(count * POINT.itemsize)
            if len(raw) != count * POINT.itemsize:
                raise ValueError("Truncated frame points")
            frames.append((begin, end, quality, np.frombuffer(raw, dtype=POINT)))
    if not frames:
        raise ValueError("Input contains no frames")
    return frames


def read_csv(path):
    """Timed test/export format. Timestamp is integer nanoseconds, not float seconds."""
    values = []
    with path.open(encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file)
        if not {"timestamp_ns", "x", "y", "z"}.issubset(reader.fieldnames or ()):
            raise ValueError("CSV needs timestamp_ns,x,y,z (integer ns; XYZ in meters)")
        for row in reader:
            if len(values) >= LIMIT:
                raise ValueError("CSV exceeds point limit; trim the time span first")
            ns = int(row["timestamp_ns"])
            if not 0 <= ns < 2**63:
                raise ValueError("Invalid CSV timestamp_ns")
            values.append((ns, tuple(float(row[k]) for k in ("x", "y", "z"))))
    if not values:
        raise ValueError("CSV has no points")
    p = np.array(values, dtype=POINT)
    return [(int(p["ns"].min()), int(p["ns"].max()), 1, p)]


def exact_windows(frames, durations, starts, stride_ms):
    time = np.concatenate([f[3]["ns"] for f in frames])
    xyz = np.concatenate([f[3]["xyz"] for f in frames])
    if not len(time) or any(q != 1 or (p["ns"] < 0).any() for _, _, q, p in frames):
        raise ValueError("Input lacks reliable point timing; use --frames for whole-frame analysis")
    ix = np.argsort(time, kind="stable") if np.any(time[1:] < time[:-1]) else slice(None)
    time, xyz = time[ix], xyz[ix]
    origin = int(time[0])
    for i in range(starts):
        begin = origin + i * stride_ms * 1_000_000
        for ms in durations:
            end = begin + ms * 1_000_000
            if end > int(time[-1]) + 1:
                yield i, ms, 0, "insufficient_data", None, None
                continue
            lo, hi = np.searchsorted(time, [begin, end])
            bracket = time[max(lo - 1, 0):min(hi + 1, len(time))]
            gap = float(np.diff(bracket).max(initial=0)) / 1e6
            yield i, ms, 0, "point_timed", xyz[lo:hi], gap


def frame_windows(frames, counts, starts, stride_frames):
    for i in range(starts):
        for n in counts:
            j = i * stride_frames
            group = frames[j:j + n]
            if len(group) != n:
                yield i, None, n, "insufficient_data", None, None
                continue
            duration = (max(f[1] for f in group) - min(f[0] for f in group)) / 1e6
            kind = "nominal_file_frames" if all(f[2] == 2 for f in group) else "whole_frames_estimated_span"
            yield i, duration, n, kind, np.concatenate([f[3]["xyz"] for f in group]), None


def whole_time_windows(frames, durations, starts, stride_ms):
    """Keep recordings intact, using file periods for LVX and timestamps otherwise."""
    nominal = all(f[2] == 2 for f in frames)
    if nominal:
        period = frames[0][1] - frames[0][0]
        if period <= 0 or any(ms * 1_000_000 % period for ms in durations):
            raise ValueError(f"积分时间必须是录制帧周期（{period / 1e6:g} ms）的整数倍。")
    begins = np.array([f[0] for f in frames], dtype=np.int64)
    ends = np.maximum.accumulate([f[1] for f in frames])
    if np.any(begins[1:] < begins[:-1]):
        raise ValueError("录制帧的时间戳顺序异常，无法按整帧计算积分时间。")
    timing = "nominal_file_frames" if nominal else "whole_frames_estimated_span"
    for i in range(starts):
        target = begins[0] + i * stride_ms * 1_000_000
        j = int(np.searchsorted(begins, target))
        if nominal and j < len(frames) and begins[j] > target:
            j -= 1
        for ms in durations:
            if j == len(frames):
                yield (i, ms, 0, "insufficient_data", None, None), ms
                continue
            if nominal:
                k = j + ms * 1_000_000 // period - 1
            else:
                k = max(j, int(np.searchsorted(ends, begins[j] + ms * 1_000_000)))
            if k >= len(frames):
                yield (i, ms, 0, "insufficient_data", None, None), ms
                continue
            group = frames[j:k + 1]
            actual = (max(f[1] for f in group) - int(begins[j])) / 1e6
            yield (i, actual, 0, timing, np.concatenate([f[3]["xyz"] for f in group]), None), ms


def angles(xyz, center, min_range, max_range):
    p = xyz.astype(np.float64, copy=False)
    r = np.linalg.norm(p, axis=1)
    p = p[np.isfinite(p).all(axis=1) & (r >= min_range) & (r <= max_range) & (r > 0)]
    az = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
    el = np.degrees(np.arctan2(p[:, 2], np.hypot(p[:, 0], p[:, 1])))
    return np.column_stack(((az - center + 180) % 360 - 180, el))


def grid(fov, step):
    lo, hi, elo, ehi = fov
    nx = max(1, math.ceil((hi - lo) / step))
    ny = max(1, math.ceil((ehi - elo) / step))
    if nx * ny > 3_000_000:
        raise ValueError("FOV grid too large; increase --grid-deg")
    x, y = np.linspace(lo, hi, nx + 1), np.linspace(elo, ehi, ny + 1)
    xx, yy = np.meshgrid((x[1:] + x[:-1]) / 2, (y[1:] + y[:-1]) / 2)
    return np.column_stack((xx.ravel(), yy.ravel())), (ny, nx)


def stats(result, prefix, values):
    for j, axis in enumerate(("horizontal", "vertical")):
        v = values[:, j]
        for name, f in (("mean", np.mean), ("p50", lambda z: np.percentile(z, 50)),
                        ("p95", lambda z: np.percentile(z, 95)), ("max", np.max)):
            result[f"{prefix}_{axis}_{name}_deg"] = float(f(v)) if len(v) else None


def measure(a, fov, sample, shape, coverage_deg, periodic):
    selected = a[(a[:, 0] >= fov[0]) & (a[:, 0] <= fov[1]) & (a[:, 1] >= fov[2]) & (a[:, 1] <= fov[3])]
    points = np.unique(np.round(selected, 8), axis=0)
    padded = np.vstack((points - [360, 0], points, points + [360, 0])) if periodic else points
    workers = min(4, os.cpu_count() or 1) if len(sample) >= 250_000 else 1
    nearest = (cKDTree(padded).query(sample, workers=workers)[0]
               if len(padded) else np.full(len(sample), np.inf))
    covered = nearest <= coverage_deg
    spacing = np.empty((0, 2))
    degenerate = 0
    local = np.full((len(sample), 2), np.nan)
    valid = np.zeros(len(sample), dtype=bool)
    inside = valid.copy()
    if len(points) >= 3:
        try:
            mesh = Delaunay(padded)
        except QhullError:
            mesh = None
        if mesh is not None:
            triangles = padded[mesh.simplices]
            spans = np.ptp(triangles, axis=1)
            # Float32 XYZ can make a straight hull edge appear microscopically bent.
            # Remove only numerical slivers, not genuinely large or sparse cells.
            a01 = triangles[:, 1] - triangles[:, 0]
            a02 = triangles[:, 2] - triangles[:, 0]
            area2 = np.abs(a01[:, 0] * a02[:, 1] - a01[:, 1] * a02[:, 0])
            length = np.maximum.reduce([np.linalg.norm(e, axis=1) for e in (a01, a02, a02 - a01)])
            nondegenerate = area2 > length * 1e-5
            # Periodic copies of a triangle are counted only once.
            use = np.ones(len(spans), dtype=bool)
            if periodic:
                az = triangles[:, :, 0].mean(axis=1)
                use = (az >= -180) & (az < 180) & (spans[:, 0] < 180)
            degenerate = int(np.count_nonzero(use & ~nondegenerate))
            spacing = spans[use & nondegenerate]
            simplex = mesh.find_simplex(sample)
            hits = np.flatnonzero(simplex >= 0)
            hits = hits[nondegenerate[simplex[hits]]]
            if periodic:
                hits = hits[spans[simplex[hits], 0] < 180]
            inside[hits] = True
            hits = hits[covered[hits]]
            valid[hits] = True
            local[hits] = spans[simplex[hits]]
    result = {
        "valid_returns": len(a), "returns_in_fov": len(selected), "unique_directions": len(points),
        "triangles": len(spacing), "numerical_slivers_removed": degenerate, "sampled_fraction": float(covered.mean()),
        "estimate_fraction": float(valid.mean()), "outside_mesh_fraction": float((~inside).mean()),
        "internal_hole_fraction": float((inside & ~covered).mean()),
        "nearest_p95_deg": float(np.percentile(nearest, 95)) if len(points) else None,
    }
    stats(result, "triangle", spacing)
    # Equal cells approximate equal area on the azimuth/elevation angular chart.
    stats(result, "area", local[valid])
    return result, local.reshape(*shape, 2), nearest.reshape(shape)


def report(path, rows, displays, fov, center, mask_source, options):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    path.mkdir(parents=True, exist_ok=True)
    aliases = {"valid_coverage_ratio": "sampled_fraction",
               **{f"area_{axis[0]}_gap_{q}": f"area_{axis}_{q}_deg"
                  for axis in ("horizontal", "vertical") for q in ("p50", "p95")}}
    for row in rows:
        for name, metric in aliases.items():
            row[name] = row.get(metric)
    groups = {}
    for row in rows:
        key = row["frames"] or row.get("requested_ms", row["duration_ms"])
        groups.setdefault(key, []).append(row)
    coverage_and_health = ["sampled_fraction", "valid_coverage_ratio", "estimate_fraction",
                           "internal_hole_fraction", "max_point_time_gap_ms"]
    metrics = [*coverage_and_health,
               *[f"{mode}_{axis}_{stat}_deg" for mode in ("triangle", "area")
                 for axis in ("horizontal", "vertical") for stat in ("mean", "p50", "p95")],
               *[name for name in aliases if name not in coverage_and_health]]
    aggregate_rows = []
    with (path / "aggregate.csv").open("w", encoding="utf-8", newline="") as out:
        keys = ["requested_ms", "requested_frames", "requested_starts", "valid_windows",
                "median_actual_ms", *[f"{metric}_{stat}" for metric in metrics
                                      for stat in ("median", "min", "max")]]
        writer = csv.DictWriter(out, fieldnames=keys)
        writer.writeheader()
        for key, group in groups.items():
            requested_frames = group[0]["frames"]
            valid = [r for r in group if r.get("triangles", 0)]
            aggregate = {"requested_ms": None if requested_frames else key,
                         "requested_frames": requested_frames, "requested_starts": len(group),
                         "valid_windows": len(valid),
                         "median_actual_ms": np.median([r["duration_ms"] for r in valid]) if valid else None}
            for metric in metrics:
                eligible = group if metric in coverage_and_health else valid
                v = [r[metric] for r in eligible if r.get(metric) is not None]
                if v:
                    for name, fn in (("median", np.median), ("min", min), ("max", max)):
                        aggregate[f"{metric}_{name}"] = fn(v)
            writer.writerow(aggregate)
            aggregate_rows.append(aggregate)
    with (path / "settings.json").open("w", encoding="utf-8") as out:
        json.dump({"azimuth_center_deg": center, "relative_fov_deg": fov,
                   "fov_source": mask_source, "options": options}, out, indent=2, ensure_ascii=False)
    chinese_report(path, rows, aggregate_rows, displays, fov, center, mask_source, options)
    technical_report(path, rows, aggregate_rows, displays, fov, center, options, plt)
    scales = []
    for j in range(2):
        finite = [a[:, :, j][np.isfinite(a[:, :, j])] for _, a, _ in displays]
        data = np.concatenate(finite) if finite else np.array([])
        scales.append(max(.01, float(np.percentile(data, 98))) if data.size else 1.)
    extent = [fov[0] + center, fov[1] + center, *fov[2:]]
    for i, maps, nearest in displays:
        fig, axes = plt.subplots(1, 3, figsize=(15, 4))
        fig.subplots_adjust(left=.06, right=.96, bottom=.16, top=.83, wspace=.40)
        for col, matrix in enumerate((maps[:, :, 0], maps[:, :, 1], nearest)):
            ax = axes[col]
            cmap = plt.get_cmap("viridis" if col < 2 else "magma").copy()
            cmap.set_bad("lightgray")
            image = ax.imshow(np.ma.masked_invalid(matrix), extent=extent, origin="lower",
                              aspect="auto", interpolation="nearest", cmap=cmap, vmin=0,
                              vmax=scales[col] if col < 2 else 2 * options["coverage_deg"])
            fig.colorbar(image, ax=ax, label="deg", extend="max")
            ax.set(xlabel="Azimuth (deg, unwrapped)", ylabel="Elevation (deg)",
                   title=("Horizontal gap", "Vertical gap", "Nearest return")[col])
        fig.suptitle(f'{rows[i]["duration_ms"]:g} ms | {rows[i]["timing"]} | gray = no estimate')
        fig.savefig(path / f"window_{i + 1:03d}.png", dpi=130)
        plt.close(fig)


def positives(text):
    values = sorted({int(x.strip()) for x in text.split(",")})
    if not values or values[0] < 1:
        raise argparse.ArgumentTypeError("Provide positive comma-separated integers")
    return values


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("input", type=Path)
    p.add_argument("--reader", type=Path, help="Path to the compiled AngleSpacingTool")
    p.add_argument("--decoded-input", type=Path, help=argparse.SUPPRESS)
    p.add_argument("--progress", action="store_true", help=argparse.SUPPRESS)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--windows-ms", type=positives, default=[100, 200, 300])
    p.add_argument("--whole-windows", action="store_true", help="Use complete recording frames for the requested durations")
    p.add_argument("--frames", type=positives, help="Use whole input frames, e.g. 1,2,3; no point interpolation")
    p.add_argument("--topic")
    p.add_argument("--starts", type=int, default=1)
    p.add_argument("--stride-ms", type=int, default=300)
    p.add_argument("--stride-frames", type=int, default=3)
    p.add_argument("--frame-read-ms", type=int, default=3000, help="Maximum input span when using --frames")
    p.add_argument("--pcap-frame-ms", type=int, default=100)
    p.add_argument("--az-center", type=float, default=0.)
    p.add_argument("--az-span", type=float, default=360.)
    p.add_argument("--el-min", type=float)
    p.add_argument("--el-max", type=float)
    p.add_argument("--min-range", type=float, default=.1)
    p.add_argument("--max-range", type=float, default=500.)
    p.add_argument("--grid-deg", type=float, default=.1)
    p.add_argument("--coverage-deg", type=float, default=.75)
    a = p.parse_args()
    if not (1 <= a.starts <= 100 and min(a.stride_ms, a.stride_frames, a.frame_read_ms, a.pcap_frame_ms) > 0
            and 0 < a.az_span <= 360 and math.isfinite(a.az_center) and 0 <= a.min_range < a.max_range
            and math.isfinite(a.max_range) and 0 < a.grid_deg < 180 and 0 < a.coverage_deg < 180):
        p.error("Invalid ranges, FOV, grid or window settings")
    if a.out.exists() and (not a.out.is_dir() or any(a.out.iterdir())):
        p.error("Choose a new or empty output directory")
    if a.input.suffix.lower() == ".csv" and (a.frames is not None or a.whole_windows):
        p.error("CSV has no frame boundaries; use --windows-ms")
    if a.input.suffix.lower() in (".lvx", ".lvx2") and a.frames is None and not a.whole_windows:
        p.error("LVX/LVX2 needs --frames (e.g. --frames 1,2,3); use recording frame period to interpret ms")
    if a.frames and a.whole_windows:
        p.error("--frames and --whole-windows are mutually exclusive")
    with tempfile.TemporaryDirectory() as tmp:
        data = a.decoded_input or a.input
        if data.suffix.lower() not in (".lva", ".csv"):
            if a.reader is None:
                p.error("--reader is required for a native recording")
            data = Path(tmp) / "input.lva"
            span = a.frame_read_ms if a.frames else (a.starts - 1) * a.stride_ms + max(a.windows_ms)
            cmd = [str(a.reader.resolve()), str(a.input.resolve()), str(data), "--limit-ms", str(span),
                   "--pcap-frame-ms", str(a.pcap_frame_ms)]
            if a.topic:
                cmd += ["--topic", a.topic]
            env = dict(os.environ)
            if os.name == "nt":
                npcap = Path(env.get("SystemRoot", r"C:\Windows")) / "System32" / "Npcap"
                if npcap.is_dir():
                    env["PATH"] = str(npcap) + os.pathsep + env.get("PATH", "")
            subprocess.run(cmd, check=True, env=env)
        frames = read_csv(data) if data.suffix.lower() == ".csv" else read_frames(data)
    if a.progress:
        print("ANALYSIS_STAGE compute", flush=True)
    # The default elevation bounds use the recording; supply both for strict A/B comparison.
    inferred = a.el_min is None or a.el_max is None
    if inferred:
        elevations = angles(np.concatenate([f[3]["xyz"] for f in frames]), a.az_center,
                            a.min_range, a.max_range)
        if not len(elevations):
            raise ValueError("Input has no valid returns after range filtering")
        low = max(-90., math.floor(elevations[:, 1].min() / a.grid_deg) * a.grid_deg)
        high = min(90., math.ceil(elevations[:, 1].max() / a.grid_deg) * a.grid_deg)
    elo = low if a.el_min is None else a.el_min
    ehi = high if a.el_max is None else a.el_max
    if not (-90 <= elo < ehi <= 90):
        p.error("Invalid elevation FOV; provide --el-min and --el-max for flat data")
    fov = [-a.az_span / 2, a.az_span / 2, elo, ehi]
    sample, shape = grid(fov, a.grid_deg)
    if a.whole_windows:
        windows = whole_time_windows(frames, a.windows_ms, a.starts, a.stride_ms)
    else:
        old_windows = (frame_windows(frames, a.frames, a.starts, a.stride_frames) if a.frames else
                       exact_windows(frames, a.windows_ms, a.starts, a.stride_ms))
        windows = ((window, None) for window in old_windows)

    def analyze(item):
        window, requested_ms = item
        start, duration, count, timing, xyz, gap = window
        row = {"start_index": start, "duration_ms": duration, "frames": count, "timing": timing,
               "max_point_time_gap_ms": gap}
        if requested_ms is not None:
            row["requested_ms"] = requested_ms
        display = None
        if xyz is not None:
            pts = angles(xyz, a.az_center, a.min_range, a.max_range)
            measures, local, nearest = measure(pts, fov, sample, shape, a.coverage_deg, a.az_span == 360.)
            row.update(measures)
            if start == 0:
                display = (local, nearest)
        return row, display

    rows, displays = [], []
    # Keep independent windows in flight without retaining large pending point clouds.
    count = a.starts * len(a.frames if a.frames else a.windows_ms)
    jobs = min(2, count, max(1, (os.cpu_count() or 1) // 4)) if len(sample) >= 250_000 else 1

    def collect(results):
        for row, display in results:
            if display is not None:
                displays.append((len(rows), *display))
            rows.append(row)

    if jobs == 1:
        collect(map(analyze, windows))
    else:
        with ThreadPoolExecutor(max_workers=jobs) as pool:
            while batch := list(islice(windows, jobs)):
                collect(pool.map(analyze, batch))
    options = {key: str(v) if isinstance(v, Path) else v for key, v in vars(a).items() if key not in ("reader", "decoded_input", "progress")}
    if not a.whole_windows:
        options.pop("whole_windows")
    if a.progress:
        print("ANALYSIS_STAGE report", flush=True)
    report(a.out, rows, displays, fov, a.az_center,
           "observed_or_partial" if inferred else "user_rectangular_mask", options)
    print(f'{sum("triangles" in r for r in rows)}/{len(rows)} windows written to {a.out}')
    if not any(row.get("triangles", 0) for row in rows):
        raise ValueError("No window could estimate angular gaps; see report_zh.md")


if __name__ == "__main__":
    if "--progress" in sys.argv and hasattr(sys.stderr, "reconfigure"):
        sys.stderr.reconfigure(encoding="utf-8", errors="backslashreplace")
    try:
        main()
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        sys.exit(f"Angle spacing: {exc}")

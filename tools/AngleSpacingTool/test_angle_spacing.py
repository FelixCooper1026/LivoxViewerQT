"""Regression tests; optional native db3/pcap integration via ANGLE_SPACING_READER."""
import base64
from contextlib import closing
import csv
import os
from pathlib import Path
import sqlite3
import struct
import subprocess
import sys
import tempfile
import unittest

import numpy as np

import angle_spacing as tool


class WholeTimeWindowTests(unittest.TestCase):
    def test_lvx_nominal_period_is_not_pcap_period(self):
        points = np.zeros(1, dtype=tool.POINT)
        frames = [(i * 50_000_000, (i + 1) * 50_000_000, 2, points) for i in range(5)]
        results = list(tool.whole_time_windows(frames, [100, 200, 300], 1, 300))
        self.assertEqual([(r[1], ms, len(r[4])) for r, ms in results[:2]],
                         [(100, 100, 2), (200, 200, 4)])
        self.assertEqual(results[2][0][3], "insufficient_data")
        with self.assertRaisesRegex(ValueError, "50 ms"):
            list(tool.whole_time_windows(frames, [125], 1, 300))
        other_period = [(i * 100_000_000, (i + 1) * 100_000_000, 2, points) for i in range(3)]
        [(row, _)] = list(tool.whole_time_windows(other_period, [100], 1, 300))
        self.assertEqual(len(row[4]), 1)

    def test_irregular_frames_keep_requested_and_actual_time(self):
        points = np.zeros(1, dtype=tool.POINT)
        frames = [(0, 45_000_000, 0, points), (45_000_000, 119_000_000, 0, points),
                  (119_000_000, 215_000_000, 0, points)]
        [(row, ms)] = list(tool.whole_time_windows(frames, [100], 1, 300))
        self.assertEqual((ms, row[1], len(row[4])), (100, 119, 2))
        self.assertEqual(row[3], "whole_frames_estimated_span")


def lattice(az, el):
    return np.column_stack([x.ravel() for x in np.meshgrid(az, el)])


def xyz(angles):
    az, el = np.deg2rad(angles).T
    return 5 * np.column_stack((np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)))


def bag(path):
    """Write a small ROS 2 CustomMsg fixture with independent timestamps."""
    def message(stamp, pts):
        payload = bytearray()
        def append(fmt, alignment, *values):
            payload.extend(b"\0" * (-len(payload) % alignment))
            payload.extend(struct.pack("<" + fmt, *values))
        append("iII", 4, stamp // 10**9, stamp % 10**9, 6)
        payload.extend(b"livox\0")
        append("QIBBBB", 8, stamp, len(pts), 1, 0, 0, 0)
        append("I", 4, len(pts))
        for i, (x, y, z) in enumerate(pts):
            append("IfffBBB", 4, i * 100_000_000 // len(pts), x, y, z, 50, 0, 1)
        return b"\0\1\0\0" + payload
    with closing(sqlite3.connect(path)) as db, db:
        db.executescript("""
            CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT);
            CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB);
            INSERT INTO topics VALUES(1, '/livox/lidar', 'livox_ros_driver2/msg/CustomMsg', 'cdr');
        """)
        for i in range(5):
            pts = xyz(lattice(np.arange(-6, 7, 2) + (i % 2), np.arange(-6, 7, 3)))
            stamp = 10**16 + i * 100_000_000
            db.execute("INSERT INTO messages VALUES (?,1,?,?)", (i + 1, stamp, message(stamp, pts)))


def pcap(path, timed=True):
    """Synthetic Ethernet/IPv4/UDP fixture, with Livox Cartesian high data."""
    with path.open("wb") as f:
        f.write(struct.pack("<IHHIIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1))
        for k in range(50):
            pts = xyz(lattice(np.arange(-6, 7, 2) + k % 2, np.arange(-6, 7, 3)))
            h = bytearray(36)
            struct.pack_into("<HH", h, 3, 49_000 if timed else 0, len(pts))
            h[10] = 1
            struct.pack_into("<Q", h, 28, 10**16 + k * 10_000_000)
            raw = b"".join(struct.pack("<iiiBB", *np.rint(p * 1000).astype(int), 50, 0) for p in pts)
            udp = struct.pack(">HHHH", 56300, 56301, 8 + len(h) + len(raw), 0) + h + raw
            ip = struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(udp), k, 0, 64, 17, 0,
                             b"\xc0\xa8\x01\x32", b"\xc0\xa8\x01\x64")
            packet = bytes(12) + b"\x08\x00" + ip + udp
            f.write(struct.pack("<IIII", 1, k * 10_000, len(packet), len(packet)) + packet)


def pcapng_from_pcap(source, output):
    def block(kind, payload):
        payload += bytes(-len(payload) % 4)
        size = len(payload) + 12
        return struct.pack("<II", kind, size) + payload + struct.pack("<I", size)

    old = source.read_bytes()
    with output.open("wb") as file:
        file.write(block(0x0A0D0D0A, struct.pack("<IHHq", 0x1A2B3C4D, 1, 0, -1)))
        file.write(block(1, struct.pack("<HHI", 1, 0, 65535)))
        offset = 24
        while offset < len(old):
            sec, micros, size, original = struct.unpack_from("<IIII", old, offset)
            offset += 16
            timestamp = sec * 1_000_000 + micros
            file.write(block(6, struct.pack("<IIIII", 0, timestamp >> 32, timestamp & 0xffffffff,
                                            size, original) + old[offset:offset + size]))
            offset += size


def lvx2(path):
    """50 ms recorded frames with nontrivial playback extrinsic."""
    with path.open("wb") as f:
        f.write(struct.pack("<16sBBBBI", b"livox_tech", 2, 0, 0, 0, 0xAC0EA767))
        f.write(struct.pack("<IB", 50, 1))
        f.write(struct.pack("<16s16sIBBB6f", b"TEST", b"", 1, 247, 9, 1, 0, 0, 49, 100, 200, 30))
        for i in range(7):
            pts = xyz(lattice(np.arange(-6, 7, 2), np.arange(-6, 7, 3)))
            raw = b"".join(struct.pack("<iiiBB", *np.rint(p * 1000).astype(int), 50, 0) for p in pts)
            packet = struct.pack("<BIBBQHBIB4s", 0, 1, 8, 0, 10**16 + i * 50_000_000,
                                 i, 1, len(raw), i, b"") + raw
            pos = f.tell()
            f.write(struct.pack("<QQQ", pos, pos + 24 + len(packet), i) + packet)


class AngleSpacingTests(unittest.TestCase):
    def test_regular_grid(self):
        fov = [-8, 8, -9, 9]
        sample, shape = tool.grid(fov, .25)
        r, _, _ = tool.measure(lattice(np.arange(-8, 9, 2), np.arange(-9, 10, 3)),
                               fov, sample, shape, 2, False)
        self.assertEqual(r["triangle_horizontal_p95_deg"], 2)
        self.assertEqual(r["triangle_vertical_p95_deg"], 3)
        self.assertEqual(r["area_horizontal_mean_deg"], 2)
        self.assertEqual(r["estimate_fraction"], 1)

    def test_periodic_seam(self):
        fov = [-180, 180, -3, 3]
        sample, shape = tool.grid(fov, .25)
        r, heat, _ = tool.measure(lattice(np.arange(-179, 180, 2), [-3, 0, 3]),
                                  fov, sample, shape, 2, True)
        self.assertEqual(r["triangle_horizontal_max_deg"], 2)
        self.assertTrue(np.isfinite(heat[:, [0, -1], :]).all())

    def test_hole_and_degenerate(self):
        fov = [-8, 8, -8, 8]
        sample, shape = tool.grid(fov, .25)
        p = lattice(np.arange(-8, 9), np.arange(-8, 9))
        hole = p[(abs(p[:, 0]) > 2) | (abs(p[:, 1]) > 2)]
        r, _, _ = tool.measure(hole, fov, sample, shape, 1, False)
        self.assertGreater(r["internal_hole_fraction"], .02)
        self.assertEqual(r["outside_mesh_fraction"], 0)
        r, _, _ = tool.measure(p[p[:, 1] == 0], fov, sample, shape, 1, False)
        self.assertEqual(r["triangles"], 0)

    def test_trend_time_tick_labels_do_not_overlap(self):
        from unittest.mock import patch
        import matplotlib
        matplotlib.use("Agg")
        from matplotlib import pyplot as plt
        import technical_report_zh as report

        for times in ([100, 200, 300], [100, 200, 300, 400, 500, 1000, 3000]):
            def check(fig, alt, pyplot, output):
                try:
                    fig.set_dpi(159)
                    fig.canvas.draw()
                    renderer = fig.canvas.get_renderer()
                    ticks = []
                    for ax in fig.axes:
                        boxes = [label.get_window_extent(renderer) for label in ax.get_xticklabels()]
                        self.assertTrue(all(a.x1 < b.x0 for a, b in zip(boxes, boxes[1:])))
                        for line in ax.lines:
                            self.assertEqual(list(line.get_xdata()), times)
                        ticks.append(list(ax.get_xticks()))
                    self.assertEqual(ticks[0], ticks[1])
                    self.assertEqual((ticks[0][0], ticks[0][-1]), (times[0], times[-1]))
                    if len(times) == 3:
                        self.assertEqual(ticks[0], times)
                    else:
                        self.assertLess(len(ticks[0]), len(times))
                finally:
                    plt.close(fig)

            groups = [{"median_actual_ms": ms, "area_horizontal_p50_deg_median": .5,
                       "area_horizontal_p95_deg_median": 1.4, "area_vertical_p50_deg_median": 2.,
                       "area_vertical_p95_deg_median": 6.} for ms in times]
            with patch.object(report, "img", side_effect=check):
                report.trend_plot(groups, plt)

    def test_windows_half_open_and_missing(self):
        p = np.zeros(5, dtype=tool.POINT)
        p["ns"] = 1_000_000_000_000_000_000 + np.array([0, 99, 100, 199, 200]) * 1_000_000
        f = [(int(p["ns"][0]), int(p["ns"][-1]), 1, p)]
        w = list(tool.exact_windows(f, [100, 200, 300], 1, 100))
        self.assertEqual([len(x[4]) if x[4] is not None else None for x in w], [2, 4, None])
        with self.assertRaises(ValueError):
            list(tool.exact_windows([(f[0][0], f[0][1], 0, p)], [100], 1, 100))

    @unittest.skipUnless(os.environ.get("ANGLE_SPACING_READER"), "native reader not supplied")
    def test_native_db3_to_report(self):
        with tempfile.TemporaryDirectory() as d:
            source, report = Path(d) / "fixture.db3", Path(d) / "report"
            bag(source)
            subprocess.run([sys.executable, str(Path(tool.__file__)), str(source),
                            "--reader", os.environ["ANGLE_SPACING_READER"], "--out", str(report),
                            "--topic", "/livox/lidar", "--az-span", "16", "--el-min", "-8",
                            "--el-max", "8"], check=True, timeout=45)
            self.assertEqual(sorted(p.name for p in report.glob("*.csv")), ["aggregate.csv"])
            self.assertTrue((report / "window_003.png").is_file())
            process = (report / "report_zh.md").read_text(encoding="utf-8")
            self.assertIn("\u89d2\u5ea6\u5206\u8fa8\u7387\u6570\u636e\u5206\u6790\u62a5\u544a", process)
            for part in range(1, 7):
                self.assertIn(f"\n## {part}. ", process)
            self.assertNotIn("Horizontal", process)
            definitions = process.split("\n## 5. ", 1)[1].split("\n## 6. ", 1)[0]
            self.assertEqual(definitions.strip().splitlines(), [
                "核心指标定义与名词解释",
                "",
                "- 角采样间隔（Angular Sampling Gap）：相邻激光回波点在方位角/俯仰角坐标系中的几何间距，用于评估空间采样密度（非光学分辨能力）。",
                "- triangle_* 指标：基于等权重 Delaunay 三角形计算的轴向宽度统计值。在点云高密度聚集区，三角形数量占比更高，易使整体统计值偏小。",
                "- area_* 指标：基于方位角/俯仰角坐标下等面积背景网格统计的角间隔值，通过面积等权映射消除局部点云疏密不均带来的统计偏差。",
                "- 有效覆盖率：观测视场内距离最近回波点不超过有效覆盖阈值的网格面积占比。",
                "- 内部空洞占比：位于三角剖分凸包内部、但距离最近回波点超过有效覆盖阈值的未覆盖区域面积占比。",
                "- 最近回波 P95：视场内 95% 的网格单元距离其最近激光回波点的角距离上限，用于量化扫描空洞的收敛程度。",
            ])
            formal = (report / "analysis_report_zh.html").read_text(encoding="utf-8")
            self.assertEqual(formal.count("data:image/png;base64,"), 4)
            trend = formal.rsplit("data:image/png;base64,", 1)[1].split('"', 1)[0]
            self.assertEqual(base64.b64decode(trend), (report / "spacing_vs_time.png").read_bytes())
            self.assertNotIn("同一方向的各张热图使用相同色标", formal)
            self.assertNotIn("首个分析起点", formal)
            self.assertIn("<figcaption>图 1　100 ms 水平与垂直角度间隔</figcaption>", formal)
            self.assertIn("figcaption { font-size: 13px; margin-top: 5px; text-align: center; }", formal)
            self.assertNotIn("角间隔", formal)
            for label in ("水平P50", "垂直P50"):
                self.assertIn(f"<th>{label}</th>", formal)
            title = "Livox激光雷达角度分辨率分析"
            for tag in ("title", "h1"):
                self.assertIn(f"<{tag}>{title}</{tag}>", formal)
            for removed in ("技术分析报告 · LiDAR", "不同累积时间下的水平与垂直角度间隔", "摘要"):
                self.assertNotIn(removed, formal)
            section_order = ("1. 分析方法", "2. 不同积分时间下的角度间隔",
                             'data-duration-ms="100"', 'data-duration-ms="200"',
                             'data-duration-ms="300"', "3. 角度间隔随累积时间的变化",
                             "扫描角度间隔统计（°）", 'alt="水平、垂直角度间隔随累积时间的变化"',
                             "4. 结论", 'id="resolution-conclusion"')
            indices = [formal.index(part) for part in section_order]
            self.assertEqual(indices, sorted(indices))
            for duration in (100, 200, 300):
                self.assertIn(f'data-duration-ms="{duration}"', formal)
            with (report / "aggregate.csv").open(newline="", encoding="utf-8") as f:
                data = list(csv.DictReader(f))
            for row in data:
                for name in ("area_h_gap_p50_median", "area_v_gap_p50_median",
                             "area_h_gap_p95_median", "area_v_gap_p95_median",
                             "valid_coverage_ratio_median", "max_point_time_gap_ms_median"):
                    self.assertNotEqual(row[name], "")
            self.assertEqual(len(data), 3)
            self.assertAlmostEqual(float(data[0]["triangle_horizontal_p95_deg_median"]), 2, places=5)
            self.assertAlmostEqual(float(data[0]["triangle_vertical_p95_deg_median"]), 3, places=5)
            self.assertIn("(aggregate.csv)", process)
            self.assertNotIn("(summary.csv)", process)
            self.assertAlmostEqual(float(data[0]["area_h_gap_p50_median"]), 2, places=5)
            self.assertEqual(data[0]["sampled_fraction_median"], data[0]["valid_coverage_ratio_median"])
            conclusion = formal.split('<section id="resolution-conclusion">', 1)[1]
            self.assertEqual(conclusion.count('class="integration-result"'), 3)
            self.assertEqual(conclusion.count(chr(0x6709)+chr(0x6548)+chr(0x8986)+chr(0x76d6)+chr(0x7387)), 3)
            self.assertNotIn("valid_coverage_ratio_median", conclusion)
            self.assertIn("100 ms", conclusion)


    @unittest.skipUnless(os.environ.get("ANGLE_SPACING_READER"), "native reader not supplied")
    def test_native_pcapng_matches_pcap(self):
        with tempfile.TemporaryDirectory() as d:
            p, ng = Path(d) / "legacy.pcap", Path(d) / "capture.pcapng"
            pcap(p)
            pcapng_from_pcap(p, ng)
            outputs = []
            for source in (p, ng):
                raw = source.with_suffix(source.suffix + ".lva")
                subprocess.run([os.environ["ANGLE_SPACING_READER"], str(source), str(raw),
                                "--limit-ms", "300"], check=True, timeout=20)
                outputs.append(raw.read_bytes())
            self.assertEqual(*outputs)

    @unittest.skipUnless(os.environ.get("ANGLE_SPACING_READER"), "native reader not supplied")
    def test_native_pcap_and_missing_timing(self):
        with tempfile.TemporaryDirectory() as d:
            for timed in (True, False):
                source, raw = Path(d) / f"{timed}.pcap", Path(d) / f"{timed}.lva"
                pcap(source, timed)
                subprocess.run([os.environ["ANGLE_SPACING_READER"], str(source), str(raw),
                                "--limit-ms", "300"], check=True, timeout=20)
                frames = tool.read_frames(raw)
                if timed:
                    w = list(tool.exact_windows(frames, [100, 200, 300], 1, 300))
                    self.assertEqual([len(x[4]) for x in w], [350, 700, 1050])
                else:
                    with self.assertRaises(ValueError):
                        list(tool.exact_windows(frames, [100], 1, 100))
                    f = list(tool.frame_windows(frames, [1, 2], 1, 3))
                    self.assertEqual([len(x[4]) for x in f], [350, 700])


    @unittest.skipUnless(os.environ.get("ANGLE_SPACING_READER"), "native reader not supplied")
    def test_native_lvx2_file_frames_and_native_coordinates(self):
        with tempfile.TemporaryDirectory() as d:
            source, raw = Path(d) / "fixture.lvx2", Path(d) / "fixture.lva"
            lvx2(source)
            subprocess.run([os.environ["ANGLE_SPACING_READER"], str(source), str(raw)],
                           check=True, timeout=20)
            f = tool.read_frames(raw)
            rows = list(tool.frame_windows(f, [2, 4, 6], 1, 1))
            self.assertEqual([x[1] for x in rows], [100., 200., 300.])
            self.assertEqual([len(x[4]) for x in rows], [70, 140, 210])
            self.assertAlmostEqual(float(rows[0][4][0, 0]), float(xyz([[-6, -6]])[0, 0]), places=3)
            self.assertEqual(rows[0][3], "nominal_file_frames")


if __name__ == "__main__":
    unittest.main()

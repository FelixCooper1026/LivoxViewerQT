"""Chinese Markdown record of the analysis process."""

from pathlib import Path


def value(x, suffix=""):
    return "—" if x is None else f"{x:.3f}{suffix}"


def percent(x):
    return "—" if x is None else f"{100 * x:.1f}%"


def window_label(group):
    n = group["requested_frames"]
    duration = group["median_actual_ms"]
    if n:
        return f"{n} 帧（{duration:g} ms）" if duration is not None else f"{n} 帧"
    requested = group["requested_ms"]
    if duration is not None and abs(duration - requested) > 0.001:
        return f"{requested:g} ms（实际 {duration:g} ms）"
    return f"{requested:g} ms"


def conclusion_rows(groups):
    for group in groups:
        duration = window_label(group)
        if group["requested_ms"] is not None and group["requested_ms"] >= 1000 and (
                group["median_actual_ms"] is None or group["median_actual_ms"] == group["requested_ms"]):
            duration = f"{group['requested_ms'] / 1000:g} 秒"
        def pair(h, v):
            hval, vval = group.get(h), group.get(v)
            return f"水平 {value(hval, '°')} / 垂直 {value(vval, '°')}"
        h50, v50 = "area_h_gap_p50_median", "area_v_gap_p50_median"
        h95, v95 = "area_h_gap_p95_median", "area_v_gap_p95_median"
        cov = "valid_coverage_ratio_median"
        yield duration, "典型值（中位数）", pair(h50, v50), (h50, v50), "可估算视场位置的典型采样间隔。"
        yield duration, "较大间隔（95% 分位）", pair(h95, v95), (h95, v95), "约 95% 的可估算视场位置，间隔不大于对应数值。"
        yield duration, "有效覆盖率", percent(group.get(cov)), (cov,), "与最近有效回波的角距离不超过设定阈值的网格面积比例。"



def chinese_report(out, rows, groups, displays, fov, center, mask_source, options):
    """Write a reproducible analysis report; use measured values, never example values."""
    def fmt(x, style="angle"):
        if x is None:
            return "—"
        return {
            "angle": f"{x:.2f}°", "ratio": f"{100*x:.2f}%", "count": f"{x:,.0f}",
            "ms": f"{x:.5f}".rstrip("0").rstrip(".") + " ms",
        }[style]

    def table(headers, records):
        return [
            "| " + " | ".join(headers) + " |",
            "|" + "|".join("---" for _ in headers) + "|",
            *("| " + " | ".join(record) + " |" for record in records),
        ]

    def vals(key):
        return [r[key] for r in rows if r.get(key) is not None]

    def span(key, style):
        found = vals(key)
        if not found:
            return "—"
        lo, hi = min(found), max(found)
        return fmt(lo, style) if lo == hi else f"{fmt(lo, style)} ~ {fmt(hi, style)}"

    def label(row):
        n, t = row["frames"], row["duration_ms"]
        if "requested_ms" in row and abs(t - row["requested_ms"]) > 0.001:
            return f"{row['requested_ms']:g} ms（实际 {t:g} ms）"
        return (f"{n} 帧（{t:g} ms）" if t is not None else f"{n} 帧") if n else f"{t:g} ms"

    def fmt_path(value):
        return chr(96) + str(value).replace(chr(96), "").replace("\n", " ").replace("\r", " ") + chr(96)

    ordered = sorted(rows, key=lambda r: (r["frames"], r["duration_ms"] or 0, r["start_index"]))
    ready = [r for r in ordered if r.get("valid_returns") is not None]
    timed = sorted({r["timing"] for r in rows if r["timing"] != "insufficient_data"})
    windows = (", ".join(map(str, options["frames"])) + " 帧" if options["frames"] else
               ", ".join(map(str, options["windows_ms"])) + " ms")
    sampling = (f"步长 {options['stride_frames']} 帧" if options["frames"] else f"步长 {options['stride_ms']} ms")
    lines = [
        "# Livox 激光雷达角度分辨率数据分析报告",
        "", "## 1. 输入配置与运行参数", "",
        f"- 输入文件路径：{fmt_path(options['input'])}",
        f"- 输出目录路径：{fmt_path(options['out'])}",
        f"- 时间解析模式：{', '.join(timed) or '—'}",
        f"- 分析时间窗口：{windows}",
        f"- 多起点采样配置：起点数 {options['starts']}，{sampling}",
        "- 空间视场边界：",
        f"  - 方位角范围（Azimuth）：{fov[0]+center:.1f}° ~ {fov[1]+center:.1f}°"
        f"（中心 {center:.1f}°，跨度 {fov[1]-fov[0]:.1f}°）",
        f"  - 俯仰角范围（Elevation）：{fov[2]:g}° ~ {fov[3]:g}°（边界来源：{mask_source}）",
        "- 空间过滤与网格参数：",
        f"  - 有效测距范围：{options['min_range']:g} m ~ {options['max_range']:g} m",
        f"  - 评估网格步长：{options['grid_deg']:g}°",
        f"  - 有效覆盖阈值：{options['coverage_deg']:g}°",
        "", "## 2. 数据完整性与健康度校验", "",
    ]
    gaps = vals("max_point_time_gap_ms")
    gap_note = ("整帧计时或无足够数据，不能检查逐点连续性。" if not gaps else
                "实测最大空档小于 1 ms；该指标用于检查时间连续性。" if max(gaps) < 1 else
                "检测到毫秒级时间空档，建议结合包序号与采集日志检查。")
    in_fov = [r["returns_in_fov"] / r["valid_returns"] for r in ready if r.get("valid_returns")]
    last = ready[-1] if ready else {}
    duplicate = (1 - last["unique_directions"] / last["returns_in_fov"]
                 if last.get("returns_in_fov") else None)
    slivers = vals("numerical_slivers_removed")
    health = [
        ("最大点时间间隔", span("max_point_time_gap_ms", "ms"), gap_note),
        ("有效回波点数", span("valid_returns", "count"), "通过坐标和测距范围筛选的点数，可对比不同积分时间的点数变化。"),
        ("视场内点数", span("returns_in_fov", "count"),
         f"各有回波窗口至少 {fmt(min(in_fov), 'ratio')} 的有效点落入设定视场边界。" if in_fov else "无有效点可计算。"),
        ("唯一方向点数", span("unique_directions", "count"),
         f"最长可用窗口（{label(last)}）的方向重合率为 {fmt(duplicate, 'ratio')}。" if duplicate is not None else "无视场内点可计算。"),
        ("数值狭长三角形剔除数", span("numerical_slivers_removed", "count"),
         ("未触发数值狭长三角形剔除。" if any(r.get("triangles") for r in ready) else
          "没有可用三角网供校验。") if not slivers or not max(slivers) else
         "已按数值退化判据剔除极扁三角形；未用该步骤过滤真实大间隔。"),
    ]
    lines += table(("校验指标", "实测结果（各窗口范围）", "判定规则与状态说明"), health)
    missing = len(rows) - len(ready)
    if missing:
        lines += ["", f"数据不足的窗口：{missing} 个；表中以「—」标记未计算值。"]
    seam = ("水平视场为 360° 时，在 ±180° 接缝处按周期拼接。" if fov[1]-fov[0] == 360 else
            "当前水平视场不足 360°，不拼接两侧边界。")
    timing = "按原始帧数累积点云" if (options["frames"] or options.get("whole_windows")) else "按逐点时间戳截取积分窗口"
    lines += [
        "", "## 3. 核心算法与计算流水线说明", "",
        "本工具采用「实际回波方向三角剖分 + 方位角/俯仰角规则网格统计」两阶段方法：",
        f"1. **点云截取与角度映射**：{timing}，将有效测距点云从笛卡尔坐标 (x, y, z)"
        f"转换为方位角与俯仰角。{seam}",
        "2. **Delaunay 三角剖分**：以回波的角度方向为顶点构建二维三角网，"
        "剔除数值退化的狭长三角形，取每个有效三角形在水平、垂直轴上的跨度作为局部间隔。",
        f"3. **规则网格映射与覆盖过滤**：按 {options['grid_deg']:g}° 目标步长划分背景网格。"
        f"网格中心到最近回波的角距离不超过 {options['coverage_deg']:g}°，且位于有效三角形内，才参与间隔统计。"
        "各有效网格继承所在三角形的水平和垂直间隔，再分别统计均值、中位数和 95% 分位。",
        "", "## 4. 全量 CSV 核心数据统计", "",
        "以下按窗口列出实测数据；同一时长有多个起点时，编号列用于区分。",
        "", "### 4.1 采样覆盖率与空洞分布统计", "",
    ]
    ids = ("积分时间", "起点编号") if options["starts"] > 1 else ("积分时间",)
    def ident(r):
        return (label(r), str(r["start_index"] + 1)) if options["starts"] > 1 else (label(r),)

    metrics = (("valid_returns", "count"), ("triangles", "count"), ("sampled_fraction", "ratio"),
               ("estimate_fraction", "ratio"), ("outside_mesh_fraction", "ratio"),
               ("internal_hole_fraction", "ratio"), ("nearest_p95_deg", "angle"))
    lines += table((*ids, "有效点数", "三角形数", "有效覆盖率", "可估算占比", "凸包外占比",
                    "内部空洞占比", "最近回波 95% 分位"),
                   ((*ident(r), *(fmt(r.get(k), style) for k, style in metrics)) for r in ordered))
    lines += ["", "### 4.2 水平与垂直角采样间隔统计（单位：°）", ""]
    angular = [(f"{axis}_{stat}_deg") for axis in ("horizontal", "vertical")
               for stat in ("mean", "p50", "p95", "max")]
    lines += table((*ids, "统计维度",
                    *(axis + stat for axis in ("水平", "垂直") for stat in ("均值", "中位数（P50）", "P95", "最大值"))),
                   ((*ident(r), f"{mode}_*", *(fmt(r.get(f"{mode}_{key}")) for key in angular))
                    for r in ordered for mode in ("triangle", "area")))
    lines += [
        "", "## 5. 核心指标定义与名词解释", "",
        "- 角采样间隔（Angular Sampling Gap）：相邻激光回波点在方位角/俯仰角坐标系中的几何间距，用于评估空间采样密度（非光学分辨能力）。",
        "- triangle_* 指标：基于等权重 Delaunay 三角形计算的轴向宽度统计值。在点云高密度聚集区，三角形数量占比更高，易使整体统计值偏小。",
        "- area_* 指标：基于方位角/俯仰角坐标下等面积背景网格统计的角间隔值，通过面积等权映射消除局部点云疏密不均带来的统计偏差。",
        "- 有效覆盖率：观测视场内距离最近回波点不超过有效覆盖阈值的网格面积占比。",
        "- 内部空洞占比：位于三角剖分凸包内部、但距离最近回波点超过有效覆盖阈值的未覆盖区域面积占比。",
        "- 最近回波 P95：视场内 95% 的网格单元距离其最近激光回波点的角距离上限，用于量化扫描空洞的收敛程度。",
        "", "## 6. 量化特征分析结论", "",
    ]
    comparable = {}
    for row in ready:
        if row.get("triangles"):
            comparable.setdefault(row["frames"] or row.get("requested_ms", row["duration_ms"]), []).append(row)
    if comparable:
        from statistics import median
        short, long = min(comparable), max(comparable)
        first, last_rows = comparable[short], comparable[long]
        def md(bucket, key):
            v = [r[key] for r in bucket if r.get(key) is not None]
            return median(v) if v else None
        first_name, last_name = label(first[0]), label(last_rows[0])
        start, end = md(first, "sampled_fraction"), md(last_rows, "sampled_fraction")
        delta = f"（{(end-start)*100:+.2f} 个百分点）" if start is not None and end is not None and short != long else ""
        lines += [
            "**1. 覆盖率与空洞变化**",
            f"- {first_name} → {last_name}：有效覆盖率 {fmt(start, 'ratio')} → {fmt(end, 'ratio')}{delta}；"
            f"内部空洞占比 {fmt(md(first, 'internal_hole_fraction'), 'ratio')} → "
            f"{fmt(md(last_rows, 'internal_hole_fraction'), 'ratio')}；"
            f"最近回波 95% 分位 {fmt(md(first, 'nearest_p95_deg'))} → {fmt(md(last_rows, 'nearest_p95_deg'))}。",
            "", "**2. 水平与垂直采样差异**",
        ]
        for key, name in (("horizontal", "水平"), ("vertical", "垂直")):
            p50, p95 = f"area_{key}_p50_deg", f"area_{key}_p95_deg"
            typical = "、".join(f"{label(bucket[0])} 为 {fmt(md(bucket, p50))}"
                               for _, bucket in sorted(comparable.items()))
            lines.append(f"- **{name}**：区域中位数 {typical}；95% 分位从 "
                         f"{fmt(md(first,p95))} 变为 {fmt(md(last_rows,p95))}。")
        lines += [
            "", "**3. 边界极值**",
            f"- 水平最大间隔实测范围：{span('triangle_horizontal_max_deg', 'angle')}。",
        ]
        vmax = vals("triangle_horizontal_max_deg")
        if vmax and max(vmax) >= 90 and fov[1]-fov[0] == 360:
            lines.append("- 大跨度可能来自全向周期三角网跨过缺少回波的区域所形成的长边；"
                         "仅凭最大值无法定位到 ±180° 接缝。评价典型采样水平时优先看区域中位数与 95% 分位。")
    else:
        lines.append("本次未得到可用于比较的角间隔结果。")
    lines += ["", "- [按积分时间汇总 CSV](aggregate.csv) · "
              "[运行参数](settings.json) · [正式图文报告](analysis_report_zh.html)", ""]
    (out / "report_zh.md").write_text("\n".join(lines), encoding="utf-8")

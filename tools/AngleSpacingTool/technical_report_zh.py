"""Self-contained, print-ready Chinese technical report with result figures."""

import base64
from html import escape
from io import BytesIO
from pathlib import Path

import numpy as np

from report_zh import window_label

AXES = (("horizontal", "水平", "#21547d"), ("vertical", "垂直", "#a54d2b"))
STYLE = """
@page { size: A4; margin: 16mm 17mm; }
* { box-sizing: border-box; }
body { margin: 0; color: #1d2935; background: #f1f4f7; font: 15px/1.72 "Microsoft YaHei","Noto Sans CJK SC",sans-serif; }
article { max-width: 900px; margin: 35px auto; background: white; padding: 50px 60px; }
header { border-top: 5px solid #21547d; border-bottom: 1px solid #b7cadb; padding: 20px 0 17px; }
h1 { color: #182e42; font-size: 31px; line-height: 1.3; margin: 10px 0 7px; }
.meta,figcaption,.note { color: #496071; }
.meta { font-size: 12px; margin-top: 9px; overflow-wrap: anywhere; }
h2 { color: #214461; font-size: 20px; margin: 23px 0 8px; break-after: avoid; }
p { margin: 8px 0; }
table { width: 100%; border-collapse: collapse; text-align: right; margin-top: 12px; font-variant-numeric: tabular-nums; font-size: 14px; }
caption { text-align: left; font-weight: 700; padding: 3px 0 6px; }
th,td { padding: 7px 9px; border-bottom: 1px solid #dce5ed; }
th { background: #ecf2f7; }
th:first-child,td:first-child { text-align: left; }
figure { margin: 16px 0; break-inside: avoid; }
img { display: block; width: 100%; height: auto; }
table.conclusion { text-align: left; table-layout: fixed; margin-top: 6px; line-height: 1.5; }
.integration-result { break-inside: avoid; margin: 14px 0 18px; }
.integration-result h3 { font-size: 16px; margin: 0 0 4px; }
.conclusion th,.conclusion td { vertical-align: middle; padding: 6px 10px; }
.conclusion thead th:first-child { width: 26%; }
.conclusion thead th:nth-child(2) { width: 20%; }
.conclusion tbody th { background: #f8fafc; font-weight: 600; }
.conclusion tbody td:nth-child(2) { color: #182e42; font-weight: 600; }
.conclusion tbody td:last-child { color: #496071; }
figcaption { font-size: 13px; margin-top: 5px; text-align: center; }
footer { border-top: 1px solid #dce5ed; margin-top: 22px; padding-top: 8px; font-size: 12px; color: #496071; }
a { color: #21547d; }
@media(max-width:660px) {
  article { margin: 0; padding: 25px 16px; }
  table { font-size: 12px; }
  .conclusion th,.conclusion td { padding: 5px 7px; overflow-wrap: anywhere; }
  .conclusion thead th:first-child { width: 28%; }
  .conclusion thead th:nth-child(2) { width: 24%; }
}
@media print { body,article { margin: 0; padding: 0; background: white; } th { print-color-adjust: exact; } }
"""


def img(fig, alt, plt, output=None):
    buf = BytesIO()
    fig.savefig(buf, format="png", dpi=159, facecolor="white")
    plt.close(fig)
    png = buf.getvalue()
    if output is not None:
        output.write_bytes(png)
    data = base64.b64encode(png).decode("ascii")
    return f'<img alt="{escape(alt, quote=True)}" src="data:image/png;base64,{data}">'


def set_time_ticks(fig, axes, times):
    values = np.unique(times[np.isfinite(times)])
    if not len(values):
        return
    # Keep true time spacing and every data marker; thin labels only.
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    font = axes[0].xaxis.get_majorticklabels()[0].get_fontproperties()
    labels = [f"{value:g}" for value in values]
    half_widths = [renderer.get_text_width_height_descent(label, font, False)[0] / 2
                   for label in labels]
    axis = min(axes, key=lambda ax: ax.bbox.width)
    centers = axis.transData.transform(np.column_stack((values, np.zeros(len(values)))))[:, 0]
    pad = renderer.points_to_pixels(10)
    keep = [0]
    for i in range(1, len(values) - 1):
        prev = keep[-1]
        if (centers[i] - centers[prev] >= half_widths[prev] + half_widths[i] + pad
                and centers[-1] - centers[i] >= half_widths[-1] + half_widths[i] + pad):
            keep.append(i)
    if len(values) > 1:
        keep.append(len(values) - 1)
    for ax in axes:
        ax.set_xticks(values[keep], labels=[labels[i] for i in keep])


def trend_plot(groups, plt, output=None):
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.35), layout="constrained")
    x = np.array([g["median_actual_ms"] for g in groups], dtype=float)
    # Frame-count windows can have nonuniform exact spans. Plot their reported times.
    for ax, (key, _, color) in zip(axes, AXES):
        for stat, marker, ls, label in (("p50", "o", "-", "P50"), ("p95", "s", "--", "P95")):
            y = [g.get(f"area_{key}_{stat}_deg_median", np.nan) for g in groups]
            ax.plot(x, y, color=color, marker=marker, ls=ls, label=label, linewidth=2)
        ax.set(xlabel="Accumulation time (ms)", ylabel="Angular spacing (deg)", title=key.capitalize())
        ax.set_ylim(bottom=0)
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", alpha=.23)
        ax.legend(frameon=False, fontsize=9)
    set_time_ticks(fig, axes, x)
    return img(fig, "水平、垂直角度间隔随累积时间的变化", plt, output)


def field_plots(rows, displays, extent, plt):
    views = [v for v in displays if rows[v[0]].get("triangles", 0)]
    views.sort(key=lambda v: rows[v[0]]["duration_ms"])
    scales = []
    for axis in range(2):
        finite = [maps[:, :, axis][np.isfinite(maps[:, :, axis])] for _, maps, _ in views]
        values = np.concatenate(finite) if finite else np.array([])
        scales.append(max(.01, float(np.percentile(values, 98))) if values.size else 1.)
    for i, maps, _ in views:
        fig, panels = plt.subplots(1, 2, figsize=(10, 2.75))
        fig.subplots_adjust(left=.08, right=.95, bottom=.21, top=.88, wspace=.42)
        for j, ((axis, _, _), ax) in enumerate(zip(AXES, panels)):
            cmap = plt.get_cmap("viridis").copy()
            cmap.set_bad("#ededed")
            image = ax.imshow(np.ma.masked_invalid(maps[:, :, j]), extent=extent, origin="lower",
                              aspect="auto", cmap=cmap, interpolation="nearest", vmin=0, vmax=scales[j])
            ax.set(title=axis.capitalize(), xlabel="Azimuth (deg)", ylabel="Elevation (deg)")
            fig.colorbar(image, ax=ax, label="Angular spacing (deg)", extend="max")
        duration = rows[i]["duration_ms"]
        label = f"{duration / 1000:g} 秒（{duration:g} ms）" if duration >= 1000 else f"{duration:g} ms"
        yield i, label, img(fig, f"{label} 水平与垂直角度间隔热图", plt)


def conclusion_html(groups):
    parts = ['<section id="resolution-conclusion"><h2>角度分辨率（角度间隔）</h2>']
    for group in groups:
        label = window_label(group)
        if group["requested_ms"] is not None and group["requested_ms"] >= 1000 and (
                group["median_actual_ms"] is None or group["median_actual_ms"] == group["requested_ms"]):
            label = f"{group['requested_ms'] / 1000:g} 秒"
        def display(key):
            value = group.get(key)
            return "—" if value is None or value == "" else f"{float(value):.3f}°"
        def directions(q):
            return f"水平 {display(f'area_h_gap_{q}_median')}<br>垂直 {display(f'area_v_gap_{q}_median')}"
        coverage = group.get("valid_coverage_ratio_median")
        measured = "—" if coverage is None or coverage == "" else f"{100 * float(coverage):.1f}%"
        lower = int(100 * float(coverage)) if measured != "—" else None
        note = (f"{label} 有效视场覆盖率 ≥ {lower}%" if lower is not None else "无可用测量值")
        parts.append(f"""<section class="integration-result">
<h3>积分时间 {escape(label)}</h3>
<table class="conclusion"><thead><tr><th>统计类型</th><th>数值</th><th>备注</th></tr></thead><tbody>
<tr><th scope="row">典型值</th><td>{directions('p50')}</td><td><strong>有效视场内的典型采样水平</strong>（积分时间 {escape(label)}）。</td></tr>
<tr><th scope="row">边缘/最差保证值</th><td>{directions('p95')}</td><td>约 95% 的可估算视场区域内，角度间隔不超过此值。</td></tr>
<tr><th scope="row">有效覆盖率</th><td>{measured}</td><td>{escape(note)}</td></tr>
</tbody></table></section>""")
    parts.append("</section>")
    return "\n".join(parts)


def technical_report(out, rows, groups, displays, fov, center, options, plt):
    good = sorted((g for g in groups if g["valid_windows"]), key=lambda g: g["median_actual_ms"])
    source = escape(Path(options["input"]).name)
    angles = (f"水平 {fov[0] + center:g}° 至 {fov[1] + center:g}°；"
              f"垂直 {fov[2]:g}° 至 {fov[3]:g}°")
    units = "录制帧的时间标签按标称时长或记录跨度给出。" if options["frames"] else ""
    if options.get("whole_windows"):
        units = "整帧分析保留原始录制边界；若实际时长不同，同时标注实际时长。"
    parts = [f"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Livox激光雷达角度分辨率分析</title><style>{STYLE}</style></head><body><article>
<header><h1>Livox激光雷达角度分辨率分析</h1>
<div class="meta">数据来源：{source}<br>测试视场角范围：{angles}</div></header>
<h2>1. 分析方法</h2><p>按积分时间截取点云，在方位角和俯仰角平面上进行 Delaunay 三角剖分。
以三角形外接矩形的宽和高作为水平、垂直角度间隔，再按可估算网格汇总中位数（P50）和 95% 分位（P95）。{units}</p>
<h2>2. 不同积分时间下的角度间隔</h2>"""]
    figures = field_plots(rows, displays, [fov[0] + center, fov[1] + center, *fov[2:]], plt)
    figure_count = 0
    for number, (i, label, field) in enumerate(figures, start=1):
        figure_count = number
        parts.append(f"""<figure data-duration-ms="{rows[i]['duration_ms']:g}">{field}
<figcaption>图 {number}　{label} 水平与垂直角度间隔</figcaption></figure>""")
    if figure_count == 0:
        parts.append("<p>所选数据未生成可用的角度间隔热图。</p>")
    parts.append("<h2>3. 角度间隔随累积时间的变化</h2>")
    if good:
        parts.append("""<table><caption>表 1　扫描角度间隔统计（°）</caption>
<thead><tr><th>积分时间 / 帧数</th><th>水平P50</th><th>水平 P95</th>
<th>垂直P50</th><th>垂直 P95</th></tr></thead><tbody>""")
        for g in good:
            nums = [g.get(f"area_{axis}_{stat}_deg_median")
                    for axis, _, _ in AXES for stat in ("p50", "p95")]
            numbers = "".join(f"<td>{x:.2f}</td>" if x is not None else "<td>—</td>" for x in nums)
            parts.append(f"<tr><td>{escape(window_label(g))}</td>{numbers}</tr>")
        parts.append("</tbody></table>")
        if options["starts"] > 1:
            parts.append('<p class="note">同一累积条件下，各项结果为不同起点窗口统计值的中位数。</p>')
        parts.append(f"""<figure>{trend_plot(good, plt, out / 'spacing_vs_time.png')}
<figcaption>图 {figure_count + 1}　水平、垂直角度间隔随累积时间的变化。实线为中位数，虚线为 95% 分位。</figcaption></figure>""")
    else:
        parts.append("<p>所选数据未得到可列出的角度间隔统计。</p>")
    parts.append("<h2>4. 结论</h2>")
    parts.append(conclusion_html(groups))
    parts.append('<footer>LivoxViewerQT · AngleSpacingTool　　<a href="report_zh.md">查看计算过程与字段说明</a></footer></article></body></html>')
    (out / "analysis_report_zh.html").write_text("\n".join(parts), encoding="utf-8")

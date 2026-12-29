#!/usr/bin/env python3
"""Render one stop folder as a local HTML report. No network or ROS required."""
import argparse
from html import escape
import json
from math import cos, sin
from pathlib import Path
import webbrowser


def plot(points):
    scale = 140 / max(1.6, *(max(abs(x), abs(y)) for x, y, _ in points))
    # Camera-time base_link: +X up and +Y left.
    coords = [(160-y*scale, 160-x*scale, a) for x, y, a in points]
    path = '160,160 ' + ' '.join(f'{x:.2f},{y:.2f}' for x, y, _ in coords)
    parts = ['<svg viewBox="0 0 320 320" aria-label="拍摄时机器人坐标系">',
             '<path d="M160 0V320 M0 160H320" stroke="#b9c6d0"/>']
    for r in (.5, 1, 1.5):
        parts.append(f'<circle cx="160" cy="160" r="{r*scale}" stroke="#dbe3ea" fill="none"/>')
    parts.append(f'<polyline points="{path}" fill="none" stroke="#00837b" stroke-width="2"/>')
    for x,y,a in coords:
        parts.append(f'<circle cx="{x}" cy="{y}" r="3" fill="#00837b"/>'
                     f'<path d="M{x} {y}l{-10*sin(a)} {-10*cos(a)}" stroke="#00534e" stroke-width="2"/>')
    parts.append('<path d="M160 150l-6 14 6-3 6 3Z" fill="#172b45"/>'
                 '<text x="6" y="310" font-size="12">前 ↑　左 ←　圆环间距 0.5 m</text></svg>')
    return ''.join(parts)


def velocity(pair):
    return '—' if pair is None else f'{pair[0]:+.3f} m/s　{pair[1]:+.3f} rad/s'


def render(folder):
    stop = json.loads((folder / 'stop.json').read_text())
    events = [json.loads(s) for s in (folder/'window.jsonl').read_text().splitlines() if s]
    controls = {}
    for row in events:
        if row['event']=='control':
            controls.setdefault((row['episode'], row['image_stamp_ns']), []).append(row)
    html = ['''<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Lite3 停车回看</title>
<style>body{font:16px/1.65 system-ui;background:#eef3f6;color:#16324d;max-width:1080px;margin:auto;padding:20px}
article,header{background:white;border-radius:15px;margin:18px 0;padding:18px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(265px,100%),1fr));gap:18px;align-items:center}
svg,img{width:100%;max-height:320px;object-fit:contain}h2{font-size:18px;margin:0 0 10px}
a{color:#056d65}#trigger{border:3px solid #c05f17}details{overflow:auto}small{color:#50667b}
td,th{padding:2px 9px;text-align:right;white-space:nowrap}span{color:#a1440b}</style>
<header><h2>Lite3　停车回看</h2>''', escape(stop['reason']),
            '<p><a href="#trigger">定位关联预测</a> · <a href="window.jsonl">逐条记录</a></p><div class="grid">']
    for name, label, key in [('trigger','关联预测实际输入','image_stamp_ns'),
                              ('latest','停车时 PC 最新图像','latest_image_stamp_ns')]:
        if (folder/f'{name}.jpg').exists():
            html.append(f'<div><img src="{name}.jpg">{label}<br><small>{stop.get(key)}</small></div>')
    html.append('</div><p>时间以 PC 记录停车为 0 秒，图中每帧以拍摄时的机身为原点。'
                '参考速度由当时里程计计算，实际发布值见控制明细。空值表示未计算。</p></header>')
    for row in events:
        if row['event']!='prediction':
            continue
        key = (row['episode'], row['image_stamp_ns'])
        hit = key == (stop['episode'], stop.get('image_stamp_ns'))
        photo = Path(row.get('image','')).name
        image = f'<img src="{escape(photo)}">' if photo else ''
        ctrl = controls.get(key, [])
        fields = row['valid_count']
        label = '—' if fields is None else f"{fields}/{len(row['waypoints'])}"
        title = '关联帧 · ' if hit else ''
        tag = ' id="trigger"' if hit else ''
        html.append(f'''<article{tag}><h2>{title}{row['relative_s']:+.3f} s　{escape(row['outcome'])}</h2>
<div class="grid">{image}{plot(row['waypoints'])}<div>
回合 {row['episode']} · 帧 {row.get('frame_index')}<br>
<span>is_stop = {str(row['is_stop']).lower()}</span><br>
有效候选 {label}　{row.get('kind') or ''}<br>参考速度<br>{velocity(row.get('target_velocity'))}<br>
<small>图戳 {row['image_stamp_ns']}</small></div></div>
<details><summary>全部航点与控制明细（{len(ctrl)} 次控制）</summary>
<table><tr><th>索引</th><th>x / m</th><th>y / m</th><th>yaw / rad</th></tr>''')
        for i, (x,y,a) in enumerate(row['waypoints']):
            html.append(f'<tr><td>{i}</td><td>{x:.4f}</td><td>{y:.4f}</td><td>{a:.4f}</td></tr>')
        html.append('</table><table><tr><th>时间 / s</th><th>状态</th><th>候选</th><th>目标速度</th><th>发布速度</th></tr>')
        for c in ctrl:
            html.append(f"<tr><td>{c['relative_s']:+.3f}</td><td>{escape(c['mode'])}</td>"
                        f"<td>{c['valid_count']}</td><td>{velocity(c['target_velocity'])}</td>"
                        f"<td>{velocity(c['command_velocity'])}</td></tr>")
        html.append('</table></details></article>')
    page = folder / 'review.html'
    page.write_text(''.join(html) + '</html>', encoding='utf8')
    return page


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='生成停车前后图片、航点和控制速度的本地报告')
    parser.add_argument('folder', nargs='?', type=Path, help='stop-001 等目录，默认选最近一次停车')
    parser.add_argument('--open', action='store_true', help='用默认浏览器打开报告')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1] / 'diagnostics'
    folder = args.folder
    if folder is None:
        last = max(root.glob('*/stop-*/window.jsonl'), key=lambda f:f.stat().st_mtime_ns, default=None)
        if last is None:
            parser.error('尚无停车记录，请先运行新版本节点')
        folder = last.parent
    report = render(folder.resolve())
    print(report)
    if args.open:
        webbrowser.open(report.as_uri() + '#trigger')

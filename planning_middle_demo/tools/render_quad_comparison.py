"""Render recorded coordinates at the same camera and metric scale."""
import argparse
import json
from pathlib import Path


def render(data, title):
    def point(value):
        return 400 + value[0]*3, 350-value[1]*3
    parts = ['<html><meta charset="utf-8"><body style="margin:0;background:#fff">',
             '<svg xmlns="http://www.w3.org/2000/svg" width="800" height="740">',
             '<rect width="800" height="740" fill="white"/>',
             f'<text x="30" y="30" font-family="sans-serif" font-size="20">{title}: t=120s, world metres, 3 px/m</text>',
             '<rect x="100" y="50" width="600" height="600" fill="#fafafa" stroke="#333"/>']
    for coordinate in range(-100, 101, 20):
        pixel = 400 + coordinate*3
        parts.append(f'<path d="M{pixel} 50V650 M100 {750-pixel}H700" stroke="#ddd" fill="none"/>')
        parts.append(f'<text x="{pixel}" y="675" font-size="12">{coordinate}</text>')
    for pid, color in (('a', '#146cc4'), ('b', '#d65522')):
        track = [row['agents'][pid] for row in data['samples']]
        points = ' '.join('%g,%g' % point(value) for value in track)
        x, y = point(track[-1])
        parts.extend([f'<polyline points="{points}" stroke="{color}" stroke-width="2" fill="none"/>',
                      f'<circle cx="{x}" cy="{y}" r="7.53455" fill="{color}" fill-opacity=".3" stroke="{color}"/>',
                      f'<text x="{x+10}" y="{y-10}" fill="{color}" font-size="16">{pid}: z={track[-1][3]:g}m</text>'])
    parts.append(f'<text x="30" y="715" font-size="16">min XY={data["min_horizontal_m"]:.3f}m; violations={data["violation_duration_s"]:.1f}s</text>')
    parts.append('</svg></body></html>')
    return ''.join(parts)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('input', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--title', default='Replay')
    args = parser.parse_args()
    args.output.write_text(render(json.loads(args.input.read_text(encoding='utf8')), args.title), encoding='utf8')

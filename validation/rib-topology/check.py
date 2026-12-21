"""复核归档结果，坐标只适用于样件 Cloud.pcd。可选参数为复测目录和旧边界 ASCII PCD。"""
import json
import math
import struct
import sys
from pathlib import Path

here = Path(__file__).resolve().parent
sys.path.insert(0, str(here.parent / 'weld'))
from metrics import duplicate_pairs, read, summarize

scene = Path(sys.argv[1]) if len(sys.argv) > 1 else here
baseline = here.parent / 'weld' / 'after.txt'
before, after = read(baseline), read(scene / 'seams.txt')
graph = json.loads((scene / 'topology.json').read_text(encoding='utf-8'))
for path in (baseline, scene / 'seams.txt'):
    summarize(path)
for data in (before, after):
    right = [s for s in data if min(s[0], s[2]) > 3088]
    print('right', len(right), round(sum(s[4] for s in right), 2))
print('review', sum(s['requires_review'] for s in graph['seams']))
print('excluded', [s for s in graph['gaps'] if s['excluded']])
print('both selected in duplicate pairs', [(i, j) for i, j in duplicate_pairs(after)
      if all(not graph['seams'][k-1]['requires_review'] for k in (i, j))])


def distance(x, y, s):
    a, b, u, v, length, _ = s
    t = max(0, min(1, ((x-a)*(u-a)+(y-b)*(v-b))/(length*length)))
    return math.hypot(x-a-t*(u-a), y-b-t*(v-b))


# 与历史版本沿用同一预警口径，不能代替人工真值。
for i, (a, b, u, v, length, _) in enumerate(before, 1):
    if length <= 80:
        continue
    lost = sum(min(distance(a+(u-a)*k/100, b+(v-b)*k/100, s)
                   for s in after) > 5 for k in range(101))
    if lost > 50:
        print('coverage warning', i, lost, 'of 101 samples')


def counts(path):
    windows = [(8819, 8882), (10197, 10279), (10721, 10785), (10921, 11002)]
    totals = [0] * len(windows)
    with path.open('rb') as f:
        for line in f:
            if line.startswith(b'DATA '):
                break
        if line.strip() == b'DATA binary':
            points = struct.iter_unpack('<fff', f.read())
        elif line.strip() == b'DATA ascii':
            points = (map(float, l.split()) for l in f if l.strip())
        else:
            raise ValueError('expected XYZ float32 binary or ASCII PCD')
        for x, y, z in points:
            if abs(x - (3111.3 - 0.008*(y-8882))) >= 3:
                continue
            for i, (lo, hi) in enumerate(windows):
                totals[i] += lo <= y < hi
    print(path.name, totals)


if len(sys.argv) > 2:
    counts(Path(sys.argv[2]))
for name in ('cloud_ribs_3d', 'cloud_denoised', 'cloud_boundary'):
    path = scene / (name + '.pcd')
    if path.is_file():
        counts(path)

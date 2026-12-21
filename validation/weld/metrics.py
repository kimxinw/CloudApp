"""Cloud.pcd 的固定复核区域，仅用于评估，不参与提取。输入为 SeamCheck 输出。"""
from pathlib import Path
from math import cos, radians
import sys

# 坐标依次为纵向区间及两端横向位置。H1 取上方横筋的稀疏边。
REGIONS = [(8078, 8747, 3117, 3113), (8882, 10196, 3111, 3101),
           (10280, 10720, 3099, 3095), (1679, 3035, 8117, 8133)]


def read(path):
    return [list(map(float, line.split())) for line in Path(path).read_text().splitlines()]


def tracks(lines, region):
    start, end, left, right = REGIONS[region]
    found = []
    for x, y, u, v, *_ in lines:
        if region != 3:
            x, y, u, v = y, x, v, u
        if x > u:
            x, y, u, v = u, v, x, y
        if u <= start or x >= end or abs(y-v) > (u-x)*0.05:
            continue
        def offset(t, r):
            return abs(r - left - (right-left)*(t-start)/(end-start))
        # 重建后的长边可超出本区域，仅在区间交集内测量，避免向区外外推参考线。
        a, b = max(x, start), min(u, end)
        if b <= a:
            continue
        def residual(t):
            return offset(t, y+(v-y)*(t-x)/(u-x))
        if max(residual(a), residual(b)) <= 3:
            found.append((a, b))
    return sorted(found)


def coverage(segments, region):
    a, b, *_ = REGIONS[region]
    tail, total = a, 0
    for x, y in segments:
        total += max(0, y-max(x, tail))
        tail = max(y, tail)
    return 100 * total / (b-a)


def duplicate_pairs(lines):
    for i, (x, y, u, v, length, _) in enumerate(lines):
        dx, dy = (u-x)/length, (v-y)/length
        for j, (p, q, r, s, size, _) in enumerate(lines):
            if size > length or (size == length and i >= j):
                continue
            if abs((r-p)*dx+(s-q)*dy) < cos(radians(3))*size:
                continue
            a, b = sorted(((p-x)*dx+(q-y)*dy, (r-x)*dx+(s-y)*dy))
            if min(length, b)-max(0, a) < 0.8*size:
                continue
            if max(abs((p-x)*dy-(q-y)*dx), abs((r-x)*dy-(s-y)*dx)) <= 4:
                yield i+1, j+1


def summarize(path):
    lines = read(path)
    print(Path(path).name, len(lines), sum(l[4] < 100 for l in lines),
          list(duplicate_pairs(lines)), end=' ')
    for k in range(4):
        spans = tracks(lines, k)
        print(f'{len(spans)}/{coverage(spans,k):.1f}%', end=' ')
    print()


if __name__ == '__main__':
    for path in sys.argv[1:]:
        summarize(path)

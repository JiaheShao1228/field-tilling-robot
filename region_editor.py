"""Validate and simplify a freehand scan boundary before sending it to the robot."""
import math


def _distance_to_segment(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    if dx == dy == 0:
        return math.hypot(point[0] - start[0], point[1] - start[1])
    t = max(0.0, min(1.0, ((point[0] - start[0]) * dx +
                             (point[1] - start[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(point[0] - start[0] - t * dx,
                      point[1] - start[1] - t * dy)


def simplify_stroke(points, tolerance=3.0):
    """Douglas-Peucker in display pixels, preserving the visible outline."""
    if len(points) < 3:
        return list(points)
    closed = list(points) + [points[0]]
    # A closed line has equal endpoints; split it at its farthest point first.
    split = max(range(1, len(points)), key=lambda i: math.hypot(
        points[i][0] - points[0][0], points[i][1] - points[0][1]))

    def reduce(line):
        keep = {0, len(line) - 1}
        stack = [(0, len(line) - 1)]
        while stack:
            start, end = stack.pop()
            if end - start < 2:
                continue
            index = max(range(start + 1, end), key=lambda i:
                        _distance_to_segment(line[i], line[start], line[end]))
            if _distance_to_segment(line[index], line[start], line[end]) > tolerance:
                keep.add(index)
                stack.extend(((start, index), (index, end)))
        return [line[i] for i in sorted(keep)]

    result = reduce(closed[:split + 1])[:-1] + reduce(closed[split:])[:-1]
    return result


def _orientation(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _intersects(a, b, c, d):
    if (max(min(a[0], b[0]), min(c[0], d[0])) >
            min(max(a[0], b[0]), max(c[0], d[0])) or
            max(min(a[1], b[1]), min(c[1], d[1])) >
            min(max(a[1], b[1]), max(c[1], d[1]))):
        return False
    ab_c, ab_d = _orientation(a, b, c), _orientation(a, b, d)
    cd_a, cd_b = _orientation(c, d, a), _orientation(c, d, b)
    return (ab_c * ab_d <= 0 and cd_a * cd_b <= 0)


def validate_polygon(points, min_area=0.04):
    if not 3 <= len(points) <= 300:
        raise ValueError('请画出闭合区域，边界至少需要 3 个点')
    if any(len(p) != 2 or not all(math.isfinite(float(v)) for v in p)
           for p in points):
        raise ValueError('扫描边界坐标无效')
    area = abs(sum(a[0] * b[1] - b[0] * a[1]
                   for a, b in zip(points, points[1:] + points[:1]))) / 2.0
    n = len(points)
    for i in range(n):
        if math.hypot(points[i][0] - points[(i + 1) % n][0],
                      points[i][1] - points[(i + 1) % n][1]) < 1e-5:
            raise ValueError('扫描边界有重复点，请重新描绘')
        for j in range(i + 1, n):
            if j == i + 1 or (i == 0 and j == n - 1):
                continue
            if _intersects(points[i], points[(i + 1) % n],
                           points[j], points[(j + 1) % n]):
                raise ValueError('扫描边界交叉，请沿区域外缘重新描绘')
    if area < min_area:
        raise ValueError('扫描区域太小，请圈出更大的可通行地面')
    return area

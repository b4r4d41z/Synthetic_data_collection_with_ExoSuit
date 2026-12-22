"""Conservative full rectangular footprint coverage by horizontal USD faces."""

from itertools import combinations

EPS = 1e-9


def _cross_section(triangle, x):
    values = []
    for (ax, ay), (bx, by) in zip(triangle, triangle[1:] + triangle[:1]):
        if min(ax, bx) - EPS <= x <= max(ax, bx) + EPS:
            if abs(bx - ax) <= EPS:
                values.extend((ay, by))
            else:
                values.append(ay + (x - ax) * (by - ay) / (bx - ax))
    return (min(values), max(values)) if values else None


def covers_rectangle(triangles, lo, hi, margin):
    """Check the union, including holes a finite set of footprint probes can miss."""
    x0, y0 = lo[0] - margin, lo[1] - margin
    x1, y1 = hi[0] + margin, hi[1] + margin
    nearby = [t for t in triangles if min(p[0] for p in t) <= x1 + EPS
              and max(p[0] for p in t) >= x0 - EPS and min(p[1] for p in t) <= y1 + EPS
              and max(p[1] for p in t) >= y0 - EPS]
    events = {x0, x1}
    edges = set()
    for triangle in nearby:
        events.update(x for x, _ in triangle if x0 < x < x1)
        for a, b in zip(triangle, triangle[1:] + triangle[:1]):
            a, b = sorted((a, b))
            if b[0] - a[0] > EPS:
                edges.add((a, b))
    # Between vertices and edge crossings, the endpoints of each vertical
    # interval are linear and their ordering stays fixed.
    for ((ax, ay), (bx, by)), ((cx, cy), (dx, dy)) in combinations(sorted(edges), 2):
        low, high = max(ax, cx, x0), min(bx, dx, x1)
        if low >= high:
            continue
        m, n = (by - ay) / (bx - ax), (dy - cy) / (dx - cx)
        if abs(m - n) > EPS:
            x = (cy - n * cx - ay + m * ax) / (m - n)
            if low < x < high:
                events.add(x)
    events = sorted(events)
    sections = events + [(a + b) / 2 for a, b in zip(events, events[1:])]
    for x in sections:
        top = y0
        intervals = [_cross_section(t, x) for t in nearby]
        for lower, upper in sorted(i for i in intervals if i is not None):
            if lower > top + EPS:
                break
            top = max(top, upper)
            if top >= y1 - EPS:
                break
        if top < y1 - EPS:
            return False
    return True

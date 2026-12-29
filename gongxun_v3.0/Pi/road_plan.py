"""Plan a run from manually closed roads, using field coordinates in millimeters."""
from collections import defaultdict
from heapq import heappop, heappush

from protocol import valid_code


# Same map frame as Mission/route.c. The outside roads run through the
# calibrated dock junctions, leaving room for the fixed station equipment.
_X = (350, 1200, 2125)
_Y = (2100, 1200, 350)
_DOCKS = ((2125, 1200), (1200, 2100), (1200, 350), (350, 1200))
_HEADINGS = (0, 0, 180, 90)
_ROADS = (
    tuple(((x1, y), (x2, y)) for y in _Y for x1, x2 in zip(_X, _X[1:]))
    + tuple(((x, y1), (x, y2)) for y1, y2 in zip(_Y, _Y[1:]) for x in _X)
)
_FIXTURES = (
    (550, 550, 1000, 1000), (1400, 550, 1850, 1000),
    (550, 1400, 1000, 1850), (1400, 1400, 1850, 1850),
    (0, 910, 150, 1490), (910, 0, 1490, 150), (950, 2315, 1450, 2400),
)
_HOMES = ((2100, 2100, 2400, 2400), (2100, 0, 2400, 300))
# 300 mm maximum footprint, 3 degree heading error and 15 mm clearance.
# Turning adds the 12 mm per-axis arrival error of the calibrated profile.
_TRAVEL_PAD = 173
_TURN_RADIUS = 245


def roads():
    """Return 12 drawing segments. IDs 1–6 are horizontal and 7–12 vertical."""
    return [(x1, y1, x2, y2) for (x1, y1), (x2, y2) in _ROADS]


def home(zone):
    """Return the configured start pose as (x, y, heading)."""
    if type(zone) is not int or zone not in (1, 2):
        raise ValueError("起点必须为 1 或 2 区")
    return 2250, 2250 if zone == 1 else 150, 0


def _translation_clear(a, b, fixtures, closed, start_area):
    ax, ay = a
    bx, by = b
    left, right = sorted((ax, bx))
    bottom, top = sorted((ay, by))
    # The parking-bay exception applies while facing the starting heading.
    # Axis-aligned exits cross the bay's interior-facing edge, at 300 mm.
    sx, sy, ex, ey = start_area
    for x, y in (a, b):
        pad = 150 if sx <= x <= ex and sy <= y <= ey else _TRAVEL_PAD
        if min(x, y, 2400-x, 2400-y) < pad:
            return False
    if any(left <= x2 + _TRAVEL_PAD and right >= x1 - _TRAVEL_PAD
           and bottom <= y2 + _TRAVEL_PAD and top >= y1 - _TRAVEL_PAD
           for x1, y1, x2, y2 in fixtures):
        return False

    # A changed dock may project into an adjoining closed road. Test the
    # connector as well as the road edges. Keep the junction ends shared.
    for (x1, y1), (x2, y2) in closed:
        if y1 == y2:
            if left < x2 and right > x1 and bottom < y1 + 200 and top > y1 - 200:
                return False
        elif top > y2 and bottom < y1 and left < x1 + 200 and right > x1 - 200:
            return False
    return True


def _turn_clear(p, fixtures):
    x, y = p
    if min(x, y, 2400-x, 2400-y) <= _TURN_RADIUS:
        return False
    for left, bottom, right, top in fixtures:
        dx = max(left-x, x-right, 0)
        dy = max(bottom-y, y-top, 0)
        if dx*dx + dy*dy <= _TURN_RADIUS*_TURN_RADIUS:
            return False
    return True


def _graph(zone, source, docks, blocked):
    fixtures = _FIXTURES + (_HOMES[2-zone],)
    start_area = _HOMES[zone-1]
    closed = [_ROADS[road-1] for road in blocked]
    graph = defaultdict(set)

    def clear(a, b):
        return _translation_clear(a, b, fixtures, closed, start_area)

    def add(a, b):
        if a != b:
            graph[a].add(b)
            graph[b].add(a)

    for road, (a, b) in enumerate(_ROADS, 1):
        if road not in blocked and clear(a, b):
            add(a, b)
    # Start by pulling away from the outer edge inside the selected home.
    _, hy = source
    inside = (_X[-1], hy)
    entry = (_X[-1], _Y[0] if zone == 1 else _Y[-1])
    if clear(source, inside) and clear(inside, entry):
        add(source, inside)
        add(inside, entry)

    for dock, junction in zip(docks, _DOCKS):
        x, y = dock
        jx, jy = junction
        # Do not let a dock assigned to another junction become a shortcut
        # through a closed road. Measure moves from the same station junction.
        nearest = (min(_X, key=lambda v: abs(x-v)), min(_Y, key=lambda v: abs(y-v)))
        if nearest != junction:
            raise ValueError(f"工位不在对应路口附近 {x},{y}")
        for bend in ((x, jy), (jx, y)):
            if clear(junction, bend) and clear(bend, dock):
                add(junction, bend)
                add(bend, dock)
    return graph, {p for p in graph if _turn_clear(p, fixtures)}


def _route(graph, turns, source, goal):
    # Distance first, then the number of turns and straight legs.
    best = {source: (0, 0, 0)}
    previous = {}
    queue = [(best[source], source)]
    while queue:
        cost, state = heappop(queue)
        if cost != best[state]:
            continue
        if state == goal:
            path = []
            while state != source:
                x, y, yaw = state
                path.append(f"MOVE {x} {y} {yaw}")
                state = previous[state]
            return list(reversed(path))
        x, y, yaw = state
        distance, rotates, legs = cost
        edges = [((nx, ny, yaw), (distance + abs(nx-x) + abs(ny-y), rotates, legs+1))
                 for nx, ny in graph[x, y]]
        if (x, y) in turns and yaw != goal[2]:
            edges.append(((x, y, goal[2]), (distance, rotates+1, legs)))
        for nxt, candidate in edges:
            if nxt not in best or candidate < best[nxt]:
                best[nxt] = candidate
                previous[nxt] = state
                heappush(queue, (candidate, nxt))
    raise ValueError(f"无可通行路径 {source[:2]} → {goal[:2]}")


def _batch(colors, process, result, layer):
    pick = [f"PICK {slot} {color}" for slot, color in enumerate(colors, 1)]
    working = ["ALIGN"]
    working.extend(f"PLACE {slot} {ring} 0" for slot, ring in enumerate(process, 1))
    working.extend(f"TAKE {slot} {ring}" for slot, ring in enumerate(process, 1))
    finish = ["ALIGN"]
    finish.extend(f"PLACE {slot} {ring} {layer}" for slot, ring in enumerate(result, 1))
    return (pick, working, finish)


def plan(zone, blocked, code, docks, *, to_raw=False):
    """Prepare travel to the QR or raw dock, or both rounds from the QR dock.

    MOVE x y yaw is an axis-aligned translation or a turn in place. PICK,
    PLACE and TAKE use one-based tray/ring IDs. PLACE layer 0 is processing,
    layer 1 is the result base and layer 2 stacks on the same color.
    """
    start = home(zone)
    if (not isinstance(blocked, (list, tuple)) or
            any(type(road) is not int or not 1 <= road <= 12 for road in blocked)):
        raise ValueError("封路编号必须为 1 至 12")
    if (not isinstance(docks, (list, tuple)) or len(docks) != len(_DOCKS) or
            any(not isinstance(p, (list, tuple)) or len(p) != 2 or
                any(type(v) is not int or not 150 <= v <= 2250 for v in p) for p in docks)):
        raise ValueError("需要四组场地坐标，按扫码、原料、加工、结果顺序输入")
    if to_raw and code:
        raise ValueError("直达转盘不接受任务码")
    if not isinstance(code, str) or (code and not valid_code(code)):
        raise ValueError("四段任务码无效")
    docks = tuple(map(tuple, docks))
    graph, turns = _graph(zone, start[:2], docks, set(blocked))
    qr, *stations = [(x, y, yaw) for (x, y), yaw in zip(docks, _HEADINGS)]
    if to_raw:
        return _route(graph, turns, start, stations[0])
    if not code:
        return _route(graph, turns, start, qr)
    colors1, process1, colors2, process2 = code.split("+")
    same_color = dict(zip(colors1, process1))
    result2 = [same_color[color] for color in colors2]
    result = []
    previous = qr
    for batch in (_batch(colors1, process1, process1, 1), _batch(colors2, process2, result2, 2)):
        for destination, actions in zip(stations, batch):
            result.extend(_route(graph, turns, previous, destination))
            result.extend(actions)
            previous = destination
    return result

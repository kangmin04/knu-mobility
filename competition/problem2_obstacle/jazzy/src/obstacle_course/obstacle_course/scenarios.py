"""Organizer-only placements for practice cases and external finals files."""
import json
import math
from pathlib import Path
from collections import defaultdict

from .layout import edges, inside, obstacle_cases, shortest


CASES = ('clear', 'full', 'partial-left', 'partial-right', 'mixed')


def obstacles(layout, case, path=''):
    if path:
        boxes = json.loads(Path(path).read_text(encoding='utf-8'))['obstacles']
    else:
        gates = obstacle_cases(layout)
        graph = defaultdict(set)
        for edge in edges(layout):
            a, b = sorted(edge)
            graph[a].add(b)
            graph[b].add(a)
        start, goal = tuple(layout['start']), tuple(layout['goal'])
        route = shortest(graph, start, goal)
        critical = next(((a, b) for a, b in zip(route, route[1:])
                         if inside(b, layout['size']) and not shortest(graph, start, goal, frozenset((a, b)))), None)
        if critical is None:
            raise ValueError('Partial avoidance cases need a required corridor on the route')
        a, b = critical
        x, y = ((p+q+1)*layout['cell_m']/2 for p, q in zip(a, b))
        horizontal = a[0] != b[0]
        left = (x, y+.18, .36, .28) if horizontal else (x-.18, y, .28, .36)
        right = (x, y-.18, .36, .28) if horizontal else (x+.18, y, .28, .36)
        boxes = {'clear': [], 'full': [gates[0]], 'partial-left': [left],
                 'partial-right': [right], 'mixed': [left, gates[2]]}[case]
    if any(len(box) != 4 or not all(math.isfinite(v) for v in box) or
           box[2] <= 0 or box[3] <= 0 for box in boxes):
        raise ValueError('Each obstacle is [center x, center y, width, depth] in metres')
    return boxes

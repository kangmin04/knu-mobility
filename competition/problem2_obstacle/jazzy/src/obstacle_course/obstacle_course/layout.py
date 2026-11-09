"""Shared grid geometry for the world generator and scorer."""
from collections import defaultdict, deque
import math


def edges(layout):
    return {frozenset((tuple(a), tuple(b))) for a, b in layout['passages']}


def center(cell, scale):
    return tuple((index + .5) * scale for index in cell)


def inside(cell, size):
    return all(0 <= value < size for value in cell)


def walls(size, passages):
    for i in range(size+1):
        for j in range(size):
            if frozenset(((i-1,j),(i,j))) not in passages:
                yield f'wall_v_{i}_{j}', (i,j), (i,j+1)
            if frozenset(((j,i-1),(j,i))) not in passages:
                yield f'wall_h_{j}_{i}', (j,i), (j+1,i)


def finish(layout):
    cell, goal = layout['cell_m'], tuple(layout['goal'])
    if inside(goal, layout['size']):
        return center(goal, cell), (0, 0)
    neighbor, = next(edge - {goal} for edge in edges(layout) if goal in edge)
    direction = tuple(g-n for g,n in zip(goal, neighbor))
    point = tuple(p+d*(cell/2+.25) for p,d in zip(center(neighbor, cell), direction))
    return point, direction


def shortest(graph, start, goal, blocked=None):
    frontier = deque([start])
    parent = {start: None}
    while frontier:
        here = frontier.popleft()
        if here == goal:
            route = []
            while here is not None:
                route.append(here)
                here = parent[here]
            return route[::-1]
        for nxt in sorted(graph[here]):
            if nxt not in parent and frozenset((here, nxt)) != blocked:
                parent[nxt] = here
                frontier.append(nxt)
    return []


def obstacle_cases(layout):
    size, scale = layout['size'], layout['cell_m']
    if type(size) is not int or size < 2 or not math.isfinite(scale) or scale < .8:
        raise ValueError('Expected size >= 2 and cell_m >= 0.8')
    start, goal = tuple(layout['start']), tuple(layout['goal'])
    passages = edges(layout)
    graph = defaultdict(set)
    for edge in passages:
        a, b = sorted(edge)
        if any(len(p) != 2 or any(type(v) is not int for v in p) for p in (a,b)):
            raise ValueError('Passages must use integer grid coordinates')
        if sum(abs(x-y) for x,y in zip(a,b)) != 1 or any(
                not inside(p,size) and p != goal for p in (a,b)):
            raise ValueError('Passages must connect adjacent cells inside the grid or the exit')
        graph[a].add(b)
        graph[b].add(a)
    if not inside(start,size) or (not inside(goal,size) and len(graph[goal]) != 1):
        raise ValueError('Invalid start or outside exit')
    route = shortest(graph, start, goal)
    if not route:
        raise ValueError('Start and goal are disconnected')
    cases = []
    for a,b in zip(route, route[1:]):
        if inside(b,size) and shortest(graph, start, goal, frozenset((a,b))):
            x,y = ((p+q+1)*scale/2 for p,q in zip(a,b))
            dimensions = (.30, scale-.12) if a[0] != b[0] else (scale-.12, .30)
            cases.append((x,y,*dimensions))
    if len(cases) < 3:
        raise ValueError('The initial route needs three distinct corridors with an alternate route')
    return cases[:3]

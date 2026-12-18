import os
import sys

WALL = 35
OPEN = 46
MARK_A = 1
MARK_B = 2


def bucket_astar(grid, stride, start, goal, goal_row, goal_col,
                 manhattan, budget):
    """A* with Manhattan heuristic and no heap.

    Every step changes g+h by 0 (stepping toward E) or +2 (stepping
    away), so the priority queue is just two stacks: the current
    f-bucket and the next one.  Popping the current bucket last-in
    first-out dives along an optimal-f plateau straight at E on
    open ground instead of widening over every equal-length route.
    A node first reached by a detour can still be improved later,
    so the best g per cell is kept and stale entries are skipped.

    Returns the exact distance, -1 if E's side is unreachable, or
    None to give up: when f climbs far past the Manhattan distance
    the route is a long detour (serpentine, perfect maze, barrier
    with a far door) or there is no route and the whole component
    is being swept, and bidirectional BFS handles those cheaper
    per cell.  Giving up is clean because the grid is untouched
    apart from the two endpoint marks, which the caller overwrites.
    """
    grid[start] = MARK_A
    grid[goal] = MARK_B
    best_g = [1073741824] * len(grid)
    best_g[start] = 0
    cur = [start << 20]
    nxt = []
    f_value = manhattan
    f_limit = manhattan + 96
    pops = 0
    min_h = manhattan
    last_progress = 0
    while cur:
        if f_value > f_limit:
            return None
        cur_push = cur.append
        nxt_push = nxt.append
        while cur:
            entry = cur.pop()
            cell = entry >> 20
            g = entry & 1048575
            if g != best_g[cell]:
                continue
            pops += 1
            h_now = f_value - g
            if h_now < min_h:
                min_h = h_now
                last_progress = pops
            elif (pops - last_progress > budget and min_h > 32
                    and f_value <= manhattan + 16):
                # A long plateau sweep with no cell getting closer
                # to E: a barrier such as a closed rectangle.  A
                # guided detour (looped maze, twisted walls) keeps
                # lowering min_h or climbing f, so it never
                # triggers this; exhaustive ground hits f_limit.
                return None
            ng = g + 1
            row, col = divmod(cell, stride)
            d_row = goal_row - row
            d_col = goal_col - col

            # Away neighbours first (they land in the next bucket),
            # toward neighbours last so they pop first.
            nb = cell - 1
            mark = grid[nb]
            if mark == OPEN:
                if ng < best_g[nb]:
                    best_g[nb] = ng
                    if d_col < 0:
                        cur_push((nb << 20) | ng)
                    else:
                        nxt_push((nb << 20) | ng)
            elif mark == MARK_B:
                return ng
            nb = cell + 1
            mark = grid[nb]
            if mark == OPEN:
                if ng < best_g[nb]:
                    best_g[nb] = ng
                    if d_col > 0:
                        cur_push((nb << 20) | ng)
                    else:
                        nxt_push((nb << 20) | ng)
            elif mark == MARK_B:
                return ng
            nb = cell - stride
            mark = grid[nb]
            if mark == OPEN:
                if ng < best_g[nb]:
                    best_g[nb] = ng
                    if d_row < 0:
                        cur_push((nb << 20) | ng)
                    else:
                        nxt_push((nb << 20) | ng)
            elif mark == MARK_B:
                return ng
            nb = cell + stride
            mark = grid[nb]
            if mark == OPEN:
                if ng < best_g[nb]:
                    best_g[nb] = ng
                    if d_row > 0:
                        cur_push((nb << 20) | ng)
                    else:
                        nxt_push((nb << 20) | ng)
            elif mark == MARK_B:
                return ng
        cur, nxt = nxt, []
        f_value += 2
    return -1


def expand_level(grid, stride, front, mark, other, dist, other_dist, depth):
    """Grow one BFS level; return (next_frontier, best_meeting_total).

    best_meeting_total is -1 when this level touches no cell of the
    other side.  Neighbour steps are unrolled: building a tuple of
    the four neighbours per cell costs more than the checks.
    """
    nxt = []
    append = nxt.append
    best = -1
    for cell in front:
        nb = cell - 1
        seen = grid[nb]
        if seen == OPEN:
            grid[nb] = mark
            dist[nb] = depth
            append(nb)
        elif seen == other:
            total = depth + other_dist[nb]
            if best < 0 or total < best:
                best = total
        nb = cell + 1
        seen = grid[nb]
        if seen == OPEN:
            grid[nb] = mark
            dist[nb] = depth
            append(nb)
        elif seen == other:
            total = depth + other_dist[nb]
            if best < 0 or total < best:
                best = total
        nb = cell - stride
        seen = grid[nb]
        if seen == OPEN:
            grid[nb] = mark
            dist[nb] = depth
            append(nb)
        elif seen == other:
            total = depth + other_dist[nb]
            if best < 0 or total < best:
                best = total
        nb = cell + stride
        seen = grid[nb]
        if seen == OPEN:
            grid[nb] = mark
            dist[nb] = depth
            append(nb)
        elif seen == other:
            total = depth + other_dist[nb]
            if best < 0 or total < best:
                best = total
    return nxt, best


def expand_narrow(grid, stride, front, mark, other, dist, other_dist,
                  depth, other_len):
    """Expand levels while the frontier stays narrow.

    Corridors and perfect mazes have frontiers of a handful of cells
    for tens of thousands of levels; a call and a fresh list per
    level would cost more than the cells.  Keep going while this
    side is still the smaller frontier, up to a bounded chunk, and
    stop the moment a level meets the other side (that level is
    finished, so its best meeting total is exact).
    """
    chunk_cells = 0
    while True:
        depth += 1
        front, best = expand_level(grid, stride, front, mark, other,
                                   dist, other_dist, depth)
        chunk_cells += len(front)
        if best >= 0 or not front or chunk_cells > 4096:
            return front, best, depth
        if len(front) > 64 or len(front) > other_len:
            return front, best, depth


def solve_one(chunk):
    """Shortest S->E moves for one maze given as bytes with LF row ends."""
    nl = chunk.find(b"\n")
    cols = len(chunk) if nl < 0 else nl
    stride = cols + 1
    s_at = chunk.find(b"S")
    e_at = chunk.find(b"E")
    s_row, s_col = divmod(s_at, stride)
    e_row, e_col = divmod(e_at, stride)
    manhattan = abs(s_row - e_row) + abs(s_col - e_col)
    if manhattan == 1:
        return 1
    walls = chunk.count(b"#")
    if walls == 0:
        return manhattan
    if s_row == e_row:
        lo, hi = (s_at, e_at) if s_at < e_at else (e_at, s_at)
        if b"#" not in chunk[lo:hi]:
            return manhattan
    elif s_col == e_col:
        lo, hi = (s_at, e_at) if s_at < e_at else (e_at, s_at)
        if b"#" not in chunk[lo:hi:stride]:
            return manhattan

    # Pad with a wall row above and below.  The LF at each row end acts as
    # the right-hand sentinel, and the previous row's LF (or the top pad)
    # blocks a step left off column 0, so neighbour steps need no bounds
    # tests and can never wrap to another row.
    pad = b"#" * stride
    grid = bytearray(pad)
    grid += chunk
    grid += b"\n"
    grid += pad
    start = s_at + stride
    goal = e_at + stride

    # Try the guided search first: on open, sparse, roomed, latticed
    # and looped ground it dives down a narrow band (or straight to
    # E) and touches a small share of the cells.  It gives up on
    # long-detour and exhaustive ground (see bucket_astar), where
    # the bidirectional search below is cheaper per cell; the
    # stall budget bounds what a give-up can waste on barrier and
    # exhaustive ground, where no cell gets closer to E.
    rows = (len(chunk) + 1) // stride
    if walls * 5 <= rows * cols * 2:
        # Dense ground (perfect mazes, barely-looped mazes, mostly
        # walls) goes straight to bidirectional BFS below.
        budget = rows * cols // 16 + 4000
        answer = bucket_astar(grid, stride, start, goal, e_row + 1,
                              e_col, manhattan, budget)
        if answer is not None:
            return answer
    grid[start] = MARK_A
    grid[goal] = MARK_B

    size = len(grid)
    dist_a = [-1] * size
    dist_b = [-1] * size
    dist_a[start] = 0
    dist_b[goal] = 0
    front_a = [start]
    front_b = [goal]
    depth_a = 0
    depth_b = 0

    # Bidirectional breadth-first search, one whole level at a time,
    # always growing the smaller frontier (the shallower side on a
    # tie, so a corridor is met in the middle instead of one side
    # walking the whole way).  A meeting edge found while growing a
    # level is only trusted once that level is finished, and the
    # cheapest such edge in the level wins.  A side whose frontier
    # dies has exhausted its component: no path exists.
    while front_a and front_b:
        if len(front_a) < len(front_b) or (
                len(front_a) == len(front_b) and depth_a <= depth_b):
            front_a, best, depth_a = expand_narrow(
                grid, stride, front_a, MARK_A, MARK_B, dist_a, dist_b,
                depth_a, len(front_b))
        else:
            front_b, best, depth_b = expand_narrow(
                grid, stride, front_b, MARK_B, MARK_A, dist_b, dist_a,
                depth_b, len(front_a))
        if best >= 0:
            return best
    return -1


def main():
    argv = sys.argv
    if len(argv) > 2:
        in_path, out_path = argv[1], argv[2]
    else:
        in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
        out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
        name = os.listdir(in_dir)[0]
        in_path = os.path.join(in_dir, name)
        base = name[:-3] if name.endswith(".in") else name
        out_path = os.path.join(out_dir, base + ".out")
    with open(in_path, "rb") as fh:
        data = fh.read()
    if data.endswith(b"\n"):
        data = data[:-1]
    answers = [str(solve_one(chunk)) for chunk in data.split(b"\n\n")]
    with open(out_path, "w") as fh:
        fh.write("\n".join(answers))
        fh.write("\n")


if __name__ == "__main__":
    main()

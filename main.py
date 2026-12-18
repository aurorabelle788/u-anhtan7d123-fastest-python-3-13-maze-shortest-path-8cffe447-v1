"""Fastest maze shortest-path solver.

The input file holds several grid mazes separated by one empty line.
For each maze we print the number of moves in a shortest S->E path,
or -1 when E is unreachable.

Two exact searches are used, chosen per maze by wall density:

* Sparse mazes (few walls): bucket A*.  With a Manhattan heuristic a
  step either keeps f = g + h unchanged (moving toward E) or raises
  it by 2 (moving away), so two stacks -- the current f bucket and
  the f+2 bucket -- replace a heap.  Cells are packed into one int
  (index, column, h) and neighbour codes are formed by adding a
  precomputed delta.  In open or lightly walled grids this explores
  only a narrow band of cells instead of the whole BFS ball.

* Very dense mazes: bidirectional breadth-first search expanding
  the smaller frontier a level at a time over a bytearray state
  grid.  The grid keeps its newline at the end of each row as a wall
  sentinel, and a wall row is padded above and below, so no bounds
  checks are needed: a step off any edge lands on a wall byte.

* A* first floods from E with a small cap: if E is shut in a tiny
  region the answer is -1 at once instead of exploring S's whole
  region.  And if A* has explored many cells, its f has risen far
  above the Manhattan distance, and its frontier is wide -- the
  signature of a wall barrier across a sparse grid, where the
  search is flooding a whole region -- it gives up to a bitset BFS
  (the whole frontier dilated one step at a time with big-integer
  shifts), which floods regions far faster.  Narrow-frontier
  searches (corridors, perfect mazes) never trigger that switch,
  because bitset steps there would number in the tens of thousands.

All searches are exact; the choice only affects speed.
"""

import os
import sys

# Translation table: '#' and '\n' become 3 (wall), everything else 0.
_TABLE = bytearray(256)
_TABLE[35] = 3
_TABLE[10] = 3
_TABLE = bytes(_TABLE)


def bibfs(data, stride, start, goal):
    """Bidirectional BFS.  data is one maze block (rows joined by
    newlines, no trailing newline); stride is width + 1."""
    pad = b"\x03" * stride
    vis = bytearray(pad)
    vis += data.translate(_TABLE)
    vis += pad
    start += stride
    goal += stride
    vis[start] = 1
    vis[goal] = 2
    # Signed distance + 1: positive from S, negative from E.  Needed
    # because the two frontiers advance at different rates, so a
    # meeting cell's distance from the far side is not just that
    # side's current depth.
    dist = [0] * len(vis)
    dist[start] = 1
    dist[goal] = -1
    front_a = [start]
    front_b = [goal]
    depth_a = 0
    depth_b = 0
    while front_a and front_b:
        if len(front_a) <= len(front_b):
            depth_a += 1
            nxt = []
            append = nxt.append
            best = -1
            for x in front_a:
                for n in (x - 1, x + 1, x - stride, x + stride):
                    v = vis[n]
                    if v == 0:
                        vis[n] = 1
                        dist[n] = depth_a + 1
                        append(n)
                    elif v == 2:
                        cand = depth_a - dist[n] - 1
                        if best < 0 or cand < best:
                            best = cand
            if best >= 0:
                return best
            front_a = nxt
        else:
            depth_b += 1
            nxt = []
            append = nxt.append
            best = -1
            for x in front_b:
                for n in (x - 1, x + 1, x - stride, x + stride):
                    v = vis[n]
                    if v == 0:
                        vis[n] = 2
                        dist[n] = -depth_b - 1
                        append(n)
                    elif v == 1:
                        cand = depth_b + dist[n] - 1
                        if best < 0 or cand < best:
                            best = cand
            if best >= 0:
                return best
            front_b = nxt
    return -1


def astar(data, stride, start, goal, width):
    """Bucket A* with Manhattan heuristic; see module docstring.

    State bytes: 0 unseen, 1 queued in the f+2 bucket, 2 queued in
    the current bucket, 3 wall, 4 closed.  A cell first reached by a
    move away from E (f+2) may still be reached in the same round by
    a move toward E (f), so state 1 cells can be promoted to the
    current bucket; the stale entry is skipped via state 4.
    """
    pad = b"\x03" * stride
    state = bytearray(pad)
    state += data.translate(_TABLE)
    state += pad
    start += stride
    goal += stride
    # Capped flood from E: a tiny enclosed E region means -1.
    state[goal] = 5
    stack = [goal]
    i = 0
    while i < len(stack) and len(stack) <= 1500:
        x = stack[i]
        i += 1
        for n in (x - 1, x + 1, x - stride, x + stride):
            if state[n] == 0:
                state[n] = 5
                stack.append(n)
    if i == len(stack) and state[start] != 5:
        return -1
    for n in stack:
        state[n] = 0
    goal_row, goal_col = divmod(goal, stride)
    start_row, start_col = divmod(start, stride)
    h0 = abs(goal_row - start_row) + abs(goal_col - start_col)
    # Row thresholds: x < top  <=>  row(x) < goal_row, etc.
    top = goal_row * stride
    bottom = top + stride
    # Packed code: index << 24 | column << 12 | h.  Column <= 1999
    # and h <= 3998, so both fit in 12 bits.  Neighbour deltas:
    d_left = -(1 << 24) - (1 << 12)
    d_right = (1 << 24) + (1 << 12)
    d_up = -(stride << 24)
    d_down = stride << 24
    cur = [(start << 24) | (start_col << 12) | h0]
    nxt = []
    f = h0
    explored = 0
    budget = 20 * h0
    if budget < 24576:
        budget = 24576
    while cur or nxt:
        cur_append = cur.append
        nxt_append = nxt.append
        while cur:
            code = cur.pop()
            x = code >> 24
            if state[x] == 4:
                continue
            state[x] = 4
            explored += 1
            if (
                explored & 8191 == 0
                and explored > budget
                and len(nxt) > 4096
            ):
                # Barrier signature: far more cells explored than
                # the Manhattan distance suggests, with a wide
                # frontier -- the search is flooding a region
                # behind a wall.  Hand over to bitset BFS by
                # returning None.  Corridors and perfect mazes
                # keep a narrow frontier and never trigger this.
                return None
            if x == goal:
                return f
            col = (code >> 12) & 4095
            # Horizontal neighbours.  Away moves go to the f+2
            # bucket, toward moves stay in the current bucket and
            # are pushed last so the stack dives toward E first.
            if col > goal_col:
                n = x + 1
                if state[n] == 0:
                    state[n] = 1
                    nxt_append(code + d_right + 1)
                n = x - 1
                v = state[n]
                if v < 2:
                    state[n] = 2
                    cur_append(code + d_left - 1)
            elif col < goal_col:
                n = x - 1
                if state[n] == 0:
                    state[n] = 1
                    nxt_append(code + d_left + 1)
                n = x + 1
                v = state[n]
                if v < 2:
                    state[n] = 2
                    cur_append(code + d_right - 1)
            else:
                n = x + 1
                if state[n] == 0:
                    state[n] = 1
                    nxt_append(code + d_right + 1)
                n = x - 1
                if state[n] == 0:
                    state[n] = 1
                    nxt_append(code + d_left + 1)
            # Vertical neighbours, same scheme.
            if x >= bottom:
                n = x + stride
                if state[n] == 0:
                    state[n] = 1
                    nxt_append(code + d_down + 1)
                n = x - stride
                v = state[n]
                if v < 2:
                    state[n] = 2
                    cur_append(code + d_up - 1)
            elif x < top:
                n = x - stride
                if state[n] == 0:
                    state[n] = 1
                    nxt_append(code + d_up + 1)
                n = x + stride
                v = state[n]
                if v < 2:
                    state[n] = 2
                    cur_append(code + d_down - 1)
            else:
                n = x + stride
                if state[n] == 0:
                    state[n] = 1
                    nxt_append(code + d_down + 1)
                n = x - stride
                if state[n] == 0:
                    state[n] = 1
                    nxt_append(code + d_up + 1)
        cur, nxt = nxt, []
        f += 2
    return -1


_BITS = bytes(49 if i in b".SE" else 48 for i in range(256))


def bitset(data, stride, start, goal):
    """Breadth-first search dilating a big-integer frontier.

    Bit i of the integer is cell i of the block (the newline at each
    row end is a 0 bit, so a step right off a row lands on it and
    dies instead of wrapping).  One dilation is four shifts and an
    AND with the still-unvisited open cells.
    """
    open_cells = int(data.translate(_BITS)[::-1], 2)
    unvisited = open_cells ^ (1 << start)
    frontier = 1 << start
    target = 1 << goal
    depth = 0
    while frontier:
        depth += 1
        frontier = (
            (frontier << 1)
            | (frontier >> 1)
            | (frontier << stride)
            | (frontier >> stride)
        ) & unvisited
        if frontier & target:
            return depth
        unvisited ^= frontier
    return -1


def solve_block(data):
    """Answer for one maze block (no trailing newline)."""
    nl = data.find(b"\n")
    width = len(data) if nl < 0 else nl
    stride = width + 1
    start = data.find(b"S")
    goal = data.find(b"E")
    cells = (len(data) + 1) // stride * width
    # A* unless the maze is very dense, where bidirectional BFS's
    # smaller-frontier expansion wins.  The wall count is one C scan.
    if cells > 400 and data.count(b"#") * 20 < cells * 11:
        answer = astar(data, stride, start, goal, width)
        if answer is None:
            return bitset(data, stride, start, goal)
        return answer
    return bibfs(data, stride, start, goal)


def main():
    if len(sys.argv) > 2:
        in_path, out_path = sys.argv[1], sys.argv[2]
    else:
        name = os.listdir("/input")[0]
        in_path = "/input/" + name
        out_path = "/output/" + name[:-3] + ".out"
    with open(in_path, "rb") as fh:
        raw = fh.read()
    answers = []
    for block in raw.split(b"\n\n"):
        if block.endswith(b"\n"):
            block = block[:-1]
        if block:
            answers.append(str(solve_block(block)))
    with open(out_path, "wb") as fh:
        fh.write(("\n".join(answers) + "\n").encode())


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
from collections import deque

# ============================================================
# ORIENTATION & MOVEMENT HELPERS
# ============================================================

DIRS = ["N", "E", "S", "W"]

REL_TURNS = {
    "straight": 0,
    "right": 1,
    "uturn": 2,
    "left": 3
}

SYMBOL = {
    "left": "L",
    "right": "R",
    "straight": "S",
    "uturn": "U"
}

def turn_abs(current, rel):
    return (current + REL_TURNS[rel]) % 4

def move_fwd(x, y, o):
    if o == 0: return x, y + 1
    if o == 1: return x + 1, y
    if o == 2: return x, y - 1
    return x - 1, y

def abs_to_rel(current, target):
    return ["straight", "right", "uturn", "left"][(target - current) % 4]

# ============================================================
# NODE
# ============================================================

class Node:
    def __init__(self, nid, x, y):
        self.id = nid
        self.x = x
        self.y = y
        self.dirs = None
        self.neigh = {}

# ============================================================
# SIMULATOR
# ============================================================

class Simulator:
    def __init__(self):
        self.coord_to_id = {}
        self.nodes = {}
        self.next_id = 0

        self.x = 0
        self.y = 0
        self.orientation = 0

        self.start = self.new_node(0, 0)
        self.path_stack = [self.start]
        self.visited = set()
        self.goal = None

        self.log = []
        self.traversal_log = ""

    def new_node(self, x, y):
        if (x, y) in self.coord_to_id:
            return self.coord_to_id[(x, y)]
        nid = self.next_id
        self.next_id += 1
        self.coord_to_id[(x, y)] = nid
        self.nodes[nid] = Node(nid, x, y)
        return nid

    # ========================================================
    # INPUT
    # ========================================================

    def prompt(self, nid):
        node = self.nodes[nid]
        if node.dirs is not None:
            return node.dirs, False, False

        raw = input("Input: ").strip().upper()
        is_goal = "E" in raw
        raw = raw.replace("E", "")

        if raw == "U":
            return [], True, is_goal

        mapping = {"L": "left", "S": "straight", "R": "right"}
        order = ["L", "S", "R"]

        rels = [mapping[c] for c in order if c in raw]
        abs_dirs = [turn_abs(self.orientation, r) for r in rels]

        return abs_dirs, False, is_goal

    # ========================================================
    # INTERNAL MOTION SIMULATION
    # ========================================================

    def execute_turn(self, rel):
        self.log.append(rel)
        self.orientation = turn_abs(self.orientation, rel)

    def execute_straight(self):
        self.log.append("straight")
        self.x, self.y = move_fwd(self.x, self.y, self.orientation)

    def move_to(self, abs_dir):
        rel = abs_to_rel(self.orientation, abs_dir)
        if rel != "straight":
            self.execute_turn(rel)
        self.execute_straight()

    # ========================================================
    # DFS EXPLORATION
    # ========================================================

    def explore(self):
        pending_backtrack = ""

        while True:
            cur = self.path_stack[-1]
            node = self.nodes[cur]
            self.visited.add(cur)

            abs_dirs, dead, goal = self.prompt(cur)

            if node.dirs is None:
                node.dirs = abs_dirs
            if goal:
                self.goal = cur

            move_out = ""

            if dead:
                pending_backtrack = self.backtrack()

            moved = False
            for absdir in node.dirs:
                neigh = node.neigh.get(absdir)
                if neigh is None or neigh not in self.visited:
                    decision = abs_to_rel(self.orientation, absdir)
                    self.move_to(absdir)

                    move_out = "S" if decision == "straight" else SYMBOL[decision] + "S"

                    nxt = self.new_node(self.x, self.y)
                    node.neigh[absdir] = nxt
                    self.nodes[nxt].neigh[(absdir + 2) % 4] = cur

                    if nxt not in self.visited:
                        self.path_stack.append(nxt)

                    moved = True
                    break

            if pending_backtrack or move_out:
                combined = pending_backtrack + move_out
                print("Move:", combined)
                self.traversal_log += combined
                pending_backtrack = ""

            if not moved and not dead:
                pending_backtrack = self.backtrack()
                if self.done():
                    if pending_backtrack:
                        print("Move:", pending_backtrack)
                        self.traversal_log += pending_backtrack
                    return

            if self.done():
                return

    # ========================================================
    # BACKTRACKING
    # ========================================================

    def compute_return_to_ancestor(self):
        stack = self.path_stack
        n = len(stack)
        anc_idx = None

        for i in range(n - 1, -1, -1):
            node = self.nodes[stack[i]]
            child = stack[i + 1] if i + 1 < n else None
            for d in node.dirs or []:
                neigh = node.neigh.get(d)
                if neigh is None or (neigh != child and neigh not in self.visited):
                    anc_idx = i
                    break
            if anc_idx is not None:
                break

        if anc_idx is None:
            return [], None

        cmds = []
        orient = self.orientation

        for j in range(n - 1, anc_idx, -1):
            u = stack[j]
            p = stack[j - 1]
            absdir = None

            for d, v in self.nodes[u].neigh.items():
                if v == p:
                    absdir = d
                    break
            if absdir is None:
                for d, v in self.nodes[p].neigh.items():
                    if v == u:
                        absdir = (d + 2) % 4
                        break

            rel = abs_to_rel(orient, absdir)
            cmds.append(rel)
            if rel != "straight":
                orient = absdir

        return cmds, anc_idx

    def backtrack(self):
        cmds, anc_idx = self.compute_return_to_ancestor()
        if anc_idx is None:
            out = ""
            while len(self.path_stack) > 1:
                self.execute_turn("uturn")
                self.execute_straight()
                out += "US"
                self.path_stack.pop()
            return out

        out = ""
        for cmd in cmds:
            if cmd == "straight":
                self.execute_straight()
                out += "S"
            else:
                self.execute_turn(cmd)
                self.execute_straight()
                out += SYMBOL[cmd] + "S"

        while len(self.path_stack) - 1 > anc_idx:
            self.path_stack.pop()

        return out

    # ========================================================
    # DONE CHECK
    # ========================================================

    def done(self):
        if len(self.path_stack) > 1:
            return False
        root = self.nodes[self.path_stack[0]]
        if root.dirs is None:
            return False
        for d in root.dirs:
            neigh = root.neigh.get(d)
            if neigh is None or neigh not in self.visited:
                return False
        return True

    # ========================================================
    # SHORTEST PATH
    # ========================================================

    def shortest_path(self):
        if self.goal is None:
            return ""

        q = deque([self.start])
        prev = {self.start: None}

        while q:
            u = q.popleft()
            if u == self.goal:
                break
            for v in self.nodes[u].neigh.values():
                if v not in prev:
                    prev[v] = u
                    q.append(v)

        path = []
        cur = self.goal
        while cur is not None:
            path.append(cur)
            cur = prev[cur]
        path.reverse()

        orient = 0
        out = ""

        for i in range(len(path) - 1):
            u = self.nodes[path[i]]
            v = self.nodes[path[i + 1]]

            if v.x == u.x and v.y == u.y + 1: absdir = 0
            elif v.x == u.x + 1 and v.y == u.y: absdir = 1
            elif v.x == u.x and v.y == u.y - 1: absdir = 2
            else: absdir = 3

            rel = abs_to_rel(orient, absdir)
            if rel != "straight":
                out += SYMBOL[rel]
                orient = absdir
            out += "S"

        return out

# ============================================================
# MAIN
# ============================================================

def main():
    sim = Simulator()
    sim.explore()

    print("\nTraversal Log:")
    print(", ".join(sim.log))

    print("\nShortest Path:")
    print(sim.shortest_path())

if __name__ == "__main__":
    main()

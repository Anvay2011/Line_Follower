#!/usr/bin/env python3
from collections import deque

# ============================================================
# CONSTANTS & HELPERS
# ============================================================

REL_TURNS = {
    "straight": 0,
    "right": 1,
    "uturn": 2,
    "left": 3
}

SYMBOL = {
    "left": "L",
    "right": "R",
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
# DFS SIMULATOR
# ============================================================

class DFSSimulator:
    def __init__(self):
        self.coord_to_id = {}
        self.nodes = {}
        self.next_id = 0

        self.x = 0
        self.y = 0
        self.orientation = 0

        self.start = self._new_node(0, 0)
        self.path_stack = [self.start]
        self.visited = set()

        self.goal = None
        self.finished = False
        self.shortest_path_str = ""

    # --------------------------------------------------------

    def _new_node(self, x, y):
        if (x, y) in self.coord_to_id:
            return self.coord_to_id[(x, y)]
        nid = self.next_id
        self.next_id += 1
        self.coord_to_id[(x, y)] = nid
        self.nodes[nid] = Node(nid, x, y)
        return nid

    # ========================================================
    # MAIN STEP FUNCTION
    # ========================================================

    def step(self, input_str):
        if self.finished:
            return ""

        cur = self.path_stack[-1]
        node = self.nodes[cur]
        self.visited.add(cur)

        raw = (input_str or "").upper()
        is_goal = "E" in raw
        raw = raw.replace("E", "")

        dead = False

        # ---------- First-time node ----------
        if node.dirs is None:
            if raw == "U":
                node.dirs = []
                dead = True
            else:
                mapping = {"L": "left", "S": "straight", "R": "right"}
                order = ["L", "S", "R"]
                rels = [mapping[c] for c in order if c in raw]
                node.dirs = [turn_abs(self.orientation, r) for r in rels]

        if is_goal:
            self.goal = cur
            dead = True

        out = ""

        # ---------- DEAD END ----------
        if dead:
            out += self._backtrack()
            out += self._forward_once()

        # ---------- NORMAL ----------
        else:
            move = self._forward_once()
            if move:
                out += move
            else:
                out += self._backtrack()
                out += self._forward_once()

        # ---------- FINAL COMPLETION ----------
        if self._done_global():
            self.finished = True
            self.shortest_path_str = self.shortest_path()
            return out + "F"

        return out

    # ========================================================
    # FORWARD MOVE
    # ========================================================

    def _forward_once(self):
        cur = self.path_stack[-1]
        node = self.nodes[cur]

        if node.dirs is None:
            return ""

        for absdir in node.dirs:
            neigh = node.neigh.get(absdir)
            if neigh is None or neigh not in self.visited:
                rel = abs_to_rel(self.orientation, absdir)

                if rel != "straight":
                    self.orientation = turn_abs(self.orientation, rel)
                    out = SYMBOL[rel] + "S"
                else:
                    out = "S"

                self.x, self.y = move_fwd(self.x, self.y, self.orientation)

                nxt = self._new_node(self.x, self.y)
                node.neigh[absdir] = nxt
                self.nodes[nxt].neigh[(absdir + 2) % 4] = cur

                if nxt not in self.visited:
                    self.path_stack.append(nxt)

                return out
        return ""

    # ========================================================
    # BACKTRACK
    # ========================================================

    def _find_ancestor(self):
        for i in range(len(self.path_stack) - 1, -1, -1):
            node = self.nodes[self.path_stack[i]]
            child = self.path_stack[i + 1] if i + 1 < len(self.path_stack) else None
            for d in node.dirs or []:
                neigh = node.neigh.get(d)
                if neigh is None or (neigh != child and neigh not in self.visited):
                    return i
        return None

    def _backtrack(self):
        anc = self._find_ancestor()
        if anc is None:
            return ""

        out = ""
        for j in range(len(self.path_stack) - 1, anc, -1):
            u = self.path_stack[j]
            p = self.path_stack[j - 1]

            absdir = None
            for d, v in self.nodes[u].neigh.items():
                if v == p:
                    absdir = d
                    break

            rel = abs_to_rel(self.orientation, absdir)
            if rel != "straight":
                self.orientation = absdir
                out += SYMBOL[rel]
            out += "S"

            self.x, self.y = move_fwd(self.x, self.y, self.orientation)

        self.path_stack = self.path_stack[: anc + 1]
        return out

    # ========================================================
    # DONE CHECK
    # ========================================================

    def _done_global(self):
        if self.goal is None:
            return False
        for node in self.nodes.values():
            if node.dirs is None:
                return False
            for d in node.dirs:
                neigh = node.neigh.get(d)
                if neigh is None or neigh not in self.visited:
                    return False
        return True

    # ========================================================
    # SHORTEST PATH
    # ========================================================

    def shortest_path(self):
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

if __name__ == "__main__":
    sim = DFSSimulator()
    print(sim.step("S"))
    print(sim.step("LR"))
    print(sim.step("S"))
    print(sim.step("R"))
    print(sim.step("R"))
    print(sim.step("L"))
    print(sim.step("R"))
    print(sim.step("L"))
    print(sim.step("R"))
    print(sim.step("SR"))
    print(sim.step("E"))
    print(sim.step("S"))
    print(sim.step("S"))
    print(sim.step("R"))
                                        
    print(sim.step("LR"))   # prints F

    print("Shortest Path:", sim.shortest_path())

#!/usr/bin/env python3
"""
FULL Meshmerize Maze Simulator — PART 1 of 4
---------------------------------------------
Features:
- Global grid coordinate system
- Automatic loop detection
- Full DFS exploration with L→S→R priority
- Correct return-to-ancestor behavior
- Orientation-aware movement model (turn + straight)
- Backtracking and END-node logic
- BFS shortest path
- Verbose logs (Option A)
"""

from collections import deque

# ============================================================
# ORIENTATION & MOVEMENT HELPERS
# ============================================================

DIRS = ["N", "E", "S", "W"]    # 0=N,1=E,2=S,3=W

REL_TURNS = {
    "straight": 0,
    "right": 1,
    "uturn": 2,
    "left": 3
}

def turn_abs(current, rel):
    """Given absolute orientation and rel ('left','right','uturn','straight'),
    return new absolute orientation."""
    return (current + REL_TURNS[rel]) % 4

def move_fwd(x, y, o):
    """Move 30 cm forward along absolute orientation o."""
    if o == 0:    # North
        return x, y+1
    if o == 1:    # East
        return x+1, y
    if o == 2:    # South
        return x, y-1
    return x-1, y  # West

def abs_to_rel(current, target):
    """Convert absolute direction → relative direction."""
    diff = (target - current) % 4
    return ["straight", "right", "uturn", "left"][diff]

# ============================================================
# NODE CLASS
# ============================================================

class Node:
    def __init__(self, nid, x, y):
        self.id = nid
        self.x = x
        self.y = y
        self.dirs = None          # absolute dirs available
        self.neigh = {}           # abs_dir → node_id

# ============================================================
# SIMULATOR CORE
# ============================================================

class Simulator:
    def __init__(self):
        self.coord_to_id = {}
        self.nodes = {}
        self.next_id = 0

        # Robot starting state
        self.x = 0
        self.y = 0
        self.orientation = 0     # Facing North

        # Create start node
        start_id = self.new_node(0,0)
        self.start = start_id

        # DFS state
        self.path_stack = [start_id]
        self.visited = set()
        self.goal = None

        # Movement log
        self.log = []

    def new_node(self, x, y):
        """Create or fetch the node at (x,y)."""
        if (x, y) in self.coord_to_id:
            return self.coord_to_id[(x, y)]

        nid = self.next_id
        self.next_id += 1
        node = Node(nid, x, y)
        self.nodes[nid] = node
        self.coord_to_id[(x, y)] = nid

        print(f"  [DEBUG] Created Node {nid} at ({x},{y})")
        return nid
# ============================================================
# PART 2 — INPUT HANDLING, MOVEMENT ENGINE, DFS EXPLORATION
# ============================================================

    # --------------------------------------------------------
    # USER INPUT FOR DIRECTIONS
    # --------------------------------------------------------
    def prompt(self, nid):
        """
        Ask the user for L/S/R/UTURN/END unless this node already has
        stored dirs. If dirs exist → no prompt.
        Returns:
            abs_dirs  (list of absolute directions)
            dead_end  (bool)
            is_goal   (bool)
        """
        node = self.nodes[nid]
        orient_str = DIRS[self.orientation]

        # Already known → no prompt
        if node.dirs is not None:
            return node.dirs, False, False

        raw = input(
f"""
[Node {nid} @({node.x},{node.y}), Facing {orient_str}]
Enter: left/right/straight combos, or 'end', or 'uturn'
> """
        ).strip().lower()

        tokens = raw.split()
        is_goal = ("end" in tokens)
        if is_goal:
            tokens = [t for t in tokens if t != "end"]

        # Explicit dead-end
        if tokens == ["uturn"]:
            return [], True, is_goal

        # Extract L, S, R
        valid = {"left","straight","right"}
        order = {"left":0, "straight":1, "right":2}

        rels = sorted({t for t in tokens if t in valid}, key=lambda r: order[r])

        # Convert relative → absolute
        abs_dirs = [turn_abs(self.orientation, r) for r in rels]

        return abs_dirs, False, is_goal


    # --------------------------------------------------------
    # LOW-LEVEL PHYSICAL MOVEMENT COMMANDS
    # --------------------------------------------------------
    def execute_turn(self, rel):
        """Turn in place: left/right/uturn."""
        print(f"  Turn: {rel}")
        self.log.append(rel)
        self.orientation = turn_abs(self.orientation, rel)

    def execute_straight(self):
        """Move 30 cm forward."""
        print("  Move: straight")
        self.log.append("straight")
        self.x, self.y = move_fwd(self.x, self.y, self.orientation)

    def move_to(self, abs_dir):
        """
        Take the branch represented by absolute direction abs_dir.
        Behavior: turn if needed, then straight 30 cm.
        """
        rel = abs_to_rel(self.orientation, abs_dir)
        if rel != "straight":
            self.execute_turn(rel)
        self.execute_straight()


    # --------------------------------------------------------
    # DFS EXPLORATION LOOP
    # --------------------------------------------------------
    def explore(self):
        """
        Full DFS with:
            - automatic loop detection
            - L→S→R priority
            - correct physical movement
            - goal marking
            - backtracking
        """
        while True:
            current = self.path_stack[-1]
            node = self.nodes[current]
            self.visited.add(current)

            abs_dirs, dead, goal = self.prompt(current)

            # Store dirs if first-time visit
            if node.dirs is None:
                node.dirs = abs_dirs

            # If marked goal
            if goal:
                print(f">>> Goal marked at Node {current}")
                self.goal = current

            # Dead-end
            if dead:
                print(f"--- Dead-end at Node {current} ---")
                self.backtrack()
                if self.done():
                    return
                continue

            # Try each branch in stored absolute dirs order
            moved = False
            for absdir in node.dirs:
                neigh = node.neigh.get(absdir, None)

                # unexplored branch if:
                #   neighbor missing OR neighbor not visited
                if neigh is None or neigh not in self.visited:
                    print(
f"""
[Node {current} @({node.x},{node.y}), Facing {DIRS[self.orientation]}]
Taking branch: {abs_to_rel(self.orientation, absdir)} (abs={absdir})
"""
                    )

                    # Move physically
                    self.move_to(absdir)

                    # New node at new coordinate
                    nxt_id = self.new_node(self.x, self.y)

                    # Connect graph edges
                    node.neigh[absdir] = nxt_id
                    opp = (absdir + 2) % 4
                    self.nodes[nxt_id].neigh[opp] = current

                    # Loop detection
                    if nxt_id not in self.visited:
                        print(f"  Arrived at Node {nxt_id} (new)")
                        self.path_stack.append(nxt_id)
                    else:
                        print(f"  Arrived at Node {nxt_id} (revisit)")

                    moved = True
                    break

            # If no branches moved → must backtrack
            if not moved:
                print(f"[Node {current}] No unexplored branches → backtracking")
                self.backtrack()
                if self.done():
                    return
# ============================================================
# PART 3 — RETURN-TO-ANCESTOR ENGINE + BACKTRACKING + BFS
# ============================================================

    # --------------------------------------------------------
    # COMPUTE RETURN PATH TO NEAREST ANCESTOR WITH UNEXPLORED BRANCH
    # --------------------------------------------------------
    def compute_return_to_ancestor(self):
        """
        Find nearest ancestor in path_stack that still has an unexplored branch.
        Build the EXACT sequence of physical movement commands needed to get
        from current node back to that ancestor, respecting orientation.

        Returns:
            commands  (list of relative movement commands)
            anc_idx   (index of ancestor in path_stack)
        """
        stack = self.path_stack
        n = len(stack)

        anc_idx = None

        # -------- FIND NEAREST ANCESTOR WITH UNEXPLORED BRANCH --------
        for i in range(n - 1, -1, -1):
            nid = stack[i]
            node = self.nodes[nid]
            dirs = node.dirs or []

            # child along DFS path (the next node down the stack)
            child = stack[i+1] if i + 1 < n else None

            for absdir in dirs:
                neigh = node.neigh.get(absdir)
                # unexplored if:
                #   - neighbor missing
                #   - neighbor not visited
                #   - neighbor is not the child in DFS path
                if neigh is None:
                    anc_idx = i
                    break
                if neigh == child:
                    continue
                if neigh not in self.visited:
                    anc_idx = i
                    break
            if anc_idx is not None:
                break

        if anc_idx is None:
            return [], None

        # -------- BUILD RETURN COMMANDS (current → ancestor) --------
        commands = []
        orient = self.orientation

        # Walk backward in the stack from leaf → ancestor+1
        for j in range(n - 1, anc_idx, -1):
            u = stack[j]
            parent = stack[j - 1]

            # Find absolute direction from u → parent
            target_abs = None
            for absdir, neigh in self.nodes[u].neigh.items():
                if neigh == parent:
                    target_abs = absdir
                    break

            # If node stored parent→child direction instead, invert it
            if target_abs is None:
                for absdir, neigh in self.nodes[parent].neigh.items():
                    if neigh == u:
                        target_abs = (absdir + 2) % 4
                        break

            if target_abs is None:
                continue  # should not happen

            # Convert absolute direction → relative movement
            rel = abs_to_rel(orient, target_abs)
            commands.append(rel)

            # Orientation update:
            if rel != "straight":
                orient = target_abs

        return commands, anc_idx


    # --------------------------------------------------------
    # EXECUTE FULL BACKTRACK SEQUENCE
    # --------------------------------------------------------
    def backtrack(self):
        """
        Robot must:
        1. Compute the EXACT physical sequence needed to return to ancestor.
        2. Execute the sequence: turns + straights.
        3. Remove intermediate nodes from path_stack.
        """
        cmds, anc_idx = self.compute_return_to_ancestor()

        # No ancestor found → final unwinding (root only)
        if anc_idx is None:
            while len(self.path_stack) > 1:
                cur = self.path_stack[-1]
                parent = self.path_stack[-2]
                print(f"  Backtracking from Node {cur} → Node {parent}")

                self.execute_turn("uturn")
                self.execute_straight()

                self.path_stack.pop()
            return

        # Execute return commands
        anc_id = self.path_stack[anc_idx]
        print(f"  Returning to ancestor Node {anc_id} via: {cmds}")

        for cmd in cmds:
            if cmd == "straight":
                self.execute_straight()
            else:
                self.execute_turn(cmd)
                self.execute_straight()

        # Remove nodes from stack until reaching ancestor
        while len(self.path_stack) - 1 > anc_idx:
            popped = self.path_stack.pop()

        print(f"  Arrived at ancestor Node {anc_id} @({self.nodes[anc_id].x},{self.nodes[anc_id].y}) Facing {DIRS[self.orientation]}")


    # --------------------------------------------------------
    # DFS COMPLETION CHECK
    # --------------------------------------------------------
    def done(self):
        """Stop when root has no unexplored branches left."""
        if len(self.path_stack) > 1:
            return False

        root = self.path_stack[0]
        node = self.nodes[root]

        if node.dirs is None:
            return False

        for absdir in node.dirs:
            neigh = node.neigh.get(absdir)
            if neigh is None or neigh not in self.visited:
                return False

        return True


    # --------------------------------------------------------
    # BFS SHORTEST PATH AFTER FULL DFS
    # --------------------------------------------------------
    def shortest_path(self):
        if self.goal is None:
            print("\nNo goal node. Cannot compute shortest path.")
            return

        start = self.start
        goal = self.goal
        q = deque([start])
        prev = {start: None}

        while q:
            u = q.popleft()
            if u == goal:
                break
            for absdir, v in self.nodes[u].neigh.items():
                if v not in prev:
                    prev[v] = u
                    q.append(v)

        if goal not in prev:
            print("Goal unreachable.")
            return

        # Reconstruct node path
        path = []
        cur = goal
        while cur is not None:
            path.append(cur)
            cur = prev[cur]
        path.reverse()

        print("\n=== SHORTEST PATH ===")
        print("Nodes:", " → ".join(map(str, path)))

        # Convert to relative movement commands
        cmds = []
        orient = 0  # start facing North

        for i in range(len(path) - 1):
            u = self.nodes[path[i]]
            v = self.nodes[path[i+1]]

            # Determine absolute direction
            if v.x == u.x and v.y == u.y + 1:
                absdir = 0
            elif v.x == u.x + 1 and v.y == u.y:
                absdir = 1
            elif v.x == u.x and v.y == u.y - 1:
                absdir = 2
            else:
                absdir = 3

            rel = abs_to_rel(orient, absdir)
            cmds.append(rel)
            orient = absdir

        print("Commands:", ", ".join(cmds), ", end")
# ============================================================
# PART 4 — MAIN PROGRAM + ENTRY POINT
# ============================================================

def main():
    print("==============================================")
    print("        FULL MESHMERIZE MAZE SIMULATOR        ")
    print("==============================================")
    print("\nControls:")
    print("  • Type: left / right / straight")
    print("  • Combinations: left right, left straight, straight right, etc.")
    print("  • Type 'uturn' for dead-end")
    print("  • Type 'end' to mark the goal (DFS continues)")
    print("  • Robot uses real turning + moving (turn then straight)")
    print("  • Orientation and grid coordinates are always tracked\n\n")

    sim = Simulator()
    sim.explore()

    print("\n==============================================")
    print("           EXPLORATION COMPLETED")
    print("==============================================")
    print("\nTraversal Log (movement commands executed):")
    print(", ".join(sim.log))

    print("\n==============================================")
    print("          SHORTEST PATH (BFS RESULT)")
    print("==============================================")
    sim.shortest_path()


# ------------------------------------------------------------
# Execute when run as script
# ------------------------------------------------------------
if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
Maze Exploration Simulator - CLI (iterative, with immediate return & next-move execution)

Features & behaviors:
- Interactive exploration of a maze (junctions every 30 cm).
- DFS exploration (implemented iteratively with an explicit stack).
- Maintains robot orientation (cardinal: north/east/south/west).
- When a dead-end occurs (user types 'uturn' alone OR there are no unexplored branches),
  the simulator computes, prints, AND executes the relative commands to return to the
  nearest ancestor node that still has an unexplored branch. It then immediately takes
  that unexplored branch — the command for that branch is computed relative to the
  robot's orientation after returning.
- When the user types 'end' at a node, that node is recorded as the goal. The simulator
  also immediately computes/prints/executes the return to the nearest ancestor with an
  unexplored branch and takes the next unexplored branch as described above.
- After full exploration is finished, prints a traversal log (all executed commands)
  and computes the shortest path from start -> goal using BFS (edges equal weight).
- Commands: left/right/straight/uturn are always relative to the robot's current orientation.
- Each 'straight' move equals one edge (30 cm).
- Ready to be extended: placeholder comments show where IMU/encoder/motor calls can be injected.

Usage:
At each node prompt, enter tokens separated by spaces. Valid tokens (case-insensitive):
  left, right, straight, uturn, end
- Example inputs:
    left right
    straight
    end
    uturn

Notes:
- The script assigns unique numeric node ids starting at 0 for the start node.
- Orientation is stored as 0..3 mapping to north/east/south/west (start = north).
"""

from collections import deque

# Cardinal directions: 0=north,1=east,2=south,3=west
DIRECTIONS = ['north', 'east', 'south', 'west']
# Relative -> clockwise 90-degree steps (straight=0, right=1, uturn=2, left=3)
RELATIVE_TURNS = {'straight': 0, 'right': 1, 'uturn': 2, 'left': 3}

def rel_to_abs(current_orientation, rel):
    return (current_orientation + RELATIVE_TURNS[rel]) % 4

def abs_to_rel(current_orientation, target_abs):
    diff = (target_abs - current_orientation) % 4
    if diff == 0:
        return 'straight'
    elif diff == 1:
        return 'right'
    elif diff == 2:
        return 'uturn'
    elif diff == 3:
        return 'left'
    else:
        return 'straight'

class MazeExplorer:
    def __init__(self):
        # graph[node] = { abs_dir: neighbor_node_id, '_dirs': [abs_dirs_list] }
        self.graph = {}
        self.next_node = 0
        self._create_node()  # start node 0
        self._input_done = set()
        self.visited = set()
        self.traversal_log = []  # executed relative commands (strings)
        self.orientation = 0  # current absolute orientation during exploration (0 = north)
        self.goal_node = None

    def _create_node(self):
        nid = self.next_node
        self.next_node += 1
        self.graph[nid] = {}
        return nid

    def add_edge(self, u, abs_dir, v):
        self.graph[u][abs_dir] = v
        opp = (abs_dir + 2) % 4
        self.graph[v][opp] = u

    def prompt_node_input(self, node_id):
        raw = input(f"[Node {node_id}] Enter directions (e.g. 'left right', 'straight', 'uturn', 'end'): ")
        tokens = raw.strip().lower().split()
        if not tokens:
            return [], False, False
        end_flag = False
        if 'end' in tokens:
            end_flag = True
            tokens = [t for t in tokens if t != 'end']
        # If 'uturn' alone -> dead-end
        if 'uturn' in tokens and len(tokens) == 1:
            return [], True, end_flag
        # Keep consistent order left -> straight -> right
        order_priority = {'left': 0, 'straight': 1, 'right': 2}
        rels = [t for t in tokens if t in RELATIVE_TURNS and t != 'uturn']
        rels = sorted(dict.fromkeys(rels), key=lambda x: order_priority.get(x, 10))  # unique, ordered
        abs_dirs = []
        for r in rels:
            a = rel_to_abs(self.orientation, r)
            if a not in abs_dirs:
                abs_dirs.append(a)
        return abs_dirs, False, end_flag

    def _has_unexplored_branch(self, node_id, exclude_child=None):
        """Return True if node_id has at least one direction leading to an unexplored neighbor
           (or a declared direction without a created neighbor). exclude_child is a node id
           that should be considered the child along the current path (so it's ignored)."""
        dirs = self.graph[node_id].get('_dirs', [])
        for d in dirs:
            neigh = self.graph[node_id].get(d)
            if neigh is None:
                return True
            if neigh == exclude_child:
                continue
            if neigh not in self.visited:
                return True
        return False

    def compute_return_to_nearest_unexplored(self, path_stack, current_orientation):
        """
        Given path_stack (list from start ... current_node) and current orientation at
        current node, find the nearest ancestor index that has an unexplored branch.
        Return (commands_list, ancestor_idx). commands_list are relative commands to execute
        from the current node to reach that ancestor (ordered from current -> ancestor).
        If no such ancestor, returns ([], None).
        """
        # path_stack: [n0, n1, ..., nk] where nk is current node
        n = len(path_stack)
        if n == 0:
            return [], None
        # Search ancestors from current up to root
        anc_idx = None
        for i in range(n - 1, -1, -1):
            node = path_stack[i]
            # The child along the stack (towards current) is path_stack[i+1] if exists
            child = path_stack[i+1] if i+1 < n else None
            if self._has_unexplored_branch(node, exclude_child=child):
                anc_idx = i
                break
        if anc_idx is None:
            return [], None

        # Build relative command sequence from current node back up to ancestor
        commands = []
        orient = current_orientation
        # walk from current index down to anc_idx+1; for each step determine relative command to move to parent
        for j in range(n - 1, anc_idx, -1):
            u = path_stack[j]     # current
            parent = path_stack[j - 1]  # parent node to move to
            # find absolute direction from u -> parent
            found = False
            for abs_d, neigh in self.graph[u].items():
                if abs_d == '_dirs':
                    continue
                if neigh == parent:
                    target_abs = abs_d
                    found = True
                    break
            if not found:
                # fallback: try to locate parent->u and invert
                target_abs = None
                for abs_d, neigh in self.graph[parent].items():
                    if abs_d == '_dirs':
                        continue
                    if neigh == u:
                        target_abs = (abs_d + 2) % 4
                        break
                if target_abs is None:
                    # if we cannot determine, skip (shouldn't happen)
                    continue
            # compute relative command given current orient
            rel = abs_to_rel(orient, target_abs)
            commands.append(rel)
            # update orientation as if we executed that move
            orient = target_abs
        return commands, anc_idx

    def find_next_unexplored_neighbor(self, node_id, exclude_child=None):
        """Return (abs_dir, neighbor_node_id) for the first unexplored branch at node_id
           excluding the branch that goes to exclude_child (child along current path)."""
        dirs = self.graph[node_id].get('_dirs', [])
        # Ensure order left, straight, right relative to node orientation when exploring is enforced
        for d in dirs:
            neigh = self.graph[node_id].get(d)
            if neigh is None:
                # a declared direction with no created neighbor => unexplored
                # create new neighbor
                newn = self._create_node()
                self.add_edge(node_id, d, newn)
                return d, newn
            if neigh == exclude_child:
                continue
            if neigh not in self.visited:
                return d, neigh
        return None, None

    def execute_rel_command(self, rel):
        """Append a relative command to traversal log and update absolute orientation accordingly.
           This function is where motor calls / IMU checks would be placed in real robot code."""
        # Placeholder: insert encoder/IMU/motor control here
        self.traversal_log.append(rel)
        # Update orientation to the absolute direction we moved into
        self.orientation = rel_to_abs(self.orientation, rel)
        # Note: moving 'straight' keeps orientation same (rel_to_abs implements that)

    def explore(self):
        """Iterative DFS exploration using an explicit stack."""
        start = 0
        path_stack = [start]
        self.visited.add(start)

        # Prompt for start node first
        abs_dirs, is_dead_end, is_goal = self.prompt_node_input(start)
        self.graph[start]['_dirs'] = abs_dirs.copy()
        # Create neighbors for listed directions
        for d in abs_dirs:
            if d not in self.graph[start]:
                newn = self._create_node()
                self.add_edge(start, d, newn)
        if is_goal:
            self.goal_node = start
            # compute immediate return (if any) and execute
            cmds, anc_idx = self.compute_return_to_nearest_unexplored(path_stack, self.orientation)
            if anc_idx is not None:
                print(f"\n>>> Goal reached at Node {start}. Immediate return commands to nearest unexplored ancestor:")
                print(", ".join(cmds) if cmds else "(already at ancestor)")
                # execute commands
                for c in cmds:
                    self.execute_rel_command(c)
                # truncate path stack to ancestor
                path_stack = path_stack[:anc_idx+1]
                # then attempt to take the next unexplored neighbor from that ancestor
                abs_dir, neigh = self.find_next_unexplored_neighbor(path_stack[-1], exclude_child=None)
                if abs_dir is not None:
                    rel = abs_to_rel(self.orientation, abs_dir)
                    print(f">>> Taking next unexplored branch from Node {path_stack[-1]}: {rel} (relative)")
                    self.execute_rel_command(rel)
                    # push neighbor and mark visited
                    path_stack.append(neigh)
                    self.visited.add(neigh)
                    # prompt for that new node's input in next loop
                else:
                    print(">>> No unexplored branches found after returning from goal.")
        # main loop
        while path_stack:
            current = path_stack[-1]
            # If we haven't prompted inputs for current node yet, do it
            if current not in self._input_done:
                abs_dirs, is_dead_end, is_goal = self.prompt_node_input(current)
                self._input_done.add(current)
                self.graph[current]['_dirs'] = abs_dirs.copy()
                for d in abs_dirs:
                    if d not in self.graph[current]:
                        newn = self._create_node()
                        self.add_edge(current, d, newn)
                if is_goal:
                    self.goal_node = current
                    # compute immediate return to nearest ancestor with unexplored branch
                    cmds, anc_idx = self.compute_return_to_nearest_unexplored(path_stack, self.orientation)
                    if anc_idx is not None:
                        print(f"\n>>> Goal reached at Node {current}. Immediate return commands to nearest unexplored ancestor:")
                        print(", ".join(cmds) if cmds else "(already at ancestor)")
                        # execute commands
                        for c in cmds:
                            self.execute_rel_command(c)
                        # truncate path stack
                        path_stack = path_stack[:anc_idx+1]
                        # after return, automatically take next unexplored branch (if any)
                        abs_dir, neigh = self.find_next_unexplored_neighbor(path_stack[-1], exclude_child=None)
                        if abs_dir is not None:
                            rel = abs_to_rel(self.orientation, abs_dir)
                            print(f">>> Taking next unexplored branch from Node {path_stack[-1]}: {rel} (relative)")
                            self.execute_rel_command(rel)
                            path_stack.append(neigh)
                            self.visited.add(neigh)
                            continue  # continue exploring from the new neighbor
                        else:
                            print(">>> No unexplored branches found after returning from goal.")
                    else:
                        print(f">>> Goal reached at Node {current}. No ancestor with unexplored branches found.")
                if is_dead_end:
                    # Dead-end explicitly marked (uturn). Compute and execute return.
                    cmds, anc_idx = self.compute_return_to_nearest_unexplored(path_stack, self.orientation)
                    if anc_idx is not None:
                        print(f"\n>>> Dead-end at Node {current} (uturn). Returning to ancestor Node {path_stack[anc_idx]}.")
                        print("Return commands: " + ", ".join(cmds))
                        for c in cmds:
                            self.execute_rel_command(c)
                        # truncate path stack to ancestor
                        path_stack = path_stack[:anc_idx+1]
                        # immediately take the next unexplored branch from that ancestor
                        abs_dir, neigh = self.find_next_unexplored_neighbor(path_stack[-1], exclude_child=None)
                        if abs_dir is not None:
                            rel = abs_to_rel(self.orientation, abs_dir)
                            print(f">>> Taking next unexplored branch from Node {path_stack[-1]}: {rel} (relative)")
                            self.execute_rel_command(rel)
                            path_stack.append(neigh)
                            self.visited.add(neigh)
                            continue
                        else:
                            # no unexplored at ancestor (weird) - loop continues and will search further ancestors
                            continue
                    else:
                        # no ancestor with unexplored (this can happen if everything is explored)
                        print(">>> Dead-end and nothing unexplored remains. Ending exploration.")
                        break

            # At this point, current node has its '_dirs' set (created if necessary).
            # Find next unexplored neighbor at current (ignore parent in path_stack)
            parent = path_stack[-2] if len(path_stack) >= 2 else None
            abs_dir, neigh = self.find_next_unexplored_neighbor(current, exclude_child=parent)
            if abs_dir is not None:
                # Move into that neighbor
                rel = abs_to_rel(self.orientation, abs_dir)
                print(f">>> From Node {current} taking branch: {rel} (relative) -> Node {neigh}")
                self.execute_rel_command(rel)
                path_stack.append(neigh)
                self.visited.add(neigh)
                continue
            else:
                # no unexplored branches at current -> implicit dead-end/backtrack
                # compute return to nearest ancestor with unexplored branch
                cmds, anc_idx = self.compute_return_to_nearest_unexplored(path_stack, self.orientation)
                if anc_idx is None:
                    # nothing left to explore anywhere
                    print(">>> No unexplored branches remain. Exploration complete.")
                    break
                # If we are already at an ancestor (anc_idx == len(path_stack)-1) there is an unexplored branch here,
                # but find_next_unexplored_neighbor should have found it earlier. So anc_idx < len(path_stack)-1.
                print(f">>> No unexplored at Node {current}. Returning to ancestor Node {path_stack[anc_idx]} using commands: " + ", ".join(cmds))
                for c in cmds:
                    self.execute_rel_command(c)
                # truncate path_stack
                path_stack = path_stack[:anc_idx+1]
                # immediately take next unexplored branch from ancestor
                abs_dir2, neigh2 = self.find_next_unexplored_neighbor(path_stack[-1], exclude_child=None)
                if abs_dir2 is not None:
                    rel2 = abs_to_rel(self.orientation, abs_dir2)
                    print(f">>> From Node {path_stack[-1]} immediately taking: {rel2} -> Node {neigh2}")
                    self.execute_rel_command(rel2)
                    path_stack.append(neigh2)
                    self.visited.add(neigh2)
                    continue
                else:
                    # No unexplored found even at ancestor (shouldn't happen) — loop again
                    continue

    def compute_shortest_path(self):
        """After exploration finishes, compute BFS shortest path start->goal and return (commands, node_list)."""
        if self.goal_node is None:
            print("\nNo goal ('end') was entered during exploration.")
            return None
        start, goal = 0, self.goal_node
        q = deque([start])
        prev = {start: None}
        while q:
            u = q.popleft()
            if u == goal:
                break
            for ad, neigh in self.graph[u].items():
                if ad == '_dirs':
                    continue
                if neigh not in prev:
                    prev[neigh] = u
                    q.append(neigh)
        if goal not in prev:
            print("\nGoal node not reachable from start (unexpected).")
            return None
        # reconstruct node path
        path = []
        cur = goal
        while cur is not None:
            path.append(cur)
            cur = prev[cur]
        path.reverse()
        # Convert to relative commands assuming start orientation = north (0)
        cmds = []
        orientation = 0
        for i in range(len(path)-1):
            u = path[i]
            v = path[i+1]
            # find abs_dir from u to v
            found = False
            for ad, neigh in self.graph[u].items():
                if ad == '_dirs':
                    continue
                if neigh == v:
                    target_abs = ad
                    found = True
                    break
            if not found:
                # fallback attempt (should not happen)
                target_abs = orientation
            rel = abs_to_rel(orientation, target_abs)
            cmds.append(rel)
            orientation = target_abs
        return cmds, path

    def run(self):
        print("=== Maze Explorer (iterative DFS) ===")
        print("Start at Node 0, starting orientation = north.")
        print("Enter directions at each node (left/right/straight). Use 'uturn' to mark dead-end; 'end' to mark goal.")
        self.explore()
        print("\n--- Exploration finished ---")
        print("Traversal log (all executed relative commands):")
        if self.traversal_log:
            print(", ".join(self.traversal_log))
        else:
            print("(no commands executed)")

        sp = self.compute_shortest_path()
        if sp:
            cmds, nodes = sp
            print("\nShortest path from start to goal (relative commands from starting orientation):")
            print("Commands: " + (", ".join(cmds) if cmds else "(already at goal)") + ", end")
            print("Nodes: " + " -> ".join(str(n) for n in nodes))
        else:
            print("\nNo shortest path computed.")

if __name__ == "__main__":
    explorer = MazeExplorer()
    explorer.run()

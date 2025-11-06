#!/usr/bin/env python3
# Trémaux-modified test_dfs.py
# I/O and debug messages kept identical to original file; traversal strategy replaced with Trémaux's algorithm.

from collections import namedtuple, defaultdict, deque

# Node structure with logical coordinates and orientation
Node = namedtuple("Node", ["id", "parent", "move_from_parent", "options", "next_idx", "orientation", "x", "y"])

ALLOWED = {"left", "right", "straight"}
SPECIAL = {"end", "blank", "quit"}

DIR_TO_LET = {"left": "L", "right": "R", "straight": "S"}
REVERSE_LET = {"L": "R", "R": "L", "S": "S"}
DIRS = ["N", "E", "S", "W"]
DIR_DELTAS = {"N": (0, 1), "E": (1, 0), "S": (0, -1), "W": (-1, 0)}


def read_junction_input(node_id):
    while True:
        s = input(f"[Node {node_id}] Enter directions (e.g. 'left right', 'straight', 'end', 'blank'): ").strip().lower()
        if not s:
            print("[DEBUG] Empty input — try again.")
            continue
        if s in SPECIAL:
            print(f"[DEBUG] Special input received: {s}")
            return s
        tokens = s.split()
        if all(tok in ALLOWED for tok in tokens):
            seen = set()
            ordered = [t for t in tokens if not (t in seen or seen.add(t))]
            print(f"[DEBUG] Parsed directions for Node {node_id}: {ordered}")
            return ordered
        print("[DEBUG] Invalid input. Allowed examples: 'left', 'right', 'straight', 'left right', 'end', 'blank'.")


def move_letter(token):
    return DIR_TO_LET[token]


def rotate_direction(ori, move_letter):
    idx = DIRS.index(ori)
    if move_letter == 'L':
        return DIRS[(idx - 1) % 4]
    if move_letter == 'R':
        return DIRS[(idx + 1) % 4]
    return ori


def opposite_orientation(ori):
    return DIRS[(DIRS.index(ori) + 2) % 4]


def reverse_move(letter):
    return REVERSE_LET.get(letter, '?' )


def current_path_moves(stack):
    return [n.move_from_parent for n in stack[1:]]


def pretty_moves(moves):
    return " ".join(moves) if moves else "(start)"


def compute_relative_action(node_ori, current_ori, option_token):
    """Compute correct relative movement (L/R/S) given stored node orientation and robot’s current physical facing."""
    wanted_letter = move_letter(option_token)
    desired_global = rotate_direction(node_ori, wanted_letter)
    if desired_global == current_ori:
        return desired_global, 'S', 'Straight'
    if rotate_direction(current_ori, 'R') == desired_global:
        return desired_global, 'R', 'Right'
    if rotate_direction(current_ori, 'L') == desired_global:
        return desired_global, 'L', 'Left'
    return desired_global, 'U', 'U-turn'


def backtrack_to_node_with_unexplored(stack, moves_to_end, exploration_moves):
    """
    Handles backtracking from END/BLANK:
    - Performs a single U-turn at the dead-end.
    - Physically reverses along the path to the nearest node with unexplored options.
    - Correctly computes the final robot orientation (for relative-turn logic).
    """
    target_idx = None
    for i in range(len(stack) - 1, -1, -1):
        if stack[i].next_idx < len(stack[i].options):
            target_idx = i
            break
    if target_idx is None:
        target_idx = 0

    # reverse segment from that node to current end
    slice_start = target_idx
    reversed_segment = []
    if slice_start < len(moves_to_end):
        segment = moves_to_end[slice_start:]
        reversed_segment = [reverse_move(m) for m in reversed(segment)]

    print("Performing U-turn to return.")
    exploration_moves.append('U')

    # simulate U-turn then physical backtracking
    rev_seq_print = []
    for rev in reversed_segment:
        if stack:
            stack.pop()
        exploration_moves.append(rev)
        rev_seq_print.append(rev)

    if rev_seq_print:
        print("[DEBUG] Returning via (reversed moves):", " ".join(rev_seq_print))
    else:
        print("[DEBUG] No intermediate nodes to pop; returned to same node.")

    # compute correct physical orientation upon returning to target node
    if stack:
        top = stack[-1]
        if target_idx < len(moves_to_end):
            first_forward_move_from_top = moves_to_end[target_idx]
            out_dir = rotate_direction(top.orientation, first_forward_move_from_top)
            current_ori = opposite_orientation(out_dir)
        else:
            current_ori = top.orientation
        print(f"[DEBUG] Backtracked to Node {top.id} with physical orientation {current_ori}")
        print(f"[DEBUG] Node {top.id} original stored orientation: {top.orientation}")
        print(f"[DEBUG] Robot physically facing: {current_ori}")
        return top, current_ori

    return None, 'N'


def node_signature_from_options(options, incoming_global_orientation):
    return (tuple(sorted(options)), incoming_global_orientation)


def main():
    # Trémaux bookkeeping: undirected edge marks and adjacency for BFS later
    edges = dict()  # frozenset({u,v}) -> mark count
    adj = defaultdict(list)  # adjacency (undirected)

    def inc_edge(u, v):
        key = frozenset({u, v})
        edges[key] = edges.get(key, 0) + 1
        if v not in adj[u]:
            adj[u].append(v)
        if u not in adj[v]:
            adj[v].append(u)

    def get_edge_mark(u, v):
        return edges.get(frozenset({u, v}), 0)

    # map of (x,y,orientation) -> node_id to detect revisits at same pose
    coord_map = dict()

    node_counter = 0
    start_options = read_junction_input(node_counter)
    if start_options == "quit":
        return
    if start_options == "end":
        print("Start is the end. Nothing to explore.\nExploration moves: (none)")
        return
    if start_options == "blank":
        print("Start is blank (dead-end). Nothing to explore.")
        return

    start_options = start_options if isinstance(start_options, list) else [start_options]
    root = Node(id=node_counter, parent=None, move_from_parent=None, options=start_options,
                next_idx=0, orientation='N', x=0, y=0)
    stack = [root]
    coord_map[(root.x, root.y, root.orientation)] = root.id
    node_counter += 1

    visited_nodes_sequence = [root.id]
    exploration_moves = []
    shortest_moves = None
    min_len = None
    goal_node_id = None

    signature_map = defaultdict(list)
    root_sig = node_signature_from_options(root.options, root.orientation)
    signature_map[root_sig].append((None, root.id))

    print("\n--- DFS exploration started ---")
    print("Start node id:", root.id)
    print("Start options:", root.options)
    print("------------------------------\n")

    while stack:
        cur = stack[-1]
        print(f"[DEBUG] At Node {cur.id} | Options: {cur.options} | Next index: {cur.next_idx} | Orientation: {cur.orientation} | Coords: ({cur.x},{cur.y})")

        # --- Trémaux selection logic (replaces naive DFS 'take next_idx' rule) ---
        # Build candidate lists for this node based on edge marks:
        candidates_zero = []  # unmarked edges (count==0)
        candidates_one = []   # single-mark edges (count==1)
        # Consider all options (not only next_idx), but keep original option order
        for idx in range(0, len(cur.options)):
            token = cur.options[idx]
            mv = move_letter(token)
            child_ori = rotate_direction(cur.orientation, mv)
            dx, dy = DIR_DELTAS[child_ori]
            child_x, child_y = cur.x + dx, cur.y + dy
            existing_id = coord_map.get((child_x, child_y, child_ori))
            if existing_id is not None:
                cnt = get_edge_mark(cur.id, existing_id)
            else:
                cnt = 0
            entry = (idx, token, existing_id, child_x, child_y, child_ori)
            if cnt == 0:
                candidates_zero.append(entry)
            elif cnt == 1:
                candidates_one.append(entry)

        chosen = None
        if candidates_zero:
            chosen = candidates_zero[0]  # prefer unmarked edge (Trémaux)
        elif candidates_one:
            chosen = candidates_one[0]   # else prefer single-mark
        # else chosen remains None -> perform backtrack as before

        if chosen:
            idx, token, existing_id, child_x, child_y, child_ori = chosen
            print(f"[DEBUG] Trying option '{token}' at Node {cur.id}")
            # preserve old behavior of next_idx but advance it past the chosen index
            updated = Node(cur.id, cur.parent, cur.move_from_parent,
                           cur.options, max(cur.next_idx, idx) + 1, cur.orientation, cur.x, cur.y)
            stack[-1] = updated

            mv = move_letter(token)
            exploration_moves.append(mv)

            # Determine child id: if existing pose known, reuse; else assign new id
            if existing_id is not None:
                child_id = existing_id
                # mark the traversal
                inc_edge(cur.id, child_id)
                print(f"[DEBUG] Moving {mv} from Node {cur.id} \u2192 Node {child_id} | Child orientation: {child_ori}, Coords: ({child_x},{child_y})")
                # Try to locate an existing Node object in stack or signature_map; otherwise create placeholder
                child_node_obj = None
                # Search stack first (recent)
                for n in stack:
                    if n.id == child_id:
                        child_node_obj = n
                        break
                if child_node_obj is None:
                    # If it exists in coord_map but not as a Node object on stack, we didn't store its options (rare).
                    # Create a placeholder terminal-like node to avoid re-prompting (keeps I/O identical).
                    child_node_obj = Node(child_id, cur.id, mv, [], 0, child_ori, child_x, child_y)
                stack.append(child_node_obj)
                visited_nodes_sequence.append(child_id)

                # If node has no options stored (terminal/placeholder), do terminal backtrack sequence
                if not child_node_obj.options:
                    moves_to_end = current_path_moves(stack)
                    print(f"[DEBUG] Path to terminal (moves): {pretty_moves(moves_to_end)}")
                    target_node, current_ori = backtrack_to_node_with_unexplored(stack, moves_to_end, exploration_moves)
                    if target_node:
                        print(f"Reached Node {target_node.id}. Continuing DFS.")
                        if target_node.next_idx < len(target_node.options):
                            next_token = target_node.options[target_node.next_idx]
                            _, _, rel_text = compute_relative_action(target_node.orientation, current_ori, next_token)
                            print(f"Reached Node {target_node.id}. Previously unvisited path: {next_token.capitalize()}. Performing {rel_text} to explore it.")
                    else:
                        print("Reached root after backtracking.")
                continue

            # NEW child: prompt once like old code
            child_id = node_counter
            node_counter += 1
            print(f"[DEBUG] Moving {mv} from Node {cur.id} → Node {child_id} | Child orientation: {child_ori}, Coords: ({child_x},{child_y})")
            inc_edge(cur.id, child_id)  # mark the forward traversal
            ans = read_junction_input(child_id)
            if ans == "quit":
                return
            visited_nodes_sequence.append(child_id)

            if ans in ("blank", "end"):
                print(f"[DEBUG] Node {child_id} reported {ans.upper()} (terminal). Treating like END for backtracking.")
                child_node = Node(child_id, cur.id, mv, [], 0, child_ori, child_x, child_y)
                stack.append(child_node)
                coord_map[(child_x, child_y, child_ori)] = child_id
                moves_to_end = current_path_moves(stack)
                print(f"[DEBUG] Path to terminal (moves): {pretty_moves(moves_to_end)}")
                if ans == "end":
                    goal_node_id = child_id
                    if (min_len is None) or (len(moves_to_end) < min_len):
                        min_len = len(moves_to_end)
                        shortest_moves = moves_to_end.copy()
                        print("[DEBUG] New shortest path saved.")
                sig = node_signature_from_options([], child_ori)
                signature_map[sig].append((cur.id, child_id))
                target_node, current_ori = backtrack_to_node_with_unexplored(stack, moves_to_end, exploration_moves)
                if target_node:
                    print(f"Reached Node {target_node.id}. Continuing DFS.")
                    if target_node.next_idx < len(target_node.options):
                        next_token = target_node.options[target_node.next_idx]
                        _, _, rel_text = compute_relative_action(target_node.orientation, current_ori, next_token)
                        print(f"Reached Node {target_node.id}. Previously unvisited path: {next_token.capitalize()}. Performing {rel_text} to explore it.")
                else:
                    print("Reached root after backtracking.")
                continue

            # Regular new non-terminal node
            child_options = ans
            sig = node_signature_from_options(child_options, child_ori)
            seen_entries = signature_map.get(sig, [])
            seen_from_same_parent = any(parent_id == cur.id for (parent_id, _) in seen_entries)

            if seen_from_same_parent:
                print(f"[DEBUG] Detected previously created child for signature {sig} from same parent {cur.id}. Skipping duplicate.")
                print("Performing U-turn to return.")
                exploration_moves.append('U')
                rev = reverse_move(mv)
                exploration_moves.append(rev)
                print(f"[DEBUG] Returning via: {rev}")
                continue

            signature_map[sig].append((cur.id, child_id))
            print(f"[DEBUG] Adding Node {child_id} | Options: {child_options} | Orientation: {child_ori}, Coords: ({child_x},{child_y})")
            child_node = Node(child_id, cur.id, mv, child_options, 0, child_ori, child_x, child_y)
            stack.append(child_node)
            coord_map[(child_x, child_y, child_ori)] = child_id
            continue

        else:
            # No Trémaux candidates -> same backtrack behavior as original DFS code
            popped = stack.pop()
            if stack:
                reversed_mv = reverse_move(popped.move_from_parent)
                print(f"[DEBUG] No more options at Node {popped.id}. Backtracking → Node {stack[-1].id} | Step: {reversed_mv} + U")
                # mark the reverse traversal for Trémaux as well
                inc_edge(stack[-1].id, popped.id)
                exploration_moves.append(reversed_mv)
                exploration_moves.append('U')
                print("Performing small U-turn to re-align while backtracking.")
                print(f"Reached Node {stack[-1].id}. Continuing DFS.")
            else:
                print(f"[DEBUG] Finished exploring root node {popped.id}. DFS complete.")

    print("\n=== EXPLORATION COMPLETE ===")
    print("Nodes visited (in order):")
    print(" -> ".join(str(n) for n in visited_nodes_sequence))
    print("\nFull exploration moves (including U-turn and reversed return moves):")
    print(pretty_moves(exploration_moves))
    if shortest_moves is not None:
        print("\nShortest path found (moves from start to end):")
        print(pretty_moves(shortest_moves))
        print(f"(length = {len(shortest_moves)} moves)")
    else:
        print("\nNo 'end' (goal) was reported during exploration.")
    # Extra line to close format exactly as before
    print("============================\n")


if __name__ == "__main__":
    main()

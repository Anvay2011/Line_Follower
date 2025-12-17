#include <Arduino.h>

#define MAX_NODES 300
#define MAX_STACK 300
#define INF 1000000000

// Directions: 0=N,1=E,2=S,3=W
const int STRAIGHT = 0;
const int RIGHT    = 1;
const int UTURN    = 2;
const int LEFT     = 3;

int REL_TURNS[4] = {0,1,2,3}; // straight,right,uturn,left

char REL_TO_LET(int rel) {
  if (rel == LEFT) return 'L';
  if (rel == RIGHT) return 'R';
  return 'S';
}

int turn_abs(int current, int rel) {
  return (current + rel) % 4;
}

int abs_to_rel(int current, int target) {
  return (target - current + 4) % 4;
}

void move_fwd(int &x, int &y, int o, int steps = 1) {
  if (o == 0) y += steps;
  else if (o == 1) x += steps;
  else if (o == 2) y -= steps;
  else x -= steps;
}

int abs_dir_from_delta(int dx, int dy) {
  if (dx == 0 && dy == 0) return -1;
  if (abs(dx) >= abs(dy)) {
    if (dx > 0) return 1;
    if (dx < 0) return 3;
    return (dy > 0) ? 0 : 2;
  } else {
    return (dy > 0) ? 0 : 2;
  }
}

// ---------------- Node ----------------
struct Node {
  int x, y;
  bool hasDirs;
  int dirCount;
  int dirList[3];               // absolute dirs
  int neigh[4];                 // absdir -> node
  int dist[4];                  // D-units

  void init() {
    x = y = 0;
    hasDirs = false;
    dirCount = 0;
    for (int i=0;i<4;i++) {
      neigh[i] = -1;
      dist[i] = 0;
    }
  }
};

// ---------------- DFSSimulator (clean) ----------------
class DFSSimulator {
public:
  DFSSimulator() {
    nodeCount = 0;
    for (int i=0;i<MAX_NODES;i++) nodes[i].init();
    for (int i=0;i<MAX_NODES;i++) visited[i] = false;

    x = 0; y = 0; orientation = 0;
    start = newNode(0,0);
    current = start;
    goal = -1;

    pending_from = -1;
    dist_since_last = 0;

    stackSize = 1;
    pathStack[0] = start;
    visited[start] = true;

    exploration_finished = false;
    shortestPathStr = "";
  }

  // step(input) - PUBLIC API
  // input: "D" (one step), or junction tokens like "L", "LS", "U", "E", etc.
  String step(String input) {
    if (exploration_finished) return "";

    input.trim();
    input.toUpperCase();

    // ---- D handling ----
    if (input == "D") {
      move_fwd(x, y, orientation, 1);
      dist_since_last++;
      if (pending_from == -1) pending_from = current;
      return "";
    }

    // ---- Junction ----
    int node_id = newNode(x, y);

    // register edge from pending_from -> node_id
    if (pending_from != -1 && pending_from != node_id) {
      int dx = nodes[node_id].x - nodes[pending_from].x;
      int dy = nodes[node_id].y - nodes[pending_from].y;
      int absdir = abs_dir_from_delta(dx, dy);
      if (absdir < 0) absdir = orientation;
      if (nodes[pending_from].neigh[absdir] == -1) {
        nodes[pending_from].neigh[absdir] = node_id;
        nodes[pending_from].dist[absdir] = dist_since_last;
        nodes[node_id].neigh[(absdir+2)%4] = pending_from;
        nodes[node_id].dist[(absdir+2)%4] = dist_since_last;
      }
    }

    // reset corridor state
    pending_from = -1;
    dist_since_last = 0;
    current = node_id;

    bool hasU = input.indexOf('U') >= 0;
    bool hasE = input.indexOf('E') >= 0;

    // store dirs on first visit (L,S,R order)
    if (!nodes[node_id].hasDirs) {
      nodes[node_id].dirCount = 0;
      if (input.indexOf('L') >= 0)
        nodes[node_id].dirList[nodes[node_id].dirCount++] = turn_abs(orientation, LEFT);
      if (input.indexOf('S') >= 0)
        nodes[node_id].dirList[nodes[node_id].dirCount++] = turn_abs(orientation, STRAIGHT);
      if (input.indexOf('R') >= 0)
        nodes[node_id].dirList[nodes[node_id].dirCount++] = turn_abs(orientation, RIGHT);
      nodes[node_id].hasDirs = true;
    }

    if (!visited[node_id]) {
      visited[node_id] = true;
      if (stackSize < MAX_STACK) pathStack[stackSize++] = node_id;
    }

    if (hasE) goal = node_id;

    bool dead = hasU;
    if (hasE && !hasAnyUnexplored(node_id)) {
      // stop on goal (no unexplored elsewhere)
      exploration_finished = true;
      computeShortestPath();
      return "";
    }
    if (hasE && hasAnyUnexplored(node_id)) dead = true;

    if (dead) {
      // backtrack then attempt to take branch at arrival
      int arrived = backtrack();
      String res = tryTakeBranch(arrived);
      return res;
    }

    // normal: try to take branch here
    return tryTakeBranch(node_id);
  }

  String shortestPathStr;

private:
  Node nodes[MAX_NODES];
  bool visited[MAX_NODES];
  int nodeCount;

  int pathStack[MAX_STACK];
  int stackSize;

  int x, y, orientation;
  int start, current, goal;

  int pending_from;
  int dist_since_last;

  bool exploration_finished;

  // create or find node at (nx,ny)
  int newNode(int nx, int ny) {
    for (int i=0;i<nodeCount;i++) {
      if (nodes[i].x==nx && nodes[i].y==ny) return i;
    }
    if (nodeCount >= MAX_NODES) return 0; // defensive
    nodes[nodeCount].init();
    nodes[nodeCount].x = nx;
    nodes[nodeCount].y = ny;
    return nodeCount++;
  }

  bool hasAnyUnexplored(int exclude=-1) {
    for (int i=0;i<nodeCount;i++) {
      if (i==exclude) continue;
      if (!nodes[i].hasDirs) continue;
      for (int k=0;k<nodes[i].dirCount;k++) {
        int d = nodes[i].dirList[k];
        if (nodes[i].neigh[d]==-1) return true;
        if (!visited[nodes[i].neigh[d]]) return true;
      }
    }
    return false;
  }

  // returns single-letter branch to take (L/S/R) or "" if none
  String tryTakeBranch(int nid) {
    if (nid < 0 || nid >= nodeCount) return "";
    Node &node = nodes[nid];
    if (!node.hasDirs) return "";

    // REL_ORDER: left, straight, right (we stored in L,S,R order originally)
    for (int k=0;k<node.dirCount;k++) {
      int absdir = node.dirList[k];
      int neigh = node.neigh[absdir];
      if (neigh == -1 || !visited[neigh]) {
        int rel = abs_to_rel(orientation, absdir);
        if (rel != STRAIGHT) {
          // update orientation to face absdir
          orientation = absdir;
        }
        pending_from = nid;
        char c = REL_TO_LET(rel);
        String s = "";
        s += c;
        return s;
      }
    }

    // no branch available at this node
    return "";
  }

  // backtrack to nearest ancestor that has unexplored branch.
  int backtrack() {
    // if stackSize <= 1, nothing to backtrack
    if (stackSize <= 1) return pathStack[0];

    // search ancestor index with unexplored
    int anc_idx = -1;
    for (int i = stackSize - 1; i >= 0; --i) {
      int nid = pathStack[i];
      if (!nodes[nid].hasDirs) continue;
      int child = (i+1 < stackSize) ? pathStack[i+1] : -1;
      bool found = false;
      for (int k=0;k<nodes[nid].dirCount;k++) {
        int d = nodes[nid].dirList[k];
        int neigh = nodes[nid].neigh[d];
        if (neigh == -1) { found = true; break; }
        if (neigh == child) continue;
        if (!visited[neigh]) { found = true; break; }
      }
      if (found) { anc_idx = i; break; }
    }

    if (anc_idx == -1) {
      // just pop one step (move to parent)
      if (stackSize <= 1) return pathStack[0];
      int cur = pathStack[--stackSize]; // pop leaf
      int parent = pathStack[stackSize-1];
      int dx = nodes[parent].x - nodes[cur].x;
      int dy = nodes[parent].y - nodes[cur].y;
      int absdir = abs_dir_from_delta(dx, dy);
      if (absdir >= 0) orientation = absdir;
      x = nodes[parent].x;
      y = nodes[parent].y;
      return parent;
    }

    // move from leaf to ancestor+1, updating orientation and coordinates
    int orient_local = orientation;
    for (int j = stackSize - 1; j > anc_idx; --j) {
      int u = pathStack[j];
      int parent = pathStack[j-1];
      int targetAbs = -1;
      // find direction u->parent
      for (int d=0; d<4; ++d) {
        if (nodes[u].neigh[d] == parent) { targetAbs = d; break; }
      }
      if (targetAbs == -1) {
        for (int d=0; d<4; ++d) {
          if (nodes[parent].neigh[d] == u) { targetAbs = (d+2)%4; break; }
        }
      }
      if (targetAbs == -1) {
        int dx = nodes[parent].x - nodes[u].x;
        int dy = nodes[parent].y - nodes[u].y;
        targetAbs = abs_dir_from_delta(dx, dy);
      }
      int rel = abs_to_rel(orient_local, targetAbs);
      if (rel != STRAIGHT) orient_local = targetAbs;
      // update position to parent
      x = nodes[parent].x;
      y = nodes[parent].y;
    }

    stackSize = anc_idx + 1;
    orientation = orient_local;
    return pathStack[stackSize-1];
  }

  // compute shortest path (Dijkstra weighted by dist[]). If Dijkstra leaves prev[goal]==-1,
  // fallback to BFS to get any valid path.
  void computeShortestPath() {
    if (goal == -1) {
      shortestPathStr = "";
      return;
    }

    int distArr[MAX_NODES];
    int prev[MAX_NODES];
    bool used[MAX_NODES];
    for (int i=0;i<nodeCount;i++) { distArr[i]=INF; prev[i]=-1; used[i]=false; }
    distArr[start] = 0;

    // Dijkstra
    while (true) {
      int u=-1, best=INF;
      for (int i=0;i<nodeCount;i++) {
        if (!used[i] && distArr[i] < best) { best = distArr[i]; u = i; }
      }
      if (u == -1) break;
      used[u] = true;
      if (u == goal) break;
      for (int d=0; d<4; ++d) {
        int v = nodes[u].neigh[d];
        if (v >= 0) {
          int w = nodes[u].dist[d];
          if (distArr[u] + w < distArr[v]) {
            distArr[v] = distArr[u] + w;
            prev[v] = u;
          }
        }
      }
    }

    // fallback BFS if Dijkstra didn't find a prev chain (rare)
    if (prev[goal] == -1 && goal != start) {
      // BFS
      for (int i=0;i<nodeCount;i++) prev[i] = -1;
      int q[MAX_NODES], qh=0, qt=0;
      q[qt++] = start; prev[start] = -2;
      while (qh < qt) {
        int u = q[qh++];
        if (u == goal) break;
        for (int d=0; d<4; ++d) {
          int v = nodes[u].neigh[d];
          if (v >= 0 && prev[v] == -1) {
            prev[v] = u;
            q[qt++] = v;
          }
        }
      }
      if (prev[goal] == -1 && goal != start) {
        shortestPathStr = "";
        return;
      }
    }

    // reconstruct path
    int path[MAX_NODES], plen=0;
    int cur = goal;
    while (cur != -1 && cur != -2) {
      path[plen++] = cur;
      cur = prev[cur];
      if (plen > nodeCount) break;
    }
    // reverse
    for (int i=0;i<plen/2;i++) {
      int t = path[i]; path[i]=path[plen-1-i]; path[plen-1-i] = t;
    }

    // convert to junction-level relative commands
    int orient_local = 0;
    shortestPathStr = "";
    for (int i=0;i<plen-1;i++) {
      int u = path[i], v = path[i+1];
      int absdir = abs_dir_from_delta(nodes[v].x - nodes[u].x, nodes[v].y - nodes[u].y);
      if (absdir < 0) absdir = orient_local;
      int rel = abs_to_rel(orient_local, absdir);
      shortestPathStr += REL_TO_LET(rel);
      orient_local = absdir;
    }

    // remove implicit leading S if present
    if (shortestPathStr.length() > 0 && shortestPathStr.charAt(0) == 'S') {
      shortestPathStr.remove(0,1);
    }
  }

}; // end DFSSimulator

// ---------------- Example usage ----------------
DFSSimulator sim;

void setup() {
  Serial.begin(115200);
  delay(200);

  // Example interaction using single-D calls.
  // Only print non-empty responses to avoid blank lines.
  String res;

  res = sim.step("D"); if (res.length()>0) Serial.println(res);
  res = sim.step("R"); if (res.length()>0) Serial.println(res);
  res = sim.step("D"); if (res.length()>0) Serial.println(res);
  res = sim.step("LS"); if (res.length()>0) Serial.println(res);
  res = sim.step("D"); if (res.length()>0) Serial.println(res);
  res = sim.step("U"); if (res.length()>0) Serial.println(res);
  res = sim.step("D"); if (res.length()>0) Serial.println(res);
  res = sim.step("R"); if (res.length()>0) Serial.println(res);
  res = sim.step("D"); if (res.length()>0) Serial.println(res);
  res = sim.step("E"); if (res.length()>0) Serial.println(res);

  Serial.print("Shortest Path: ");
  Serial.println(sim.shortestPathStr);
}

void loop() {
  // In a real robot you'd call sim.step(...) as sensor events happen.
}

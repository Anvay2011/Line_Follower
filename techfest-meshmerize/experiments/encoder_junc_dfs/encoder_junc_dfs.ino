/* === Cell 1 of 3 === */

#include <Arduino.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <vector>
#include "BluetoothSerial.h"
#include <Preferences.h>   // NVS storage

std::vector<String> myList;   // path storage
Preferences prefs;
BluetoothSerial SerialBT;

Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28);

// --- Motor pins ---
#define lf 14
#define lb 27
#define rf 13
#define rb 12
String shortestPath = "";  
int pathIndex = 0;
// --- Sensors ---
#define NUM_SENSORS 8
int stateVar = 0;              // variable you want to set
int lastButtonState = HIGH;  
int L4 = 26, L3 = 25, L2 = 33, L1 = 32;
int R1 = 35, R2 = 34, R3 = 15, R4 = 2;
int run = 0;
int end = 0;
int sensorPins[NUM_SENSORS] = {L4, L3, L2, L1, R1, R2, R3, R4};
int sensorValues[NUM_SENSORS];
int l4, l3, l2, l1, r1, r2, r3, r4;
float targetYaw = 0.0;   
// --- PID Params ---
int speed = 255;
int maxSpeed = speed;
int baseSpeed = 255;    // cruising forward speed when straight
int minSpeed = 150;     // minimum motor speed (avoid stalling)
int prevLeftSpeed = 0;
int prevRightSpeed = 0;
const int SLEW_LIMIT = 18;
float Kp = 500000000000.0;
float Kp2 = 130.0;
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
// Behavior tuning
const int CENTER_DEADZONE = 200; // error units (0..7000) treated as "straight"
const int CENTER_LOW_INDEX = 3;  // index of left-center sensor
const int CENTER_HIGH_INDEX = 4; // index of right-center sensor

// Last known error (used for lost-line recovery)
int lastKnownError = 0;

// === Encoder settings & pins ===
#define L_ENC_A 19
#define L_ENC_B 23
#define R_ENC_A 5
#define R_ENC_B 18

volatile long leftCount = 0;
volatile long rightCount = 0;

const int CPR = 2050;                    // counts per revolution (your measured value)
const float wheel_circumference_cm = 13.2; // wheel circumference in cm

// Encoder correction tuning for forward(distance)
const float ENC_CORRECT_K = 2.0f; // proportional gain for encoder balancing (tune as needed)

// --- Utils ---
float getYaw() {
  sensors_event_t event;
  bno.getEvent(&event);
  return event.orientation.x;
}

float wrapAngle(float angle) {
  if (angle > 180) angle -= 360;
  if (angle < -180) angle += 360;
  return angle;
}

// === Simplification Logic ===
String simplifyPath(String path) {
  bool changed = true;
  while (changed) {
    changed = false;

    if (path.indexOf("LUL") != -1) {
      path.replace("LUL", "S");
      changed = true;
    }
    else if (path.indexOf("RUR") != -1) {
      path.replace("RUR", "S");
      changed = true;
    }
    else if (path.indexOf("LUR") != -1) {
      path.replace("LUR", "U");
      changed = true;
    }
    else if (path.indexOf("RUL") != -1) {
      path.replace("RUL", "U");
      changed = true;
    }
    else if (path.indexOf("LUS") != -1) {
      path.replace("LUS", "R");
      changed = true;
    }
    else if (path.indexOf("SUL") != -1) {
      path.replace("SUL", "R");
      changed = true;
    }
    else if (path.indexOf("RUS") != -1) {
      path.replace("RUS", "L");
      changed = true;
    }
    else if (path.indexOf("SUR") != -1) {
      path.replace("SUR", "L");
      changed = true;
    }
    else if (path.indexOf("SUS") != -1) {
      path.replace("SUS", "U");
      changed = true;
    }
  }
  return path;
}

// === NVS ===
String readPathFromNVS() {
  prefs.begin("storage", true);
  String storedPath = prefs.getString("path", "");
  prefs.end();
  return storedPath;
}

void clearNVS() {
  prefs.begin("storage", false);
  prefs.clear();
  prefs.end();
  Serial.println("🗑️ Cleared NVS data.");
}

// ---------------- Motor helpers (unchanged) ----------------
void applyMotors(int leftPWM, int rightPWM) {
  leftPWM = constrain(leftPWM, -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

  // Slew limiter (smooth transitions)
  int dL = leftPWM - prevLeftSpeed;
  if (dL > SLEW_LIMIT) leftPWM = prevLeftSpeed + SLEW_LIMIT;
  else if (dL < -SLEW_LIMIT) leftPWM = prevLeftSpeed - SLEW_LIMIT;

  int dR = rightPWM - prevRightSpeed;
  if (dR > SLEW_LIMIT) rightPWM = prevRightSpeed + SLEW_LIMIT;
  else if (dR < -SLEW_LIMIT) rightPWM = prevRightSpeed - SLEW_LIMIT;

  // Drive left motor
  if (leftPWM >= 0) {
    analogWrite(lf, leftPWM);
    analogWrite(lb, 0);
  } else {
    analogWrite(lf, 0);
    analogWrite(lb, -leftPWM);
  }

  // Drive right motor
  if (rightPWM >= 0) {
    analogWrite(rf, rightPWM);
    analogWrite(rb, 0);
  } else {
    analogWrite(rf, 0);
    analogWrite(rb, -rightPWM);
  }

  prevLeftSpeed = leftPWM;
  prevRightSpeed = rightPWM;
}

// lineFollowP unchanged (keeps using applyMotors)
void lineFollowP() {
  for (int i = 0; i < 8; i++) {
    // invert so black line -> 1, white -> 0 (user requested that logic)
    sensorValues[i] = !digitalRead(sensorPins[i]);
  }
  // Weighted position (indices 0..7 => weights 0..7000)
  long numerator = 0;
  int activeCount = 0;
  for (int i = 0; i < 8; i++) {
    if (sensorValues[i]) {
      numerator += (long)i * 1000L;
      activeCount++;
    }
  }

  // If no sensors active -> lost line
  if (activeCount == 0) {
    // gentle search toward last known side (use lastKnownError sign)
    int steer = 0;
    if (lastKnownError > 0) steer = 80;    // steer right
    else if (lastKnownError < 0) steer = -80; // steer left
    else steer = 0; // unknown, go moderately forward

    int leftSpeed = baseSpeed - steer;
    int rightSpeed = baseSpeed + steer;

    // keep within min/max
    leftSpeed = constrain(leftSpeed, minSpeed, maxSpeed);
    rightSpeed = constrain(rightSpeed, minSpeed, maxSpeed);

    applyMotors(leftSpeed, rightSpeed);
    return;
  }

  int position = (int)(numerator / activeCount); // 0..7000
  const int center = 3500;
  int error = position - center; // negative -> line left, positive -> line right

  // Remember last known error for recovery
  lastKnownError = error;

  // If error is small => treat as straight line (no correction)
  if (abs(error) <= CENTER_DEADZONE) {
    int leftSpeed = baseSpeed;
    int rightSpeed = baseSpeed;
    applyMotors(leftSpeed, rightSpeed);
    return;
  }

  // Quick central-sensors shortcut: if only the two center sensors detect line, go straight
  bool onlyCenter = (sensorValues[CENTER_LOW_INDEX] && sensorValues[CENTER_HIGH_INDEX]);
  for (int i = 0; i < 8; i++) {
    if (i != CENTER_LOW_INDEX && i != CENTER_HIGH_INDEX && sensorValues[i]) {
      onlyCenter = false;
      break;
    }
  }
  if (onlyCenter) {
    int leftSpeed = baseSpeed;
    int rightSpeed = baseSpeed;
    applyMotors(leftSpeed, rightSpeed);
    return;
  }

  // Proportional correction (scale error so it maps well to PWM)
  // position range center..edge ~= 3500 -> use /3500 to normalize
  int rawCorrection = (int)(Kp * (float)error / 3500.0);

  // Constrain correction so P doesn't overshoot strongly on sharp errors
  int maxCorrection = baseSpeed - minSpeed; // prevent stopping one motor completely
  rawCorrection = constrain(rawCorrection, -maxCorrection, maxCorrection);

  // If the outer sensors are active, we can allow slightly larger corrections
  if (sensorValues[0] || sensorValues[7]) {
    // outermost sensor triggered -> increase correction margin slightly (still P-only)
    rawCorrection = constrain(rawCorrection, -maxCorrection, maxCorrection);
  }

  // Compute motor speeds
  int leftSpeed = baseSpeed - rawCorrection;
  int rightSpeed = baseSpeed + rawCorrection;

  // Ensure min and max
  leftSpeed = constrain(leftSpeed, minSpeed, maxSpeed);
  rightSpeed = constrain(rightSpeed, minSpeed, maxSpeed);

  applyMotors(leftSpeed, rightSpeed);
}

void update() {
  r4 = !digitalRead(R4);
  r3 = !digitalRead(R3);
  r2 = !digitalRead(R2);
  r1 = !digitalRead(R1);
  l4 = !digitalRead(L4);
  l3 = !digitalRead(L3);
  l2 = !digitalRead(L2);
  l1 = !digitalRead(L1);
}

int conv(int spd){
  int k =160*200;
  int delay_time =k/spd;
  return delay_time;
}

// ---------- STOP function ----------
void stop() {
  analogWrite(lf, 0); analogWrite(lb, 0);
  analogWrite(rf, 0); analogWrite(rb, 0);
}

// ---------- Encoder ISRs ----------
void IRAM_ATTR isr_left() {
  int A = digitalRead(L_ENC_A);
  int B = digitalRead(L_ENC_B);
  if (A == B) leftCount++;
  else leftCount--;
}

void IRAM_ATTR isr_right() {
  int A = digitalRead(R_ENC_A);
  int B = digitalRead(R_ENC_B);
  if (A == B) rightCount++;
  else rightCount--;
}

/* === End of Cell 1 === */


/* === Cell 2 of 3 === */

// ---------- NEW forward(speed, distance_cm) using encoders ----------
// ---------- NEW forward(speed, distance_cm) using driveMotors ----------
void forward(int spd, float distance_cm) {

  // Reset encoder counts
  leftCount = 0;
  rightCount = 0;

  // Convert target distance → encoder counts
  long targetCounts = (long)((distance_cm / wheel_circumference_cm) * CPR);

  // Start motors forward
  driveMotors(spd, spd);

  // Move until BOTH wheels reach the target
  while ((leftCount < targetCounts) && (rightCount < targetCounts)) {
    // Do nothing → just wait until encoders reach distance
    delay(1);  
  }

  // Stop motors
  stop();

  Serial.print("Forward done. Distance reached: ");
  Serial.print(distance_cm);
  Serial.println(" cm");
}


// ---------- existing turn functions (left2,right2,left,right,right,u_turn) left unchanged ----------
void left2(int speed) {
  float startYaw = getYaw();
  float targetYawLocal = startYaw - 45.0f;
  if (targetYawLocal < 0) targetYawLocal += 360.0f;

  while (true) {
    float currentYaw = getYaw();
    float error = wrapAngle(targetYawLocal - currentYaw); // -180..+180 (signed shortest)
    float absError = fabs(error);

    // Done?
    if (absError <= 5.0f) break;

    // Slowdown profile (max = maxSpeed, min = 100)
    int turnSpeed;
    if (absError > 60)      turnSpeed = 255;
    else if (absError > 30) turnSpeed = (int)(maxSpeed * 0.6f);
    else if (absError > 10) turnSpeed = (int)(maxSpeed * 0.4f);
    else                    turnSpeed = 230;

    // Spin left: left reverse, right forward
    driveMotors(-turnSpeed, turnSpeed);
    delay(10);
  }
  while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 0);
    analogWrite(lb, 100);
    analogWrite(rf, 100);
    analogWrite(rb, 0);
  }
  stop();
  update();
  if(r1 == 0 || l1 == 0){
    return ;
  }
  else if( r2 == 0 || r3 == 0 || r4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 100);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, 100);
  }
  }
  else if( l2 == 0 || l3 == 0 || l4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 0);
    analogWrite(lb, 100);
    analogWrite(rf, 100);
    analogWrite(rb, 0);
  }
  }
  
  targetYaw = targetYawLocal;
  delay(50);
}

void right2(int speed) {
  float startYaw = getYaw();
  float targetYawLocal = startYaw + 45.0f;
  if (targetYawLocal >= 360.0f) targetYawLocal -= 360.0f;

  while (true) {
    float currentYaw = getYaw();
    float error = wrapAngle(targetYawLocal - currentYaw);
    float absError = fabs(error);

    if (absError <= 5.0f) break;

    int turnSpeed;
    if (absError > 60)      turnSpeed = 255;
    else if (absError > 30) turnSpeed = (int)(maxSpeed * 0.6f);
    else if (absError > 10) turnSpeed = (int)(maxSpeed * 0.4f);
    else                    turnSpeed = 230;

    // Spin right: left forward, right reverse
    driveMotors(turnSpeed, -turnSpeed);
    delay(10);
  }

  stop();
  while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 100);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, 100);
  }
  stop();
   if(r1 == 0 || l1 == 0){
    return;
  }
  else if( r2 == 0 || r3 == 0 || r4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 100);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, 100);
  }
  }
  else if( l2 == 0 || l3 == 0 || l4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 0);
    analogWrite(lb, 100);
    analogWrite(rf, 100);
    analogWrite(rb, 0);
  }
  }
  targetYaw = targetYawLocal;
  delay(50);
}
void left(int speed) {
  float startYaw = getYaw();
  float targetYawLocal = startYaw - 70.0f;
  if (targetYawLocal < 0) targetYawLocal += 360.0f;

  while (true) {
    float currentYaw = getYaw();
    float error = wrapAngle(targetYawLocal - currentYaw); // -180..+180 (signed shortest)
    float absError = fabs(error);

    // Done?
    if (absError <= 5.0f) break;

    // Slowdown profile (max = maxSpeed, min = 100)
    int turnSpeed;
    if (absError > 60)      turnSpeed = maxSpeed;
    else if (absError > 30) turnSpeed = (int)(maxSpeed * 0.8f);
    else if (absError > 10) turnSpeed = (int)(maxSpeed * 0.6f);
    else                    turnSpeed = 200;

    // Spin left: left reverse, right forward
    driveMotors(-turnSpeed, turnSpeed);
    delay(10);
  }
  
  stop();
  update();
  if(r1 == 0 || l1 == 0){
    return ;
  }
  else if( r2 == 0 || r3 == 0 || r4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 100);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, 100);
  }
  }
  else if( l2 == 0 || l3 == 0 || l4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 0);
    analogWrite(lb, 100);
    analogWrite(rf, 100);
    analogWrite(rb, 0);
  }
  }
  
  targetYaw = targetYawLocal;
  delay(50);
}

void right(int speed) {
  float startYaw = getYaw();
  float targetYawLocal = startYaw + 70.0f;
  if (targetYawLocal >= 360.0f) targetYawLocal -= 360.0f;

  while (true) {
    float currentYaw = getYaw();
    float error = wrapAngle(targetYawLocal - currentYaw);
    float absError = fabs(error);

    if (absError <= 5.0f) break;

    int turnSpeed;
    if (absError > 60)      turnSpeed = maxSpeed;
    else if (absError > 30) turnSpeed = (int)(maxSpeed * 0.8f);
    else if (absError > 10) turnSpeed = (int)(maxSpeed * 0.6f);
    else                    turnSpeed = 200;

    // Spin right: left forward, right reverse
    driveMotors(turnSpeed, -turnSpeed);
    delay(10);
  }


  stop();
   if(r1 == 0 || l1 == 0){
    return;
  }
  else if( r2 == 0 || r3 == 0 || r4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 100);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, 100);
  }
  }
  else if( l2 == 0 || l3 == 0 || l4 == 0){
      while (true) {
    update();
    if (l1 == 0 || r1 == 0) break;
    analogWrite(lf, 0);
    analogWrite(lb, 100);
    analogWrite(rf, 100);
    analogWrite(rb, 0);
  }
  }
  targetYaw = targetYawLocal;
  delay(50);
}

void u_turn(int speed) {
  float startYaw = getYaw();
  float targetYawLocal = startYaw + 160.0f;
  if (targetYawLocal >= 360.0f) targetYawLocal -= 360.0f;

  while (true) {
    float currentYaw = getYaw();
    float error = wrapAngle(targetYawLocal - currentYaw); // sign gives direction
    float absError = fabs(error);

    if (absError <= 5.0f) break;

    int turnSpeed;
    if (absError > 90)      turnSpeed = maxSpeed;
    else if (absError > 45) turnSpeed = (int)(maxSpeed * 0.7f);
    else if (absError > 15) turnSpeed = (int)(maxSpeed * 0.5f);
    else                    turnSpeed = 110;

    // Spin in direction of error (shortest path)
    if (error > 0)  driveMotors(turnSpeed, -turnSpeed);  // CW
    else            driveMotors(-turnSpeed, turnSpeed);  // CCW

    delay(10);
  }

  stop();
  targetYaw = targetYawLocal;
  delay(50);
}

void driveMotors(int leftPWM, int rightPWM) {
  // Clamp PWM values between -255 and 255
  leftPWM = constrain(leftPWM, -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

  if (leftPWM > 0) {
    analogWrite(lf, leftPWM);
    analogWrite(lb, 0);
  } else if (leftPWM < 0) {
    analogWrite(lf, 0);
    analogWrite(lb, -leftPWM);
  } else {
    analogWrite(lf, 0);
    analogWrite(lb, 0);
  }

  if (rightPWM > 0) {
    analogWrite(rf, rightPWM);
    analogWrite(rb, 0);
  } else if (rightPWM < 0) {
    analogWrite(rf, 0);
    analogWrite(rb, -rightPWM);
  } else {
    analogWrite(rf, 0);
    analogWrite(rb, 0);
  }
}


#define BUTTON_PIN 4  // your button connected to GPIO14 and GND

void setup() {
  Serial.begin(115200);
  pinMode(BUTTON_PIN, INPUT_PULLDOWN); // active-LOW button
  SerialBT.begin("Encoder_ESP32");
  Serial.println("Bluetooth Ready!");
  SerialBT.println("Bluetooth Ready!");
  // --- Motor pins ---
  pinMode(1, OUTPUT);
  digitalWrite(1, HIGH);
  pinMode(lf, OUTPUT); 
  pinMode(lb, OUTPUT);
  pinMode(rf, OUTPUT); 
  pinMode(rb, OUTPUT);

  // --- Encoder pins ---
  pinMode(L_ENC_A, INPUT_PULLUP);
  pinMode(L_ENC_B, INPUT_PULLUP);
  pinMode(R_ENC_A, INPUT_PULLUP);
  pinMode(R_ENC_B, INPUT_PULLUP);

  // attach encoder interrupts (use A channel edges)
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), isr_left, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), isr_right, CHANGE);

  // --- Sensor pins ---
  for (int i = 0; i < NUM_SENSORS; i++) pinMode(sensorPins[i], INPUT);
  while (!SerialBT.hasClient()) delay(200);

  // ===============================
  //  BUTTON LONG-PRESS CHECK (2000 ms)
  // ===============================
  Serial.println("Press and release button:");
  Serial.println(" - Hold ≥ 2000 ms → clear NVS");
  Serial.println(" - Hold < 2000 ms → normal start");

  // 1️⃣ Wait for button to be pressed (go LOW)
  while (digitalRead(BUTTON_PIN) == LOW) {
    // waiting for press
    delay(5);
  }

  // 2️⃣ Button just pressed → start timer
  unsigned long pressStart = millis();

  // 3️⃣ Wait for button release (go HIGH)
  while (digitalRead(BUTTON_PIN) == HIGH) {
    // just wait until release
    delay(5);
  }

  // 4️⃣ Compute press duration
  unsigned long pressDuration = millis() - pressStart;

  Serial.print("Button press duration: ");
  Serial.print(pressDuration);
  Serial.println(" ms");

  // 5️⃣ Decide long or short press
  if (pressDuration >= 2000) {
    Serial.println("🗑️ Long press detected → clearing NVS...");
    clearNVS();
  } else {
    Serial.println("▶️ Short press → continuing without clearing NVS");
  }

  // ===============================
  //   IMU INITIALIZATION
  // ===============================
  Serial.println("Initializing IMU...");

  if (!bno.begin()) {
    Serial.println("BNO055 not detected. Check wiring!");
    while (1);
  }
  bno.setExtCrystalUse(true);
  delay(1000); // wait 1s for gyro

  stateVar = 0;
  Serial.println("BNO055 ready, starting line following...");

  // --- Bluetooth setup delays (from your original code) ---
  delay(50);
  delay(5);
  delay(5);

  // --- Check if path already exists in NVS ---
  String storedPath = readPathFromNVS();
  if (storedPath != "") {
    Serial.println("📂 Found stored path in NVS.");
    Serial.println("📤 Using stored shortest path...");
    shortestPath = storedPath;
    run = 1;
  }

  delay(70);
  delay(50);
  digitalWrite(1, LOW);
}

/* === End of Cell 2 === */


/* === Cell 3 of 3 === */

void path_explore(const String &path) {
  static int pathIndex = 0;   // persists across loop calls

  // -------------------------------
  // Path completed
  // -------------------------------
  if (pathIndex >= path.length()) {
    stop();
    return;
  }

  char move = path[pathIndex++];

  // -------------------------------
  // Execute move directly
  // -------------------------------
  if (move == 'L') {
    left(speed);
    stop();
    delay(1000);
  }
  else if (move == 'R') {
    right(speed);
  }
  else if (move == 'S') {
    forward(speed, 10);
    stop();
  }
}

void path_follow(const String &path) {
  static int pathIndex = 0;   // persists across loop calls

  // -------------------------------
  // Path completed
  // -------------------------------
  if (pathIndex >= path.length()) {
    stop();
    return;
  }

  update();

  // -------------------------------
  // Junction detected
  // -------------------------------
  if ((l2 == 0 && l3 == 0 && l4 == 0) ||
      (r2 == 0 && r3 == 0 && r4 == 0)) {

    char move = path[pathIndex++];

    if (move == 'L') {
      forward(speed, 7);
      left(speed);
    }
    else if (move == 'R') {
      forward(speed, 7);
      right(speed);
    }
    else if (move == 'S') {
      forward(speed, 10);
      stop();
    }
  }
  else {
    // -------------------------------
    // No junction → line following
    // -------------------------------
    lineFollowP();
  }
}

void loop() {
String storedPath = readPathFromNVS();
   int buttonState = digitalRead(BUTTON_PIN);
   SerialBT.println("Checking");
update();     
        delay(1000);
  if (l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1 && r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) {

        String res = sim.step("U");
        u_turn(speed);
        SerialBT.println("U:");
        SerialBT.println(res);
        path_follow(res);
      }
      else if (r3 == 0 && r4 == 0 && l3 == 0 && l4 == 0 ) {
        stop();
    forward(speed,7);
    stop();

    update();
    if(r3 == 0 && r4 == 0 && l3 == 0 && l4 == 0 ) {
        String res = sim.step("E");
        SerialBT.println("End Detcted:");
        SerialBT.println(res);
        path_follow(res);

   }
   else if(l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1 && r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1){
     String res = sim.step("LR");
     SerialBT.println("LR");
        SerialBT.println(res);
      if (res == "L") {
    left(speed);
    stop();
  }
  else if (res =="R") {
    right(speed);
        stop();

  }
  else if (res == "S") {
    forward(speed, 10);
    stop();
  }      }
   else{
     String res = sim.step("LSR");
     SerialBT.println("LSR");
        SerialBT.println(res);
if (res == "L") {
    left(speed);
    stop();
  }
  else if (res =="R") {
    right(speed);
        stop();

  }
  else if (res == "S") {
    forward(speed, 10);
    stop();
  }      }
      }
    else if (r3 == 1 && r4 == 1 && l3 == 0 && l4 == 0 && l2 == 0) {
        stop();
    forward(speed,8);
    stop();

    update();
    if(r3 == 1 && r4 == 1 && l3 == 0 && l4 == 0 && l2 == 0) {
        String res = sim.step("E");
        SerialBT.println("End:");
        SerialBT.println(res);
        path_follow(res);

   }
   else if(l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1 && r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1){
     String res = sim.step("L");
     SerialBT.println("L:");
        SerialBT.println(res);
if (res == "L") {
    left(speed);
    stop();
  }
  else if (res =="R") {
    right(speed);
        stop();

  }
  else if (res == "S") {
    forward(speed, 10);
    stop();
  }      }
   else{
     String res = sim.step("LS");
     SerialBT.println("LS:");
        SerialBT.println(res);
if (res == "L") {
    left(speed);
    stop();
  }
  else if (res =="R") {
    right(speed);
        stop();

  }
  else if (res == "S") {
    forward(speed, 10);
    stop();
  }      }
      }
  else if ((r3 == 0 && r4 == 0 && l3 == 1 && l4 == 1 && r2 == 0)) {
        stop();
    forward(speed,8);
    stop();

    update();
    if((r3 == 0 && r4 == 0 && l3 == 1 && l4 == 1 && r2 == 0)) {
        String res = sim.step("E");
        SerialBT.println("End:");
        SerialBT.println(res);
        path_follow( res);

   }
   else if(l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1 && r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1){
     String res = sim.step("R");
     SerialBT.println("R:");
        SerialBT.println(res);
if (res == "L") {
    left(speed);
    stop();
  }
  else if (res =="R") {
    right(speed);
        stop();

  }
  else if (res == "S") {
    forward(speed, 10);
    stop();
  }      }
   else{
     String res = sim.step("SR");
     SerialBT.println("SR:");
        SerialBT.println(res);
if (res == "L") {
    left(speed);
    stop();
  }
  else if (res =="R") {
    right(speed);
        stop();

  }
  else if (res == "S") {
    forward(speed, 10);
    stop();
  }      }}
 
    else
    {int lastLineFollowSegments = 0; // number of 25cm segments (rounded)
int lastLineFollowDistance = 0.0f;
        long startLeft = leftCount;
        long startRight = rightCount;
        float dist = 0.0f;while (true) {
  update();

  long dL = leftCount - startLeft;
  long dR = rightCount - startRight;
  float avgCounts = (abs(dL) + abs(dR)) / 2.0f;
  dist = (avgCounts / (float)CPR) * wheel_circumference_cm;
  lastLineFollowDistance = dist;

  // Junction / distance break
  if (
    ( l3 == 0 && l4 == 0) ||
    ( r3 == 0 && r4 == 0) ||
          (l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1&&
      r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1)
      ) {
    stop();
    // compute number of 25cm segments (rounded to nearest whole number)
    lastLineFollowSegments = (int)roundf(dist / 25.0f);
    for (int i = 0; i < lastLineFollowSegments; i++) {
      String res = sim.step("D");
        SerialBT.println("D");

}

    // you can use lastLineFollowSegments elsewhere as needed
    break;
  }
  else if (
    // Left-side lock conditions (several left patterns OR symmetric outer patterns)
    (l4 == 0 && l3 == 1 && l2 == 1 && l1 == 1 &&
     r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

    (l3 == 0 && l4 == 1 && l2 == 1 && l1 == 1 &&
     r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

    (l2 == 0 && l3 == 0 && l4 == 1 && l1 == 1 &&
     r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

    (l4 == 0 && l3 == 1 && l2 == 0 && l1 == 1 &&
     r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

    (l4 == 0 && l3 == 0 && l2 == 1 && l1 == 1 &&
     r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

    (l4 == 0 && l2 == 0 && l3 == 1 && l1 == 1 &&
     r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

    (l4 == 0 && r4 == 0 &&
     l3 == 1 && l2 == 1 && l1 == 1 &&
     r1 == 1 && r2 == 1 && r3 == 1) ||

    (l3 == 0 && r3 == 0 &&
     l4 == 1 && l2 == 1 && l1 == 1 &&
     r1 == 1 && r2 == 1 && r4 == 1)
  ) {
    while (true) {
      update();
      if (l1 == 0) {
        // compute segments before breaking
        lastLineFollowSegments = (int)roundf(dist / 25.0f);
        break;
      }
      // placeholder corrective motor output while seeking - adjust as needed
      analogWrite(lf, 0);
      analogWrite(lb, 100);
      analogWrite(rf, 100);
      analogWrite(rb, 0);
    }
  }
  else if (
    // Right-side patterns
    (r4 == 0 && r3 == 1 && r2 == 1 && r1 == 1 &&
     l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

    (r3 == 0 && r4 == 1 && r2 == 1 && r1 == 1 &&
     l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

    (r2 == 0 && r3 == 0 && r4 == 1 && r1 == 1 &&
     l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

    (r4 == 0 && r3 == 1 && r2 == 0 && r1 == 1 &&
     l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

    (r4 == 0 && r3 == 0 && r2 == 1 && r1 == 1 &&
     l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

    (r4 == 0 && r2 == 0 && r3 == 1 && r1 == 1 &&
     l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1)
  ) {
    while (true) {
      update();
      if (r1 == 0) {
        // compute segments before breaking
        lastLineFollowSegments = (int)roundf(dist / 25.0f);
        break;
      }
      // placeholder corrective motor output while seeking - adjust as needed
      analogWrite(lf, 100);
      analogWrite(lb, 0);
      analogWrite(rf, 0);
      analogWrite(rb, 100);
    }
  }
  else {
    lineFollowP();
  }
}
stop();}
    
}

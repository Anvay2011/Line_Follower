#include <Arduino.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <vector>
#include <Preferences.h>   // NVS storage
#include "BluetoothSerial.h"
std::vector<String> myList;   // path storage
Preferences prefs;
BluetoothSerial SerialBT;

Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28);

// --- Motor pins ---
#define lf 14
#define lb 27
#define setu 13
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
int speed = 120;
int maxSpeed = speed;
int baseSpeed = 120;    // cruising forward speed when straight
int minSpeed = 120;     // minimum motor speed (avoid stalling)
int prevLeftSpeed = 0;
int prevRightSpeed = 0;
const int SLEW_LIMIT = 18;
float Kp = 500000000000.0;
float Kp2 = 130.0;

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
/*
  DFS Maze Simulator for Arduino IDE
  - step(input) API: provide junction token (e.g. "LR","S","U","E")
  - returns movement string like "LS", "S", "USLS", and appends "F" to the final move
  - shortest path saved in sim.shortestPathStr
*/

#define MAX_NODES 300
#define MAX_STACK 300

// relative turn codes
const int STRAIGHT = 0;
const int RIGHT = 1;
const int UTURN = 2;
const int LEFT = 3;

char relSymbol(int rel) {
  if (rel == LEFT) return 'L';
  if (rel == RIGHT) return 'R';
  if (rel == UTURN) return 'U';
  return 0;
}

int turnAbs(int current, int rel) {
  return (current + rel) % 4;
}

void moveForwardCoords(int &x, int &y, int o) {
  if (o == 0) y += 1;       // North
  else if (o == 1) x += 1;  // East
  else if (o == 2) y -= 1;  // South
  else x -= 1;              // West
}

int absToRel(int current, int target) {
  int diff = (target - current + 4) % 4;
  // diff: 0->straight,1->right,2->uturn,3->left
  return diff;
}

struct Node {
  int x;
  int y;
  bool hasDirs;
  int dirCount;        // number of stored absolute dirs in order (L,S,R order originally)
  int dirList[3];      // stored absolute directions in observation order (at most 3)
  int neigh[4];        // neighbor index by abs direction; -1 when unknown

  void init() {
    x = y = 0;
    hasDirs = false;
    dirCount = 0;
    for (int i = 0; i < 4; ++i) neigh[i] = -1;
  }
};

class DFSSimulator {
public:
  DFSSimulator() {
    nodeCount = 0;
    for (int i = 0; i < MAX_NODES; ++i) {
      nodes[i].init();
      visited[i] = false;
    }
    x = 0; y = 0; orientation = 0;
    goal = -1;
    finished = false;
    shortestPathStr = "";

    start = newNode(0, 0);
    stackSize = 1;
    pathStack[0] = start;
  }

  // step(input) returns a movement string. Inputs are:
  // "L","R","S","LR","LS","SR","LSR","U","E" (case-insensitive)
  // It returns "" when finished (after the last move that included 'F').
  String step(String input) {
    if (finished) return ""; // once finished, return empty on subsequent calls

    int cur = pathStack[stackSize - 1];
    visited[cur] = true;

    input.toUpperCase();
    bool isGoal = (input.indexOf('E') >= 0);
    input.replace("E", "");

    bool dead = false;

    if (!nodes[cur].hasDirs) {
      // first time at node: parse input and store absolute directions in order L,S,R
      if (input == "U") {
        nodes[cur].hasDirs = true;
        nodes[cur].dirCount = 0; // dead end
        dead = true;
      } else {
        // check presence of L, S, R in that order
        nodes[cur].dirCount = 0;
        if (input.indexOf('L') >= 0) {
          int absd = turnAbs(orientation, LEFT);
          nodes[cur].dirList[nodes[cur].dirCount++] = absd;
        }
        if (input.indexOf('S') >= 0) {
          int absd = turnAbs(orientation, STRAIGHT);
          nodes[cur].dirList[nodes[cur].dirCount++] = absd;
        }
        if (input.indexOf('R') >= 0) {
          int absd = turnAbs(orientation, RIGHT);
          nodes[cur].dirList[nodes[cur].dirCount++] = absd;
        }
        nodes[cur].hasDirs = true;
      }
    }

    if (isGoal) {
      goal = cur;
      dead = true;
    }

    String out = "";

    if (dead) {
      out += backtrack();
      out += forwardOnce();
    } else {
      String mv = forwardOnce();
      if (mv.length() > 0) out += mv;
      else {
        out += backtrack();
        out += forwardOnce();
      }
    }

    // final global done check
    if (doneGlobal()) {
      // compute shortest path and store, append 'F' to last move as requested
      finished = true;
      shortestPathStr = computeShortestPath();
      if (out.length() > 0) {
        out += "F";
      } else {
        // if there was no move this call but it's now done, we return "F"
        out = "F";
      }
    }

    return out;
  }

  String shortestPathStr;

private:
  Node nodes[MAX_NODES];
  bool visited[MAX_NODES];
  int nodeCount;

  int pathStack[MAX_STACK];
  int stackSize;

  int start;
  int goal;
  int x, y;           // robot coordinates
  int orientation;    // 0=N,1=E,2=S,3=W

  bool finished;

  int newNode(int nx, int ny) {
    // lookup first
    for (int i = 0; i < nodeCount; ++i) {
      if (nodes[i].x == nx && nodes[i].y == ny) return i;
    }
    if (nodeCount >= MAX_NODES) return 0; // defensive, shouldn't happen
    nodes[nodeCount].init();
    nodes[nodeCount].x = nx;
    nodes[nodeCount].y = ny;
    return nodeCount++;
  }

  // forward once using stored dirList order
  String forwardOnce() {
    int cur = pathStack[stackSize - 1];
    if (!nodes[cur].hasDirs) return "";

    for (int k = 0; k < nodes[cur].dirCount; ++k) {
      int absdir = nodes[cur].dirList[k];
      int neigh = nodes[cur].neigh[absdir];
      if (neigh == -1 || !visited[neigh]) {
        // decide relative move
        int rel = absToRel(orientation, absdir);
        String out = "";
        if (rel != STRAIGHT) {
          // perform turn in place (update orientation to absdir)
          orientation = absdir;
          char c = relSymbol(rel);
          out += c;
        }
        out += 'S';
        // move forward physically
        moveForwardCoords(x, y, orientation);

        int nxt = newNode(x, y);
        nodes[cur].neigh[absdir] = nxt;
        nodes[nxt].neigh[(absdir + 2) % 4] = cur;

        if (!visited[nxt]) {
          pathStack[stackSize++] = nxt;
        }
        return out;
      }
    }
    return "";
  }

  // find nearest ancestor with unexplored branch (like python version)
  int findAncestor() {
    for (int i = stackSize - 1; i >= 0; --i) {
      int nid = pathStack[i];
      int child = (i + 1 < stackSize) ? pathStack[i + 1] : -1;
      for (int k = 0; k < nodes[nid].dirCount; ++k) {
        int d = nodes[nid].dirList[k];
        int neigh = nodes[nid].neigh[d];
        if (neigh == -1) return i;
        if (neigh == child) continue;
        if (!visited[neigh]) return i;
      }
    }
    return -1;
  }

  // backtrack to ancestor and return command string
  String backtrack() {
    int anc = findAncestor();
    if (anc == -1) return "";

    String out = "";
    for (int j = stackSize - 1; j > anc; --j) {
      int u = pathStack[j];
      int p = pathStack[j - 1];

      int targetAbs = -1;
      // find abs dir u -> p
      for (int d = 0; d < 4; ++d) {
        if (nodes[u].neigh[d] == p) {
          targetAbs = d;
          break;
        }
      }
      if (targetAbs == -1) {
        // fallback: check parent neigh
        for (int d = 0; d < 4; ++d) {
          if (nodes[p].neigh[d] == u) {
            targetAbs = (d + 2) % 4;
            break;
          }
        }
      }
      if (targetAbs == -1) continue; // defensive

      int rel = absToRel(orientation, targetAbs);
      if (rel != STRAIGHT) {
        char c = relSymbol(rel);
        out += c;
        orientation = targetAbs; // orientation becomes absolute target
      }
      out += 'S';
      moveForwardCoords(x, y, orientation);
    }

    // trim stack to ancestor
    stackSize = anc + 1;
    return out;
  }

  // global done check: every observed node has neighbours for all its listed dirs and visited
  bool doneGlobal() {
    if (goal == -1) return false;
    for (int i = 0; i < nodeCount; ++i) {
      if (!nodes[i].hasDirs) return false;
      for (int k = 0; k < nodes[i].dirCount; ++k) {
        int d = nodes[i].dirList[k];
        int neigh = nodes[i].neigh[d];
        if (neigh == -1) return false;
        if (!visited[neigh]) return false;
      }
    }
    return true;
  }

  // compute shortest path BFS, return command string (not printed by step)
  String computeShortestPath() {
    if (goal == -1) return "";

    int q[MAX_NODES];
    int qh = 0, qt = 0;
    int prev[MAX_NODES];
    for (int i = 0; i < nodeCount; ++i) prev[i] = -2;
    q[qt++] = start;
    prev[start] = -1;

    while (qh < qt) {
      int u = q[qh++];
      if (u == goal) break;
      for (int d = 0; d < 4; ++d) {
        int v = nodes[u].neigh[d];
        if (v >= 0 && prev[v] == -2) {
          prev[v] = u;
          q[qt++] = v;
        }
      }
    }

    if (prev[goal] == -2) return "";

    // reconstruct path
    int path[MAX_NODES];
    int plen = 0;
    int cur = goal;
    while (cur != -1 && cur != -2) {
      path[plen++] = cur;
      cur = prev[cur];
    }
    // reverse
    for (int i = 0; i < plen / 2; ++i) {
      int t = path[i];
      path[i] = path[plen - 1 - i];
      path[plen - 1 - i] = t;
    }

    int orientLocal = 0; // assume start facing North
    String out = "";
    for (int i = 0; i < plen - 1; ++i) {
      Node &nu = nodes[path[i]];
      Node &nv = nodes[path[i + 1]];
      int absdir;
      if (nv.x == nu.x && nv.y == nu.y + 1) absdir = 0;
      else if (nv.x == nu.x + 1 && nv.y == nu.y) absdir = 1;
      else if (nv.x == nu.x && nv.y == nu.y - 1) absdir = 2;
      else absdir = 3;
      int rel = absToRel(orientLocal, absdir);
      if (rel != STRAIGHT) {
        out += relSymbol(rel);
        orientLocal = absdir;
      }
      out += 'S';
    }
    return out;
  }
};

// ------------------------------------------------------------
// Example usage in Arduino setup() to run your test sequence
// ------------------------------------------------------------

DFSSimulator sim;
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
  SerialBT.println("Checking turn");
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
    SerialBT.println("Checking turn");

  update();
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
  float targetYawLocal = startYaw + 180.0f;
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
void lineFollowPath() {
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
// Call example:
// path_follow("LSRS", 120);

void path_follow(const String &path) {

  for (unsigned int i = 0; i < path.length(); ++i) {
    char move = path.charAt(i);

    switch (move) {

      // ================= LEFT =================
      case 'L':
        SerialBT.println("Left");
        left(speed);

        break;

      // ================= RIGHT =================
      case 'R':
        SerialBT.println("Right");
        right(speed);
        break;

      // ================= U TURN =================
      case 'U':
        SerialBT.println("Uturn");
        u_turn(speed);
        break;

      // ================= STRAIGHT =================
      case 'S': {
        SerialBT.println("Straight");
        int lastLineFollowDistance = 0.0f;
        long startLeft = leftCount;
        long startRight = rightCount;
        float dist = 0.0f;

        while (true) {
          update();

          long dL = leftCount - startLeft;
          long dR = rightCount - startRight;
          float avgCounts = (abs(dL) + abs(dR)) / 2.0f;
          dist = (avgCounts / (float)CPR) * wheel_circumference_cm;
          lastLineFollowDistance = dist;

          // Junction / distance break
          if (
            (l2 == 0 && l3 == 0 && l4 == 0) ||
            (r2 == 0 && r3 == 0 && r4 == 0) ||
            (
              (l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) &&
              (r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1)
            ) 
          ) {
            forward(speed,10);
            break;}
            else if(dist>25.0f){
            break;
          }
        else if(
  // Far right only (R4 = 0, everything else = 1)
  
  // Far left only (L4 = 0, everything else = 1)
  (l4 == 0 && l3 == 1 && l2 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // Slightly left (L3 = 0)
  (l3 == 0 && l4 == 1 && l2 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // Mid-left (L2 & L3 = 0)
  (l2 == 0 && l3 == 0 && l4 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // Diagonal left (L4 & L2 = 0, L3 = 1)
  (l4 == 0 && l3 == 1 && l2 == 0 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // Both far-left sensors detect line (L4 & L3 = 0)
  (l4 == 0 && l3 == 0 && l2 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // Far-left & inner-mid (L4 & L2 = 0)
  (l4 == 0 && l2 == 0 && l3 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // ✅ Both outermost detect line (L4 & R4 = 0, others 1)
  (l4 == 0 && r4 == 0 &&
   l3 == 1 && l2 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1) ||

  // ✅ Both mid-outer detect line (L3 & R3 = 0, others 1)
  (l3 == 0 && r3 == 0 &&
   l4 == 1 && l2 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r4 == 1)
)

{
    while (true) {
    update();
    if (l1 == 0) break;
 // placeholder for progress, can be dynamic// decrement gradually
    analogWrite(lf, 0);
    analogWrite(lb, 100);
    analogWrite(rf, 100);
    analogWrite(rb, 0);
  }
  }
  else if(
  // Far right only (R4 = 0, everything else = 1)
  (
  // Far right only (R4 = 0, everything else = 1)
  (r4 == 0 && r3 == 1 && r2 == 1 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

  // Slightly right (R3 = 0, rest 1)
  (r3 == 0 && r4 == 1 && r2 == 1 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

  // Mid-right (R2 & R3 = 0)
  (r2 == 0 && r3 == 0 && r4 == 1 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

  // Diagonal right (R4 & R2 = 0, R3 = 1)
  (r4 == 0 && r3 == 1 && r2 == 0 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

  // Both far-right sensors detect line (R4 & R3 = 0)
  (r4 == 0 && r3 == 0 && r2 == 1 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

  // Far-right & inner-mid detect line (R4 & R2 = 0)
  (r4 == 0 && r2 == 0 && r3 == 1 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1)
)

)
{
   while (true) {
    update();
    if (r1 == 0) break;

    // Linearly reduce speed/ decrement gradually
    analogWrite(lf, 100);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, 100);
  }
}
          else {
            lineFollowPath();
          }
        }

        stop();
        break;
      }

      // ================= FINISH =================
      case 'F':
        stop();
        return;

      default:
        delay(50);
        break;
    }

    delay(100);
  }

  stop();
}

void loop() {
String storedPath = readPathFromNVS();
   int buttonState = digitalRead(BUTTON_PIN);
   update();
   path_follow("SRSRSSF");

   stop();
   delay(1000);
  /*if ((l2 == 0 && l3 == 0 && l4 == 0) || (r2 == 0 && r3 == 0 && r4 == 0)||(l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1 &&
                   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ) {
      update();              
      if (r3 == 0 && r4 == 0 && l3 == 0 && l4 == 0 && r2 == 0 && r1 == 0 && l2 == 0 && l1 == 0) {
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
     path_follow(res);
   }
   else{
     String res = sim.step("LSR");
     SerialBT.println("LSR");
        SerialBT.println(res);
     path_follow(res);
   }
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
     path_follow(res);
   }
   else{
     String res = sim.step("LS");
     SerialBT.println("LS:");
        SerialBT.println(res);
     path_follow(res);
   }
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
     path_follow( res);
   }
   else{
     String res = sim.step("SR");
     SerialBT.println("SR:");
        SerialBT.println(res);
     path_follow( res);
   }}
  else if (l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1 && r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) {

        String res = sim.step("U");
        SerialBT.println("U:");
        SerialBT.println(res);
        path_follow(res);
      }
    }
    else if(
  // Far right only (R4 = 0, everything else = 1)
  
  // Far left only (L4 = 0, everything else = 1)
  (l4 == 1 && l3 == 1 && l2 == 0 && l1 == 0 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  (l4 == 0 && l3 == 1 && l2 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // Slightly left (L3 = 0)
  (l3 == 0 && l4 == 1 && l2 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // Mid-left (L2 & L3 = 0)
  (l2 == 0 && l3 == 0 && l4 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // Diagonal left (L4 & L2 = 0, L3 = 1)
  (l4 == 0 && l3 == 1 && l2 == 0 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // Both far-left sensors detect line (L4 & L3 = 0)
  (l4 == 0 && l3 == 0 && l2 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // Far-left & inner-mid (L4 & L2 = 0)
  (l4 == 0 && l2 == 0 && l3 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1 && r4 == 1) ||

  // ✅ Both outermost detect line (L4 & R4 = 0, others 1)
  (l4 == 0 && r4 == 0 &&
   l3 == 1 && l2 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r3 == 1) ||

  // ✅ Both mid-outer detect line (L3 & R3 = 0, others 1)
  (l3 == 0 && r3 == 0 &&
   l4 == 1 && l2 == 1 && l1 == 1 &&
   r1 == 1 && r2 == 1 && r4 == 1)
||
(l3 == 0 && r3 == 1 &&
   l4 == 1 && l2 == 0 && l1 == 0 &&
   r1 == 1 && r2 == 1 && r4 == 1)
)

{
    while (true) {
    update();
    if (l1 == 0 && r1 == 0) break;
 // placeholder for progress, can be dynamic// decrement gradually
    analogWrite(lf, 0);
    analogWrite(lb, 100);
    analogWrite(rf, 100);
    analogWrite(rb, 0);
  }
  }
  else if(
  // Far right only (R4 = 0, everything else = 1)
  (
  // Far right only (R4 = 0, everything else = 1)
  (r4 == 0 && r3 == 1 && r2 == 1 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

  // Slightly right (R3 = 0, rest 1)
  (r3 == 0 && r4 == 1 && r2 == 1 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

  // Mid-right (R2 & R3 = 0)
  (r2 == 0 && r3 == 0 && r4 == 1 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

  // Diagonal right (R4 & R2 = 0, R3 = 1)
  (r4 == 0 && r3 == 1 && r2 == 0 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

  // Both far-right sensors detect line (R4 & R3 = 0)
  (r4 == 0 && r3 == 0 && r2 == 1 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

   (r4 == 1 && r3 == 1 && r2 == 0 && r1 == 0 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1) ||

  // Far-right & inner-mid detect line (R4 & R2 = 0)
  (r4 == 0 && r2 == 0 && r3 == 1 && r1 == 1 &&
   l1 == 1 && l2 == 1 && l3 == 1 && l4 == 1)
)


)
{
   while (true) {
    update();
    if (r1 == 0 && l1 == 0) break;

    // Linearly reduce speed/ decrement gradually
    analogWrite(lf, 100);
    analogWrite(lb, 0);
    analogWrite(rf, 0);
    analogWrite(rb, 100);
  }}
  else {
    lineFollowFollow();
  }*/

}




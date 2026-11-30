/*
 * bot.ino  --  maze solving line follower for Arduino Nano (ATmega328P)
 *
 * Hardware layer around bot_core.h (the brain, a 1:1 port of Simulation/bot.py
 * that is verified with  python3 tester.py --all --bot c --bot-hz 1000).
 * Wiring, sensor calibration and motor driver follow the previous line follower
 * code (Simulation/Basic_line_follower_code): TB6612FNG, 7 analog IR sensors on
 * A0..A6, two push buttons, LED on D13.
 *
 * Buttons
 *   D11  CALIBRATE  bot spins on the spot for ~3 s over the line, records the
 *                   white/black range of every sensor (saved to EEPROM)
 *   D12  START      1 s later the run starts.  First press after power-on with no
 *                   saved map = DRY RUN (explore); with a saved map = MAIN RUN.
 *                   Pressing during a run = emergency stop.
 *   hold D12 while powering on (2 s) = forget the saved map
 *
 * LED (D13)
 *   at power-on: 1 blink = fresh brain, 2 blinks = map restored, fast flashing = not calibrated yet
 *   flickers during the 1 s countdown, steady ON when the bot has finished
 *
 * Wiring
 *   IR sensors  A0 A1 A2 A3 A4 A5 A6 = LSen_Edge LSen_2 LSen_1 CentSen RSen_1 RSen_2 RSen_Edge
 *   TB6612FNG   motor A = LEFT  : AIN1 D4, AIN2 D3, PWMA D9
 *               motor B = RIGHT : BIN1 D6, BIN2 D7, PWMB D10
 *               STBY D5 (driven HIGH; harmless if the board has the enable jumper)
 *   encoders    optional, USE_ENCODERS 1: left D2, right D8 (single channel)
 */
#include <EEPROM.h>

// ------------------------------------------------------------------ build options
#define DEBUG 0                  // 1: state changes + status line on Serial 115200 (costs ~8 KB flash, 200 B RAM)
#define BOT_DEBUG DEBUG
#define BOT_MAX_NODES 40         // RAM: 13 B per node, 5 B per edge (+6 B per node of scratch; EEPROM holds 1 KB)
#define BOT_MAX_EDGES 52

// ------------------------------------------------------------------ hardware
const uint8_t PIN_SENS[7] = {A0, A1, A2, A3, A4, A5, A6};
#define IS_BLACK_LINE 1          // 1: black line on white, 0: white line on black

#define AIN1 4                   // TB6612FNG, motor A = left wheel
#define AIN2 3
#define PWMA 9
#define BIN1 6                   // motor B = right wheel
#define BIN2 7
#define PWMB 10
#define STBY 5
#define L_REVERSED 0             // 1 if the left wheel runs backwards when it should go forward
#define R_REVERSED 0

#define PIN_LED 13
#define PIN_BTN_CAL 11
#define PIN_BTN_START 12

#define WHEEL_V_MAX 1.5f         // m/s the wheel does at PWM 255 on a fresh battery  -- MEASURE THIS
#define PWM_MIN 30               // PWM below which the motor does not turn at all     -- MEASURE THIS

#define USE_ENCODERS 0           // 1: dead reckon from wheel encoders instead of the commanded speeds
#define PIN_ENC_L 2              // INT0
#define PIN_ENC_R 8              // PCINT0
#define ENC_TICKS_PER_M 1000.0f  // encoder edges (both edges counted) per metre of wheel travel -- MEASURE THIS

#define CAL_SPIN_PWM 50          // wheel PWM while spinning for calibration
#define CAL_TIME_MS 3000

// ------------------------------------------------------------------ brain tunables
// Overrides the defaults in bot_core.h (defining BOT_V_START skips that whole block, so every
// value is listed here).  SLOW SETTING: travel speeds are half of the simulated bot's,
// pivot speeds (V_TURN, V_TURN_SLOW) are a third.  All speeds in m/s.
#define BOT_V_START 0.25f
#define BOT_V_EXPLORE       0.60f   // m/s on unknown lines
#define BOT_V_KNOWN         0.65f   // m/s on already-measured lines
#define BOT_V_FAST          0.75f   // m/s main run, straights
#define BOT_V_APPROACH      0.35f   // m/s when a known junction is near
#define BOT_V_JUNC          0.30f   // m/s passing a junction before a pivot
#define BOT_V_JUNC_STRAIGHT 0.45f   // m/s passing straight through a known junction
#define BOT_V_TURN          0.28f   // wheel speed while pivoting (fast phase)
#define BOT_V_TURN_SLOW     0.09f   // wheel speed for the last degrees onto the line
#define BOT_TURN_SLOW_ANGLE 30.0f   // deg left to go when we slow the pivot
#define BOT_YAW_SLEW        80.0f   // rad/s^2, how fast the yaw rate can change
#define BOT_HEADING_TAU     0.4f    // s, straight lines pull the heading estimate back
#define BOT_EXPECT_R        0.35f   // m, match radius for the node expected at the end of a known edge
#define BOT_V_LOST          0.15f
#define BOT_V_FINISH        0.15f
#define BOT_ACCEL_UP        3.0f    // m/s^2 ramp of the commanded speed
#define BOT_KP              0.10f   // m/s wheel difference per cm of line error
#define BOT_KD              0.0025f // m/s per cm/s
#define BOT_BRAKE_DIST      0.35f   // m before a known junction start slowing
#define BOT_JUNC_ADVANCE    0.150f  // m from first edge hit until the axle sits on the junction
#define BOT_JUNC_COMP       0.5f    // fraction of the predicted stopping distance taken off
#define BOT_END_LEN         0.06f   // m of "all seven black" => finish box
#define BOT_LOST_LEN        0.04f   // m of "nothing" => dead end
#define BOT_MATCH_R         0.16f   // m, same node if within this distance
#define BOT_TURN_WINDOW     25.0f   // deg, accept the line this close to the target heading
#define BOT_DRY_BUDGET      105.0f  // s, stop exploring and head home after this
#define BOT_PRUNE           1       // skip exits that cannot be on a shorter route
#define BOT_PRUNE_MARGIN_MM 300     // mm of safety on that bound
// ===================== bot_core.h (the brain, pasted in so this is one file) =====================
/*
 * bot_core.h  --  the line-follower brain, portable C++
 *
 * A 1:1 port of Simulation/bot.py.  No Arduino calls, no heap, no STL, so the
 * very same file is compiled into the Nano sketch (bot.ino) and into the desktop
 * simulator (Simulation/core_shim.cpp -> tester.py --bot c).
 *
 * Interface:
 *   BotCore bot;
 *   bot.begin();                              fresh brain, dry run
 *   bot.update(on, dt, vl, vr);               on[7] = sensors see black (L->R), dt in s
 *                                              -> wheel surface speeds in m/s (-1.5..1.5)
 *   bot.newRun();                             start button for the main run (memory kept)
 *   bot.led                                   true when finished
 *   bot.setMeasured(vl, vr);                  optional: encoder speeds for dead reckoning
 *
 * Memory budget (ATmega328P, 2 KB RAM): nodes 13 B each, edges 5 B each, plus
 * 6 B per node of planner scratch.  40 nodes / 52 edges is ~1.0 KB; the 7x7
 * mazes of the simulation need up to 36 nodes.
 */
#include <stdint.h>
#include <math.h>
#include <string.h>
#include <stdio.h>

#ifndef BOT_MAX_NODES
#define BOT_MAX_NODES 40
#endif
#ifndef BOT_MAX_EDGES
#define BOT_MAX_EDGES 52
#endif
#ifndef BOT_DEBUG
#define BOT_DEBUG 0
#endif

// ------------------------------------------------------------- geometry (m)
#define BOT_SENSOR_FWD 0.135f     // centre sensor ahead of the axle midpoint
#define BOT_TRACK      0.155f     // wheel track
#define BOT_TAU_MOTOR  0.04f      // the bot's model of its own motors

// ------------------------------------------------------------- tunables
// (all overridable from the sketch with #define before including this file)
#ifndef BOT_V_START
#define BOT_V_START         0.50f
#define BOT_V_EXPLORE       1.20f   // m/s on unknown lines
#define BOT_V_KNOWN         1.30f   // m/s on already-measured lines
#define BOT_V_FAST          1.50f   // m/s main run, straights
#define BOT_V_APPROACH      0.70f   // m/s when a known junction is near
#define BOT_V_JUNC          0.60f   // m/s passing a junction before a pivot
#define BOT_V_JUNC_STRAIGHT 0.90f   // m/s passing straight through a known junction
#define BOT_V_TURN          0.85f   // wheel speed while pivoting (fast phase)
#define BOT_V_TURN_SLOW     0.28f   // wheel speed for the last degrees onto the line
#define BOT_TURN_SLOW_ANGLE 30.0f   // deg left to go when we slow the pivot
#define BOT_YAW_SLEW        80.0f   // rad/s^2, how fast the yaw rate can change
#define BOT_HEADING_TAU     0.4f    // s, straight lines pull the heading estimate back
#define BOT_EXPECT_R        0.35f   // m, match radius for the node expected at the end of a known edge
#define BOT_V_LOST          0.30f
#define BOT_V_FINISH        0.30f
#define BOT_ACCEL_UP        3.0f    // m/s^2 ramp of the commanded speed
#define BOT_KP              0.10f   // m/s wheel difference per cm of line error
#define BOT_KD              0.0025f // m/s per cm/s
#define BOT_BRAKE_DIST      0.35f   // m before a known junction start slowing
#define BOT_JUNC_ADVANCE    0.150f  // m from first edge hit until the axle sits on the junction
#define BOT_JUNC_COMP       0.5f    // fraction of the predicted stopping distance taken off
#define BOT_END_LEN         0.06f   // m of "all seven black" => finish box
#define BOT_LOST_LEN        0.04f   // m of "nothing" => dead end
#define BOT_MATCH_R         0.16f   // m, same node if within this distance
#define BOT_TURN_WINDOW     25.0f   // deg, accept the line this close to the target heading
#define BOT_DRY_BUDGET      105.0f  // s, stop exploring and head home after this
#define BOT_PRUNE           1       // skip exits that cannot be on a shorter route
#define BOT_PRUNE_MARGIN_MM 300     // mm of safety on that bound
#endif

#define BOT_NONE   0xFF
#define BOT_UNEXPL 0xFE
#define BOT_INF    0xFFFF

enum BotKind : uint8_t { K_START, K_JUNCTION, K_BEND, K_DEAD, K_END };
enum BotState : uint8_t { ST_START, ST_FOLLOW, ST_JUNC, ST_TURN, ST_LOST, ST_END_STOP, ST_STOPPED };
enum BotRun : uint8_t { RUN_DRY, RUN_MAIN };

struct BotNode {
    int16_t x, y;        // mm
    uint8_t kind;
    uint8_t ex[8];       // per heading index (0..7 = 0..315 deg): edge index, BOT_UNEXPL or BOT_NONE
};
struct BotEdge {
    uint8_t a, b;           // from node a leaving at heading ha(), arriving at b travelling hb()
    uint8_t hh;             // ha | hb << 4  (heading indices)
    uint16_t len;           // mm
    uint8_t ha() const { return hh & 7; }
    uint8_t hb() const { return hh >> 4; }
};

// -------------------------------------------------------------- logging
#if BOT_DEBUG
#if defined(ARDUINO) && defined(__AVR__)
#include <avr/pgmspace.h>
#define BLOG(fmt, ...) do { if (logFn) { char _b[80]; snprintf_P(_b, sizeof _b, PSTR(fmt), ##__VA_ARGS__); logFn(_b); } } while (0)
#else
#define BLOG(fmt, ...) do { if (logFn) { char _b[160]; snprintf(_b, sizeof _b, fmt, ##__VA_ARGS__); logFn(_b); } } while (0)
#endif
#else
#define BLOG(fmt, ...) do { } while (0)
#endif

class BotCore {
public:
    // ---- memory (public so the sketch can save/restore it)
    BotNode nodes[BOT_MAX_NODES];
    BotEdge edges[BOT_MAX_EDGES];
    uint8_t nNodes, nEdges, startNode, endNode;
    uint8_t run, state;
    bool led;
    float t;
    void (*logFn)(const char *);

    BotCore() : logFn(0) { begin(); }

    void begin() {
        nNodes = nEdges = 0;
        startNode = endNode = BOT_NONE;
        run = RUN_DRY;
        led = false;
        measured = false;
        resetRunState();
    }

    void newRun() {
        run = RUN_MAIN;
        led = false;
        resetRunState();
        BLOG("=== MAIN RUN === nodes %d edges %d", nNodes, nEdges);
    }

    void setMeasured(float vl, float vr) { measured = true; vlMeas = vl; vrMeas = vr; }

    void update(const bool *on, float dtIn, float &vl, float &vr) {
        dt = dtIn;
        t += dt;
        float ds = deadReckon();
        uint8_t nOn = 0;
        for (uint8_t i = 0; i < 7; i++) nOn += on[i] ? 1 : 0;
        bool innerOn = on[1] || on[2] || on[3] || on[4] || on[5];
        if (nOn == 7) allonDist += ds; else allonDist = 0.0f;
        step(on, nOn, innerOn, ds);
        vl = cmdL;
        vr = cmdR;
    }

    // for the sketch's status display
    float posX() const { return x; }
    float posY() const { return y; }
    float heading() const { return th; }

private:
    // ---- pose and run state
    float x, y, th, odo, vlEst, vrEst, wEst, vCmd, dt;
    float ePrev, deF, allonDist, lostDist, endDist, blind, odoLeave, tLeave;
    float cmdL, cmdR;
    float cosTh, sinTh, thCache;
    float vlMeas, vrMeas;
    bool measured, seenBar, goingHome;
    uint8_t leavingNode, leavingH, curEdge, expected;
    // ---- plan: leave planNode[i] via heading planHx[i]
    uint8_t planNode[BOT_MAX_NODES], planHx[BOT_MAX_NODES];
    uint8_t planLen, planPos;
    // ---- junction in progress
    float juncPx, juncPy, juncAdv;
    bool juncL, juncR;
    uint8_t juncVotes, juncSamples;
    // ---- pivot in progress
    uint8_t turnNode, turnTarget;
    int8_t turnDir;
    float turnTurned, turnNeed;
    // ---- planner scratch
    uint16_t distS[BOT_MAX_NODES], distA[BOT_MAX_NODES];
    uint8_t prevN[BOT_MAX_NODES], prevXH[BOT_MAX_NODES];   // prevXH: exit used | arrival heading << 4
    uint16_t bestCost;
    bool grid, worthAll;

    static constexpr float LAT_CM[7] = {3.8f, 2.0f, 1.0f, 0.0f, -1.0f, -2.0f, -3.8f};

    void resetRunState() {
        t = 0.0f;
        x = y = th = odo = 0.0f;
        vlEst = vrEst = wEst = vCmd = 0.0f;
        dt = 0.001f;
        state = ST_START;
        seenBar = false;
        ePrev = deF = allonDist = lostDist = endDist = blind = 0.0f;
        leavingNode = BOT_NONE;
        leavingH = 0;
        odoLeave = tLeave = 0.0f;
        curEdge = expected = BOT_NONE;
        planLen = planPos = 0;
        goingHome = false;
        cmdL = cmdR = 0.0f;
        thCache = 1e9f;
        cosTh = 1.0f;
        sinTh = 0.0f;
    }

    // ------------------------------------------------------------ helpers
    static float wrapDeg(float d) {
        while (d > 180.0f) d -= 360.0f;
        while (d < -180.0f) d += 360.0f;
        return d;
    }
    static float normDeg(float d) {
        while (d >= 360.0f) d -= 360.0f;
        while (d < 0.0f) d += 360.0f;
        return d;
    }
    uint8_t quant() const {                       // heading index 0..7 nearest to th
        int q = (int)(th / 45.0f + 0.5f);
        return (uint8_t)(q & 7);
    }
    bool planActive() const { return planPos < planLen; }

    void gotoState(uint8_t s) {
        BLOG("state %d -> %d", state, s);      // 0 START 1 FOLLOW 2 JUNC 3 TURN 4 LOST 5 END_STOP 6 STOPPED
        state = s;
    }

    float ramp(float target) {
        if (target < vCmd) vCmd = target;
        else {
            vCmd += BOT_ACCEL_UP * dt;
            if (vCmd > target) vCmd = target;
        }
        return vCmd;
    }

    float deadReckon() {
        float k = dt / BOT_TAU_MOTOR;
        if (k > 1.0f) k = 1.0f;
        if (measured) {
            vlEst = vlMeas;
            vrEst = vrMeas;
        } else {
            vlEst += (cmdL - vlEst) * k;
            vrEst += (cmdR - vrEst) * k;
        }
        float v = 0.5f * (vlEst + vrEst);
        float wDes = (vrEst - vlEst) / BOT_TRACK;
        if (measured) {
            wEst = wDes;
        } else {
            float lim = BOT_YAW_SLEW * dt;
            float dw = wDes - wEst;
            wEst += dw < -lim ? -lim : (dw > lim ? lim : dw);
        }
        if (fabsf(th - thCache) > 0.2f) {
            float r = th * 0.017453292f;
            cosTh = cosf(r);
            sinTh = sinf(r);
            thCache = th;
        }
        x += v * cosTh * dt;
        y += v * sinTh * dt;
        th = normDeg(th + wEst * 57.29578f * dt);
        float ds = fabsf(v) * dt;
        odo += ds;
        return ds;
    }

    void fwdPoint(float dist, float &px, float &py) const {
        float r = th * 0.017453292f;
        px = x + dist * cosf(r);
        py = y + dist * sinf(r);
    }

    float nodeDist(uint8_t n, float px, float py) const {
        float dx = nodes[n].x * 0.001f - px, dy = nodes[n].y * 0.001f - py;
        return sqrtf(dx * dx + dy * dy);
    }
    uint8_t other(uint8_t e, uint8_t n) const { return edges[e].a == n ? edges[e].b : edges[e].a; }
    uint8_t arriveH(uint8_t e, uint8_t frm) const {
        return edges[e].a == frm ? edges[e].hb() : (uint8_t)((edges[e].ha() + 4) & 7);
    }
    bool hasUnexplored(uint8_t n) const {
        for (uint8_t h = 0; h < 8; h++) if (nodes[n].ex[h] == BOT_UNEXPL) return true;
        return false;
    }

    // ------------------------------------------------------------ line following
    void follow(const bool *on, float vTarget, float gain) {
        float e, sum = 0.0f;
        uint8_t tot = 0;
        for (uint8_t i = 1; i <= 5; i++) if (on[i]) { tot++; sum += LAT_CM[i]; }
        if (tot) e = -sum / tot;
        else if (on[0]) e = -3.8f;
        else if (on[6]) e = 3.8f;
        else e = ePrev;
        float de = (e - ePrev) / dt;
        float a = dt / 0.01f;
        if (a > 1.0f) a = 1.0f;
        deF += (de - deF) * a;
        ePrev = e;
        float diff = gain * (BOT_KP * e + BOT_KD * deF);
        if (fabsf(e) < 0.6f && leavingNode != BOT_NONE && fabsf(wEst) < 1.0f) {
            // centred on the line => our heading is the line's heading (the way we left the node)
            float err = wrapDeg(leavingH * 45.0f - th);
            float a2 = dt / BOT_HEADING_TAU;
            if (a2 > 1.0f) a2 = 1.0f;
            th = normDeg(th + err * a2);
        }
        float f = 1.0f - 0.15f * fabsf(e);
        if (f < 0.35f) f = 0.35f;
        float v = ramp(vTarget * f);
        cmdL = v + diff;
        cmdR = v - diff;
    }

    // ------------------------------------------------------------ graph memory
    uint8_t match(float px, float py) const {
        uint8_t best = BOT_NONE;
        float bd = BOT_MATCH_R;
        for (uint8_t n = 0; n < nNodes; n++) {
            float d = nodeDist(n, px, py);
            if (d < bd) { best = n; bd = d; }
        }
        return best;
    }

    uint8_t newNode(float px, float py, uint8_t kind) {
        if (nNodes >= BOT_MAX_NODES) {
            BLOG("NODE MEMORY FULL");
            uint8_t best = 0;
            float bd = 1e9f;
            for (uint8_t n = 0; n < nNodes; n++) {
                float d = nodeDist(n, px, py);
                if (d < bd) { best = n; bd = d; }
            }
            return best;
        }
        BotNode &nd = nodes[nNodes];
        nd.x = (int16_t)lroundf(px * 1000.0f);
        nd.y = (int16_t)lroundf(py * 1000.0f);
        nd.kind = kind;
        memset(nd.ex, BOT_NONE, 8);
        return nNodes++;
    }

    // we are at a node. relMask: bit r set => an exit at relative heading index r was seen
    uint8_t arrive(uint8_t kind, uint8_t relMask, float px, float py) {
        uint8_t h = quant();
        th = h * 45.0f;
        uint8_t node = BOT_NONE;
        if (expected != BOT_NONE && nodeDist(expected, px, py) < BOT_EXPECT_R) node = expected;
        if (node == BOT_NONE) node = match(px, py);
        if (node == BOT_NONE) {
            node = newNode(px, py, kind);
            BLOG("NEW node %d kind %d at (%d,%d) arriving %d", node, kind, nodes[node].x, nodes[node].y, h * 45);
        } else {
            BLOG("matched node %d (kind %d) at (%d,%d) arriving %d (est %d,%d)", node, nodes[node].kind,
                 nodes[node].x, nodes[node].y, h * 45, (int)(px * 1000), (int)(py * 1000));
            bool nj = nodes[node].kind == K_JUNCTION || nodes[node].kind == K_BEND;
            bool kj = kind == K_JUNCTION || kind == K_BEND;
            if (nj && kj) { x = nodes[node].x * 0.001f; y = nodes[node].y * 0.001f; }
            if (kind == K_JUNCTION && nodes[node].kind == K_BEND) nodes[node].kind = K_JUNCTION;
        }
        if (kind == K_END) { nodes[node].kind = K_END; endNode = node; }
        uint8_t edge = BOT_NONE;
        if (leavingNode != BOT_NONE) {
            uint8_t a = leavingNode, ha = leavingH;
            float lenM = odo - odoLeave;
            if (lenM < 0.05f) lenM = 0.05f;
            uint16_t len = (uint16_t)(lenM * 1000.0f);
            uint8_t old = nodes[a].ex[ha];
            if (old < BOT_UNEXPL && other(old, a) == node) {
                edge = old;
                if (len < edges[edge].len) edges[edge].len = len;
            } else if (nEdges < BOT_MAX_EDGES) {
                edge = nEdges++;
                edges[edge].a = a;
                edges[edge].b = node;
                edges[edge].hh = ha | (h << 4);
                edges[edge].len = len;
                nodes[a].ex[ha] = edge;
                BLOG("edge %d->%d len %d mm (%d ms)", a, node, len, (int)((t - tLeave) * 1000));
            } else {
                BLOG("EDGE MEMORY FULL");
            }
        }
        uint8_t back = (h + 4) & 7;
        if (nodes[node].ex[back] >= BOT_UNEXPL) nodes[node].ex[back] = edge == BOT_NONE ? BOT_UNEXPL : edge;
        for (uint8_t r = 0; r < 8; r++)
            if (relMask & (1 << r)) {
                uint8_t k = (h + r) & 7;
                if (nodes[node].ex[k] == BOT_NONE) nodes[node].ex[k] = BOT_UNEXPL;
            }
        leavingNode = BOT_NONE;
        return node;
    }

    void depart(uint8_t node, uint8_t heading) {
        blind = 0.05f;
        leavingNode = node;
        leavingH = heading;
        odoLeave = odo;
        tLeave = t;
        uint8_t e = nodes[node].ex[heading];
        curEdge = e < BOT_UNEXPL ? e : BOT_NONE;
        expected = curEdge != BOT_NONE ? other(curEdge, node) : BOT_NONE;
        if (planActive() && planNode[planPos] == node) planPos++;
    }

    // node-level Dijkstra on edge length (mm) with a tiny turn penalty as tie-breaker.
    // fills dist[], prevN[], prevXH[]
    void dijkstra(uint8_t src, uint8_t h0, uint16_t *dist) {
        static const uint8_t PEN[5] = {0, 3, 6, 9, 12};       // 0.02 x {0,.15,.30,.45,.60} m
        bool vis[BOT_MAX_NODES];
        for (uint8_t i = 0; i < nNodes; i++) { dist[i] = BOT_INF; vis[i] = false; prevN[i] = BOT_NONE; }
        dist[src] = 0;
        prevXH[src] = h0 << 4;
        for (uint8_t it = 0; it < nNodes; it++) {
            uint8_t u = BOT_NONE;
            uint16_t bd = BOT_INF;
            for (uint8_t i = 0; i < nNodes; i++)
                if (!vis[i] && dist[i] < bd) { bd = dist[i]; u = i; }
            if (u == BOT_NONE) break;
            vis[u] = true;
            for (uint8_t hx = 0; hx < 8; hx++) {
                uint8_t e = nodes[u].ex[hx];
                if (e >= BOT_UNEXPL) continue;
                uint8_t v = other(e, u);
                int k = (int)hx - (int)(prevXH[u] >> 4);
                if (k < 0) k = -k;
                if (k > 4) k = 8 - k;
                uint32_t nd = (uint32_t)dist[u] + edges[e].len + PEN[k];
                if (nd > 65000u) nd = 65000u;
                if (nd < dist[v]) {
                    dist[v] = (uint16_t)nd;
                    prevN[v] = u;
                    prevXH[v] = hx | (arriveH(e, u) << 4);
                }
            }
        }
    }

    // builds the plan src -> dst from the last dijkstra() call. returns number of steps
    uint8_t pathTo(uint8_t src, uint8_t dst, const uint16_t *dist) {
        planLen = planPos = 0;
        if (dist[dst] == BOT_INF || dst == src) return 0;
        uint8_t n = 0, v = dst;
        while (v != src && prevN[v] != BOT_NONE && n < BOT_MAX_NODES) { n++; v = prevN[v]; }
        if (v != src) return 0;
        planLen = n;
        v = dst;
        while (n > 0) {
            uint8_t u = prevN[v];
            n--;
            planNode[n] = u;
            planHx[n] = prevXH[v] & 7;
            v = u;
        }
        return planLen;
    }

    void prepWorth() {
        worthAll = !BOT_PRUNE || endNode == BOT_NONE || startNode == BOT_NONE;
        if (worthAll) return;
        dijkstra(startNode, 0, distS);
        if (distS[endNode] == BOT_INF) { worthAll = true; return; }
        bestCost = distS[endNode];
        // every line met so far axis aligned => any route length >= Manhattan distance
        grid = true;
        for (uint8_t n = 0; n < nNodes && grid; n++)
            for (uint8_t h = 1; h < 8; h += 2)
                if (nodes[n].ex[h] != BOT_NONE) { grid = false; break; }
    }

    bool worth(uint8_t n) const {
        if (worthAll || distS[n] == BOT_INF) return true;
        int32_t dx = (int32_t)nodes[n].x - nodes[endNode].x, dy = (int32_t)nodes[n].y - nodes[endNode].y;
        if (dx < 0) dx = -dx;
        if (dy < 0) dy = -dy;
        int32_t lower = grid ? dx + dy : (int32_t)sqrtf((float)dx * dx + (float)dy * dy);
        int32_t bound = (int32_t)distS[n] + lower - BOT_PRUNE_MARGIN_MM;
        return bound < (int32_t)bestCost;
    }

    // which heading to leave node by. BOT_NONE = stop here
    uint8_t chooseExit(uint8_t node, bool recursed = false) {
        static const uint8_t PRIO[8] = {0, 3, 1, 5, 7, 6, 2, 4};   // straight, left, right, then diagonals, back last
        uint8_t h = quant();
        if (planActive() && planNode[planPos] == node) return planHx[planPos];
        if (planActive()) { BLOG("plan lost (unexpected node), re-planning"); planLen = planPos = 0; }
        if ((run == RUN_MAIN || goingHome) && endNode != BOT_NONE) {
            dijkstra(node, h, distA);
            if (pathTo(node, endNode, distA)) {
                BLOG("plan to END: %d steps, first %d", planLen, planHx[0] * 45);
                return planHx[0];
            }
            BLOG("no known route to the finish from here - exploring instead");
        }
        // ---- depth first, straight before left before right
        prepWorth();
        uint8_t best = BOT_NONE, bp = 255;
        if (worth(node)) {
            for (uint8_t hx = 0; hx < 8; hx++)
                if (nodes[node].ex[hx] == BOT_UNEXPL) {
                    uint8_t p = PRIO[(hx - h) & 7];
                    if (p < bp) { bp = p; best = hx; }
                }
        } else if (hasUnexplored(node)) {
            BLOG("pruned exits at node %d (cannot beat the known route)", node);
        }
        if (best != BOT_NONE) return best;
        dijkstra(node, h, distA);
        uint8_t target = BOT_NONE;
        uint16_t td = BOT_INF;
        for (uint8_t n = 0; n < nNodes; n++)
            if (n != node && distA[n] < td && hasUnexplored(n) && worth(n)) { td = distA[n]; target = n; }
        if (target != BOT_NONE && pathTo(node, target, distA)) {
            BLOG("backtrack to node %d: %d steps", target, planLen);
            return planHx[0];
        }
        // everything explored -> go home
        if (!goingHome && endNode != BOT_NONE && !recursed) {
            goingHome = true;
            BLOG("exploration complete, heading for the finish");
            return chooseExit(node, true);
        }
        // nothing left we can do except turn round and look again
        uint8_t back = (h + 4) & 7;
        return nodes[node].ex[back] != BOT_NONE ? back : BOT_NONE;
    }

    // turn (if needed) and depart
    void leaveVia(uint8_t node, uint8_t heading) {
        if (heading == BOT_NONE) {
            gotoState(ST_STOPPED);
            cmdL = cmdR = 0.0f;
            return;
        }
        float d = wrapDeg(heading * 45.0f - th);
        BLOG("at node %d leaving via %d (turn %d)", node, heading * 45, (int)d);
        if (fabsf(d) < 10.0f) {
            th = heading * 45.0f;
            depart(node, heading);
            gotoState(ST_FOLLOW);
            cmdL = cmdR = vCmd;
            return;
        }
        turnNode = node;
        turnTarget = heading;
        turnDir = (d > 0 || fabsf(d) > 170.0f) ? 1 : -1;
        turnTurned = 0.0f;
        turnNeed = fabsf(d);
        vCmd = 0.0f;
        gotoState(ST_TURN);
        turnCmd();
    }

    void turnCmd() {
        float remaining = fabsf(wrapDeg(turnTarget * 45.0f - th));
        bool fast = remaining > BOT_TURN_SLOW_ANGLE || (turnNeed > 170.0f && turnTurned < 90.0f);
        float s = (fast ? BOT_V_TURN : BOT_V_TURN_SLOW) * turnDir;
        cmdL = -s;
        cmdR = s;
    }

    float cruiseSpeed() const {
        if (curEdge != BOT_NONE) {
            float remaining = edges[curEdge].len * 0.001f - (odo - odoLeave);
            if (remaining < BOT_BRAKE_DIST) return BOT_V_APPROACH;
            return run == RUN_MAIN ? BOT_V_FAST : BOT_V_KNOWN;
        }
        return BOT_V_EXPLORE;
    }

    void juncCmd(const bool *on, bool innerOn) {
        float vT = BOT_V_JUNC;
        if (planActive() && planHx[planPos] == quant() && run == RUN_MAIN) vT = BOT_V_JUNC_STRAIGHT;
        if (innerOn) { follow(on, vT, 0.6f); return; }
        float v = ramp(vT);
        cmdL = cmdR = v;
    }

    void startJunc(const bool *on) {
        fwdPoint(BOT_SENSOR_FWD + 0.015f, juncPx, juncPy);
        juncAdv = 0.0f;
        juncL = on[0];
        juncR = on[6];
        juncVotes = juncSamples = 0;
        gotoState(ST_JUNC);
    }

    // ------------------------------------------------------------ the state machine
    void step(const bool *on, uint8_t nOn, bool innerOn, float ds) {
        uint8_t st = state;
        float px, py;

        if (st == ST_STOPPED) { cmdL = cmdR = 0.0f; return; }

        // ================================================================ START
        if (st == ST_START) {
            if (nOn == 7) seenBar = true;
            if (seenBar && innerOn && !on[0] && !on[6]) {
                if (startNode == BOT_NONE) {
                    fwdPoint(BOT_SENSOR_FWD, px, py);
                    startNode = newNode(px, py, K_START);
                    nodes[startNode].ex[0] = BOT_UNEXPL;
                    BLOG("start node at (%d,%d)", nodes[startNode].x, nodes[startNode].y);
                } else {
                    x = nodes[startNode].x * 0.001f - BOT_SENSOR_FWD;
                    y = nodes[startNode].y * 0.001f;
                    th = 0.0f;
                }
                allonDist = 0.0f;
                leavingNode = BOT_NONE;
                if (run == RUN_MAIN) {
                    uint8_t hx = chooseExit(startNode);
                    if (hx == BOT_NONE) { gotoState(ST_STOPPED); cmdL = cmdR = 0.0f; return; }
                    depart(startNode, hx);
                } else {
                    depart(startNode, 0);
                }
                gotoState(ST_FOLLOW);
                follow(on, BOT_V_EXPLORE, 1.0f);
                return;
            }
            if (seenBar) { follow(on, BOT_V_START, 1.0f); return; }   // steer onto the stem as soon as the bar is behind us
            float v = ramp(BOT_V_START);
            cmdL = cmdR = v;
            return;
        }

        // ================================================================ END_STOP
        if (st == ST_END_STOP) {
            endDist += ds;
            if (endDist >= 0.04f) {
                led = true;
                vCmd = 0.0f;
                gotoState(ST_STOPPED);
                cmdL = cmdR = 0.0f;
                return;
            }
            float v = ramp(BOT_V_FINISH);
            cmdL = cmdR = v;
            return;
        }

        // ================================================================ TURN
        if (st == ST_TURN) {
            turnTurned += fabsf(wEst) * 57.29578f * dt;
            float remaining = wrapDeg(turnTarget * 45.0f - th);
            bool close = fabsf(remaining) <= BOT_TURN_WINDOW || turnTurned > turnNeed + 45.0f;
            bool found = on[3] && !on[0] && !on[6] && nOn < 7;
            if (close && found && turnTurned > 10.0f) {
                th = turnTarget * 45.0f;
                ePrev = 0.0f;
                depart(turnNode, turnTarget);
                BLOG("line found after %d deg", (int)turnTurned);
                gotoState(ST_FOLLOW);
                cmdL = cmdR = vCmd;
                return;
            }
            if (turnTurned > turnNeed + 200.0f) {
                th = turnTarget * 45.0f;
                depart(turnNode, turnTarget);
                BLOG("turn gave up, carrying on");
                gotoState(ST_FOLLOW);
                cmdL = cmdR = vCmd;
                return;
            }
            turnCmd();
            return;
        }

        // ================================================================ finish box?
        if ((st == ST_FOLLOW || st == ST_JUNC || st == ST_LOST) && allonDist >= BOT_END_LEN) {
            fwdPoint(BOT_SENSOR_FWD + 0.04f, px, py);
            uint8_t node = arrive(K_END, 0, px, py);
            if (run == RUN_MAIN || goingHome) {
                endDist = 0.0f;
                BLOG("finish box reached");
                gotoState(ST_END_STOP);
                cmdL = cmdR = vCmd;
                return;
            }
            BLOG("finish box found during exploration, carrying on");
            uint8_t hx = chooseExit(node);
            if (hx == BOT_NONE || (node == endNode && goingHome && !planActive())) {
                endDist = 0.0f;
                BLOG("finish box, done exploring");
                gotoState(ST_END_STOP);
                cmdL = cmdR = vCmd;
                return;
            }
            leaveVia(node, hx);
            return;
        }

        if (run == RUN_DRY && !goingHome && t > BOT_DRY_BUDGET && endNode != BOT_NONE) {
            goingHome = true;
            planLen = planPos = 0;
            BLOG("time budget used up, heading home at the next node");
        }

        // ================================================================ FOLLOW
        if (st == ST_FOLLOW) {
            if (blind > 0.0f) {
                blind -= ds;
            } else if (on[0] || on[6]) {
                BLOG("edge hit L=%d R=%d", on[0], on[6]);
                startJunc(on);
                juncCmd(on, innerOn);
                return;
            }
            if (nOn == 0) {
                lostDist = 0.0f;
                BLOG("line vanished");
                gotoState(ST_LOST);
                float v = ramp(BOT_V_LOST);
                cmdL = cmdR = v;
                return;
            }
            follow(on, cruiseSpeed(), 1.0f);
            return;
        }

        // ================================================================ JUNC
        if (st == ST_JUNC) {
            juncAdv += ds;
            if (juncAdv < 0.05f) {
                juncL = juncL || on[0];
                juncR = juncR || on[6];
            } else if (juncAdv >= 0.07f && juncAdv <= 0.12f) {
                juncSamples++;
                if (innerOn) juncVotes++;
            }
            float vNow = 0.5f * (vlEst + vrEst);
            if (juncAdv >= BOT_JUNC_ADVANCE - BOT_JUNC_COMP * (vNow * vNow / 13.0f + vNow * 0.04f)) {
                bool straight = juncSamples > 0 && (uint16_t)juncVotes * 2 > juncSamples;
                uint8_t mask = 0, cnt = 0;
                if (straight) { mask |= 1 << 0; cnt++; }
                if (juncL) { mask |= 1 << 2; cnt++; }
                if (juncR) { mask |= 1 << 6; cnt++; }
                uint8_t kind = cnt >= 2 ? K_JUNCTION : K_BEND;
                uint8_t node = arrive(kind, mask, juncPx, juncPy);
                x = nodes[node].x * 0.001f;
                y = nodes[node].y * 0.001f;
                BLOG("junction mask %d -> node %d", mask, node);
                leaveVia(node, chooseExit(node));
                return;
            }
            juncCmd(on, innerOn);
            return;
        }

        // ================================================================ LOST
        if (st == ST_LOST) {
            lostDist += ds;
            if (on[0] || on[6]) {
                BLOG("edge hit while lost");
                startJunc(on);
                juncCmd(on, innerOn);
                return;
            }
            if (innerOn) {
                BLOG("line back");
                gotoState(ST_FOLLOW);
                follow(on, BOT_V_LOST, 1.0f);
                return;
            }
            if (lostDist >= BOT_LOST_LEN) {
                fwdPoint(BOT_SENSOR_FWD, px, py);
                uint8_t node = arrive(K_DEAD, 0, px, py);
                leaveVia(node, chooseExit(node));
                return;
            }
            float v = ramp(BOT_V_LOST);
            cmdL = cmdR = v;
            return;
        }

        cmdL = cmdR = 0.0f;
    }
};

constexpr float BotCore::LAT_CM[7];

// ===================== end of bot_core.h =====================

// ------------------------------------------------------------------ EEPROM layout
struct CalData { uint16_t magic; int16_t minV[7], maxV[7]; };
struct MapHeader { uint16_t magic; uint8_t nNodes, nEdges, startNode, endNode; };
#define CAL_MAGIC 0xCA1B
#define MAP_MAGIC 0x4C46
#define EE_CAL 0
#define EE_HDR (EE_CAL + sizeof(CalData))
#define EE_NODES (EE_HDR + sizeof(MapHeader))
#define EE_EDGES (EE_NODES + BOT_MAX_NODES * sizeof(BotNode))
static_assert(EE_EDGES + BOT_MAX_EDGES * sizeof(BotEdge) <= 1024, "graph does not fit in the Nano's 1 KB EEPROM");

// ------------------------------------------------------------------ state
BotCore bot;
CalData cal;
bool calibrated = false, haveMap = false;
enum Mode : uint8_t { WAIT, COUNTDOWN, RUN };
Mode mode = WAIT;
unsigned long tLoop = 0, tMode = 0, tStatus = 0;
float cmdL = 0, cmdR = 0;

#if USE_ENCODERS
volatile long encL = 0, encR = 0;
long encLPrev = 0, encRPrev = 0;
float vlMeas = 0, vrMeas = 0;
void isrL() { encL++; }
ISR(PCINT0_vect) { encR++; }
#endif

// ------------------------------------------------------------------ debug
#if DEBUG
void logLine(const char *s) {
  Serial.print(bot.t, 2);
  Serial.print(F("s  "));
  Serial.println(s);
}
#endif

// ------------------------------------------------------------------ sensors
// reading normalised to 0..1000 with the calibration, > 500 = on the line
int sensorNorm(uint8_t i) {
  long v = analogRead(PIN_SENS[i]);
  long lo = cal.minV[i], hi = cal.maxV[i];
  if (hi - lo < 20) return 0;                 // sensor never saw both colours
  v = (v - lo) * 1000 / (hi - lo);
  if (v < 0) v = 0;
  if (v > 1000) v = 1000;
  return IS_BLACK_LINE ? (int)v : (int)(1000 - v);
}

void readSensors(bool *on) {
  for (uint8_t i = 0; i < 7; i++) on[i] = sensorNorm(i) > 500;
}

// ------------------------------------------------------------------ motors (TB6612FNG)
void motorRun(uint8_t in1, uint8_t in2, uint8_t pwmPin, int pwm) {   // pwm -255..255, 0 = short brake
  if (pwm > 255) pwm = 255;
  if (pwm < -255) pwm = -255;
  if (pwm > 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);
    analogWrite(pwmPin, pwm);
  } else if (pwm < 0) {
    digitalWrite(in1, LOW); digitalWrite(in2, HIGH);
    analogWrite(pwmPin, -pwm);
  } else {
    digitalWrite(in1, HIGH); digitalWrite(in2, HIGH);
    analogWrite(pwmPin, 0);
  }
}

int speedToPwm(float v) {                       // m/s -> signed PWM through the measured wheel speed
  float mag = fabsf(v);
  if (mag < 0.02f) return 0;
  float p = PWM_MIN + (255 - PWM_MIN) * (mag / WHEEL_V_MAX);
  int pwm = p >= 255 ? 255 : (int)p;
  return v > 0 ? pwm : -pwm;
}

void motorsSet(float vl, float vr) {
  motorRun(AIN1, AIN2, PWMA, speedToPwm(L_REVERSED ? -vl : vl));
  motorRun(BIN1, BIN2, PWMB, speedToPwm(R_REVERSED ? -vr : vr));
}

void motorsOff() {
  motorRun(AIN1, AIN2, PWMA, 0);
  motorRun(BIN1, BIN2, PWMB, 0);
}

// ------------------------------------------------------------------ calibration (as the old code: spin and record)
void calibrate() {
#if DEBUG
  Serial.println(F("calibrating..."));
#endif
  for (uint8_t i = 0; i < 7; i++) { cal.minV[i] = analogRead(PIN_SENS[i]); cal.maxV[i] = cal.minV[i]; }
  motorRun(AIN1, AIN2, PWMA, L_REVERSED ? -CAL_SPIN_PWM : CAL_SPIN_PWM);
  motorRun(BIN1, BIN2, PWMB, R_REVERSED ? CAL_SPIN_PWM : -CAL_SPIN_PWM);
  unsigned long t0 = millis();
  while (millis() - t0 < CAL_TIME_MS) {
    digitalWrite(PIN_LED, (millis() / 50) & 1);
    for (uint8_t i = 0; i < 7; i++) {
      int v = analogRead(PIN_SENS[i]);
      if (v < cal.minV[i]) cal.minV[i] = v;
      if (v > cal.maxV[i]) cal.maxV[i] = v;
    }
  }
  motorsOff();
  digitalWrite(PIN_LED, LOW);
  cal.magic = CAL_MAGIC;
  EEPROM.put(EE_CAL, cal);
  calibrated = true;
#if DEBUG
  Serial.print(F("thresholds:"));
  for (uint8_t i = 0; i < 7; i++) { Serial.print(' '); Serial.print((cal.minV[i] + cal.maxV[i]) / 2); }
  Serial.println();
#endif
}

// ------------------------------------------------------------------ map in EEPROM
void saveMap() {
  MapHeader h = {MAP_MAGIC, bot.nNodes, bot.nEdges, bot.startNode, bot.endNode};
  EEPROM.put(EE_HDR, h);
  for (uint8_t i = 0; i < bot.nNodes; i++) EEPROM.put(EE_NODES + i * sizeof(BotNode), bot.nodes[i]);
  for (uint8_t i = 0; i < bot.nEdges; i++) EEPROM.put(EE_EDGES + i * sizeof(BotEdge), bot.edges[i]);
}

bool loadMap() {
  MapHeader h;
  EEPROM.get(EE_HDR, h);
  if (h.magic != MAP_MAGIC || h.nNodes > BOT_MAX_NODES || h.nEdges > BOT_MAX_EDGES || h.endNode == BOT_NONE) return false;
  bot.begin();
  bot.nNodes = h.nNodes;
  bot.nEdges = h.nEdges;
  bot.startNode = h.startNode;
  bot.endNode = h.endNode;
  for (uint8_t i = 0; i < bot.nNodes; i++) EEPROM.get(EE_NODES + i * sizeof(BotNode), bot.nodes[i]);
  for (uint8_t i = 0; i < bot.nEdges; i++) EEPROM.get(EE_EDGES + i * sizeof(BotEdge), bot.edges[i]);
  return true;
}

void clearMap() {
  MapHeader h = {0, 0, 0, 0, 0};
  EEPROM.put(EE_HDR, h);
}

// ------------------------------------------------------------------ buttons / LED
bool btnDown(uint8_t pin) { return digitalRead(pin) == LOW; }

bool btnPressed(uint8_t pin, bool &was, unsigned long &tChange) {   // once per press, on release, debounced
  bool now = btnDown(pin);
  if (now != was && millis() - tChange > 30) {
    was = now;
    tChange = millis();
    if (!now) return true;
  }
  return false;
}
bool wasCal = false, wasStart = false;
unsigned long tCal = 0, tStart = 0;
bool calPressed() { return btnPressed(PIN_BTN_CAL, wasCal, tCal); }
bool startPressed() { return btnPressed(PIN_BTN_START, wasStart, tStart); }

void blink(uint8_t n, unsigned int ms) {
  for (uint8_t i = 0; i < n; i++) {
    digitalWrite(PIN_LED, HIGH); delay(ms);
    digitalWrite(PIN_LED, LOW); delay(ms);
  }
}

// ------------------------------------------------------------------ setup
void setup() {
  ADCSRA = (ADCSRA & ~0x07) | 0x04;    // ADC prescaler 16 (as before): ~20 us per analogRead
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT); pinMode(PWMB, OUTPUT);
  pinMode(STBY, OUTPUT); digitalWrite(STBY, HIGH);
  motorsOff();
  pinMode(PIN_BTN_CAL, INPUT_PULLUP);
  pinMode(PIN_BTN_START, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
#if USE_ENCODERS
  pinMode(PIN_ENC_L, INPUT_PULLUP);
  pinMode(PIN_ENC_R, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L), isrL, CHANGE);
  PCICR |= (1 << PCIE0);               // pin change interrupt on D8 (PCINT0)
  PCMSK0 |= (1 << PCINT0);
#endif
#if DEBUG
  Serial.begin(115200);
  bot.logFn = logLine;
  Serial.print(F("maze bot  nodes/edges max "));
  Serial.print(BOT_MAX_NODES); Serial.print('/'); Serial.println(BOT_MAX_EDGES);
#endif

  // hold START while powering on => forget the map
  if (btnDown(PIN_BTN_START)) {
    unsigned long t0 = millis();
    while (btnDown(PIN_BTN_START) && millis() - t0 < 2000) {}
    if (millis() - t0 >= 2000) {
      clearMap();
      blink(10, 50);
#if DEBUG
      Serial.println(F("map cleared"));
#endif
    }
    while (btnDown(PIN_BTN_START)) {}
  }
  EEPROM.get(EE_CAL, cal);
  calibrated = cal.magic == CAL_MAGIC;
  haveMap = loadMap();
  if (!haveMap) bot.begin();
  blink(haveMap ? 2 : 1, 200);
#if DEBUG
  Serial.println(calibrated ? F("calibration loaded") : F("NOT CALIBRATED: press D11 on the line"));
  Serial.println(haveMap ? F("map restored: START = main run") : F("fresh: START = dry run"));
#endif
  tLoop = micros();
}

// ------------------------------------------------------------------ loop
void loop() {
  bool on[7];

  // ---------------------------------------------------------------- WAIT
  if (mode == WAIT) {
    motorsOff();
    if (!calibrated) digitalWrite(PIN_LED, (millis() / 100) & 1);
    else digitalWrite(PIN_LED, bot.led ? HIGH : LOW);
    if (calPressed()) { delay(1000); calibrate(); }
    if (startPressed() && calibrated) {
      mode = COUNTDOWN;
      tMode = millis();
    }
#if DEBUG
    if (calibrated && millis() - tStatus > 500) {      // sensor test while waiting: 0..1000, * = black
      tStatus = millis();
      Serial.print(F("sensors"));
      for (uint8_t i = 0; i < 7; i++) {
        int v = sensorNorm(i);
        Serial.print(' '); Serial.print(v); Serial.print(v > 500 ? '*' : ' ');
      }
      Serial.println();
    }
#endif
    return;
  }

  // ---------------------------------------------------------------- COUNTDOWN
  if (mode == COUNTDOWN) {
    digitalWrite(PIN_LED, (millis() / 100) & 1);
    if (millis() - tMode >= 1000) {
      if (haveMap) bot.newRun(); else bot.begin();
#if DEBUG
      Serial.println(haveMap ? F("MAIN RUN") : F("DRY RUN"));
#endif
#if USE_ENCODERS
      noInterrupts(); encLPrev = encL; encRPrev = encR; interrupts();
      vlMeas = vrMeas = 0;
#endif
      cmdL = cmdR = 0;
      mode = RUN;
      tLoop = micros();
      digitalWrite(PIN_LED, LOW);
    }
    return;
  }

  // ---------------------------------------------------------------- RUN
  unsigned long now = micros();
  float dt = (now - tLoop) * 1e-6f;
  tLoop = now;
  if (dt > 0.05f) dt = 0.05f;
  if (dt < 0.0001f) dt = 0.0001f;

#if USE_ENCODERS
  long l, r;
  noInterrupts(); l = encL; r = encR; interrupts();
  float dl = (l - encLPrev) / ENC_TICKS_PER_M, dr = (r - encRPrev) / ENC_TICKS_PER_M;
  encLPrev = l; encRPrev = r;
  if (cmdL < 0) dl = -dl;                     // single-channel encoders: direction from the command
  if (cmdR < 0) dr = -dr;
  float a = dt / 0.02f; if (a > 1) a = 1;      // 20 ms smoothing of the tick rate
  vlMeas += (dl / dt - vlMeas) * a;
  vrMeas += (dr / dt - vrMeas) * a;
  bot.setMeasured(vlMeas, vrMeas);
#endif

  readSensors(on);
  bot.update(on, dt, cmdL, cmdR);
  if (cmdL > WHEEL_V_MAX) cmdL = WHEEL_V_MAX; else if (cmdL < -WHEEL_V_MAX) cmdL = -WHEEL_V_MAX;
  if (cmdR > WHEEL_V_MAX) cmdR = WHEEL_V_MAX; else if (cmdR < -WHEEL_V_MAX) cmdR = -WHEEL_V_MAX;
  motorsSet(cmdL, cmdR);
  digitalWrite(PIN_LED, bot.led ? HIGH : LOW);

  bool stopped = bot.state == ST_STOPPED;
  if (stopped || startPressed()) {
    motorsOff();
#if DEBUG
    Serial.print(stopped ? F("run finished") : F("ABORTED"));
    Serial.print(F(" at ")); Serial.print(bot.t, 1); Serial.print(F(" s, nodes "));
    Serial.print(bot.nNodes); Serial.print(F(" edges ")); Serial.println(bot.nEdges);
#endif
    if (stopped && bot.run == RUN_DRY && bot.endNode != BOT_NONE) {
      saveMap();
      haveMap = true;
#if DEBUG
      Serial.println(F("map saved: START = main run"));
#endif
    }
    mode = WAIT;
    return;
  }

#if DEBUG
  if (millis() - tStatus > 500) {
    tStatus = millis();
    Serial.print(F("t ")); Serial.print(bot.t, 1);
    Serial.print(F(" st ")); Serial.print(bot.state);
    Serial.print(F(" pos ")); Serial.print(bot.posX(), 2); Serial.print(' '); Serial.print(bot.posY(), 2);
    Serial.print(F(" hd ")); Serial.print((int)bot.heading());
    Serial.print(F(" cmd ")); Serial.print(cmdL, 2); Serial.print(' '); Serial.print(cmdR, 2);
    Serial.print(F(" dt_us ")); Serial.println((unsigned long)(dt * 1e6f));
  }
#endif
}

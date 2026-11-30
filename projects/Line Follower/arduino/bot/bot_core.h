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
#pragma once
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
// ---- scouting (dry) run speeds, m/s.  Slow, so that pivots and branches are seen reliably.
#define BOT_V_START         0.19f   // m/s accelerating from the start, all sensors on white
#define BOT_V_EXPLORE       0.45f   // m/s on unknown lines
#define BOT_V_KNOWN         0.49f   // m/s on already-measured lines (backtracking)
#define BOT_V_FAST          0.49f   // (main run only, see BOT_MV_FAST)
#define BOT_V_APPROACH      0.26f   // m/s when a known junction is near
#define BOT_V_JUNC          0.225f  // m/s passing a junction before a pivot
#define BOT_V_JUNC_STRAIGHT 0.30f   // m/s passing straight through a known junction
#define BOT_V_TURN          0.21f   // wheel speed while pivoting (fast phase)
#define BOT_V_TURN_SLOW     0.0675f // wheel speed for the last degrees onto the line
#define BOT_V_LOST          0.11f
#define BOT_V_FINISH        0.11f
// ---- main run speeds, m/s.  Straights at the original full speed, pivots about twice the scouting pivots.
#define BOT_MV_START        0.50f
#define BOT_MV_EXPLORE      0.45f   // only if the main run has to explore after all
#define BOT_MV_KNOWN        1.30f
#define BOT_MV_FAST         1.50f   // straights on the known route
#define BOT_MV_APPROACH     0.70f
#define BOT_MV_JUNC         0.60f
#define BOT_MV_JUNC_STRAIGHT 0.90f
#define BOT_MV_TURN         0.42f
#define BOT_MV_TURN_SLOW    0.135f
#define BOT_MV_LOST         0.30f
#define BOT_MV_FINISH       0.30f
// ---- braking and pivots
#define BOT_DECEL           1.5f    // m/s^2 the bot can really slow down by; braking starts v^2/(2*DECEL) before a junction
#define BOT_BRAKE_MARGIN    0.05f   // m kept in hand before the junction
#define BOT_TURN_SLOW_ANGLE 30.0f   // deg left to go when we slow the pivot
#define BOT_TURN_WINDOW     40.0f   // deg, accept the line this close to the target heading
#define BOT_DEADEND_ACCEPT  100.0f  // deg, a U-turn at a dead end takes the first line seen after this much rotation
#define BOT_CAL_TIMEOUT     14.0f   // s allowed per pivot-calibration spin
// ---- everything else
#define BOT_YAW_SLEW        80.0f   // rad/s^2, how fast the yaw rate can change
#define BOT_HEADING_TAU     0.4f    // s, straight lines pull the heading estimate back
#define BOT_EXPECT_R        0.35f   // m, match radius for the node expected at the end of a known edge
#define BOT_ACCEL_UP        3.0f    // m/s^2 ramp of the commanded speed
#define BOT_KP              0.10f   // m/s wheel difference per cm of line error
#define BOT_KD              0.0025f // m/s per cm/s
#define BOT_JUNC_ADVANCE    0.150f  // m from first edge hit until the axle sits on the junction
#define BOT_JUNC_COMP       0.5f    // fraction of the predicted stopping distance taken off
#define BOT_END_LEN         0.06f   // m of "all seven black" => finish box
#define BOT_LOST_LEN        0.04f   // m of "nothing" => dead end
#define BOT_MATCH_R         0.16f   // m, same node if within this distance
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

    BotCore() : logFn(0) {
        for (uint8_t i = 0; i < 4; i++) pivotRate[i] = 0.0f;
        begin();
    }

    void begin() {
        nNodes = nEdges = 0;
        startNode = endNode = BOT_NONE;
        run = RUN_DRY;
        led = false;
        measured = false;
        setSpeeds();
        resetRunState();
    }

    void newRun() {
        run = RUN_MAIN;
        led = false;
        setSpeeds();
        resetRunState();
        BLOG("=== MAIN RUN === nodes %d edges %d", nNodes, nEdges);
    }

    void setMeasured(float vl, float vr) { measured = true; vlMeas = vl; vrMeas = vr; }

    // measured pivot rates (deg/s) from pivotCalStep(); keep them across runs and power cycles
    void setPivotRates(const float *r) { for (uint8_t i = 0; i < 4; i++) pivotRate[i] = r[i]; }
    const float *pivotRates() const { return pivotRate; }
    // wheel speed (m/s, each wheel, opposite directions) the calibration spin number i uses
    float pivotSpeed(uint8_t i) const {
        static const float V[4] = {BOT_V_TURN, BOT_V_TURN_SLOW, BOT_MV_TURN, BOT_MV_TURN_SLOW};
        return V[i];
    }

    // ---------------------------------------------------------------- pivot calibration
    // Put the bot with its axle on a straight line, aligned with it.  Call pivotCalStart(), then
    // pivotCalStep() every loop with the centre sensor.  The bot spins on the spot at each of the four pivot
    // speeds; the centre sensor crosses the line every 180 degrees, so the time between two crossings is the
    // time of a half turn.  Returns true while still running; false when finished (or never started).
    void pivotCalStart() { calProf = 0; calSt = 0; calT = 0.0f; calMid2 = 0.0f; calRunning = true; }
    bool pivotCalStep(bool centreOn, float dtIn, float &vl, float &vr) {
        vl = vr = 0.0f;
        if (!calRunning) return false;
        float s = pivotSpeed(calProf);
        calT += dtIn;
        bool timeout = calT > BOT_CAL_TIMEOUT;
        // st 0: wait until the centre sensor has left the line  1: wait for the next crossing to start
        // 2: wait for it to end (-> middle of window 1)  3: wait for the next to start  4: ...and end (-> window 2)
        switch (calSt) {
            case 0: if (!centreOn) calSt = 1; break;
            case 1: if (centreOn) { calTRise = calT; calSt = 2; } break;
            case 2: if (!centreOn) { calMid2 = 0.5f * (calTRise + calT); calSt = 3; } break;
            case 3: if (centreOn) { calTRise = calT; calSt = 4; } break;
            case 4: if (!centreOn) {
                float mid3 = 0.5f * (calTRise + calT);
                float half = mid3 - calMid2;                     // time of exactly 180 degrees
                pivotRate[calProf] = half > 0.05f ? 180.0f / half : 0.0f;
                BLOG("pivot %d: 180 deg in %d ms = %d deg/s", calProf, (int)(half * 1000), (int)pivotRate[calProf]);
                calSt = 5;
            } break;
        }
        if (calSt == 5 || timeout) {
            if (timeout && calSt != 5) { pivotRate[calProf] = 0.0f; BLOG("pivot %d: no line crossings, not calibrated", calProf); }
            calProf++;
            calSt = 0;
            calT = 0.0f;
            if (calProf >= 4) { calRunning = false; return false; }
            s = pivotSpeed(calProf);
        }
        vl = -s;                  // spin left, the same way the brain pivots left
        vr = s;
        return true;
    }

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
    // speeds of the current run (set in begin() / newRun())
    float vStart, vExplore, vKnown, vFast, vApproach, vJunc, vJuncStraight, vTurn, vTurnSlow, vLost, vFinish;
    // measured pivot rates, deg/s: [0] scouting fast, [1] scouting slow, [2] main fast, [3] main slow. 0 = not calibrated
    float pivotRate[4];
    // pivot calibration in progress
    uint8_t calProf, calSt;
    float calT, calTRise, calMid2;
    bool measured, seenBar, goingHome, calRunning = false;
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

    void setSpeeds() {
        if (run == RUN_MAIN) {
            vStart = BOT_MV_START; vExplore = BOT_MV_EXPLORE; vKnown = BOT_MV_KNOWN; vFast = BOT_MV_FAST;
            vApproach = BOT_MV_APPROACH; vJunc = BOT_MV_JUNC; vJuncStraight = BOT_MV_JUNC_STRAIGHT;
            vTurn = BOT_MV_TURN; vTurnSlow = BOT_MV_TURN_SLOW; vLost = BOT_MV_LOST; vFinish = BOT_MV_FINISH;
        } else {
            vStart = BOT_V_START; vExplore = BOT_V_EXPLORE; vKnown = BOT_V_KNOWN; vFast = BOT_V_FAST;
            vApproach = BOT_V_APPROACH; vJunc = BOT_V_JUNC; vJuncStraight = BOT_V_JUNC_STRAIGHT;
            vTurn = BOT_V_TURN; vTurnSlow = BOT_V_TURN_SLOW; vLost = BOT_V_LOST; vFinish = BOT_V_FINISH;
        }
    }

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

    bool turnFast() const {
        float remaining = fabsf(wrapDeg(turnTarget * 45.0f - th));
        return remaining > BOT_TURN_SLOW_ANGLE || (turnNeed > 170.0f && turnTurned < 90.0f);
    }

    // real yaw rate / the rate the motor model expects, for the pivot speed in use (1 = not calibrated)
    float pivotScale(bool fast) const {
        if (measured) return 1.0f;
        float r = pivotRate[(run == RUN_MAIN ? 2 : 0) + (fast ? 0 : 1)];
        if (r <= 0.0f) return 1.0f;
        float s = fast ? vTurn : vTurnSlow;
        return r / (2.0f * s / BOT_TRACK * 57.29578f);
    }

    void turnCmd() {
        float s = (turnFast() ? vTurn : vTurnSlow) * turnDir;
        cmdL = -s;
        cmdR = s;
    }

    float cruiseSpeed() const {
        if (curEdge != BOT_NONE) {
            float cruise = run == RUN_MAIN ? vFast : vKnown;
            float room = edges[curEdge].len * 0.001f - (odo - odoLeave) - BOT_BRAKE_MARGIN;
            if (room < 0.0f) room = 0.0f;
            // fastest speed from which we can still slow to the approach speed within the room left
            float vLim = sqrtf(vApproach * vApproach + 2.0f * BOT_DECEL * room);
            return vLim < cruise ? vLim : cruise;
        }
        return vExplore;
    }

    void juncCmd(const bool *on, bool innerOn) {
        float vT = vJunc;
        if (planActive() && planHx[planPos] == quant() && run == RUN_MAIN) vT = vJuncStraight;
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
                follow(on, vExplore, 1.0f);
                return;
            }
            if (seenBar) { follow(on, vStart, 1.0f); return; }   // steer onto the stem as soon as the bar is behind us
            float v = ramp(vStart);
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
            float v = ramp(vFinish);
            cmdL = cmdR = v;
            return;
        }

        // ================================================================ TURN
        if (st == ST_TURN) {
            // the pivot really turns kk times as fast as the motor model says (friction, stiction): correct heading
            float kk = pivotScale(turnFast());
            float dMod = wEst * 57.29578f * dt;
            th = normDeg(th + dMod * (kk - 1.0f));
            turnTurned += fabsf(dMod) * kk;
            float remaining = wrapDeg(turnTarget * 45.0f - th);
            bool close = fabsf(remaining) <= BOT_TURN_WINDOW || turnTurned > turnNeed + 45.0f;
            // a dead end has one line only, the one we came in on: take it once we are well round
            if (nodes[turnNode].kind == K_DEAD && turnTurned > BOT_DEADEND_ACCEPT) close = true;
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
                float v = ramp(vLost);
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
                follow(on, vLost, 1.0f);
                return;
            }
            if (lostDist >= BOT_LOST_LEN) {
                fwdPoint(BOT_SENSOR_FWD, px, py);
                uint8_t node = arrive(K_DEAD, 0, px, py);
                leaveVia(node, chooseExit(node));
                return;
            }
            float v = ramp(vLost);
            cmdL = cmdR = v;
            return;
        }

        cmdL = cmdR = 0.0f;
    }
};

constexpr float BotCore::LAT_CM[7];

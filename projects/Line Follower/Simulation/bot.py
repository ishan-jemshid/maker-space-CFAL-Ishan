#!/usr/bin/env python3
"""
bot.py  --  PART 2: THE BOT (its brain only)

The ONLY interface with the outside world:

    bot = Bot(loop_hz=3000)
    Left_Wheel, Right_Wheel = bot.update(LSen_Edge, LSen_2, LSen_1, CentSen, RSen_1, RSen_2, RSen_Edge)
    bot.new_run()      # the "start button" for the main run - memory is kept
    bot.led            # True when the bot thinks it has finished (the LED)

  in : seven booleans, True = that IR sensor sees BLACK.  Left to right.
  out: two wheel surface speeds in m/s, each in [-1.5, 1.5]

The bot knows only its own hardware (sensor spacing, wheel track, loop rate) and
what it has learnt.  It dead-reckons its position from the wheel speeds it
commands (an Arduino would use encoders or exactly this), builds a graph of the
junctions it meets, explores every exit depth-first with planned backtracking,
and in the main run drives the cheapest (fastest) known route to the finish box.

Hardware the bot assumes about itself (metres):
  centre sensor 13.5 cm ahead of the axle midpoint (the centre of rotation)
  sensors at lateral  +3.8 +2.0 +1.0 0 -1.0 -2.0 -3.8 cm (left positive)
  wheel track 15.5 cm; line 3 cm wide, so 1 to 3 inner sensors see it normally
"""
import heapq
import math

# ------------------------------------------------------------------ constants
LAT_CM = [3.8, 2.0, 1.0, 0.0, -1.0, -2.0, -3.8]      # lateral position of each sensor, left +ve
SENSOR_FWD = 0.135
TRACK = 0.155
TAU_MOTOR = 0.04                                      # the bot's own model of its motors (for dead reckoning)

START, FOLLOW, JUNC, TURN, LOST, END_STOP, STOPPED = range(7)
STATE_NAMES = ["START", "FOLLOW", "JUNC", "TURN", "LOST", "END_STOP", "STOPPED"]


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


def quant(deg):
    return int(round(deg / 45.0) * 45) % 360


class Node:
    __slots__ = ("id", "x", "y", "kind", "exits")

    def __init__(self, nid, x, y, kind):
        self.id, self.x, self.y, self.kind = nid, x, y, kind
        self.exits = {}                                   # heading (0..315 step 45) -> Edge or None

    def unexplored(self):
        return [h for h, e in self.exits.items() if e is None]


class Edge:
    __slots__ = ("a", "ha", "b", "hb", "length", "time")

    def __init__(self, a, ha, b, hb, length, time):
        self.a, self.ha, self.b, self.hb, self.length, self.time = a, ha, b, hb, length, time

    def other(self, n):
        return self.b if n is self.a else self.a

    def arrive_heading(self, frm):
        """heading of travel when arriving at the far end, leaving from node frm"""
        return self.hb if frm is self.a else (self.ha + 180) % 360


class Bot:
    # ------------------------------------------------------------- tunables
    V_START = 0.50
    V_EXPLORE = 1.20          # m/s on unknown lines
    V_KNOWN = 1.30            # m/s on already-measured lines (backtracking)
    V_FAST = 1.50             # m/s main run, straight sections
    V_APPROACH = 0.70         # m/s when a known junction is near
    V_JUNC = 0.60             # m/s passing a junction before a pivot
    V_JUNC_STRAIGHT = 0.90    # m/s passing straight through a known junction
    V_TURN = 0.85             # wheel speed while pivoting (fast phase)
    V_TURN_SLOW = 0.28        # wheel speed for the last degrees onto the line
    TURN_SLOW_ANGLE = 30.0    # deg left to go when we slow the pivot
    YAW_SLEW = 80.0           # rad/s^2, the bot's model of how fast its yaw rate can change
    HEADING_TAU = 0.4         # s, how fast a straight line pulls the heading estimate back
    EXPECT_R = 0.35           # m, match radius for the node we expect at the end of a known edge
    V_LOST = 0.30
    V_FINISH = 0.30
    ACCEL_UP = 3.0            # m/s^2 ramp of the commanded speed
    KP = 0.10                 # m/s wheel difference per cm of line error
    KD = 0.0025               # m/s per cm/s
    BRAKE_DIST = 0.35         # m before a known junction start slowing
    JUNC_ADVANCE = 0.150      # m from sensor row at first edge hit until the axle sits on the junction
    JUNC_COMP = 0.5           # fraction of the predicted stopping distance to take off the advance
    END_LEN = 0.06            # m of "all seven black" => finish box (a crossing line is only 3 cm)
    LOST_LEN = 0.04           # m of "nothing" => dead end
    MATCH_R = 0.16            # m, same node if within this distance
    TURN_WINDOW = 25.0        # deg, accept the line this close to the target heading
    TURN_PENALTY = {0: 0.0, 45: 0.15, 90: 0.30, 135: 0.45, 180: 0.60}   # metres-equivalent per pivot
    PENALTY_WEIGHT = 0.02     # the score rewards the SHORTEST route; turns only break ties
    DRY_BUDGET = 105.0        # s, stop exploring and head home after this
    PRUNE = True              # once the finish is known, skip exits that cannot be on a cheaper route
    PRUNE_MARGIN = 0.30       # m of safety on that bound (dead-reckoning error)

    def __init__(self, loop_hz=3000, debug=False):
        self.dt = 1.0 / loop_hz
        self.debug = debug
        self.log = []
        self.nodes = []
        self.edges = []
        self.start_node = None
        self.end_node = None
        self.run = "dry"
        self.led = False
        self._reset_run_state()

    def _reset_run_state(self):
        self.t = 0.0
        self.x = self.y = 0.0
        self.th = 0.0                 # deg
        self.odo = 0.0
        self.vl_est = self.vr_est = 0.0
        self.v_cmd = 0.0
        self.state = START
        self.state_t0 = 0.0
        self.seen_bar = False
        self.e_prev = 0.0
        self.de_f = 0.0
        self.allon_dist = 0.0
        self.leaving = None           # (node, heading) we last departed from
        self.odo_leave = 0.0
        self.t_leave = 0.0
        self.cur_edge = None
        self.plan = []                # [(node, heading), ...]
        self.going_home = False
        self.junc = None
        self.turn = None
        self.lost_dist = 0.0
        self.end_dist = 0.0
        self.cmd = (0.0, 0.0)
        self.blind = 0.0
        self.w_est = 0.0
        self.expected = None

    def new_run(self):
        """Start button pressed for the main run: same brain, same memory, fresh pose."""
        self.run = "main"
        self.led = False
        self._reset_run_state()
        self._log("=== MAIN RUN === nodes %d edges %d" % (len(self.nodes), len(self.edges)))

    # ------------------------------------------------------------- utilities
    def _log(self, msg):
        if self.debug:
            self.log.append(f"{self.t:7.2f}s  {msg}")

    def _goto(self, s, why=""):
        self._log(f"{STATE_NAMES[self.state]:>8s} -> {STATE_NAMES[s]:<8s} {why}")
        self.state = s
        self.state_t0 = self.t

    def _ramp(self, target):
        if target < self.v_cmd:
            self.v_cmd = target
        else:
            self.v_cmd = min(target, self.v_cmd + self.ACCEL_UP * self.dt)
        return self.v_cmd

    def _dead_reckon(self):
        L, R = self.cmd
        k = self.dt / TAU_MOTOR
        self.vl_est += (L - self.vl_est) * k
        self.vr_est += (R - self.vr_est) * k
        v = 0.5 * (self.vl_est + self.vr_est)
        w_des = (self.vr_est - self.vl_est) / TRACK
        lim = self.YAW_SLEW * self.dt
        dw = w_des - self.w_est
        self.w_est += -lim if dw < -lim else (lim if dw > lim else dw)
        w = self.w_est
        th = math.radians(self.th)
        self.x += v * math.cos(th) * self.dt
        self.y += v * math.sin(th) * self.dt
        self.th = (self.th + math.degrees(w) * self.dt) % 360.0
        ds = abs(v) * self.dt
        self.odo += ds
        return ds

    def _fwd_point(self, dist):
        th = math.radians(self.th)
        return self.x + dist * math.cos(th), self.y + dist * math.sin(th)

    # ------------------------------------------------------------- line following
    def _follow(self, on, v_target, gain=1.0):
        inner = [(LAT_CM[i], on[i]) for i in range(1, 6)]
        tot = sum(1 for _, s in inner if s)
        if tot:
            e = -sum(l for l, s in inner if s) / tot
        elif on[0]:
            e = -3.8
        elif on[6]:
            e = 3.8
        else:
            e = self.e_prev
        de = (e - self.e_prev) / self.dt
        self.de_f += (de - self.de_f) * (self.dt / 0.01)
        self.e_prev = e
        diff = gain * (self.KP * e + self.KD * self.de_f)
        if abs(e) < 0.6 and self.leaving is not None and abs(self.w_est) < 1.0:
            # centred on the line => our heading is the line's heading (the way we left the node)
            err = wrap(self.leaving[1] - self.th)
            self.th = (self.th + err * (self.dt / self.HEADING_TAU)) % 360.0
        v = self._ramp(v_target * max(0.35, 1.0 - 0.15 * abs(e)))
        return v + diff, v - diff

    # ------------------------------------------------------------- graph memory
    def _match(self, x, y):
        best, bd = None, self.MATCH_R
        for n in self.nodes:
            d = math.hypot(n.x - x, n.y - y)
            if d < bd:
                best, bd = n, d
        return best

    def _arrive(self, kind, rel_exits, pos):
        """We are at a node. kind: junction/bend/dead/end. rel_exits: relative headings (deg) seen."""
        h = quant(self.th)
        self.th = float(h)
        node = None
        if self.expected is not None and math.hypot(self.expected.x - pos[0], self.expected.y - pos[1]) < self.EXPECT_R:
            node = self.expected
        if node is None:
            node = self._match(*pos)
        if node is None:
            node = Node(len(self.nodes), pos[0], pos[1], kind)
            self.nodes.append(node)
            self._log(f"NEW node {node.id} {kind} at ({pos[0]:.2f},{pos[1]:.2f}) arriving {h}")
        else:
            self._log(f"matched node {node.id} ({node.kind}) at ({node.x:.2f},{node.y:.2f}) arriving {h}"
                      f" (est ({pos[0]:.2f},{pos[1]:.2f}))")
            if node.kind in ("junction", "bend") and kind in ("junction", "bend"):
                self.x, self.y = node.x, node.y
            if kind == "junction" and node.kind == "bend":
                node.kind = "junction"
        if kind == "end":
            node.kind = "end"
            self.end_node = node
        edge = None
        if self.leaving is not None:
            a, ha = self.leaving
            length = max(0.05, self.odo - self.odo_leave)
            old = a.exits.get(ha)
            if old is not None and old.other(a) is node:
                edge = old
                edge.length = min(edge.length, length)
            else:
                edge = Edge(a, ha, node, h, length, self.t - self.t_leave)
                self.edges.append(edge)
                a.exits[ha] = edge
                self._log(f"edge {a.id}->{node.id} len {length:.2f} m ({self.t - self.t_leave:.1f}s)")
        back = (h + 180) % 360
        if node.exits.get(back) is None:
            node.exits[back] = edge
        for r in rel_exits:
            node.exits.setdefault((h + r) % 360, None)
        self.leaving = None
        return node

    def _depart(self, node, heading):
        self.blind = 0.05
        self.leaving = (node, heading)
        self.odo_leave = self.odo
        self.t_leave = self.t
        self.cur_edge = node.exits.get(heading)
        self.expected = self.cur_edge.other(node) if self.cur_edge is not None else None
        if self.plan and self.plan[0][0] is node:
            self.plan.pop(0)

    def _dijkstra(self, src, h0=None):
        """cost from src (entered with heading h0, default: current) to every node: returns best, prev maps."""
        if h0 is None:
            h0 = quant(self.th)
        dist = {(src, h0): 0.0}
        prev = {}
        pq = [(0.0, src.id, src, h0)]
        best = {}
        while pq:
            d, _, u, hin = heapq.heappop(pq)
            if d > dist.get((u, hin), 1e18):
                continue
            if u not in best or d < best[u][0]:
                best[u] = (d, hin)
            for hx, e in u.exits.items():
                if e is None:
                    continue
                v = e.other(u)
                turn = abs(wrap(hx - hin))
                nd = d + e.length + self.PENALTY_WEIGHT * self.TURN_PENALTY.get(int(round(turn / 45) * 45), 0.3)
                hv = e.arrive_heading(u)
                if nd < dist.get((v, hv), 1e18):
                    dist[(v, hv)] = nd
                    prev[(v, hv)] = (u, hin, hx)
                    heapq.heappush(pq, (nd, v.id, v, hv))
        return best, prev

    def _path_to(self, src, dst, best, prev):
        if dst not in best:
            return None
        steps = []
        key = (dst, best[dst][1])
        while key in prev:
            u, hin, hx = prev[key]
            steps.append((u, hx))
            key = (u, hin)
        return steps[::-1]

    def _choose_exit(self, node):
        """Decide which heading to leave node by. Returns heading or None (stop here)."""
        h = quant(self.th)
        if self.plan and self.plan[0][0] is node:
            return self.plan[0][1]
        if self.plan:
            self._log("plan lost (unexpected node), re-planning")
            self.plan = []
        if (self.run == "main" or self.going_home) and self.end_node is not None:
            best, prev = self._dijkstra(node)
            steps = self._path_to(node, self.end_node, best, prev)
            if steps:
                self.plan = steps
                self._log("plan to END: " + " ".join(f"{n.id}:{hx}" for n, hx in steps))
                return steps[0][1]
            self._log("no known route to the finish from here - exploring instead")
        # ---- depth first, straight before left before right
        worth = self._worth_exploring()
        un = node.unexplored() if worth(node) else []
        if node.unexplored() and not un:
            self._log(f"pruned exits {node.unexplored()} at node {node.id} (cannot beat the known route)")
        if un:
            prio = {0: 0, 90: 1, 270: 2, 45: 3, 315: 4, 135: 5, 225: 6, 180: 7}
            un.sort(key=lambda hx: prio[(hx - h) % 360])
            return un[0]
        best, prev = self._dijkstra(node)
        targets = [(best[n][0], n) for n in self.nodes
                   if n is not node and n in best and n.unexplored() and worth(n)]
        if targets:
            targets.sort(key=lambda t: (t[0], t[1].id))
            steps = self._path_to(node, targets[0][1], best, prev)
            if steps:
                self.plan = steps
                self._log(f"backtrack to node {targets[0][1].id}: " + " ".join(f"{n.id}:{hx}" for n, hx in steps))
                return steps[0][1]
        # everything explored -> go home
        if not self.going_home and self.end_node is not None:
            self.going_home = True
            self._log("exploration complete, heading for the finish")
            return self._choose_exit(node)
        # nothing left we can do except turn round and look again
        back = (h + 180) % 360
        return back if back in node.exits else None

    def _worth_exploring(self):
        """Returns f(node) -> bool: could an unexplored exit at node still lead to a cheaper route?"""
        if not self.PRUNE or self.end_node is None or self.start_node is None:
            return lambda n: True
        from_start, _ = self._dijkstra(self.start_node, 0)
        if self.end_node not in from_start:
            return lambda n: True
        best_cost = from_start[self.end_node][0]
        ex, ey = self.end_node.x, self.end_node.y

        # every line met so far was axis aligned => any route is a chain of axis-aligned
        # pieces => its length is at least the Manhattan distance (tighter than Euclid)
        grid = all(h % 90 == 0 for n in self.nodes for h in n.exits)

        def worth(n):
            if n not in from_start:
                return True
            lower = (abs(n.x - ex) + abs(n.y - ey)) if grid else math.hypot(n.x - ex, n.y - ey)
            bound = from_start[n][0] + lower - self.PRUNE_MARGIN
            return bound < best_cost
        return worth

    def _leave_via(self, node, heading):
        """Turn (if needed) and depart."""
        if heading is None:
            self._goto(STOPPED, "nothing left to do")
            return 0.0, 0.0
        d = wrap(heading - self.th)
        self._log(f"at node {node.id} leaving via {heading} (turn {d:+.0f})")
        if abs(d) < 10:
            self.th = float(heading)
            self._depart(node, heading)
            self._goto(FOLLOW, "straight on")
            return self.v_cmd, self.v_cmd
        self.turn = {"node": node, "target": heading, "dir": 1 if d > 0 or abs(d) > 170 else -1,
                     "th0": self.th, "turned": 0.0, "need": abs(d)}
        self.v_cmd = 0.0
        self._goto(TURN, f"pivot {d:+.0f}")
        return self._turn_cmd()

    def _turn_cmd(self):
        tr = self.turn
        remaining = abs(wrap(tr["target"] - self.th))
        fast = remaining > self.TURN_SLOW_ANGLE or (tr["need"] > 170 and tr["turned"] < 90)
        s = (self.V_TURN if fast else self.V_TURN_SLOW) * tr["dir"]
        return -s, s

    # ------------------------------------------------------------- main update
    def update(self, LSen_Edge, LSen_2, LSen_1, CentSen, RSen_1, RSen_2, RSen_Edge):
        self.t += self.dt
        ds = self._dead_reckon()
        on = [bool(LSen_Edge), bool(LSen_2), bool(LSen_1), bool(CentSen), bool(RSen_1), bool(RSen_2), bool(RSen_Edge)]
        n_on = sum(on)
        inner_on = on[1] or on[2] or on[3] or on[4] or on[5]
        if n_on == 7:
            self.allon_dist += ds
        else:
            self.allon_dist = 0.0
        self.cmd = self._step(on, n_on, inner_on, ds)
        return self.cmd

    def _step(self, on, n_on, inner_on, ds):
        st = self.state

        if st == STOPPED:
            return 0.0, 0.0

        # ================================================================ START
        if st == START:
            if n_on == 7:
                self.seen_bar = True
            if self.seen_bar and inner_on and not on[0] and not on[6]:
                if self.start_node is None:
                    px, py = self._fwd_point(SENSOR_FWD)
                    self.start_node = Node(0, px, py, "start")
                    self.start_node.exits[0] = None
                    self.nodes.append(self.start_node)
                    self._log(f"start node at ({px:.2f},{py:.2f})")
                else:
                    self.x, self.y = self.start_node.x - SENSOR_FWD, self.start_node.y
                    self.th = 0.0
                self.allon_dist = 0.0
                self.leaving = None
                if self.run == "main":
                    hx = self._choose_exit(self.start_node)
                    if hx is None:
                        self._goto(STOPPED, "no route to finish known")
                        return 0.0, 0.0
                    self._depart(self.start_node, hx)
                else:
                    self._depart(self.start_node, 0)
                self._goto(FOLLOW, "through the start bar")
                return self._follow(on, self.V_EXPLORE)
            if self.seen_bar:
                return self._follow(on, self.V_START)      # steer onto the stem as soon as the bar is behind us
            v = self._ramp(self.V_START)
            return v, v

        # ================================================================ END_STOP
        if st == END_STOP:
            self.end_dist += ds
            if self.end_dist >= 0.04:
                self.led = True
                self.v_cmd = 0.0
                self._goto(STOPPED, "finished, LED on")
                return 0.0, 0.0
            v = self._ramp(self.V_FINISH)
            return v, v

        # ================================================================ TURN
        if st == TURN:
            tr = self.turn
            tr["turned"] += abs(math.degrees(self.w_est)) * self.dt
            remaining = wrap(tr["target"] - self.th)
            close = abs(remaining) <= self.TURN_WINDOW or tr["turned"] > tr["need"] + 45
            found = on[3] and not on[0] and not on[6] and n_on < 7
            if close and found and tr["turned"] > 10:
                self.th = float(tr["target"])
                self.e_prev = 0.0
                self._depart(tr["node"], tr["target"])
                self._goto(FOLLOW, f"line found after {tr['turned']:.0f} deg")
                return self.v_cmd, self.v_cmd
            if tr["turned"] > tr["need"] + 200:
                self.th = float(tr["target"])
                self._depart(tr["node"], tr["target"])
                self._goto(FOLLOW, "turn gave up, carrying on")
                return self.v_cmd, self.v_cmd
            return self._turn_cmd()

        # ================================================================ finish box?
        if st in (FOLLOW, JUNC, LOST) and self.allon_dist >= self.END_LEN:
            px, py = self._fwd_point(SENSOR_FWD + 0.04)
            node = self._arrive("end", [], (px, py))
            if self.run == "main" or self.going_home:
                self.end_dist = 0.0
                self._goto(END_STOP, "finish box reached")
                return self.v_cmd, self.v_cmd
            self._log("finish box found during exploration, carrying on")
            hx = self._choose_exit(node)
            if hx is None or node is self.end_node and self.going_home and not self.plan:
                self.end_dist = 0.0
                self._goto(END_STOP, "finish box, done exploring")
                return self.v_cmd, self.v_cmd
            return self._leave_via(node, hx)

        if self.run == "dry" and not self.going_home and self.t > self.DRY_BUDGET and self.end_node is not None:
            self.going_home = True
            self.plan = []
            self._log("time budget used up, heading home at the next node")

        # ================================================================ FOLLOW
        if st == FOLLOW:
            if self.blind > 0.0:
                self.blind -= ds
            elif on[0] or on[6]:
                px, py = self._fwd_point(SENSOR_FWD + 0.015)
                self.junc = {"pos": (px, py), "adv": 0.0, "L": on[0], "R": on[6], "votes": 0, "samples": 0}
                self._goto(JUNC, f"edge hit L={int(on[0])} R={int(on[6])}")
                return self._junc_cmd(on, inner_on)
            if n_on == 0:
                self.lost_dist = 0.0
                self._goto(LOST, "line vanished")
                v = self._ramp(self.V_LOST)
                return v, v
            return self._follow(on, self._cruise_speed())

        # ================================================================ JUNC
        if st == JUNC:
            j = self.junc
            j["adv"] += ds
            if j["adv"] < 0.05:
                j["L"] = j["L"] or on[0]
                j["R"] = j["R"] or on[6]
            elif 0.07 <= j["adv"] <= 0.12:
                j["samples"] += 1
                j["votes"] += 1 if inner_on else 0
            v_now = 0.5 * (self.vl_est + self.vr_est)
            if j["adv"] >= self.JUNC_ADVANCE - self.JUNC_COMP * (v_now * v_now / 13.0 + v_now * 0.04):
                straight = j["samples"] > 0 and j["votes"] * 2 > j["samples"]
                rel = ([0] if straight else []) + ([90] if j["L"] else []) + ([270] if j["R"] else [])
                kind = "junction" if len(rel) >= 2 else "bend"
                node = self._arrive(kind, rel, j["pos"])
                self.x, self.y = node.x, node.y
                self._log(f"junction exits rel {rel} -> node {node.id} exits {sorted(node.exits.items(), key=lambda kv: kv[0])}"
                          .replace("<bot.Edge object at ", "E").replace(">", ""))
                return self._leave_via(node, self._choose_exit(node))
            return self._junc_cmd(on, inner_on)

        # ================================================================ LOST
        if st == LOST:
            self.lost_dist += ds
            if on[0] or on[6]:
                px, py = self._fwd_point(SENSOR_FWD + 0.015)
                self.junc = {"pos": (px, py), "adv": 0.0, "L": on[0], "R": on[6], "votes": 0, "samples": 0}
                self._goto(JUNC, "edge hit while lost")
                return self._junc_cmd(on, inner_on)
            if inner_on:
                self._goto(FOLLOW, "line back")
                return self._follow(on, self.V_LOST)
            if self.lost_dist >= self.LOST_LEN:
                px, py = self._fwd_point(SENSOR_FWD)
                node = self._arrive("dead", [], (px, py))
                return self._leave_via(node, self._choose_exit(node))
            v = self._ramp(self.V_LOST)
            return v, v

        return 0.0, 0.0

    def _cruise_speed(self):
        e = self.cur_edge
        if e is not None:
            remaining = e.length - (self.odo - self.odo_leave)
            if remaining < self.BRAKE_DIST:
                return self.V_APPROACH
            return self.V_FAST if self.run == "main" else self.V_KNOWN
        return self.V_EXPLORE

    def _junc_cmd(self, on, inner_on):
        v_t = self.V_JUNC
        if self.plan and self.leaving is None:
            pass
        if self.plan and self.plan[0][1] == quant(self.th) and self.run == "main":
            v_t = self.V_JUNC_STRAIGHT
        if inner_on:
            return self._follow(on, v_t, gain=0.6)
        v = self._ramp(v_t)
        return v, v


if __name__ == "__main__":
    b = Bot(debug=True)
    print(b.update(False, False, False, False, False, False, False))

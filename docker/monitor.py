#!/usr/bin/env python3
"""Start the exploration (like src/scripts/start_exploration.sh), follow the mission and score it.

Pass criterion of one trial (fixed before the first run):
  1. every agreement of the rendezvous plan that ends before the policy's 30 min limit is
     fulfilled by all its participants, without timeout;
  2. the union of the robots' maps knows at least 95 % of the cells of the flat testing area.
MAP=large_map (supplementary, 256 m of corridors): only 1. is required, the coverage is reported.
"""
import json
import math
import os
import sys
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rospy
from gazebo_msgs.srv import GetPhysicsProperties, SetPhysicsProperties
from actionlib_msgs.msg import GoalStatusArray
from multirobotsimulations.msg import CustomPose, Frontiers
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Float64MultiArray, String

# Flat pit of gazebo_resources/models/testing_area/materials/textures/heightmap.png
# (value 2: columns 44..74, rows 54..94 of 129; 129 m wide, centred at the origin).
SCALE = 129.0 / 128.0
ARENA = ((44 - 64) * SCALE, (64 - 94) * SCALE, (74 - 64) * SCALE, (64 - 54) * SCALE)
LARGE = os.environ.get("MAP", "sandbox") == "large_map"
if LARGE:
    ARENA = (-128.0, -128.0, 128.0, 128.0)
MISSION_LIMIT = 1800.0
MIN_COVERAGE = 0.0 if LARGE else 0.95
WAITING_THRESHOLD = 10000.0


class Monitor:
    def __init__(self, robots):
        self.robots = robots
        self.maps = {}
        self.fusions = {}
        self.poses = {r: [] for r in range(robots)}
        self.stats = {r: {} for r in range(robots)}
        self.cspaces = {}
        self.planners = set()
        self.empty = []
        for r in range(robots):
            ns = "/robot_%d" % r
            rospy.Subscriber(ns + "/map", OccupancyGrid, self.on_grid, (self.maps, r), queue_size=1)
            rospy.Subscriber(ns + "/fusion", OccupancyGrid, self.on_grid, (self.fusions, r), queue_size=1)
            rospy.Subscriber(ns + "/world_pose", CustomPose, self.on_pose, r, queue_size=10)
            rospy.Subscriber(ns + "/waiting_time_at_rendezvous", Float64MultiArray, self.on_stats, r,
                             queue_size=100)
            rospy.Subscriber(ns + "/c_space", OccupancyGrid, self.on_grid, (self.cspaces, r), queue_size=1)
            rospy.Subscriber(ns + "/move_base/status", GoalStatusArray, self.on_status, r, queue_size=1)
            rospy.Subscriber(ns + "/frontier_discovery/frontiers_clusters", Frontiers, self.on_frontiers, r,
                             queue_size=10)
        self.start_pub = rospy.Publisher("/global_explorer/set_exploring", String, queue_size=1)

    @staticmethod
    def on_grid(msg, target):
        store, robot = target
        store[robot] = msg

    def on_pose(self, msg, robot):
        p = msg.pose.position
        self.poses[robot].append((rospy.get_time(), p.x, p.y))

    def on_stats(self, msg, robot):
        _, waited, agreement, at, planned = msg.data
        self.stats[robot][int(agreement)] = {"waited": waited, "at": at, "planned": planned}

    def on_status(self, _, robot):
        self.planners.add(robot)

    def on_frontiers(self, msg, robot):
        """Diagnose the replies "no frontier left", which make the policy end its exploration."""
        if msg.centroids.poses or robot not in self.cspaces or not self.poses[robot]:
            return
        t, x, y = self.poses[robot][-1]
        exits, clusters = open_frontiers(self.cspaces[robot], x, y)
        self.empty.append({"robot": robot, "t": t, "x": x, "y": y, "free_neighbours": exits,
                           "clusters_in_map": clusters})

    def policies_ready(self):
        return self.start_pub.get_num_connections() >= self.robots and len(self.planners) == self.robots

    def distance(self, robot):
        p = self.poses[robot]
        return sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(p, p[1:]))


def known_mask(grids):
    """Cells of the arena (0.5 m) whose centre is known in any of the grids."""
    xs = np.arange(ARENA[0] + 0.25, ARENA[2], 0.5)
    ys = np.arange(ARENA[1] + 0.25, ARENA[3], 0.5)
    known = np.zeros((len(ys), len(xs)), bool)
    for g in grids:
        i = g.info
        data = np.asarray(g.data, dtype=np.int16).reshape(i.height, i.width)
        cx = np.floor((xs - i.origin.position.x) / i.resolution).astype(int)
        cy = np.floor((ys - i.origin.position.y) / i.resolution).astype(int)
        okx, oky = (cx >= 0) & (cx < i.width), (cy >= 0) & (cy < i.height)
        sub = np.zeros_like(known)
        sub[np.ix_(oky, okx)] = data[np.ix_(cy[oky], cx[okx])] != -1
        known |= sub
    return known


def flood(mask, seeds):
    """Cells of mask 8-connected to the seeds."""
    seen = np.zeros_like(mask)
    stack = [s for s in seeds if mask[s]]
    for s in stack:
        seen[s] = True
    while stack:
        y, x = stack.pop()
        for j in range(max(0, y - 1), min(mask.shape[0], y + 2)):
            for i in range(max(0, x - 1), min(mask.shape[1], x + 2)):
                if mask[j, i] and not seen[j, i]:
                    seen[j, i] = True
                    stack.append((j, i))
    return seen


def open_frontiers(grid, x, y):
    """Free cells around the robot, and frontier clusters (> 3 cells, as FrontierDiscoveryNode with
    cluster_detection_min=3) in the largest free region of its configuration space."""
    i = grid.info
    data = np.asarray(grid.data, dtype=np.int16).reshape(i.height, i.width)
    free = (data >= 0) & (data < 50)
    cx = int((x - i.origin.position.x) / i.resolution)
    cy = int((y - i.origin.position.y) / i.resolution)
    box = free[max(0, cy - 1):cy + 2, max(0, cx - 1):cx + 2]
    exits = int(box.sum()) - int(free[cy, cx])
    todo, region = free.copy(), np.zeros_like(free)
    while todo.any():
        part = flood(todo, [tuple(np.argwhere(todo)[0])])
        todo &= ~part
        if part.sum() > region.sum():
            region = part
    unknown = np.pad(data == -1, 1)
    near = np.zeros_like(free)
    for dy in range(3):
        for dx in range(3):
            near |= unknown[dy:dy + i.height, dx:dx + i.width]
    todo, clusters = region & near, []
    while todo.any():
        part = flood(todo, [tuple(np.argwhere(todo)[0])])
        todo &= ~part
        if part.sum() > 3:
            cells = np.argwhere(part).mean(axis=0)
            clusters.append([int(part.sum()), round(float(i.origin.position.x + (cells[1] + 0.5) * i.resolution), 1),
                             round(float(i.origin.position.y + (cells[0] + 0.5) * i.resolution), 1)])
    return exits, clusters


def floor_mask():
    """Cells that count for the coverage: the corridors (height 0) of large_map, all of the testing area."""
    if not LARGE:
        return slice(None)
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "gazebo_resources", "models",
                        "large_scale", "materials", "textures", "heightmap.png")
    height = plt.imread(path)[:, :, 0]
    centre = np.arange(ARENA[0] + 0.25, ARENA[2], 0.5)
    col = np.rint(128 + centre).astype(int)
    row = np.rint(128 - centre).astype(int)
    return height[np.ix_(row, col)] == 0


FLOOR = floor_mask()


def coverage(grids):
    return float(known_mask(grids)[FLOOR].mean()) if grids else 0.0


def load_plan():
    width = rospy.get_param("/width")
    k = np.array(rospy.get_param("/K")).reshape(-1, width)
    w = np.array(rospy.get_param("/W")).reshape(-1, width)
    clock = np.zeros(width)
    plan = []
    for row, steps in zip(k, w):
        who = [r for r in range(width) if row[r] == 1]
        end = max(clock[r] + steps[r] for r in who)
        for r in who:
            clock[r] = end
        plan.append((who, end))
    return plan


def plot(mon, path, title):
    fig, ax = plt.subplots(figsize=(6, 7))
    known = known_mask(list(mon.maps.values()))
    ax.imshow(np.where(known, 1.0, 0.7), origin="lower", cmap="gray", vmin=0, vmax=1,
              extent=(ARENA[0], ARENA[0] + 0.5 * known.shape[1], ARENA[1], ARENA[1] + 0.5 * known.shape[0]))
    for g in mon.maps.values():
        i = g.info
        data = np.asarray(g.data, dtype=float).reshape(i.height, i.width)
        data = np.ma.masked_where(data < 50, data)
        x0, y0 = i.origin.position.x, i.origin.position.y
        ax.imshow(data, origin="lower", cmap="Greys", alpha=0.5, vmin=0, vmax=100,
                  extent=(x0, x0 + i.width * i.resolution, y0, y0 + i.height * i.resolution))
    for r, color in zip(range(mon.robots), ("tab:red", "tab:blue", "tab:green")):
        p = np.array(mon.poses[r])
        ax.plot(p[:, 1], p[:, 2], color=color, lw=1, label="robot %d" % r)
    ax.set_xlim(ARENA[0] - 5, ARENA[2] + 5)
    ax.set_ylim(ARENA[1] - 5, ARENA[3] + 5)
    ax.set_aspect("equal")
    ax.set_title(title)
    ax.legend(loc="lower left")
    fig.savefig(path, dpi=110)


def set_max_rtf(max_rtf):
    rospy.wait_for_service("/gazebo/get_physics_properties", timeout=120)
    get = rospy.ServiceProxy("/gazebo/get_physics_properties", GetPhysicsProperties)()
    if max_rtf > 0:
        rate = max_rtf / get.time_step
        rospy.ServiceProxy("/gazebo/set_physics_properties", SetPhysicsProperties)(
            get.time_step, rate, get.gravity, get.ode_config)
        print("[trial] simulation speed capped at %.2f x real time (world file: %.0f x)"
              % (max_rtf, get.max_update_rate * get.time_step))


def main():
    label, out = sys.argv[1], sys.argv[2]
    max_sim = float(os.environ.get("MAX_SIM", "2400"))
    max_wall = float(os.environ.get("MAX_WALL", "7200"))
    rospy.init_node("demo_monitor", disable_signals=True)
    set_max_rtf(float(os.environ.get("MAX_RTF", "1")))
    mon = Monitor(int(rospy.get_param("/robots", 3)))

    wall0 = time.time()
    while not (mon.policies_ready() and len(mon.fusions) == mon.robots and all(mon.poses.values())):
        if time.time() - wall0 > 600:
            print("[trial] %s FAIL: robots not ready after 600 s (policies %d, maps %d)"
                  % (label, mon.start_pub.get_num_connections(), len(mon.fusions)))
            return 1
        time.sleep(1)
    time.sleep(5)
    plan = load_plan()
    required = [a for a, (_, end) in enumerate(plan) if end < MISSION_LIMIT - 1e-6]
    print("[trial] plan (participants, planned end s): %s; required: %s"
          % ([(who, round(end, 1)) for who, end in plan], required))
    mon.start_pub.publish(String())
    sim0, wall0, last = rospy.get_time(), time.time(), 0.0
    history, reached = [], None
    while True:
        time.sleep(1)
        t = rospy.get_time() - sim0
        cov = coverage(list(mon.maps.values()))
        own = [coverage([mon.fusions[r]]) for r in range(mon.robots)]
        history.append([t, cov] + own)
        if reached is None and cov >= 0.95:
            reached = t
        if t - last >= 60:
            last = t
            print("[trial] t=%4.0f s sim, rtf %.2f, arena known: union %.3f, per robot %s, distance m %s"
                  % (t, t / (time.time() - wall0), cov, ["%.3f" % c for c in own],
                     ["%.0f" % mon.distance(r) for r in range(mon.robots)]))
        done = all(len(mon.stats[r]) == sum(r in who for who, _ in plan) for r in range(mon.robots))
        if done or t > max_sim or time.time() - wall0 > max_wall:
            break
    time.sleep(3)
    wall = time.time() - wall0
    for e in mon.empty:
        print("[trial] robot %d found no frontier at t=%.0f s, position (%.1f, %.1f): %d free neighbour cells; "
              "clusters [cells, x, y] in its map: %s" % (e["robot"], e["t"] - sim0, e["x"], e["y"],
                                                         e["free_neighbours"], e["clusters_in_map"]))

    fulfilled = {}
    for a, (who, end) in enumerate(plan):
        entries = {r: mon.stats[r].get(a) for r in who}
        fulfilled[a] = all(e and 0 <= e["waited"] <= WAITING_THRESHOLD for e in entries.values())
        print("[trial] agreement %d robots %s planned %4.0f s: %s %s"
              % (a, who, end, "fulfilled" if fulfilled[a] else "NOT fulfilled",
                 "; ".join("r%d %s" % (r, "waited %.0f s, at %.0f s" % (e["waited"], e["at"])
                                       if e and e["waited"] >= 0 else "none")
                           for r, e in entries.items())))
    cov = coverage(list(mon.maps.values()))
    own = [coverage([mon.fusions[r]]) for r in range(mon.robots)]
    ok = all(fulfilled[a] for a in required) and cov >= MIN_COVERAGE
    result = {"label": label, "pass": ok, "sim_s": t, "wall_s": wall, "rtf": t / wall, "coverage": cov,
              "coverage_per_robot": own, "coverage_95_at_s": reached,
              "distance_m": [mon.distance(r) for r in range(mon.robots)],
              "fulfilled": fulfilled, "required": required, "stats": mon.stats, "no_frontier_events": mon.empty}
    with open(os.path.join(out, label + ".json"), "w") as f:
        json.dump(result, f, indent=1)
    np.savetxt(os.path.join(out, label + "_coverage.csv"), np.array(history), fmt="%.4f", delimiter=",",
               header="t_sim,union," + ",".join("robot_%d" % r for r in range(mon.robots)))
    for r in range(mon.robots):
        np.savetxt(os.path.join(out, "%s_robot_%d.csv" % (label, r)), np.array(mon.poses[r]), fmt="%.3f",
                   delimiter=",", header="t,x,y")
    plot(mon, os.path.join(out, label + ".png"), "%s: %.1f %% of the arena known" % (label, 100 * cov))
    print("[trial] %s %s: agreements %d/%d required (%d/%d in the plan), arena known %.1f %% "
          "(95 %% at %s s), per robot %s, sim %.0f s, rtf %.2f"
          % (label, "PASS" if ok else "FAIL", sum(fulfilled[a] for a in required), len(required),
             sum(fulfilled.values()), len(plan), 100 * cov,
             "-" if reached is None else "%.0f" % reached, ["%.1f %%" % (100 * c) for c in own], t, t / wall))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

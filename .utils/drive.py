"""Runs the blog post's commands with the example's settings and sends one goal like the layout does."""
import collections, math, os, re, signal, subprocess, sys, time
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, TransformListener

params, out, distance = sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 2.0
os.makedirs(out, exist_ok=True)
procs = {}
def start(name, *cmd):
    procs[name] = subprocess.Popen(cmd, stdout=open(f"{out}/{name}.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
def log(name): return re.sub(r"\x1b\[[0-9;]*m", "", open(f"{out}/{name}.log", errors="replace").read())
def finish(code, text):
    m = got.get("costmap")
    if m and code:
        w = m.info.width; print(m.info.origin.position, w, m.info.height, "robot", pos())
        for y in range(m.info.height - 1, -1, -2): print("".join("?" if v < 0 else "." if v == 0 else "o" if v < 60 else "#" for v in m.data[y*w:(y+1)*w][::1]))
    print(text, flush=True)
    for p in procs.values():
        try: os.killpg(p.pid, signal.SIGINT)
        except ProcessLookupError: pass
    time.sleep(4)
    for p in procs.values():
        try: os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError: pass
    os._exit(code)
T0 = time.time()
def say(t): print(f"[{time.time()-T0:5.0f}s] {t}", flush=True)

start("gazebo", "ros2", "launch", "turtlebot3_gazebo", "turtlebot3_house.launch.py")
rclpy.init(); node = rclpy.create_node("drive_check")
got = {}; count = collections.Counter()
def keep(k):
    def f(m): got[k] = m; count[k] += 1
    return f
be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
from sensor_msgs.msg import LaserScan
node.create_subscription(LaserScan, "/scan", keep("scan"), be)
node.create_subscription(Clock, "/clock", keep("clock"), be)
node.create_subscription(Odometry, "/odom", keep("odom"), be)
tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(OccupancyGrid, "/global_costmap/costmap", keep("costmap"), tl)
node.create_subscription(Path, "/plan", keep("plan"), 5)
node.create_subscription(TwistStamped, "/cmd_vel", keep("cmd_vel"), 5)
from nav_msgs.msg import Path as P2
for t in ("/local_plan", "/received_global_plan", "/transformed_global_plan"): node.create_subscription(P2, t, keep(t), 5)
buf = Buffer(); TransformListener(buf, node)
goal_pub = node.create_publisher(PoseStamped, "/goal_pose", 1)
def until(cond, what, timeout):
    end = time.time() + timeout
    while not (r := cond()):
        rclpy.spin_once(node, timeout_sec=0.1)
        dead = [n for n, p in procs.items() if p.poll() is not None]
        if time.time() > end or dead: finish(1, f"FAIL: no {what} (ended early: {dead})\n--- nav2:\n{log('nav2')[-5000:] if 'nav2' in procs else ''}\n--- gazebo:\n{log('gazebo')[-3000:]}")
    say(what); return r
until(lambda: count["scan"] > 3 and "odom" in got, "simulated robot with a laser scan", 180)
if os.environ["ROS_DISTRO"] == "lyrical":
    start("nav2", "ros2", "launch", "nav2_bringup", "bringup_launch.py", "slam:=True", "use_keepout_zones:=False", "use_speed_zones:=False", f"params_file:={params}", "use_sim_time:=true")
else:
    start("slam", "ros2", "launch", "slam_toolbox", "online_async_launch.py", "use_sim_time:=true")
    start("nav2", "ros2", "launch", "nav2_bringup", "navigation_launch.py", f"params_file:={params}", "use_sim_time:=true")
def active():
    if re.search(r"process has died|Failed to bring up|FATAL", log("nav2")): finish(1, "FAIL: Nav2 didn't start\n" + log("nav2")[-6000:])
    return "Managed nodes are active" in log("nav2")
until(active, "all Nav2 servers active", 120)
def pos():
    try: t = buf.lookup_transform("map", "base_footprint", rclpy.time.Time()).transform.translation; return t.x, t.y
    except Exception: return None
def pick():
    p, m = pos(), got.get("costmap")
    if not p or not m: return None
    i = m.info; w, h, r = i.width, i.height, i.resolution
    c = lambda x, y: (int((x - i.origin.position.x) / r), int((y - i.origin.position.y) / r))
    s = c(*p); seen = {s: 0}; q = collections.deque([s]); best = None
    while q:
        x, y = q.popleft()
        if m.data[y * w + x] == 0 and seen[(x, y)] * r <= distance and (best is None or seen[(x, y)] > seen[best]): best = (x, y)
        for n in ((x+1, y), (x-1, y), (x, y+1), (x, y-1)):
            if 0 <= n[0] < w and 0 <= n[1] < h and n not in seen and (m.data[n[1]*w+n[0]] < 60 or math.dist(n, s) * r < 0.4): seen[n] = seen[(x, y)] + 1; q.append(n)
    if best is None or seen[best] * r < distance - 0.3: return None
    return i.origin.position.x + (best[0]+.5)*r, i.origin.position.y + (best[1]+.5)*r
gx, gy = until(pick, f"a free spot {distance} m of driving away", 15)
sx, sy = pos(); ox = got["odom"].pose.pose.position; ox = (ox.x, ox.y)
g = PoseStamped(); g.header.frame_id = "map"; g.pose.position.x, g.pose.position.y, g.pose.orientation.w = gx, gy, 1.0
say(f"goal ({gx:.2f}, {gy:.2f}), robot at ({sx:.2f}, {sy:.2f})"); goal_pub.publish(g)
top = [0.0]
def arrived():
    if "cmd_vel" in got: top[0] = max(top[0], abs(got["cmd_vel"].twist.linear.x))
    if re.search(r"Goal failed|process has died", log("nav2")): finish(1, "FAIL: goal failed\n" + log("nav2")[-6000:])
    return "Goal succeeded" in log("nav2")
until(arrived, "Nav2 says the goal succeeded", 150)
x, y = pos(); o = got["odom"].pose.pose.position
d = math.dist((x, y), (gx, gy)); moved = math.dist(ox, (o.x, o.y))
nav = log("nav2")
print("messages:", dict(count)); print(f"top speed {top[0]:.2f} m/s, moved {moved:.2f} m, {d:.2f} m from the goal")
warn = collections.Counter(re.sub(r"\[\d+\.\d+\]|\d+\.\d+", "#", l) for l in nav.splitlines() if re.search(r"WARN|ERROR|FATAL", l))
for l, n in warn.most_common(25): print(f"  {n}x {l[:260]}")
print(subprocess.run([sys.executable, ".utils/unused.py", params], capture_output=True, text=True).stdout)
finish(0 if d < 0.4 and moved > 1 else 1, "PASS" if d < 0.4 and moved > 1 else "FAIL: ended in the wrong place")

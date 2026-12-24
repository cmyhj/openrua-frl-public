"""Supervised two-turn drill. Run from workspace in ROS2 with NumPy, SciPy, OpenCV."""
import nero_lowering
import nero_geometry as geo

from nero_review import release_motion, release_top, low_pose_match
from nero_timeline import Timeline, moving
from collections import deque
from contextlib import nullcontext
from sensor_msgs.msg import JointState

trace = None


def span(category, name, **kw):
    return trace.span(category, name, **kw) if trace else nullcontext({})


def measure(category, label):
    def wrap(fn):
        @functools.wraps(fn)
        def run(*args, **kwargs):
            with span(category, label):
                return fn(*args, **kwargs)

        return run

    return wrap


def feedback_interval(start, name, jaw, acknowledged=None):
    if trace is None or views is None:
        return
    with views.changed:
        points = [x for x in views.samples if x[0] >= start]
    with (trace.path / "joints.csv").open("a") as f:
        for ts, values in points:
            print(ts - trace.origin, *values, sep=",", file=f)
    interval = moving(points, jaw)
    if interval is None:
        trace.add(
            "反馈", "未能确定运动边界 " + name, start, clock(), samples=len(points)
        )
        return
    if acknowledged and acknowledged > interval[1]:
        trace.add("等待", name + "主位移结束至回执", interval[1], acknowledged)
    trace.add(
        "夹爪运动" if jaw else "机械臂运动",
        name,
        *interval,
        samples=len(points),
        resolution_s=round(max(b[0] - a[0] for a, b in zip(points, points[1:])), 5),
    )


def pause(seconds, label):
    with span("等待", label):
        time.sleep(seconds)


import time, subprocess as sp, json, re, tempfile, pathlib, functools

if not __debug__:
    raise RuntimeError("Safety checks require assertions")
folder = pathlib.Path(tempfile.mkdtemp())


def clock():
    return time.monotonic()


def timed(key):
    def wrap(fn):
        @functools.wraps(fn)
        def measure(*args, **kw):
            t = clock()
            try:
                return fn(*args, **kw)
            finally:
                totals[key] += clock() - t

        return measure

    return wrap


import numpy as np, xml.etree.ElementTree as E
from scipy.spatial.transform import Rotation as R
from scipy.optimize import least_squares

js = E.fromstring(
    sp.check_output(
        [
            "ros2",
            "topic",
            "echo",
            "/robot_description",
            "--once",
            "--field",
            "data",
            "--full-length",
        ],
        text=True,
        timeout=8,
    ).split("</robot>")[0]
    + "</robot>"
).findall("joint")[1:10]


def vec(j, k):
    return np.fromstring(j.find("origin").get(k), sep=" ")


chain = [
    (vec(j, "xyz") * 1000, R.from_euler("xyz", vec(j, "rpy")).as_matrix()) for j in js
]


def fk(q):
    p = np.zeros(3)
    a = np.eye(3)
    for i, (t, r) in enumerate(chain):
        p += a @ t
        a = a @ r
        if i < 7:
            a = a @ R.from_euler("z", q[i]).as_matrix()
    return p + 125 * a[:, 2], a


home = np.deg2rad([0, -85, 0, 105, 0, 0, 70])


def ik(q, x, y, z, b=180, h=-24):
    a = R.from_euler("ZY", [h, b], degrees=True).as_matrix()

    def f(w):
        t, r = fk(w)
        return np.r_[
            t - [x, y, z], 200 * R.from_matrix(r @ a.T).as_rotvec(), 2 * (w - q)
        ]

    s = least_squares(
        f,
        q,
        bounds=np.deg2rad(
            [[-153, -98, -155, -56, -155, -40, -88], [153, 98, 155, 121, 155, 48, 88]]
        ),
    )
    return s.x


def solve(q, *a):
    t = ik(q, *a)
    p, r = fk(t)
    assert (
        np.linalg.norm(p - a[:3]) < 0.4
        and np.linalg.norm(
            r - R.from_euler("ZY", list(a[3:])[::-1], degrees=True).as_matrix()
        )
        < 0.003
    )
    return t


import rclpy, cv2
from rclpy.action import ActionClient
from std_srvs.srv import Trigger
from control_msgs.action import FollowJointTrajectory as F, GripperCommand as G
from trajectory_msgs.msg import JointTrajectoryPoint as P
from sensor_msgs.msg import Image

rclpy.init(args=[])
n = rclpy.create_node("practice_check")
s = n.create_client(Trigger, "/nero/status")
arm = ActionClient(n, F, "/arm_controller/follow_joint_trajectory")
jaw = ActionClient(n, G, "/gripper_controller/gripper_cmd")
assert s.wait_for_service(4) and arm.wait_for_server(4) and jaw.wait_for_server(4)


target_pub = n.create_publisher(JointState, "/nero_record/target", 10)
target_state = {"q": None, "grip": None}


def publish_target(q=None, gripper_m=None):
    """Publish the latest commanded joint/gripper target for trajectory recording."""
    if q is not None:
        target_state["q"] = [float(v) for v in q]
    if gripper_m is not None:
        target_state["grip"] = float(gripper_m)
    if target_state["q"] is None or target_state["grip"] is None:
        return
    msg = JointState()
    msg.header.stamp = n.get_clock().now().to_msg()
    msg.name = [f"joint{i}" for i in range(1, 8)] + ["gripper"]
    msg.position = list(target_state["q"]) + [target_state["grip"]]
    target_pub.publish(msg)


def wait(f, timeout=15):
    rclpy.spin_until_future_complete(n, f, timeout_sec=timeout)
    assert f.done()
    return f.result()


def read():
    for i in range(6):
        global status
        b = status = wait(s.call_async(Trigger.Request()), 2).message
        assert "enabled=True arm_status=0 err=0" in b
        if int(re.search(r"age=(\d+)ms", b)[1]) <= 50:
            break
        time.sleep(0.04)
    else:
        raise RuntimeError(b)
    return np.deg2rad(
        np.fromstring(b.split("joints_deg=[")[1].split("]")[0], sep=",")
    ), float(b.split("width_m=")[1])


def check(t, held=False):
    q, w = read()
    assert max(abs(q - t)) < 0.012 and (0.04 < w < 0.051 if held else w > 0.075), (q, w)
    return q


@measure("程序", "采样路径高度")
def path_height(q, t):
    return min(fk(x)[0][2] for x in np.linspace(q, t, 15))


def confirm_arrival(t, held):
    end = clock() + 0.65
    prior = read()[0]
    while clock() < end:
        time.sleep(0.055)
        current, w = read()
        assert 0.04 < w < 0.051 if held else w > 0.075
        if policy["settled_joints"](max(abs(current - t)), max(abs(current - prior))):
            return
        prior = current
    raise RuntimeError("joint feedback did not settle")


@timed("motion")
def goto(start, targets, held=False, *, label, next_target=None, predicted=None):
    home_move = "home" in label.lower() or any(
        np.allclose(t, home, atol=0.01) for t in targets)
    for index, t in enumerate(targets):
        with span("程序", "动作前状态及夹宽检查"):
            q = check(start, held)
        z = path_height(q, t)
        if predicted is not None:
            z = min(z, predicted)
        timing = policy["home_segment_seconds" if home_move else "segment_seconds"]
        d = timing(max(abs(q - t)), z)
        assert d < 15
        g = F.Goal()
        g.trajectory.joint_names = ["joint" + str(i) for i in range(1, 8)]
        point = P(positions=t.tolist())
        point.time_from_start = rclpy.duration.Duration(seconds=d).to_msg()
        g.trajectory.points = [point]
        name = f"{label} {index+1}/{len(targets)}"
        started = clock()
        with span("控制器", name, planned_s=d):
            publish_target(t, target_state["grip"])
            h = wait(arm.send_goal_async(g))
            assert h.accepted
            pending = h.get_result_async()
            if index + 1 < len(targets):
                with span("程序", "预查下一段路径"):
                    predicted = path_height(t, targets[index + 1])
            elif next_target is not None:
                with span("程序", "接近时预查下降路径"):
                    predicted = path_height(t, next_target)
            else:
                predicted = None
            res = wait(pending)
            assert res.status == 4 and res.result.error_code == 0
        with span("程序", "确认关节到位"):
            confirm_arrival(t, held)
        feedback_interval(started, name, False)
        start = t
    return predicted


@timed("motion")
def width(v, *, initial_open=False):
    q_now, _ = read()
    if target_state["q"] is None:
        publish_target(q_now, None)
    g = G.Goal()
    g.command.position = float(v)
    g.command.max_effort = 750.0
    label = "闭合夹爪" if v == 0 else ("第一段松爪" if v < 0.07 else "完全张开")
    started = clock()
    with span("控制器", label, target_m=v):
        publish_target(None, v)
        h = wait(jaw.send_goal_async(g))
        assert h.accepted
        result = wait(h.get_result_async())
        acknowledged = clock()
    if v == 0:
        with span("程序", "检查回执前夹宽"):
            with views.changed:
                points = [(t, q[-1]) for t, q in views.samples if t >= acknowledged - .55]
            window = policy["grasp_window"](points, started, acknowledged)
            if window:
                samples = [w for _, w in window] + [read()[1]]
                trace.add("反馈", "连续夹宽采样", window[0][0], window[-1][0], count=len(window))
        if not window:
            pause(0.3, "夹持稳定")
            with span("程序", "连续采样夹宽"):
                samples = [read()[1]]
                for _ in range(2):
                    time.sleep(0.06)
                    samples.append(read()[1])
        w = samples[-1]
        with span("程序", "夹宽判定", widths_m=samples):
            if not policy["measured_grasp"](samples):
                snap()
                raise RuntimeError(f"Grip uncertain; inspect /tmp/check.jpg: {samples}")
    else:
        w = read()[1]
    if initial_open and v == 0.078 and policy["initial_open_recheck"](w):
        time.sleep(0.4)
        w = read()[1]
        assert w >= 0.075
    if v > 0:
        opening = clock()
        until = clock() + 0.6
        while clock() < until:
            time.sleep(0.06)
            last, w = w, read()[1]
            if abs(w - v) < 0.003 and abs(last - w) < 0.0005:
                break
        else:
            raise RuntimeError("jaw not stable")
        if trace is not None:
            trace.add("程序", "张爪稳定复测", opening, clock(), width_m=w)
    print("width", w, flush=True)
    assert 0.04 < w < 0.051 if v == 0 else abs(w - v) < 0.003
    feedback_interval(started, label, True, acknowledged)
    return w


from moveit_msgs.srv import GetMotionPlan
from moveit_msgs.msg import Constraints, JointConstraint

planner = n.create_client(GetMotionPlan, "/plan_kinematic_path")


def report(expected, **kw):
    with span("程序", "状态检查和流程提交 → " + expected):
        return submit(expected, **kw)


def submit(expected, **kw):
    q, w = read()
    o = dict(status=status, cameras_ok=True, workspace_clear=True, **kw)
    a = json.loads(
        sp.check_output(
            [
                "python3",
                "scripts/nero_procedure.py",
                "done",
                "--ok",
                "--obs",
                json.dumps(o),
            ]
        )
    )
    print(a["phase"], w)
    assert a["phase"] == expected, a


PLACE_XY_MM = (-366, -191)

def block_info(x, y, z, h, face="blank", count=2, *, surfaces):
    return dict(
        x=x / 1000,
        y=y / 1000,
        top_z=z / 1000,
        table_z=surfaces[0]["planning_mm"]/1000,
        place_table_z=surfaces[1]["planning_mm"]/1000,
        stereo_source=geo.CONFIG["source"],
        yaw_deg=h,
        face_up=face,
        flips_required=count,
        place_x=PLACE_XY_MM[0]/1000,
        place_y=PLACE_XY_MM[1]/1000,
        place_yaw_deg=-23,
    )


@measure("程序", "逆解与 MoveIt 规划")
def route():
    global A, B, C, D, E1, H, I, J, K, L, M
    p = json.load(open("logs/tasks/pick-place-block-face-up.json"))["plan"]
    x, y, z = [1000 * p["grasp"][k] for k in "xyz"]
    h = p["grasp"]["yaw_deg"]
    q = seed
    out = []
    for zz in [p["pregrasp"]["z"] * 1000, z + 45, z, z + 45, p["lift"]["z"] * 1000]:
        q = solve(q, x, y, zz, 180, h)
        out.append(q)
    o = p["orient"]
    pl = p["place"]
    for b, zz in [(b, o["z_ref_m"] * 1000) for b in o["pitch_deg"]] + [
        (pl["pitch_deg"], zz)
        for zz in [78, pl["z_ref_m"] * 1000, p["withdraw"]["z"] * 1000]
    ]:
        q = solve(out[-1], pl["x"] * 1000, pl["y"] * 1000, zz, b, pl["yaw_deg"])
        out.append(q)
    A, B, C, D, E1, H, I, J, K, L, M = out
    assert np.max(np.abs(np.rad2deg(out)[:, 5])) < 47.5
    r = GetMotionPlan.Request()
    m = r.motion_plan_request
    m.group_name = "nero_arm"
    m.allowed_planning_time = 3.0
    m.start_state.is_diff = True
    m.goal_constraints = [
        Constraints(
            joint_constraints=[
                JointConstraint(
                    joint_name="joint" + str(i + 1),
                    position=float(a),
                    tolerance_above=0.001,
                    tolerance_below=0.001,
                    weight=1.0,
                )
                for i, a in enumerate(A)
            ]
        )
    ]
    res = wait(planner.call_async(r)).motion_plan_response
    assert res.error_code.val == 1, res.error_code
    print("planned", len(res.trajectory.joint_trajectory.points))
    return p


import threading
from rclpy.executors import SingleThreadedExecutor


from sensor_msgs.msg import CompressedImage


class LiveViews:
    """Continuous acquisition and colour processing independent of action waits."""

    def __init__(self, compressed=False):
        self.node = rclpy.create_node("nero_practice_views")
        self.changed = threading.Condition()
        self.frames = {}
        self.depth_sub = None
        self.monitor = None
        self.samples = deque(maxlen=5000)
        self.node.create_subscription(
            JointState, "/joint_states", self.joints, rclpy.qos.qos_profile_sensor_data
        )
        self.preview_time = 0.0
        self.next_check = "localize"
        print("Live preview:", folder / "preview.jpg", flush=True)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        for key, topic in [
            ("base", "/base/color/image_raw"),
            ("wrist", "/wrist/image_raw"),

        ]:
            if compressed and key != "depth":
                self.node.create_subscription(
                    CompressedImage, topic+"/compressed",
                    lambda msg,k=key:self.store(k,msg), rclpy.qos.qos_profile_sensor_data)
                continue
            self.node.create_subscription(
                Image,
                topic,
                lambda msg, k=key: self.store(k, msg),
                rclpy.qos.qos_profile_sensor_data,
            )
        self.worker = threading.Thread(target=self.executor.spin, daemon=True)
        self.worker.start()
        import atexit

        atexit.register(self.close)

    def close(self):
        if self.worker is None:
            return
        self.executor.shutdown()
        self.worker.join()
        self.node.destroy_node()
        self.worker = None

    def joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        names = [f"joint{i}" for i in range(1, 8)] + ["gripper"]
        if all(k in pos for k in names):
            with self.changed:
                self.samples.append((clock(), [pos[k] for k in names]))

    def store(self, key, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if isinstance(msg, CompressedImage):
            image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            if image is None or image.shape[:2] not in ([(480,640)] if key=="base" else [(336,448),(480,640)]):
                return
            if image.shape[:2] != (480,640):
                image = cv2.resize(image,(640,480))
        elif (msg.height, msg.width) != (480, 640):
            return
        elif key == "depth":
            if msg.encoding != "16UC1":
                return
            image = np.frombuffer(msg.data, np.uint16).reshape(480, 640).copy()
        else:
            if msg.encoding not in ("bgr8", "rgb8"):
                return
            image = np.frombuffer(msg.data, np.uint8).reshape(480, 640, 3)
            image = (
                cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
                if msg.encoding == "rgb8"
                else image.copy()
            )
        with self.changed:
            self.frames[key] = (stamp, image)
            self.changed.notify_all()

        monitor = self.monitor
        if key in ("depth","base") and monitor is not None and {"base","depth"} <= self.frames.keys():
            ts, rgb = self.frames["base"]
            ds, dep = self.frames["depth"]
            if abs(ts-ds)<.075 and (not monitor or (ts>monitor[-1][1] and ds>monitor[-1][2])):
                try:
                    monitor.append((clock(),ts,ds,release_top(rgb,dep)))
                except Exception as exc:
                    self.monitor = None
                    print("release monitor disabled", exc)

        if (
            key == "base"
            and "wrist" in self.frames
            and stamp - self.preview_time > 0.20
        ):
            other, wrist = self.frames["wrist"]
            if not policy["fresh_pair"]([stamp, other], self.preview_time, time.time()):
                return
            self.preview_time = stamp
            preview = cv2.resize(np.hstack([image, wrist]), (768, 288))
            for offset in (0, 384):
                view = preview[:, offset : offset + 384]
                mask = cv2.inRange(
                    cv2.cvtColor(view, cv2.COLOR_BGR2HSV), (14, 110, 90), (40, 255, 255)
                )
                contours = cv2.findContours(
                    mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
                )[0]
                if contours:
                    c = max(contours, key=cv2.contourArea)
                    if cv2.contourArea(c) > 100:
                        cv2.rectangle(view, cv2.boundingRect(c), (0, 255, 0), 1)
            cv2.putText(
                preview,
                f"PREVIEW {stamp:.2f}  next: {self.next_check}",
                (5, 18),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (25, 155, 255),
                2,
            )
            tmp = folder / "partial.jpg"
            if cv2.imwrite(str(tmp), preview):
                tmp.replace(folder / "preview.jpg")

    def depth_stream(self, enabled):
        if enabled and self.depth_sub is None:
            self.depth_sub = self.node.create_subscription(
                Image, "/base/depth/image_raw", lambda msg:self.store("depth",msg),
                rclpy.qos.qos_profile_sensor_data)
        elif not enabled and self.depth_sub is not None:
            self.node.destroy_subscription(self.depth_sub)
            self.depth_sub = None

    def capture(self, depth, *, settled_at=None):
        if depth:
            self.depth_stream(True)
        try:
            return self.fresh_frames(depth, settled_at)
        finally:
            if depth and self.monitor is None:
                self.depth_stream(False)

    def fresh_frames(self, depth, settled_at):
        keys = ["base", "wrist"] + (["depth"] if depth else [])
        after = time.time() if settled_at is None else settled_at
        until = clock() + 3
        with self.changed:
            while clock() < until:
                if all(k in self.frames for k in keys):
                    stamps = [self.frames[k][0] for k in keys]
                    if policy["fresh_pair"](stamps, after, time.time()):
                        return [self.frames[k][1] for k in keys]
                self.changed.wait(0.04)
        raise RuntimeError("fresh synchronized views unavailable")


views = None


@timed("vision")
def snap(depth=False, *, record_depth=None, settled_at=None):
    global views
    if views is None:
        views = LiveViews()
    with_depth = depth or record_depth is not None
    with span("相机", "取双相机及深度" if with_depth else "双相机拍照"):
        imgs = views.capture(with_depth, settled_at=settled_at)
    if record_depth is not None:
        assert cv2.imwrite(str(record_depth), imgs[2])
    if trace is not None:
        views.last = imgs
    assert cv2.imwrite(str(folder / "base.png"), imgs[0])
    show(imgs)
    if depth:
        return detect(imgs[0], imgs[2])
    return imgs


def show(imgs):
    tmp = folder / "check.jpg"
    assert cv2.imwrite(str(tmp), cv2.resize(np.hstack(imgs[:2]), (768, 288)))
    tmp.replace("/tmp/check.jpg")


@measure("程序", "方块定位和角度拟合")
def detect(img, d):
    m = cv2.inRange(cv2.cvtColor(img, cv2.COLOR_BGR2HSV), (14, 110, 90), (40, 255, 255))
    c = max(cv2.findContours(m, 0, 2)[0], key=cv2.contourArea)
    u, v, w, h = cv2.boundingRect(c)
    assert 42 < w < 64 and 48 < h < 72 and 315 < u < 350 and 280 < v < 310, (u, v, w, h)

    x,y,z=geo.cube_top(u+w/2,v+17)
    ys, xs = np.where(m[v : v + 25, u : u + w])
    line = np.array([ys[xs == j].min() for j in range(w // 2, w - 4)])
    slope = np.polyfit(np.arange(len(line)), line, 1)[0]
    yaw = round(-np.degrees(np.arctan(slope * 1.22)) - 1)
    result = (round(x), round(y), z, yaw)
    print("fit", result)
    return result


def ask(label):
    t = clock()
    marker = folder / "review"
    marker.write_text(label)
    try:
        answer = input("CHECK " + label + " > ")
    finally:
        marker.unlink(missing_ok=True)
    end = clock()
    if trace:
        trace.add("模型复核", label, t, end, valid=answer == "ok" and end - t <= 25)
    if answer != "ok" or end - t > 25:
        raise RuntimeError("stop")
    return t, end


def record_review(label, start, end, blocked):
    totals["review"] += blocked
    reviews.append(
        dict(
            turn=turn,
            label=label,
            offset=start - review_origin,
            wall=end - start,
            wait=blocked,
            overlap=end - start - blocked,
        )
    )


def gate(label):
    start, end = ask(label)
    record_review(label, start, end, end - start)


@timed("motion")
def carry(closed):
    """One checked FJT goal. Keep all waypoints and observe actual crossings."""
    q = check(C, True)
    targets = [D, E1, H, I, J, K, L]
    goal = F.Goal()
    goal.trajectory.joint_names = [f"joint{i}" for i in range(1, 8)]
    elapsed = 0.
    for t in targets:
        elapsed += policy["segment_seconds"](max(abs(q-t)), path_height(q,t))
        point = P(positions=t.tolist())
        point.time_from_start = rclpy.duration.Duration(seconds=elapsed).to_msg()
        goal.trajectory.points.append(point)
        q = t
    started = clock()
    last = started
    index = 0
    widths = [closed]
    with span("控制器", "连续上抬翻转下放", planned_s=elapsed):
        h = wait(arm.send_goal_async(goal))
        if not h.accepted:
            raise RuntimeError("continuous trajectory rejected")
        pending = h.get_result_async()
        try:
            publish = globals().get("publish_target")
            if publish:
                publish(D, target_state["grip"])
            while True:
                rclpy.spin_once(n, timeout_sec=.015)
                with views.changed:
                    batch = []
                    for sample in reversed(views.samples):
                        if sample[0] <= last:
                            break
                        batch.append(sample)
                    if any(k not in views.frames or not 0 <= time.time()-views.frames[k][0] < .5
                           for k in ("base","wrist")):
                        raise RuntimeError("camera lost during carry")
                for ts,v in reversed(batch):
                    policy["carry_sample"](closed, v[-1], ts-last)
                    if not np.all(np.isfinite(v)):
                        raise RuntimeError("invalid joint feedback")
                    if index < len(targets):
                        a = targets[index-1] if index else C
                        b = targets[index]
                        delta = b-a
                        ratio = np.clip(np.dot(v[:7]-a, delta)/max(1e-12,np.dot(delta,delta)),0,1)
                        if max(abs(v[:7]-(a+ratio*delta))) > .05:
                            raise RuntimeError("carry departed from checked path")
                    widths.append(v[-1])
                    last = ts
                    if index < len(targets) and max(abs(targets[index]-v[:7])) < .025:
                        trace.add("反馈", "连续轨迹途经点", ts, ts, waypoint=index+1)
                        index += 1
                        if publish and index < len(targets):
                            publish(targets[index], target_state["grip"])
                if clock()-last > .18 or clock()-started > elapsed+2:
                    raise RuntimeError("carry feedback or action timeout")
                if pending.done():
                    break
        except BaseException:
            if not pending.done():
                wait(h.cancel_goal_async(), 2)
                wait(pending, 2)
            raise
        res = pending.result()
        if res.status != 4 or res.result.error_code != 0 or index < 6:
            raise RuntimeError("continuous trajectory incomplete")
    confirm_arrival(L, True)
    check(L, True)
    feedback_interval(started, "连续上抬翻转下放", False)
    return dict(crossed=7, low=min(widths), high=max(widths), samples=len(widths))


def verify_lift(width_before):
    with span("程序", "提起后复测夹宽"):
        w = read()[1]
        if not policy["measured_grasp"]([width_before, w, read()[1]]):
            snap()
            raise RuntimeError(
                "Grip changed. Inspect /tmp/check.jpg before proceeding."
            )


import runpy

policy = runpy.run_path(".agents/procedures/pick_place_block_face_up.py")


def drill(target, visual_sides=None, *, record=False, task=None, continuous=True):
    global trace
    assert target in ("blank", "barcode")
    trace = Timeline("logs/timelines", target)
    rec = None
    rec_error = None
    if record:
        import nero_record

        default_task = (
            "Place the yellow block with its barcode side facing up."
            if target == "barcode"
            else "Place the yellow block with its blank side facing up."
        )
        rec = nero_record.Recorder(task=task or default_task)
        rec.start()
    try:
        return run_drill(target, visual_sides, continuous=continuous)
    except BaseException as exc:
        rec_error = str(exc) or type(exc).__name__
        raise
    finally:
        try:
            trace.export()
        finally:
            if rec is not None:
                rec.stop(complete=rec_error is None, error=rec_error or "")


def record_drill(target, visual_sides=None, *, task=None, continuous=True):
    """Run one supervised drill and record teleop-format trajectory."""
    return drill(target, visual_sides, record=True, task=task, continuous=continuous)


_recorder = None


def start_recording(task=None, **kwargs):
    """Manually start a teleop-format recording in the current python session."""
    global _recorder
    import nero_record

    if _recorder is not None:
        raise RuntimeError("recording already active")
    _recorder = nero_record.Recorder(
        task=task or "NERO task", **kwargs
    )
    _recorder.start()
    return _recorder


def stop_recording(*, complete=True, error=""):
    global _recorder
    if _recorder is None:
        raise RuntimeError("no active recording")
    rec, _recorder = _recorder, None
    return rec.stop(complete=complete, error=error)


def run_drill(target, visual_sides=None, *, continuous=True):
    global totals, seed, reviews, review_origin, turn
    assert target in ("blank", "barcode")
    totals = dict(motion=0.0, vision=0.0, review=0.0)
    sp.check_call(
        ["python3", "scripts/nero_procedure.py", "reset", "--target-face", target],
        stdout=sp.DEVNULL,
    )
    standard = solve(
        np.deg2rad([40, 35, -25, 77, 34, 42, 63]), -380, -175, 140, 180, -30
    )
    with span("程序", "初始状态检查"):
        geo.verify_live(n)
        q0, w0 = read()
        assert w0 > 0.075
        publish_target(q0, w0)
    def locate_cube(index):
        if visual_sides is None:
            return snap(True)
        frames=snap(record_depth=trace.path/f"{index}-visual-depth.png")
        cv2.imwrite(str(trace.path/f"{index}-visual-color.png"),frames[0])
        with span("程序","视觉平面方块轮廓拟合"):
            return geo.silhouette_fit(frames[0])
    fit = locate_cube(0)
    placement = None
    initial = totals["vision"]
    t = clock()
    trace.add("计时", "可比起点", t, t)
    reviews = []
    review_origin = t
    stamp = time.time()
    source = "blank" if target == "barcode" else "barcode"
    for i in range(2):
        turn = i + 1
        if visual_sides is not None:
            fit, start_seed=policy["visual_approach"](fit,visual_sides[i])
            seed=read()[0] if start_seed is None else np.deg2rad(start_seed)
            print("Review selected face and yaw",fit,flush=True)
        else:
            choice = policy["practice_fit_action"](fit[3])
            if choice == "refit":
                previous = fit
                fit = snap(True)
                choice = policy["practice_fit_action"](fit[3], True)
                if (
                    choice == "stop"
                    and i == 1
                    and -43 <= previous[3] <= -41
                    and -43 <= fit[3] <= -41
                ):
                    with span("程序", "边界角度四帧复核"):
                        fits = [previous, fit, snap(True), snap(True)]
                        alternate = policy["boundary_regrasp"](fits, [geo.table_mm(*f[:2]) for f in fits])
                        if alternate is not None:
                            choice = "boundary"
                            fit = fits[-1]
            assert choice != "stop", fit
            seed = read()[0] if choice == "withdrawn_seed" else standard
            if choice == "boundary":
                seed = np.deg2rad(alternate)
            assert -400 < fit[0] < -355 and -200 < fit[1] < -150 and (choice == "boundary" or -41 < fit[3] < -7)
        with span("程序", "拟合方块周边桌面") as details:
            surfaces = nero_lowering.planning_surfaces(views.last[2],fit,PLACE_XY_MM)
            plane, destination = surfaces
            details.update(board_plane=plane, destination=destination, source=geo.CONFIG["source"])
        obs = (block_info(*fit, source, 2-i, surfaces=surfaces) if visual_sides is None
               else policy["visual_turn"](fit,source,2-i,surfaces))
        if visual_sides is not None:
            obs["continuous"] = continuous
        if not i:
            gate(source + " 朝上及工作区")
            report("locate")
            trace.step = 2
            report("pregrasp", block=obs)
            trace.step = 3
        else:
            trace.step = 6
            gate("确认 R 朝上及目标侧面")
            if policy["stable_release"](placement):
                report("pregrasp", face_up="R", block=obs, release_motion=placement)
            else:
                report("locate", face_up="R")
                report("pregrasp", block=obs)
        surface = nero_lowering.board_upper(views.last[2])
        p = route()
        setup = (p["place"]["pitch_deg"] == 262 and p["place"]["z_ref_m"] == .033
                 and p["place"]["yaw_deg"] == -23)
        with span("程序", "放置余量估计") as details:
            # Query the swept approach at both jaw widths, with no scene edits.
            guard = max(4.,plane["planning_mm"]+3,destination["planning_mm"]+3)
            for start,end,width_m in ((B,C,.078),(C,D,.047),(K,L,.047),(L,K,.078)):
                if not nero_lowering.free_plane(n,wait,start,path=np.linspace(start,end,12),
                                                 width=width_m,plane_mm=guard):
                    raise RuntimeError("Table clearance check failed before approach")
            free = nero_lowering.free_plane(n,wait,L)
            if free is None or free-destination["planning_mm"] < 3:
                raise RuntimeError("Insufficient model clearance at release")
            past = nero_lowering.history(trace.path.parent,target,turn) if setup else []
            estimate = policy["learn_lowering"](past,free,surface)
            details.update(free_plane_mm=free,board_upper_mm=surface,estimate=estimate)
            print("lowering estimate",estimate)

        q, w = read()
        from_home = (visual_sides is not None and i == 0 and fit[3]>0
                     and max(abs(q-home)) < .012)
        assert w > 0.075 and (from_home or np.linalg.norm(fk(q)[0] - fk(M)[0]) < 6)
        views.next_check = "alignment"
        approach = [I,H,A]
        if visual_sides is not None:
            with span("程序", "转移逆解与全路径碰撞检查"):
                approach = [A] if from_home else [solve((q+A)/2,*policy["transfer_waypoint"]()),A]
                for points,jaw,limit in (([q,*approach],w,68),([A,B],w,guard),([D,E1],.047,guard),([E1,H,I,J,K],.047,guard),
                                         ([K,M],.078,guard)):
                    for frm,to in zip(points,points[1:]):
                        count=max(12,int(max(abs(frm-to))/.035))
                        if not nero_lowering.free_plane(n,wait,frm,path=np.linspace(frm,to,count),
                                                          width=jaw,plane_mm=limit):
                            raise RuntimeError("visual transfer path blocked")
        descent_z = goto(q, approach, label="移至方块上方", next_target=B)
        settled_at = time.time()  # Cameras stream while the procedure checks status.
        report("grasp")
        if not i:
            trace.step = 4
        snap(settled_at=settled_at)
        gate("对准、下降通道及整段翻转放置区" if p.get("continuous") else "对准及下降通道")
        views.next_check = "grasp and lift"
        goto(A, [B, C], label="下降抓取", predicted=descent_z)
        closed = width(0)
        report("lift")
        if p.get("continuous"):
            views.next_check = "low pose and exposed face"
            evidence = carry(closed)
            settled_at = time.time()
            trace.step = 7 if i else 5
            report("release", carry=evidence)
            views.monitor = []
            face = "R" if not i else target
            frames = snap(settled_at=settled_at, record_depth=trace.path / f"{turn}-pre-depth.png")
            with span("程序", "低位双相机与末端姿态核验") as info:
                matched = low_pose_match(*frames[:2],face)
                actual,w = read()
                xyz,rot = fk(actual)
                ref,rotation = fk(L)
                err = np.linalg.norm(xyz-ref)
                angle = np.rad2deg(R.from_matrix(rot.T@rotation).magnitude())
                ready = policy["low_pose_ready"](p["place"],err,angle,w,matched)
                info.update(matched=matched,error_mm=float(err),angle_deg=float(angle),ready=bool(ready))
            if not ready:
                gate(face + " 朝上及放置高度")
            pre = frames[0]
        else:
            snap()
            goto(C, [D, E1], True, label="提起")
            verify_lift(closed)
            report("orient")
            snap()
            views.next_check = "face and surface clearance"
            goto(E1, [H, I, J], True, label="翻转")
            settled_at = time.time()
            report("place")
            snap(settled_at=settled_at)
            gate(("R" if not i else target) + " 朝上及放置区")
            trace.step = 7 if i else 5
            views.next_check = "release gap"
            goto(J, [K, L], True, label="下降放置")
            settled_at = time.time()
            report("release")
            snap(settled_at=settled_at)
            views.monitor = []
            gate("放置高度")
            pre = snap(record_depth=trace.path / f"{turn}-pre-depth.png")[0]
        cv2.imwrite(str(trace.path / f"{turn}-pre.png"), pre)
        check(L,True)
        r = p["release"]
        opened = clock()
        width(r["stages_m"][0])
        pause(r["pause_s"], "两段之间停稳")
        width(r["stages_m"][1])
        pause(r["settle_s"], "方块落稳")
        settled = clock()
        post = snap(record_depth=trace.path / f"{turn}-post-depth.png")[0]
        with span("程序", "松爪前后标记位移") as details:
            placement = release_motion(pre, post)
            details.update(placement)
            print("release", placement)
            cv2.imwrite(str(trace.path / f"{turn}-post.png"), post)
        report("withdraw")
        views.next_check = "top face"
        goto(L, [K, M], label="向上撤爪")
        with span("程序", "撤爪位移复核") as details:
            records = list(views.monitor or [])
            views.monitor = None
            views.depth_stream(False)
            before = [p for t,_,_,p in records if opened-2.5<t<opened]
            after = [p for t,_,_,p in records if t>settled][-12:]
            delta = policy["release_delta"](before,after,destination["planning_mm"])
            dz = policy["observed_top_change"](records,opened,settled,destination["planning_mm"])
            local_dz = nero_lowering.relative_change(records,opened,settled,destination)
            details.update(top_delta_mm=delta, observed_dz_mm=dz, relative_dz_mm=local_dz,
                           before=before, after=after)
            print("top delta mm", delta)
            (trace.path / f"{turn}-depth.json").write_text(json.dumps(
                dict(opened=opened, settled=settled, samples=records, observed_dz_mm=dz,
                     setup="nero-125-262-33" if setup else None,
                     board_plane=destination, stereo_source=geo.CONFIG["source"], relative_dz_mm=local_dz,
                     next_estimate=policy["learn_lowering"](past+[local_dz],free,surface),
                     top_delta_mm=delta)))
            if delta is None or max(map(abs,delta))>3:
                placement = None
        report("verify")
        source = "R"
        trace.step = 8 if i else 6
        fit = snap() if i else locate_cube(1)
    finish = clock()
    trace.add("计时", "最终照片就绪", finish, finish)
    elapsed = finish - t
    before = totals["review"]
    gate("最终确认" + target + " 朝上")
    report("log", face_up=target)
    totals["review"] = before
    totals["other"] = elapsed - sum(totals.values()) + initial
    totals["vision"] -= initial
    row = dict(
        timeline=str(trace.path), start=stamp, target=target, elapsed=elapsed, **totals
    )
    print(row)
    row["reviews"] = reviews
    row["reviews"][-1]["after_finish"] = True
    with open("logs/practice.jsonl", "a") as f:
        print(json.dumps(row), file=f)
    cv2.imwrite(
        "observations/"
        + time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
        + "-"
        + target
        + ".png",
        cv2.imread(str(folder / "base.png")),
    )
    report("complete")
    return elapsed


def train(previous):
    """Start with barcode up at withdrawal. Stop at first nonpositive saving."""
    while True:
        drill("blank")
        current = drill("barcode")
        sp.run(
            [
                "python3",
                "scripts/nero_speed.py",
                "blank",
                str(previous),
                str(current),
                "--verified",
                "--fixed-speed",
            ],
            check=True,
        )
        if policy["practice_gain"](previous, current) <= 0:
            return current
        previous = current

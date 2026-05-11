#!/usr/bin/env python3
"""
Flask web teleop for the Lebai 6-DOF arm.

Mirrors keyboard_teleop.py: a 30 Hz background loop integrates per-tick TCP
pose deltas into a target pose and streams movej commands. Instead of a
local pynput listener, the browser sends the set of currently-held axes
via /api/held every ~100 ms. If no heartbeat arrives within DEADMAN_TIMEOUT_S
the loop treats all axes as released (deadman switch), so a stuck client
or dropped network never leaves the robot moving.

Run:
    pip install -r requirements.txt
    python app.py
    open http://localhost:5000
"""

import base64
import json
import math
import threading
import time
from pathlib import Path

import lebai_sdk
import numpy as np
import requests
from flask import Flask, jsonify, render_template, request


# ========== Config (mirrors keyboard_teleop.py) ==========
ROBOT_IP = "192.168.31.254"
RATE_HZ = 30
PERIOD_S = 1.0 / RATE_HZ

TRANSLATION_STEP = 0.001   # m per tick at speed_scale = 1.0
ROTATION_STEP    = 0.005   # rad per tick at speed_scale = 1.0

SAFE_BOX = {
    'x': (-0.45,  0.45),
    'y': (-0.70, -0.10),
    'z': ( 0.20,  0.90),
}

JOINT_ACC    = 2.0
JOINT_VEL    = 1.5
BLEND_RADIUS = 0.02

# "Home" joint configuration, copied verbatim from grasp_to_the_bowl.py's
# INITIAL_JOINTS. Used by /api/return-home — a joint-space move is more
# predictable than a TCP-pose move because the SDK doesn't have to pick an
# IK solution.
INITIAL_JOINTS = [
    math.radians(90), math.radians(-75), math.radians(30),
    math.radians(-45), math.radians(-90), 0.0,
]

GRIPPER_FORCE      = 10
GRIPPER_OPEN_AMP   = 100
GRIPPER_CLOSED_AMP = 0

# Clear all held axes if no heartbeat from the browser within this many seconds.
DEADMAN_TIMEOUT_S = 0.5

# ========== Camera config ==========
# Adapted from the CameraClient in "grasp to the bowl.py". Same HTTP camera
# server: POST /cameras/start_all to start streaming, GET /cameras/{id}/frame/color
# returns a JSON envelope with a base64 JPEG. We only fetch a frame when the
# user presses the snapshot button — no continuous polling.
CAMERA_URL = "http://192.168.31.192:8000"
CAMERA_REQUEST_TIMEOUT_S = 3.0

# Snapshots live next to app.py so they're easy to find regardless of CWD.
SNAPSHOT_DIR = Path(__file__).parent / "snapshots"


# ========== Axis codes ==========
# 'xp' = +x, 'xn' = -x, ... 'rzp' = +rz, 'rzn' = -rz
AXES_TO_DELTA = {
    'xp':  ('x',  +1), 'xn':  ('x',  -1),
    'yp':  ('y',  +1), 'yn':  ('y',  -1),
    'zp':  ('z',  +1), 'zn':  ('z',  -1),
    'rxp': ('rx', +1), 'rxn': ('rx', -1),
    'ryp': ('ry', +1), 'ryn': ('ry', -1),
    'rzp': ('rz', +1), 'rzn': ('rz', -1),
}
TRANSLATION_AXES = {'x', 'y', 'z'}


# ========== Shared state ==========
state_lock = threading.Lock()
held_axes: set = set()
speed_scale = 3.0
gripper_open = True
target: dict | None = None
actual: dict | None = None
last_heartbeat = 0.0
robot = None
robot_connected = False
program_quit = False
homing = False   # set while /api/return-home is executing the joint move

# Camera state. We don't keep a preview buffer — snapshots are captured
# on demand and returned to the browser inline.
camera_lock = threading.Lock()
camera = None
camera_connected = False


def read_tcp_pose(lebai):
    kin = lebai.get_kin_data()
    tcp = kin.get('actual_tcp_pose')
    axes = ('x', 'y', 'z', 'rx', 'ry', 'rz')
    if isinstance(tcp, dict):
        return {a: float(tcp.get(a, 0.0)) for a in axes}
    if isinstance(tcp, (list, tuple)) and len(tcp) >= 6:
        return {a: float(tcp[i]) for i, a in enumerate(axes)}
    raise RuntimeError(f"Unrecognised actual_tcp_pose shape: {tcp!r}")


def clamp_pose(pose):
    for a in ('x', 'y', 'z'):
        pose[a] = float(np.clip(pose[a], *SAFE_BOX[a]))
    return pose


def read_kin(lebai) -> dict:
    """Return the kinematic snapshot we save next to each snapshot image.
    Includes joint poses (target & actual) when the SDK exposes them — these
    are what ACT / Diffusion Policy training pipelines typically consume."""
    try:
        kin = lebai.get_kin_data()
    except Exception:
        return {}
    out = {}
    for key in ('actual_tcp_pose', 'target_tcp_pose',
                'actual_joint_pose', 'target_joint_pose'):
        v = kin.get(key)
        if v is None:
            continue
        if isinstance(v, dict):
            out[key] = {k: float(vv) for k, vv in v.items()}
        elif isinstance(v, (list, tuple)):
            out[key] = [float(x) for x in v]
    return out


# ========== Camera client ==========
# Mirrors the camera HTTP client in "grasp to the bowl.py" but only the
# color-frame path is needed here. We pull one frame on demand each time the
# user presses the snapshot button — no continuous streaming.
class CameraClient:
    # POST body for /cameras/start_all. Kept as a class attribute so init
    # and the per-snapshot restart can't drift apart.
    START_CONFIG = {
        "enable_color": True,
        "enable_depth": False,
        "color_config": {"width": 640, "height": 480, "fps": 30},
    }
    # Time the camera needs after start_all before /frame/color returns a
    # truly fresh frame. Tune up if snapshots still look stale; the user
    # only pays this latency on the manual button press.
    SETTLE_S = 0.5

    def __init__(self, url=CAMERA_URL):
        self.url = url.rstrip('/')
        self.s = requests.Session()
        self.cid: str | None = None

    def start(self):
        """One-time setup at app launch: enable the stream and find the
        camera id. /api/snapshot re-issues start_all on every press."""
        self._post_start_all()
        cams_resp = self.s.get(f"{self.url}/cameras", timeout=5)
        cams_resp.raise_for_status()
        cams = cams_resp.json()
        if not cams:
            raise RuntimeError("camera server returned no cameras")
        self.cid = cams[0]['serial_number']

    def _post_start_all(self):
        r = self.s.post(
            f"{self.url}/cameras/start_all",
            json=self.START_CONFIG,
            timeout=5,
        )
        r.raise_for_status()

    def color_jpeg(self) -> bytes:
        """Fetch a current color JPEG.

        The original problem: if nothing has polled `/frame/color` for a
        while, the camera server's buffer can be from a previous session
        entirely (e.g. when `grasp to the bowl.py` last ran). `grasp to
        the bowl.py` never hits this because its tight loop keeps the
        stream alive. We poll only on user button press, so we explicitly
        wake the stream every time: re-POST start_all, sleep long enough
        for the camera to actually capture a new frame, then fetch.
        """
        self._post_start_all()
        time.sleep(self.SETTLE_S)
        return self._fetch_color_jpeg()

    def _fetch_color_jpeg(self) -> bytes:
        # Cache-bust query + no-cache header in case any HTTP-level cache
        # sits between us and the camera server.
        r = self.s.get(
            f"{self.url}/cameras/{self.cid}/frame/color",
            params={"format": "jpeg", "_t": str(time.time_ns())},
            headers={"Cache-Control": "no-cache"},
            timeout=CAMERA_REQUEST_TIMEOUT_S,
        )
        r.raise_for_status()
        return base64.b64decode(r.json()['data'])


def init_camera():
    """Start the camera server stream. On failure the app keeps running;
    the snapshot endpoint just returns 503 instead of taking the process down."""
    global camera, camera_connected
    try:
        c = CameraClient(CAMERA_URL)
        c.start()
        with camera_lock:
            camera = c
            camera_connected = True
        print(f"Camera connected: {c.cid}")
    except Exception as e:
        print(f"Camera connection failed: {e}")
        print("Continuing without camera (snapshot disabled).")
        with camera_lock:
            camera_connected = False


def init_robot():
    """Connect to the arm. On failure, the app still serves the UI in a
    simulation mode where target/actual move but no movej is sent."""
    global robot, robot_connected, target, actual
    try:
        lebai_sdk.init()
        print(f"Connecting to robot {ROBOT_IP}...")
        r = lebai_sdk.connect(ROBOT_IP, False)
        r.start_sys()
        try:
            r.init_claw()
        except Exception as e:
            print(f"  init_claw warning (probably already initialized): {e}")
        pose = read_tcp_pose(r)
        with state_lock:
            robot = r
            target = pose
            actual = dict(pose)
            robot_connected = True
        print(f"Robot connected. Starting TCP pose: { {k: round(v, 3) for k, v in pose.items()} }")
    except Exception as e:
        print(f"Robot connection failed: {e}")
        print("Continuing in simulation mode (UI works, no commands sent).")
        with state_lock:
            target = {'x': 0.0, 'y': -0.4, 'z': 0.4,
                      'rx': 0.0, 'ry': math.pi, 'rz': 0.0}
            actual = dict(target)
            robot_connected = False


def control_loop():
    """30 Hz loop. Integrates held axes into target, clamps, sends movej.
    While `homing` is set the loop skips both integration and the SDK calls,
    so the /api/return-home request thread can drive a joint move without
    racing with our streaming TCP-pose moves."""
    global actual
    next_tick = time.monotonic()
    while not program_quit:
        tgt_copy = None
        with state_lock:
            if not homing and target is not None:
                # Deadman: clear motion if heartbeat is stale
                if time.monotonic() - last_heartbeat > DEADMAN_TIMEOUT_S:
                    held_local = set()
                else:
                    held_local = set(held_axes)

                s_t = TRANSLATION_STEP * speed_scale
                s_r = ROTATION_STEP    * speed_scale
                for code in held_local:
                    axis, sign = AXES_TO_DELTA[code]
                    step = s_t if axis in TRANSLATION_AXES else s_r
                    target[axis] += sign * step
                clamp_pose(target)
                tgt_copy = dict(target)

                if robot_connected:
                    try:
                        actual = read_tcp_pose(robot)
                    except Exception:
                        pass
                else:
                    actual = dict(target)

        if tgt_copy is not None and robot_connected:
            try:
                robot.movej(tgt_copy, JOINT_ACC, JOINT_VEL, 0, BLEND_RADIUS)
            except Exception as e:
                print(f"  movej error: {e}")

        next_tick += PERIOD_S
        sleep_for = next_tick - time.monotonic()
        if sleep_for > 0:
            time.sleep(sleep_for)
        else:
            next_tick = time.monotonic()


# ========== Flask app ==========
app = Flask(__name__)


@app.get('/')
def index():
    return render_template('index.html')


@app.get('/api/state')
def api_state():
    with state_lock:
        payload = {
            'connected': robot_connected,
            'target': target,
            'actual': actual,
            'speed': speed_scale,
            'gripper_open': gripper_open,
            'held': sorted(held_axes),
            'safe_box': SAFE_BOX,
            'homing': homing,
        }
    with camera_lock:
        payload['camera_connected'] = camera_connected
    return jsonify(payload)


@app.post('/api/held')
def api_held():
    """Client heartbeat: replaces the held set with whatever the browser
    sends right now. Must arrive at least every DEADMAN_TIMEOUT_S seconds."""
    global last_heartbeat
    data = request.get_json(silent=True) or {}
    incoming = data.get('axes') or []
    valid = {a for a in incoming if a in AXES_TO_DELTA}
    with state_lock:
        held_axes.clear()
        held_axes.update(valid)
        last_heartbeat = time.monotonic()
    return jsonify({'ok': True, 'held': sorted(valid)})


@app.post('/api/gripper/toggle')
def api_gripper_toggle():
    global gripper_open
    with state_lock:
        gripper_open = not gripper_open
        amp = GRIPPER_OPEN_AMP if gripper_open else GRIPPER_CLOSED_AMP
        new_state = gripper_open
        r = robot
        connected = robot_connected
    if connected and r is not None:
        try:
            r.set_claw(GRIPPER_FORCE, amp)
        except Exception as e:
            return jsonify({'ok': False, 'error': str(e)}), 500
    return jsonify({'ok': True, 'gripper_open': new_state})


@app.post('/api/speed')
def api_speed():
    global speed_scale
    data = request.get_json(silent=True) or {}
    try:
        v = float(data.get('value'))
    except (TypeError, ValueError):
        return jsonify({'ok': False, 'error': 'invalid value'}), 400
    v = max(1.0, min(9.0, v))
    with state_lock:
        speed_scale = v
    return jsonify({'ok': True, 'speed': v})


@app.post('/api/reset-target')
def api_reset_target():
    """Resync the commanded target to wherever the robot actually is.
    Use when the target has drifted (e.g. after hitting a joint limit)."""
    global target
    with state_lock:
        r = robot
        connected = robot_connected
    if not connected or r is None:
        return jsonify({'ok': False, 'error': 'robot not connected'}), 503
    try:
        pose = read_tcp_pose(r)
    except Exception as e:
        return jsonify({'ok': False, 'error': str(e)}), 500
    with state_lock:
        target = pose
    return jsonify({'ok': True, 'target': pose})


@app.post('/api/return-home')
def api_return_home():
    """Move the arm to INITIAL_JOINTS via a joint-space movej (same call as
    `robot.joints(INITIAL_JOINTS)` in grasp_to_the_bowl.py). This blocks
    until the move finishes. While in flight the control loop pauses (via
    the `homing` flag) so its streaming TCP-pose moves don't race the
    joint move."""
    global target, actual, homing
    with state_lock:
        if homing:
            return jsonify({'ok': False, 'error': 'already homing'}), 409
        r = robot if robot_connected else None
        if r is None:
            return jsonify({'ok': False, 'error': 'robot not connected'}), 503
        held_axes.clear()
        homing = True

    try:
        mid = r.movej(INITIAL_JOINTS, JOINT_ACC, JOINT_VEL, 0, BLEND_RADIUS)
        try:
            r.wait_move(mid)
        except Exception as e:
            print(f"  wait_move warning: {e}")
        try:
            pose = read_tcp_pose(r)
            with state_lock:
                target = pose
                actual = dict(pose)
        except Exception as e:
            print(f"  read_tcp_pose after home failed: {e}")
            pose = None
    except Exception as e:
        with state_lock:
            homing = False
        return jsonify({'ok': False, 'error': str(e)}), 500

    with state_lock:
        homing = False
    return jsonify({'ok': True, 'target': pose})


@app.post('/api/stop')
def api_stop():
    """Immediate motion stop: clear held axes."""
    with state_lock:
        held_axes.clear()
    return jsonify({'ok': True})


@app.post('/api/snapshot')
def api_snapshot():
    """Pull one fresh frame from the camera right now, save it under
    snapshots/ together with the robot state, and return the JPEG inline
    (as a base64 data URL) so the UI can display it without a second
    request.

    Expect ~0.5–1 s latency: we re-POST start_all and then wait for the
    camera to capture a fresh frame, otherwise the response is a stale
    frame buffered from a previous session (see CameraClient.color_jpeg)."""
    with camera_lock:
        c = camera if camera_connected else None
    if c is None:
        return jsonify({'ok': False, 'error': 'camera not connected'}), 503

    try:
        jpeg = c.color_jpeg()
    except Exception as e:
        return jsonify({'ok': False, 'error': f'camera error: {e}'}), 500

    SNAPSHOT_DIR.mkdir(parents=True, exist_ok=True)
    name = time.strftime('%Y%m%d_%H%M%S') + f'_{int(time.time() * 1000) % 1000:03d}'
    (SNAPSHOT_DIR / f'{name}.jpg').write_bytes(jpeg)

    with state_lock:
        snap_state = {
            'name': name,
            't': time.time(),
            'target_pose_commanded': dict(target) if target else None,
            'gripper_open': gripper_open,
            'speed_scale': speed_scale,
        }
        r = robot if robot_connected else None
    snap_state.update(read_kin(r) if r is not None else {})
    with open(SNAPSHOT_DIR / 'states.jsonl', 'a') as f:
        f.write(json.dumps(snap_state) + '\n')

    image_data_url = 'data:image/jpeg;base64,' + base64.b64encode(jpeg).decode('ascii')
    resp = jsonify({
        'ok': True,
        'name': name,
        'dir': str(SNAPSHOT_DIR),
        'image': image_data_url,
    })
    # Belt-and-suspenders: tell any intermediate cache (and the browser) not
    # to serve a previous snapshot response if the next POST happens to look
    # the same to them.
    resp.headers['Cache-Control'] = 'no-store'
    return resp


def main():
    init_robot()
    init_camera()
    threading.Thread(target=control_loop, daemon=True).start()
    print("Web UI: http://localhost:5006")
    app.run(host='0.0.0.0', port=5006, debug=False, use_reloader=False)


if __name__ == '__main__':
    main()

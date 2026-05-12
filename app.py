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

import atexit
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

# After the joint-space move to INITIAL_JOINTS, slide the TCP by this
# offset (meters, base frame) for the final home pose. Z is the vertical
# axis on the Lebai base frame, so -0.15 here drops the gripper 15 cm
# toward the table — what the operator perceives as "down".
# If you want a horizontal slide instead, set 'y' (forward/back from
# the operator) or 'x' (left/right) and leave 'z' at 0.
HOME_TCP_OFFSET = {'x': 0.0, 'y': 0.0, 'z': -0.15}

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
# The most recent `target` the SDK accepted (movej returned without error).
# On an IK failure we revert `target` to this so held axes can't keep
# marching the commanded pose into unreachable space tick after tick.
last_good_target: dict | None = None
last_heartbeat = 0.0
robot = None
robot_connected = False
program_quit = False
homing = False   # set while /api/return-home is executing the joint move

# Camera state. We don't keep a preview buffer — snapshots are captured
# on demand and returned to the browser inline. Warmup runs once at app
# launch in a background thread; snapshots are gated on it completing.
camera_lock = threading.Lock()
camera = None
camera_connected = False
camera_warmed_up = False
camera_warmup_error: str | None = None   # None while in-progress or successful; string on failure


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
# Mirrors the camera HTTP client used in snapshot.py and "grasp to the bowl.py"
# — only the color-frame path is needed here. The camera is started once at
# app launch and a background warmup loop watches frame_number tick forward
# before snapshots are allowed; without this the first few responses can be
# the firmware-cached frame from before the stream restart, or a leftover
# frame from a previous client.
class CameraClient:
    # Match snapshot.py and grasp_to_the_bowl.py exactly: both enable
    # color *and* depth. Enabling color-only sometimes leaves the camera
    # server in a state where /frame/color returns a stale buffered frame
    # forever (warmup never sees frame_number advance). We don't use the
    # depth feed here, but enabling it makes the color stream actually run.
    START_CONFIG = {
        "enable_color": True,
        "enable_depth": True,
        "color_config": {"width": 640, "height": 480, "fps": 30},
        "depth_config": {"width": 640, "height": 480, "fps": 30},
    }
    # Distinct frames we need to see during warmup before we trust the
    # stream. 20 ≈ 0.7 s at 30 FPS — long enough for the pipeline to be
    # live, short enough that the user isn't waiting visibly. snapshot.py
    # uses 60 because it also waits for auto-exposure to settle on a
    # one-shot save; here the user retakes if exposure is off.
    WARMUP_FRAMES = 20
    # Safety cap so warmup can't hang forever if frames aren't advancing.
    WARMUP_MAX_POLLS = 300

    def __init__(self, url=CAMERA_URL):
        self.url = url.rstrip('/')
        self.s = requests.Session()
        self.cid: str | None = None

    def start(self):
        """One-time at app launch: enable the stream and pick a camera.

        We always stop_all *before* start_all. If a previous client (or a
        previous run of this app) left the stream in a started state with
        a stuck pipeline, a fresh start_all alone is treated as a no-op by
        the server — frame_number never advances. stop_all clears that
        state so the subsequent start_all genuinely (re)initialises capture.
        """
        try:
            self.s.post(f"{self.url}/cameras/stop_all", timeout=5)
        except Exception as e:
            # No prior session to stop — usually fine.
            print(f"  pre-start stop_all warning: {e}")
        time.sleep(0.2)  # let the server fully tear the pipeline down

        r = self.s.post(
            f"{self.url}/cameras/start_all",
            json=self.START_CONFIG,
            timeout=5,
        )
        r.raise_for_status()

        resp = self.s.get(f"{self.url}/cameras", timeout=5)
        resp.raise_for_status()
        cams = resp.json()
        if not cams:
            raise RuntimeError("camera server returned no cameras")
        self.cid = cams[0]['serial_number']

    def stop(self):
        """Best-effort shutdown so the next app launch starts from a clean
        slate. Called from atexit."""
        try:
            self.s.post(f"{self.url}/cameras/stop_all", timeout=2)
        except Exception:
            pass

    def warmup(self):
        """Block until the server is producing fresh frames.

        We poll /frame/color and watch `frame_number` advance. If the
        server doesn't include `frame_number` we fall back to comparing
        the JPEG payload — slower but works on any camera server.

        Same intent as snapshot.py's warmup loop, with progress logging
        so the operator can see if it's stuck and why."""
        last_marker = None
        fresh = 0
        first_keys_logged = False
        used_fallback = False

        for i in range(self.WARMUP_MAX_POLLS):
            try:
                cj = self._fetch_color_json()
            except Exception as e:
                if i < 3:
                    print(f"  warmup poll {i} HTTP error: {e}")
                continue

            if not first_keys_logged:
                print(f"  warmup: first response keys={list(cj.keys())}, "
                      f"frame_number={cj.get('frame_number')!r}")
                first_keys_logged = True

            # Primary signal: frame_number (matches snapshot.py).
            marker = cj.get('frame_number')
            if marker is None:
                # Fallback: a short prefix of the base64 JPEG. If the data
                # changes between polls the bytes will differ.
                if not used_fallback:
                    print("  warmup: no frame_number field, falling back to JPEG-byte comparison")
                    used_fallback = True
                data = cj.get('data')
                marker = data[:64] if isinstance(data, str) else None

            if last_marker is not None and marker is not None and marker != last_marker:
                fresh += 1
                if fresh >= self.WARMUP_FRAMES:
                    print(f"  warmup done: saw {fresh} fresh frames in {i + 1} polls")
                    return
            last_marker = marker

            # Progress every ~1 s of polling at typical latency. Stays
            # quiet if everything is fine and warmup finishes quickly.
            if (i + 1) % 30 == 0:
                print(f"  warmup progress: {i + 1} polls, {fresh}/{self.WARMUP_FRAMES} fresh frames")

        raise RuntimeError(
            f"warmup gave up after {self.WARMUP_MAX_POLLS} polls "
            f"(only saw {fresh}/{self.WARMUP_FRAMES} fresh frames)"
        )

    def color_jpeg(self) -> bytes:
        """Fetch the latest color JPEG.

        On 400 we assume another client (e.g. a separate recorder script)
        ran stop_all between our last fetch and this one — the camera id
        is still valid but the server says the stream isn't running. We
        restart the stream and retry once. Subsequent snapshots in the
        same session go back to a single fast fetch.
        """
        try:
            return base64.b64decode(self._fetch_color_json()['data'])
        except requests.HTTPError as e:
            status = e.response.status_code if e.response is not None else None
            if status != 400:
                raise
            print(f"  /frame/color returned 400 — stream likely stopped by another client; restarting")
            self._restart_stream()
            return base64.b64decode(self._fetch_color_json()['data'])

    def _restart_stream(self):
        """Force a clean re-init of the stream after an external stop_all.
        Refreshes cid in case the camera was re-enumerated."""
        try:
            self.s.post(f"{self.url}/cameras/stop_all", timeout=2)
        except Exception:
            pass
        time.sleep(0.2)
        r = self.s.post(
            f"{self.url}/cameras/start_all",
            json=self.START_CONFIG,
            timeout=5,
        )
        r.raise_for_status()
        try:
            cams = self.s.get(f"{self.url}/cameras", timeout=5).json()
            if cams:
                new_cid = cams[0]['serial_number']
                if new_cid != self.cid:
                    print(f"  camera id changed: {self.cid} -> {new_cid}")
                    self.cid = new_cid
        except Exception:
            pass
        # Brief settle so the next /frame/color isn't a cached frame from
        # before the restart. Shorter than a full warmup; we accept the
        # occasional one-frame staleness on the recovery path.
        time.sleep(0.5)

    def _fetch_color_json(self) -> dict:
        r = self.s.get(
            f"{self.url}/cameras/{self.cid}/frame/color",
            params={"format": "jpeg"},
            timeout=CAMERA_REQUEST_TIMEOUT_S,
        )
        r.raise_for_status()
        return r.json()


def init_camera():
    """Start the camera server stream once at app launch and kick off a
    background warmup thread. On connection failure the app keeps running;
    the snapshot endpoint returns 503 instead of taking the process down."""
    global camera, camera_connected, camera_warmed_up, camera_warmup_error
    try:
        c = CameraClient(CAMERA_URL)
        c.start()
        with camera_lock:
            camera = c
            camera_connected = True
            camera_warmed_up = False
            camera_warmup_error = None
        # Stop the stream on clean exit so the next launch isn't blocked
        # by a "still started" pipeline (the bug that caused warmup to fail).
        atexit.register(c.stop)
        print(f"Camera connected: {c.cid}. Warming up...")
        threading.Thread(target=_camera_warmup_thread, args=(c,), daemon=True).start()
    except Exception as e:
        print(f"Camera connection failed: {e}")
        print("Continuing without camera (snapshot disabled).")
        with camera_lock:
            camera_connected = False
            camera_warmed_up = False
            camera_warmup_error = str(e)


def _camera_warmup_thread(c: CameraClient):
    """Runs once at startup. Snapshots stay disabled until this finishes."""
    global camera_warmed_up, camera_warmup_error
    try:
        c.warmup()
        with camera_lock:
            camera_warmed_up = True
            camera_warmup_error = None
        print("Camera warmup complete; snapshots enabled.")
    except Exception as e:
        msg = str(e)
        print(f"Camera warmup failed: {msg}")
        with camera_lock:
            camera_warmed_up = False
            camera_warmup_error = msg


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
    global actual, last_good_target
    next_tick = time.monotonic()
    last_err_log_t = 0.0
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
                with state_lock:
                    last_good_target = dict(tgt_copy)
            except Exception as e:
                # Most common cause: KdlErr("kinematics_inverse") — the
                # requested TCP pose has no IK solution from the current
                # joint config. If we leave `target` where it is, the next
                # held-key tick pushes it further into unreachable space
                # and we re-fail forever. Snap target back to the last
                # pose the SDK accepted; the held key is effectively
                # ignored until the user releases or pushes a different axis.
                with state_lock:
                    if last_good_target is not None and target is not None:
                        target.update(last_good_target)
                now = time.monotonic()
                if now - last_err_log_t > 1.0:
                    print(f"  movej rejected, target reverted: {e}")
                    last_err_log_t = now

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
        payload['camera_warmed_up'] = camera_warmed_up
        payload['camera_warmup_error'] = camera_warmup_error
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
    global target, last_good_target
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
        last_good_target = dict(pose)
    return jsonify({'ok': True, 'target': pose})


@app.post('/api/return-home')
def api_return_home():
    """Two-stage home:
      1. Joint-space movej to INITIAL_JOINTS (same call as
         `robot.joints(INITIAL_JOINTS)` in grasp_to_the_bowl.py). Predictable
         because the SDK doesn't have to pick an IK solution.
      2. TCP-pose movej that applies HOME_TCP_OFFSET to the resulting pose
         — currently slides Y by -15 cm so the gripper ends up near the
         workspace, ready for teleop without a manual drop.
    Blocks until both moves finish. While in flight the control loop pauses
    (via the `homing` flag) so its streaming TCP-pose moves don't race
    these moves on the SDK."""
    global target, actual, homing, last_good_target
    with state_lock:
        if homing:
            return jsonify({'ok': False, 'error': 'already homing'}), 409
        r = robot if robot_connected else None
        if r is None:
            return jsonify({'ok': False, 'error': 'robot not connected'}), 503
        held_axes.clear()
        homing = True

    try:
        # --- Stage 1: joint-space home ---
        print("[home] stage 1: joint move to INITIAL_JOINTS")
        mid = r.movej(INITIAL_JOINTS, JOINT_ACC, JOINT_VEL, 0, BLEND_RADIUS)
        try:
            r.wait_move(mid)
        except Exception as e:
            print(f"[home] wait_move (joints) warning: {e}")

        # --- Stage 2: TCP offset from the joint home ---
        try:
            after_joints = read_tcp_pose(r)
            offset_pose = dict(after_joints)
            for axis, delta in HOME_TCP_OFFSET.items():
                offset_pose[axis] = offset_pose.get(axis, 0.0) + delta
            unclamped = dict(offset_pose)
            clamp_pose(offset_pose)
            if (offset_pose['x'], offset_pose['y'], offset_pose['z']) != \
               (unclamped['x'], unclamped['y'], unclamped['z']):
                print(f"[home] offset clamped by SAFE_BOX: "
                      f"want=({unclamped['x']:.3f},{unclamped['y']:.3f},{unclamped['z']:.3f}) "
                      f"got=({offset_pose['x']:.3f},{offset_pose['y']:.3f},{offset_pose['z']:.3f})")
            print(f"[home] stage 2: TCP offset {HOME_TCP_OFFSET} "
                  f"from ({after_joints['x']:.3f},{after_joints['y']:.3f},{after_joints['z']:.3f}) "
                  f"to ({offset_pose['x']:.3f},{offset_pose['y']:.3f},{offset_pose['z']:.3f})")
            mid2 = r.movej(offset_pose, JOINT_ACC, JOINT_VEL, 0, BLEND_RADIUS)
            try:
                r.wait_move(mid2)
                print("[home] stage 2 complete")
            except Exception as e:
                print(f"[home] wait_move (offset) warning: {e}")
        except Exception as e:
            # Stage 2 failed but stage 1 is done — arm is at the joint home.
            # Don't abort the whole request; the teleop loop can resume from
            # wherever the arm actually ended up.
            print(f"[home] stage 2 FAILED (arm left at joint home): {e}")

        # --- Sync state to wherever the arm actually ended up ---
        try:
            pose = read_tcp_pose(r)
            with state_lock:
                target = pose
                actual = dict(pose)
                # Refresh the IK fallback so a movej failure right after
                # home reverts to here, not to wherever target was before.
                last_good_target = dict(pose)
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

    Gated on the startup warmup having completed (see _camera_warmup_thread);
    until then the stream may still be serving cached frames from before
    start_all or from a previous client."""
    with camera_lock:
        c = camera if camera_connected else None
        warm = camera_warmed_up
    if c is None:
        return jsonify({'ok': False, 'error': 'camera not connected'}), 503
    if not warm:
        return jsonify({'ok': False, 'error': 'camera still warming up'}), 503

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

#!/usr/bin/env python3
"""
Keyboard teleoperation for the Lebai 6-DOF arm.

Run this in one terminal while save_state_img.py is recording in another.
The human sits at the keyboard, off-camera; the robot moves under keyboard
control. The recorder captures state + images at 10 Hz, and target_joint_pose
gets populated by the SDK because we are the ones sending movej commands.

Why keyboard teleop (vs hand-on-robot)
--------------------------------------
With kinesthetic teaching (hand on the robot), your hand appears in every
training image and the policy learns it as a shortcut feature -- it can't
generalize because at inference time there's no hand. Keyboard teleop keeps
the human out of frame entirely, so ACT or Diffusion Policy sees only the
workspace and learns the actual task.

Controls (see the manual at the bottom of this file)
----------------------------------------------------
Translation (TCP, base frame):
    w / s   -> +Y / -Y    (forward / back, away/toward you)
    a / d   -> -X / +X    (left / right)
    q / e   -> +Z / -Z    (up / down)

Rotation (TCP, base frame):
    i / k   -> +rx / -rx  (tilt forward/back)
    j / l   -> +ry / -ry  (tilt left/right)
    u / o   -> +rz / -rz  (rotate gripper CCW/CW)

Gripper:
    space   -> toggle open/closed

Speed:
    + or =  -> faster
    - or _  -> slower
    1..9    -> set speed scale to that number directly (1 = slowest, 9 = fastest)

Other:
    r       -> reset target pose to robot's current pose (use if you feel
               the commanded target has drifted away from where the arm is)
    h       -> print this control reference
    x       -> quit cleanly

Press-and-hold gives continuous motion. Release stops motion on that axis.
You can press multiple keys at the same time to combine axes
(e.g. w + e for diagonal forward + down).

Install
-------
pip install pynput

macOS permissions: System Settings -> Privacy & Security -> Input Monitoring
-> add your terminal app (Terminal / iTerm / VS Code). Restart the terminal
after granting. Without this, pynput won't see your keypresses.

Workspace safety
----------------
SAFE_BOX clamps the target TCP pose. The robot's own joint limits also
apply. Tune SAFE_BOX before first use to match your table layout.

Usage: python keyboard_teleop.py
"""

import math
import signal
import time

import lebai_sdk
import numpy as np
from pynput import keyboard


# ========== Config ==========
ROBOT_IP = "192.168.31.254"
RATE_HZ = 30
PERIOD_S = 1.0 / RATE_HZ

# Per-tick deltas at speed_scale = 1.0
# Final speed = STEP * RATE_HZ * speed_scale
# Defaults: ~3 cm/s translation, ~9 deg/s rotation at speed_scale = 1.0
TRANSLATION_STEP = 0.001   # meters per tick
ROTATION_STEP    = 0.005   # radians per tick

# TCP pose clamp box, meters, base frame.
# CHANGE THESE for your workspace before first use.
SAFE_BOX = {
    'x': (-0.45,  0.45),
    'y': (-0.70, -0.10),
    'z': ( 0.20,  0.90),
}

# movej parameters (matches grasp_to_the_bowl.py style)
JOINT_ACC    = 2.0    # rad/s^2
JOINT_VEL    = 1.5    # rad/s
BLEND_RADIUS = 0.02   # rad, small value gives smooth blending between commands

# Gripper
GRIPPER_FORCE      = 10
GRIPPER_OPEN_AMP   = 100
GRIPPER_CLOSED_AMP = 0


# ========== Key state ==========
# Each entry: True while the key is held down, False otherwise.
held = {
    'w': False, 's': False, 'a': False, 'd': False, 'q': False, 'e': False,
    'i': False, 'k': False, 'j': False, 'l': False, 'u': False, 'o': False,
}

# Single-shot events that the main loop should react to once, then clear.
events = {
    'toggle_gripper': False,
    'reset_target':   False,
    'help':           False,
    'quit':           False,
    'speed_up':       False,
    'speed_down':     False,
    'set_speed':      None,   # int or None
}


def _key_char(key):
    """Return the character for a pynput key, or None for special keys we
    don't care about."""
    if isinstance(key, keyboard.KeyCode) and key.char is not None:
        return key.char.lower()
    if key == keyboard.Key.space:
        return 'space'
    return None


def on_press(key):
    c = _key_char(key)
    if c is None:
        return
    if c in held:
        held[c] = True
    elif c == 'space':
        events['toggle_gripper'] = True
    elif c == 'r':
        events['reset_target'] = True
    elif c == 'h':
        events['help'] = True
    elif c == 'x':
        events['quit'] = True
    elif c in ('+', '='):
        events['speed_up'] = True
    elif c in ('-', '_'):
        events['speed_down'] = True
    elif c in '123456789':
        events['set_speed'] = int(c)


def on_release(key):
    c = _key_char(key)
    if c is None:
        return
    if c in held:
        held[c] = False


# ========== Robot helpers ==========
def read_tcp_pose(lebai):
    """Return current TCP pose as a dict {x, y, z, rx, ry, rz}, robust to SDK shape."""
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


def keys_to_delta(speed_scale):
    """Convert currently-held keys into a 6-axis pose delta."""
    s_t = TRANSLATION_STEP * speed_scale
    s_r = ROTATION_STEP    * speed_scale

    dx  = (held['d'] - held['a']) * s_t
    dy  = (held['w'] - held['s']) * s_t
    dz  = (held['q'] - held['e']) * s_t
    drx = (held['i'] - held['k']) * s_r
    dry = (held['j'] - held['l']) * s_r
    drz = (held['u'] - held['o']) * s_r
    return dx, dy, dz, drx, dry, drz


# ========== Help text ==========
HELP_TEXT = """
=== Keyboard Teleop Controls ===
Translation: w/s = forward/back   a/d = left/right   q/e = up/down
Rotation:    i/k = tilt fwd/back  j/l = tilt L/R    u/o = rotate CCW/CW
Gripper:     SPACE = toggle open/closed
Speed:       +/- to adjust, or 1..9 to set directly
Other:       r = reset target to current pose
             h = show this help
             x = quit
"""


# ========== Main ==========
def main():
    # Robot
    lebai_sdk.init()
    print(f"Connecting to robot {ROBOT_IP}...")
    lebai = lebai_sdk.connect(ROBOT_IP, False)
    lebai.start_sys()
    try:
        lebai.init_claw()
    except Exception as e:
        print(f"  init_claw warning (probably already initialized): {e}")
    print(f"Robot connected: {lebai.is_connected()}")

    # Initialize target pose to current pose so we start from rest.
    target = read_tcp_pose(lebai)
    print(f"Starting TCP pose: { {k: round(v, 3) for k, v in target.items()} }")

    # Start keyboard listener (runs in a background thread)
    listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    listener.start()
    print("Keyboard listener active.")

    speed_scale = 3.0
    gripper_open = True   # assume gripper starts open; toggle changes this
    program_quit = {"flag": False}
    next_tick = time.time()

    def handle_sig(*_):
        program_quit["flag"] = True
    signal.signal(signal.SIGINT, handle_sig)

    print(HELP_TEXT)
    print(f"Initial speed scale: {speed_scale:.1f}")
    print("Ready. Press 'h' to reprint help, 'x' to quit.\n")

    last_print = time.time()

    try:
        while not program_quit["flag"]:
            # --- Handle single-shot events first ---
            if events['quit']:
                events['quit'] = False
                break
            if events['help']:
                events['help'] = False
                print(HELP_TEXT)
            if events['reset_target']:
                events['reset_target'] = False
                target = read_tcp_pose(lebai)
                print(f"[reset] target -> { {k: round(v, 3) for k, v in target.items()} }")
            if events['speed_up']:
                events['speed_up'] = False
                speed_scale = min(9.0, speed_scale + 1.0)
                print(f"[speed] {speed_scale:.1f}")
            if events['speed_down']:
                events['speed_down'] = False
                speed_scale = max(1.0, speed_scale - 1.0)
                print(f"[speed] {speed_scale:.1f}")
            if events['set_speed'] is not None:
                speed_scale = float(events['set_speed'])
                events['set_speed'] = None
                print(f"[speed] {speed_scale:.1f}")
            if events['toggle_gripper']:
                events['toggle_gripper'] = False
                gripper_open = not gripper_open
                amp = GRIPPER_OPEN_AMP if gripper_open else GRIPPER_CLOSED_AMP
                lebai.set_claw(GRIPPER_FORCE, amp)
                print(f"[gripper] {'OPEN' if gripper_open else 'CLOSED'}")

            # --- Continuous motion from held keys ---
            dx, dy, dz, drx, dry, drz = keys_to_delta(speed_scale)
            target['x']  += dx
            target['y']  += dy
            target['z']  += dz
            target['rx'] += drx
            target['ry'] += dry
            target['rz'] += drz
            clamp_pose(target)

            try:
                lebai.movej(target, JOINT_ACC, JOINT_VEL, 0, BLEND_RADIUS)
            except Exception as e:
                print(f"  movej error: {e}")

            # Periodic status line so you know things are alive
            if time.time() - last_print > 1.0:
                last_print = time.time()
                active = [k for k, v in held.items() if v]
                if active:
                    print(f"[active keys: {' '.join(active)}]  "
                          f"target=({target['x']:.3f}, {target['y']:.3f}, {target['z']:.3f})")

            # --- Pacing ---
            next_tick += PERIOD_S
            sleep_for = next_tick - time.time()
            if sleep_for > 0:
                time.sleep(sleep_for)
            else:
                next_tick = time.time()

    finally:
        listener.stop()
        try:
            lebai.stop_sys()
        except Exception:
            pass
        print("\nStopped cleanly.")


if __name__ == "__main__":
    main()

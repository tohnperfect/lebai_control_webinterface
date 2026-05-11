# lebai_control_webinterface

Teleop for a **Lebai 6-DOF robot arm** — a Flask web UI plus the original
terminal script. Both stream `movej` commands at 30 Hz to a TCP target
pose that the operator nudges with directional input. The web UI also has
an on-demand snapshot button so you can capture and save the camera view +
robot state between actions (useful for building imitation-learning
datasets — ACT, Diffusion Policy).

The operator drives the arm from off-camera so their hand never appears in
captured frames — that's the whole reason this exists instead of
kinesthetic teaching.

| | |
|--|--|
| Web UI (recommended) | [`app.py`](app.py) — click-and-hold control, snapshot button, joint-space home. Same shortcuts as the terminal version. |
| Terminal | [`keyboard_teleop.py`](keyboard_teleop.py) — single-script `pynput` version, no camera. |

## Install

```bash
pip install -r requirements.txt
```

Requires Python 3.10+, the Lebai Python SDK, Flask, NumPy. The terminal
version additionally uses `pynput` (see its docstring for the macOS Input
Monitoring permission step).

## Configure

Before first use, edit the constants at the top of [`app.py`](app.py)
(and [`keyboard_teleop.py`](keyboard_teleop.py) if you use it):

- `ROBOT_IP` — the arm's IP address.
- `CAMERA_URL` — the HTTP camera server (same one used by `snapshot.py`
  and `grasp to the bowl.py`). The web app calls `/cameras/start_all`
  once at launch, runs a warmup loop until frames are flowing, then
  serves `/cameras/{id}/frame/color?format=jpeg` on each snapshot press.
- `INITIAL_JOINTS` — joint configuration used by **Return to start
  position** (stage 1). Copied verbatim from `grasp to the bowl.py`.
- `HOME_TCP_OFFSET` — TCP-space offset applied *after* the joint home
  (stage 2). Defaults to `{x: 0, y: 0, z: -0.15}` so the gripper drops
  15 cm toward the table once it's at the joint home. Set the axis you
  want to slide along; leave the others at 0.
- `SAFE_BOX` — XYZ clamp on the commanded TCP pose, in meters, base frame.
  **This is the only software guard between the operator and a crash —
  tune it for your table layout before letting the arm move.** Also
  clamps the home-stage-2 target.
- `TRANSLATION_STEP`, `ROTATION_STEP` — per-tick deltas at speed = 1.
  Final speed = `STEP × 30 Hz × speed_scale`.

The robot and camera connect independently on startup. If either fails the
app keeps running:

- **No robot** → simulation mode: target pose still moves, but no `movej`
  is sent and the home button reports "robot not connected".
- **No camera** or **warmup failed** → the snapshot button stays disabled
  and the camera state in the header shows the reason (`offline` /
  `warmup failed`). Hover the badge for the underlying error.

## Run

### Web UI

```bash
python app.py
# open http://localhost:5006
```

The page exposes two directional pads (translation, rotation), a Z/twist
column for each, and a side panel with the snapshot pane, speed, gripper,
pose readout, home/reset, and stop. Hold a button (mouse or touch) to
move; release to stop. The same WASD/IJKL/space/1–9/R/C keys from the
terminal version work in-browser.

**Safety:** the browser sends a heartbeat with the current held buttons
~10×/sec. If heartbeats stop for more than 500 ms (tab closed, network
lost, button dragged off), the server clears all held axes and the arm
stops on its own. There's also a red **STOP** button.

#### Snapshots

The camera stream is started **once** at app launch and a background
warmup loop watches `frame_number` advance until it's confident the
pipeline is live (≈1 s). During warmup the snapshot button is greyed
out and the camera badge shows `warming up…`; once ready it shows `ready`.

Press **Take snapshot** (button or `C` key) to capture one fresh frame
from the camera. The frame is displayed in the side-panel preview and
saved to `snapshots/` next to `app.py`:

```
snapshots/
├── 20260511_142318_704.jpg
├── 20260511_142331_115.jpg
└── states.jsonl          # one JSON line per snapshot
```

Each `states.jsonl` line includes the snapshot name, timestamp, commanded
target pose, gripper state, speed, and whatever the SDK exposes via
`get_kin_data()` — typically `actual_tcp_pose`, `target_tcp_pose`,
`actual_joint_pose`, `target_joint_pose` (the same fields ACT / Diffusion
Policy training pipelines consume).

There is no continuous recording or live video feed — capture happens only
when you press the button. On clean exit the app sends `stop_all` to the
camera server so the next launch starts from a clean state; if the app
crashes hard, the next `start()` does `stop_all → start_all` to clear
any zombie state from the previous run.

#### Return to start position

The blue **Return to start position** button at the bottom of the side
panel performs a two-stage move:

1. **Stage 1 — joint home**: `movej(INITIAL_JOINTS, …)` + `wait_move`
   (same call as `robot.joints(INITIAL_JOINTS)` in `grasp to the bowl.py`).
   Predictable because no IK choice is involved.
2. **Stage 2 — TCP offset**: reads the resulting TCP pose, adds
   `HOME_TCP_OFFSET` (defaults to −15 cm on Z), clamps to `SAFE_BOX`, and
   moves there. Lands the gripper close to the workspace ready to teleop.

The whole request blocks until both moves finish. The teleop control
loop pauses (via a `homing` flag) so it doesn't fight the home moves on
the SDK. Each stage prints a `[home] …` line to the terminal so you can
see what happened — useful when the offset gets clamped by `SAFE_BOX` or
the SDK rejects the offset pose for IK reasons.

#### IK failure handling

If `movej` rejects a target during teleop (e.g.
`KdlErr("kinematics_inverse")`), the control loop rolls `target` back to
the last pose the SDK accepted instead of leaving it where the held key
last pushed it. The arm "sits" at the limit and the operator can release
or press a different axis; the terminal logs the rejection at most once
per second.

### Terminal

```bash
python keyboard_teleop.py
```

See the docstring at the top of the file for the full key reference and
the macOS permission setup.

## Controls

Both interfaces use the same bindings:

| Action | Key |
|--|--|
| Translate (TCP, base frame) | `W/S` ±Y · `A/D` ∓X/±X · `Q/E` ±Z/∓Z |
| Rotate (TCP, base frame) | `I/K` ±RX · `J/L` ±RY · `U/O` ±RZ |
| Toggle gripper | `Space` |
| Set speed (1 = slowest, 9 = fastest) | `1`–`9`, or `+` / `-` |
| Resync target to actual pose | `R` |
| Snapshot (web only) | `C` |
| Stop / quit | `X` (terminal) · STOP button (web) |

## Project layout

```
app.py                  Flask backend: control loop, snapshot, HTTP API
keyboard_teleop.py      Standalone terminal teleop (no camera)
snapshot.py             Standalone single-shot capture script. The
                        warmup logic in app.py's CameraClient mirrors
                        this — start the stream, watch frame_number tick
                        forward, then trust the frames.
grasp to the bowl.py    Reference: object-detection grasp pipeline. The
                        CameraClient and INITIAL_JOINTS in app.py also
                        come from this file.
templates/index.html    Web UI markup
static/style.css        Web UI styles
static/script.js        Browser input, snapshot, state sync
snapshots/              Captured frames + states.jsonl (gitignored)
```

See [CLAUDE.md](CLAUDE.md) for the architecture notes (control loop,
heartbeat/deadman model, shared constants between the two entry points).

## License

MIT — see [LICENSE](LICENSE).

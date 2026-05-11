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
- `CAMERA_URL` — the HTTP camera server (same one used by
  `grasp to the bowl.py`). Snapshots use
  `/cameras/start_all` once at startup and `/cameras/{id}/frame/color?format=jpeg`
  per snapshot request.
- `INITIAL_JOINTS` — the joint configuration used by **Return to start
  position**. Copied verbatim from `grasp to the bowl.py`; change here to
  match your table setup.
- `SAFE_BOX` — XYZ clamp on the commanded TCP pose, in meters, base frame.
  **This is the only software guard between the operator and a crash —
  tune it for your table layout before letting the arm move.**
- `TRANSLATION_STEP`, `ROTATION_STEP` — per-tick deltas at speed = 1.
  Final speed = `STEP × 30 Hz × speed_scale`.

The robot and camera connect independently on startup. If either fails the
app keeps running:

- **No robot** → simulation mode: target pose still moves, but no `movej` is
  sent and the home button reports "robot not connected".
- **No camera** → the snapshot button disables itself.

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
when you press the button.

#### Return to start position

The blue **Return to start position** button at the bottom of the side
panel issues a joint-space `movej` to `INITIAL_JOINTS` (the same
configuration used by `grasp to the bowl.py`'s `robot.joints(INITIAL_JOINTS)`).
The request blocks until the move finishes; the teleop control loop pauses
while it runs so it doesn't fight the home motion.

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
grasp to the bowl.py    Reference: object-detection grasp pipeline. The
                        CameraClient and INITIAL_JOINTS in app.py come
                        from this file.
templates/index.html    Web UI markup
static/style.css        Web UI styles
static/script.js        Browser input, snapshot, state sync
snapshots/              Created on first snapshot (add to .gitignore)
```

See [CLAUDE.md](CLAUDE.md) for the architecture notes (control loop,
heartbeat/deadman model, shared constants between the two entry points).

## License

MIT — see [LICENSE](LICENSE).

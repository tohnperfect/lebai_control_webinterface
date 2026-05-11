# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this repo is

Two ways to teleoperate a **Lebai 6-DOF robot arm** over the network. Both stream `movej` commands at 30 Hz to a TCP target pose that the operator nudges with input deltas:

- [keyboard_teleop.py](keyboard_teleop.py) — terminal-only, uses `pynput` for direct keyboard capture. The original prototype. **No camera.**
- [app.py](app.py) — Flask web UI with click-and-hold buttons (and the same keyboard shortcuts in-browser). Serves [templates/index.html](templates/index.html) and the assets in [static/](static/). **Adds an on-demand snapshot button** (captures one frame, saves it + state to `snapshots/`, returns it inline for display) and a **joint-space home button** that issues `movej(INITIAL_JOINTS)`.

A third file, [grasp to the bowl.py](grasp%20to%20the%20bowl.py), is a reference grasp pipeline that talks to the same HTTP camera server. **The `CameraClient` and `INITIAL_JOINTS` in `app.py` are copied/adapted from this file** — depth, intrinsics, and SAM3 detection are omitted because they aren't needed for teleop.

The deliberate design choice across the repo is **remote control rather than kinesthetic teaching** so the operator's hand never appears in training images. Datasets are collected to train imitation-learning policies (ACT, Diffusion Policy).

## Run

```bash
pip install -r requirements.txt
python app.py                # web UI at http://localhost:5000
# or
python keyboard_teleop.py    # terminal version
```

**macOS only (terminal version):** `pynput` needs Input Monitoring permission for the terminal app (System Settings → Privacy & Security → Input Monitoring). The web version doesn't need this — the browser handles input.

If `app.py` can't reach the robot at `ROBOT_IP`, it falls back to a **simulation mode**: the UI works, the target pose moves, but no `movej` is sent. Useful for layout/UX work without the arm.

There are no tests, no build step, no linter config.

## Architecture

Both entry points share the same control model:

- **30 Hz integration loop** — reads currently-held axes, accumulates per-tick deltas (`TRANSLATION_STEP`, `ROTATION_STEP`, scaled by `speed_scale`) into a `target` TCP pose dict `{x,y,z,rx,ry,rz}`, clamps to `SAFE_BOX`, then issues `lebai.movej(target, ..., BLEND_RADIUS)` for smooth chaining. Absolute pacing via `next_tick += PERIOD_S` to avoid drift.
- **`target` pose is authoritative, not the robot's actual pose.** The loop integrates deltas into `target` and the robot tracks it. The "reset target" action (`r` in terminal, button in web) resyncs `target` to `read_tcp_pose()` if the commanded target drifts away from where the arm actually is (e.g. after hitting a joint limit).
- **`read_tcp_pose()`** handles both dict and list/tuple shapes for `actual_tcp_pose` because the SDK return type isn't guaranteed. `read_kin()` in `app.py` is the broader version used by snapshots — it grabs all four `*_tcp_pose` / `*_joint_pose` fields and tolerates each one being missing.

What differs between the two:

| | `keyboard_teleop.py` | `app.py` |
|--|--|--|
| Input | `pynput` listener thread mutates a `held` dict | Browser POSTs `/api/held` ~10×/sec with the current held set |
| Safety on input loss | N/A (process-local) | **Deadman switch**: if no heartbeat for `DEADMAN_TIMEOUT_S` (0.5s), held axes are cleared. Closing the tab stops the arm. |
| Single-shot actions (gripper, speed, reset, home, stop, snapshot) | `events` dict drained by the main loop | Separate HTTP endpoints (`/api/gripper/toggle`, `/api/speed`, `/api/reset-target`, `/api/return-home`, `/api/stop`, `/api/snapshot`) |
| Camera | none | On-demand: snapshot button pulls one JPEG from the camera server and returns it inline |

Axis codes used across the web layer: `xp/xn/yp/yn/zp/zn` for translation, `rxp/rxn/...` for rotation. `AXES_TO_DELTA` in [app.py](app.py) maps each code to `(axis_name, sign)`. The JS `KEY_TO_AXIS` map in [static/script.js](static/script.js) keeps the in-browser key bindings identical to the terminal version.

### Return-to-home (joint-space)

`/api/return-home` does **not** use a TCP-pose target — it issues `movej(INITIAL_JOINTS, ...)` and `wait_move(mid)`, the same pair of calls as `Robot.joints()` in `grasp to the bowl.py`. Joint-space moves are more predictable than TCP-pose moves because the SDK doesn't have to pick an IK solution.

The home request blocks until the move finishes. While it's in flight, the `homing` flag is set and the 30 Hz control loop's `if not homing and target is not None:` guard short-circuits — no `movej`, no `read_tcp_pose`. This avoids two SDK threads issuing concurrent moves. After the home move completes, the handler reads the actual TCP pose and writes it back into `target` / `actual` so the control loop resumes from the same place.

The home button on the UI is disabled while `state.homing` is true (polled in `/api/state`).

### Snapshot (web only)

`/api/snapshot` is purely on-demand. There is no preview thread and no recording loop. Each call:

1. Pulls one fresh JPEG from the camera server (`GET /cameras/{id}/frame/color?format=jpeg`).
2. Writes it to `snapshots/<timestamp>.jpg`.
3. Appends a `states.jsonl` line with the synchronized robot state.
4. Returns the JPEG inline as a `data:image/jpeg;base64,...` URL — the browser swaps that into the preview `<img>` in a single round trip, no second GET.

`states.jsonl` schema per line:

```json
{
  "name": "20260511_142318_704", "t": 1731420198.34,
  "target_pose_commanded": {"x":...,"y":...,"z":...,"rx":...,"ry":...,"rz":...},
  "gripper_open": true, "speed_scale": 3.0,
  "actual_tcp_pose": {...}, "target_tcp_pose": {...},
  "actual_joint_pose": [...], "target_joint_pose": [...]
}
```

The `target_joint_pose` field is meaningful here because the loop is the one sending `movej` — the SDK populates it as a side effect. This is the same pattern the docstring of `keyboard_teleop.py` describes for the original separate recorder.

## Things to know before changing anything

- **`ROBOT_IP`, `SAFE_BOX`, `TRANSLATION_STEP`, `ROTATION_STEP`, gripper amps** are duplicated as constants at the top of both `keyboard_teleop.py` and `app.py`. `SAFE_BOX` must be tuned per workspace before first use — it's the only software guard between the operator and a crash. Robot joint limits are the second line of defense. **If you change these in one file, change them in the other.** `CAMERA_URL` and `INITIAL_JOINTS` live in `app.py` and `grasp to the bowl.py`; those two should stay in sync.
- The control mapping is intentional and matches across both files: `w/s` is ±Y (forward/back from operator's view), `a/d` is ±X, `q/e` is ±Z, `i/k`/`j/l` for tilt, `u/o` for twist. Don't "fix" this without checking the docstring at the top of `keyboard_teleop.py`.
- Final motion speed = `STEP * RATE_HZ * speed_scale`. `speed_scale` is 1–9, default 3. Changing `RATE_HZ` rescales all motion.
- Flask runs single-process with one daemon thread: `control_loop` (30 Hz movej). Snapshot and home requests are handled synchronously in Flask's request threads. `state_lock` and `camera_lock` are held only across short critical sections — SDK calls and the camera HTTP request happen outside any lock except during home (which uses the `homing` flag to make the control loop step out of the way instead).
- The full control reference lives in the docstring of `keyboard_teleop.py`; the web UI labels each button with its keyboard equivalent so the two stay in sync visually.
- `snapshots/` is created next to `app.py` (not in CWD) so captures land in a predictable place. Names are millisecond timestamps; collisions only happen within the same millisecond, which would overwrite. Fine for manual snapshotting.

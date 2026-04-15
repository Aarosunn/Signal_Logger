# Design Spec: DUST Signal Logger
**Date:** 2026-04-15
**Status:** Approved

---

## Goal

A single, self-contained Python script that lets a operator:

1. Connect to DUST via TSS
2. Drive the rover with WASD keyboard input
3. Continuously log rover position + LTV ping signal strength to CSV
4. See live position and signal strength in the terminal while driving
5. Print the final x/y/z position on exit

This replaces the relevant parts of `lidar_read.py` with a script that is readable,
WSL-compatible, and purpose-built for the signal-strength mapping task the lead
described. No lidar scan logging, no pygame, no path planning, no ML model.

---

## Scope

### In scope
- DUST connection wait with resilient retry
- WASD drive control via `pynput` (WSL/Linux compatible)
- Background ping thread: position stamped at T+0 (ping send), signal read at T+1
- CSV output: one row per ping, columns `iso_time, elapsed_s, x_cm, y_cm, z_cm, signal_strength`
- Live terminal display: current position + latest signal strength, rewritten in-place with ANSI codes
- Final x/y/z printed to terminal on clean exit (Q or Ctrl+C)

### Out of scope
- Lidar scan logging (17-sensor array)
- Drive autonomy / path planning
- Pygame map window
- ML model inference
- Obstacle mapping
- Unlimited ping mode toggle (hardcode standard ping for simplicity)
- Cabin heating/cooling/lights commands

---

## File Layout

```
rovercontroltesting/
├── rover_control.py          ← existing, untouched — imported from parent
├── lidar_read.py             ← existing, untouched
│
└── signal_logger/
    ├── __init__.py           ← empty
    ├── config.py             ← all constants
    └── run.py                ← everything else: connection, threading, drive, log, display
```

Two files only (`config.py` + `run.py`). The task is small enough that splitting into
more modules would add navigation overhead without clarity benefit. If `run.py` grows
beyond ~200 lines it can be split later.

`rover_control.py` is imported from the parent directory via a `sys.path` insert at
the top of `run.py`. It is never copied — one source of truth for UDP communication.

---

## Architecture

```
┌─────────────────────────────────────────────────────────┐
│  run.py                                                  │
│                                                          │
│  ┌─────────────┐     shared state (Lock-protected)       │
│  │ Main thread │ ──► { x, y, z }  ◄─── stamped at T+0  │
│  │             │                                         │
│  │ pynput      │     ┌──────────────┐                   │
│  │ keyboard    │     │  Ping thread │                   │
│  │ listener    │     │              │                   │
│  │             │     │ loop:        │                   │
│  │ 20 Hz loop: │     │  send ping   │                   │
│  │  read pose  │     │  stamp pos ──┼──► CSV row        │
│  │  update     │     │  sleep 1s    │                   │
│  │  shared pos │     │  read signal │                   │
│  │  send drive │     │  write row   │                   │
│  │  commands   │     │  update disp │                   │
│  └─────────────┘     └──────────────┘                   │
│                                                          │
│  stop_event (threading.Event) ── set on Q / Ctrl+C      │
└─────────────────────────────────────────────────────────┘
```

---

## Threading Model

Four threading primitives, nothing more:

| Primitive | Purpose |
|---|---|
| `threading.Lock` (`_pos_lock`) | Protects shared position dict — prevents torn reads/writes |
| `threading.Lock` (`_sock_lock`) | Protects the UDP socket — prevents concurrent sends from main and ping threads |
| `threading.Thread` | Runs the ping loop independently of keyboard/drive loop |
| `threading.Event` | `stop_event` — main thread sets it, ping thread checks it to exit |

**Shared state:**

```python
_pos_lock  = threading.Lock()
_sock_lock = threading.Lock()
_shared_pos = {"x": 0.0, "y": 0.0, "z": 0.0}
```

Both threads write to the same UDP socket (drive commands at 20 Hz from main,
ping command at 1 Hz from ping thread). `_sock_lock` ensures they never send
simultaneously. In practice lock contention is negligible at these rates.

Main thread writes to `_shared_pos` on every telemetry fetch (20 Hz).
Ping thread reads a snapshot under `_pos_lock` at T+0, then uses that snapshot for
the CSV row written at T+1 — this is the key accuracy guarantee.

**Ping thread lifecycle:**

```
start → wait for DUST connected flag → loop:
    snapshot position (_pos_lock)
    send ping command  (_sock_lock)
    sleep PING_SETTLE_SEC (1.0s)
    read signal strength (_sock_lock for the fetch request)
    write CSV row with snapshotted position
    check stop_event → exit if set
```

Display updates are owned by the **main thread** only. The ping thread writes
new signal data to a shared variable; the main thread reads it and redraws the
terminal block each tick. This avoids both threads racing to write to stdout.

**Keyboard listener:**
`pynput` runs its own internal thread automatically. The `on_press` / `on_release`
callbacks update a simple `keys_held` set. The main loop reads `keys_held` each tick
to compute throttle and steering. No lock needed — Python's GIL makes set reads/writes
on the main thread safe for this use case.

---

## config.py

```python
SERVER_HOST = "172.22.188.55"   # TSS address — change if TSS moves
SERVER_PORT = 14141

POLL_HZ      = 20.0             # main loop rate (drive commands + pose fetch)
PING_SETTLE  = 1.0              # seconds between ping send and signal read
LOG_ROOT     = "signal_logs"    # directory for CSV output

MAX_THROTTLE = 100.0            # full forward/reverse throttle value
MAX_STEERING = 1.0              # full left/right steering value

# Only ping has no rover_control helper function — define its command ID here.
# set_throttle(), set_steering(), set_brakes() are used directly from rover_control.
CMD_LTV_PING = 2050

# Pose conversion — matches main.py so logged coordinates are directly comparable.
# rover_pos_* fields from TSS arrive in meter-scale world units; multiply then subtract
# offset to get centimeters in the local rover frame used by all other log files.
POSE_UNITS_TO_CM  =  100.0
POSE_OFFSET_X_CM  = -566700.0
POSE_OFFSET_Y_CM  = -1009190.039
POSE_OFFSET_Z_CM  =  144000.006
```

Only values that a team member might need to change for a different run. No sensor
layout constants, no obstacle tuning, no model flags.

---

## CSV Format

**Filename:** `signal_logs/signal_<YYYYMMDD_HHMMSS>.csv`

**Columns:**

| Column | Type | Description |
|---|---|---|
| `iso_time` | string | UTC timestamp at ping send (T+0) |
| `elapsed_s` | float | Seconds since script started |
| `x_cm` | float | Rover X position at T+0 |
| `y_cm` | float | Rover Y position at T+0 |
| `z_cm` | float | Rover Z position at T+0 |
| `signal_strength` | float | LTV ping signal read at T+1 |

One row per ping. At `PING_SETTLE = 1.0s` this is ~1 row/second.

Position columns use the same unit conversion and offset as `main.py`
(`POSE_UNITS_TO_CM`, `POSE_OFFSET_*`) so coordinates are directly comparable with
existing log files.

---

## Display

ANSI in-place rewrite — no Windows APIs, no library, works in any real terminal.

```
DUST Signal Logger — elapsed: 14.2s
pos   x=  312.4  y= -850.1  z=   12.3  cm
sig   strength= -34.7 dB
keys  W=0 A=0 S=0 D=0   throttle=  0.0  steering= 0.00
```

On first render: print normally.
On subsequent renders: `\033[4A` (move cursor up 4 lines) then overwrite each line.
If stdout is not a TTY (piped/redirected): fall back to plain `print`, no cursor tricks.

---

## Drive Control

`pynput.keyboard.Listener` in non-blocking mode. Callbacks:

```python
def on_press(key):
    keys_held.add(key)

def on_release(key):
    keys_held.discard(key)
    if key == keyboard.KeyCode.from_char('q'):
        stop_event.set()
```

Main loop translates `keys_held` → throttle/steering each tick:

```
W held → throttle = +MAX_THROTTLE
S held → throttle = -MAX_THROTTLE
A held → steering = -MAX_STEERING
D held → steering = +MAX_STEERING
nothing → throttle = 0, brakes = True
```

Brakes applied automatically when throttle is zero — same behaviour as original
`lidar_read.py`.

---

## Connection

Resilient DUST wait — retries on JSON errors and socket timeouts, same logic as
`wait_for_dust_resilient` in `lidar_read.py` but stripped of the dual-socket setup.
Single socket for all commands. Ping uses same socket as drive commands (simpler,
no measurable timing impact at 1 ping/sec).

On connection success: print confirmation and start ping thread.
On timeout (20s): print error and exit cleanly.

---

## Exit Behaviour

On Q keypress or Ctrl+C:

1. Set `stop_event` — ping thread exits after current iteration
2. Send throttle=0, steering=0, brakes=True
3. Join ping thread (wait for it to finish)
4. Close CSV file
5. Close socket
6. Print final position:

```
Session ended.
Final position: x=312.4  y=-850.1  z=12.3  cm
Log saved to: signal_logs/signal_20260415_143201.csv
```

The lead asked for final x/y/z explicitly — this ensures it's always printed and
never lost even if the terminal scrolls.

---

## Error Handling

| Situation | Behaviour |
|---|---|
| DUST not connected after 20s | Print error, exit — don't start logging |
| Socket timeout during drive loop | Retry next tick, print warning, don't crash |
| Socket timeout during ping | Log row with `signal_strength=nan`, continue |
| LTV JSON missing signal field | Log `nan`, continue |
| CSV write failure | Print error, attempt to close cleanly |
| `pynput` not installed | Clear error message: `pip install pynput` |

---

## What Changes from `lidar_read.py`

| `lidar_read.py` | `signal_logger/run.py` |
|---|---|
| `ctypes.windll` keyboard | `pynput` keyboard listener |
| `ctypes.windll` console API | ANSI escape codes |
| Logs full 17-sensor lidar array | No lidar logging |
| Separate ping socket | Single shared socket |
| Position logged at T+1 (ping read) | Position snapshotted at T+0 (ping send) |
| Two-socket setup for main + ping | One socket |
| 400+ lines mixing drive + log + display | ~150 lines, drive + log + display separated into clear sections |

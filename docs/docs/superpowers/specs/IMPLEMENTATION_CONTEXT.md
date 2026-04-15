# Implementation Context: DUST Signal Logger

This document contains everything extracted from `rover_control.py`, `lidar_read.py`,
and `main.py` that is needed to implement the signal logger from scratch.
No other files in `rovercontroltesting/` need to be read.

---

## Network Setup

```
TSS server:  UDP at 172.22.188.55:14141
Socket:      AF_INET, SOCK_DGRAM
Timeout:     1.0 seconds (set with sock.settimeout(1.0))
```

TSS is the C server that sits between this script and the DUST Unreal Engine simulation.
All commands go Python → TSS → DUST. All telemetry comes back the same path.

---

## Packet Format

All packets are big-endian (`>` in struct format strings).

### Sending a command (set throttle, steering, brakes, ping)

```python
import struct, time

def unix_timestamp() -> int:
    return int(time.time())

# Pack: unsigned int timestamp | unsigned int command_id | float value
packet = struct.pack(">IIf", unix_timestamp(), command_id, float(value))

sock.sendto(packet, ("172.22.188.55", 14141))
response, _ = sock.recvfrom(64)   # ACK is small, 64 bytes is enough

# ACK check: first 4 bytes nonzero = success
success = any(response[:4])
```

### Requesting telemetry (GET rover/LTV JSON)

```python
# Pack: unsigned int timestamp | unsigned int command_id  (no value field)
packet = struct.pack(">II", unix_timestamp(), command_id)

sock.sendto(packet, ("172.22.188.55", 14141))
response, _ = sock.recvfrom(8192)  # JSON responses can be large
```

### Parsing the JSON response

TSS prepends an 8-byte header to GET responses. Strip it to find the JSON:

```python
def extract_json(response: bytes) -> dict:
    import json
    stripped = response.lstrip()
    # Sometimes response starts directly with '{' (no header)
    if stripped.startswith(b"{"):
        payload = stripped
    else:
        payload = response[8:]          # skip 8-byte header
    start = payload.find(b"{")
    if start == -1:
        raise RuntimeError(f"No JSON in response: {response[:32]!r}")
    json_bytes = payload[start:].split(b"\x00", 1)[0]  # trim null terminator
    return json.loads(json_bytes.decode("utf-8"))
```

---

## Command IDs

```python
# GET commands (use the no-value packet format)
GET_ROVER_JSON = 0      # returns full ROVER.json — contains pose + lidar + status
GET_LTV_JSON   = 2      # returns LTV.json — contains signal strength

# SET commands (use the float-value packet format)
CMD_BRAKES   = 1107     # value: 1.0 = brakes on, 0.0 = brakes off
CMD_THROTTLE = 1109     # value: -100.0 to 100.0 (negative = reverse)
CMD_STEERING = 1110     # value: -1.0 to 1.0 — BUT see sign note below
CMD_LTV_PING = 2050     # value: 1.0 (triggers one ping to the LTV beacon)
```

### Steering sign convention

TSS expects the opposite sign from the math convention. Always negate before sending:

```python
# steering_input is your value: -1.0 = left, +1.0 = right
packet_value = -1.0 * steering_input   # flip sign for TSS
```

### Throttle clamping

```python
throttle = max(-100.0, min(100.0, throttle))
steering = max(-1.0,   min(1.0,   steering))
```

---

## JSON Telemetry Structure

### ROVER.json (from GET_ROVER_JSON)

```json
{
  "pr_telemetry": {
    "dust_connected": true,
    "rover_pos_x": 5667.0,
    "rover_pos_y": 10091.9,
    "rover_pos_z": -1440.0,
    "heading": 270.0,
    "pitch": 0.0,
    "roll": 0.0,
    "speed": 0.0,
    "throttle": 0.0,
    "steering": 0.0,
    "brakes": true,
    "distance_traveled": 0.0,
    "lidar": [500.0, 300.0, -1.0, 750.0, ...]
  }
}
```

Key fields:
- `dust_connected` — bool. `False` means DUST sim is not running/connected to TSS.
  Always check this before starting the main loop.
- `rover_pos_x/y/z` — floats in **meter-scale world units**. Must be converted (see below).
- `heading` — compass degrees (0 = north/+Y, clockwise positive). Convert if you want
  math-convention degrees, though for this script raw heading is fine to log as-is.
- `lidar` — array of 17 floats in cm. Not needed for signal logger.

### LTV.json (from GET_LTV_JSON)

```json
{
  "signal": {
    "strength": -34.7,
    "...": "other fields not needed"
  }
}
```

Read signal strength:
```python
ltv = extract_json(response)
strength = float(ltv.get("signal", {}).get("strength", float("nan")))
```

---

## Pose Conversion

`rover_pos_x/y/z` arrive in meter-scale world coordinates from Unreal Engine.
Convert to centimeters in a local frame that matches other team log files:

```python
POSE_UNITS_TO_CM = 100.0
POSE_OFFSET_X_CM = -566700.0
POSE_OFFSET_Y_CM = -1009190.039
POSE_OFFSET_Z_CM =  144000.006

def to_local_cm(raw_x, raw_y, raw_z):
    x = raw_x * POSE_UNITS_TO_CM - POSE_OFFSET_X_CM
    y = raw_y * POSE_UNITS_TO_CM - POSE_OFFSET_Y_CM
    z = raw_z * POSE_UNITS_TO_CM - POSE_OFFSET_Z_CM
    return x, y, z
```

These offsets are hardcoded to the specific Unreal map. If the map changes,
all coordinates will shift and the offsets will need to be re-calibrated.

---

## DUST Connection Wait

Before starting any logging or drive commands, poll until `dust_connected` is `True`.
TSS may be running but DUST may not be connected yet (sim still loading, etc.).

```python
import time

def wait_for_dust(sock, timeout_sec=20.0, poll_sec=0.5) -> bool:
    end = time.monotonic() + timeout_sec
    while time.monotonic() < end:
        try:
            packet = struct.pack(">II", unix_timestamp(), GET_ROVER_JSON)
            sock.sendto(packet, ("172.22.188.55", 14141))
            response, _ = sock.recvfrom(8192)
            data = extract_json(response)
            telemetry = data.get("pr_telemetry", {})
            if telemetry.get("dust_connected"):
                return True
        except Exception:
            pass   # JSON error, timeout, etc. — just retry
        time.sleep(poll_sec)
    return False
```

Retry on all exceptions — TSS may return malformed JSON during startup.

---

## Ping Workflow and Timing

```
T+0.0s  Send CMD_LTV_PING with value=1.0
         → record rover position NOW (this is T+0, the accurate position)
T+0.0s  DO NOT read signal yet — LTV hasn't responded
T+1.0s  Send GET_LTV_JSON
         → read signal.strength from response
         → write CSV row using T+0 position + T+1 signal
```

The 1-second settle is mandatory. Reading signal strength before T+1 returns the
previous ping's value (stale). This is the non-obvious part of the protocol.

---

## Threading Pattern

Two locks, one event:

```python
import threading

_pos_lock  = threading.Lock()
_sock_lock = threading.Lock()
_shared_pos = {"x": 0.0, "y": 0.0, "z": 0.0}
stop_event  = threading.Event()
```

**Main thread (20 Hz):**
```python
while not stop_event.is_set():
    # 1. Fetch telemetry (under sock lock)
    with _sock_lock:
        ... fetch rover json ...

    # 2. Update shared position (under pos lock)
    with _pos_lock:
        _shared_pos["x"] = x
        _shared_pos["y"] = y
        _shared_pos["z"] = z

    # 3. Send drive commands based on keys_held (under sock lock)
    with _sock_lock:
        ... set_throttle, set_steering, set_brakes ...

    # 4. Redraw terminal display
    ...
    time.sleep(1.0 / POLL_HZ)
```

**Ping thread (1 Hz):**
```python
def ping_loop():
    while not stop_event.is_set():
        # Snapshot position at T+0
        with _pos_lock:
            pos = dict(_shared_pos)

        # Send ping at T+0
        with _sock_lock:
            ... send CMD_LTV_PING ...

        # Wait for LTV to respond
        time.sleep(PING_SETTLE)

        # Read signal at T+1
        with _sock_lock:
            ... fetch GET_LTV_JSON ...

        # Write CSV row (pos from T+0, signal from T+1)
        writer.writerow(...)
```

**Why sock_lock:** Both threads send/receive on the same UDP socket. Without the lock,
a drive command send and a telemetry receive could interleave, corrupting both.

**Why two locks not one:** `_pos_lock` is held very briefly (dict read/write).
`_sock_lock` is held for a full network round trip (~1-10ms). Using one lock would
stall position updates during every network call.

---

## ANSI Terminal Display (Linux/WSL)

No Windows APIs. Move cursor up and overwrite lines in-place:

```python
import sys

_display_line_count = 0

def redraw(lines: list[str]) -> None:
    global _display_line_count
    if not sys.stdout.isatty():
        # Piped/redirected — just print, no cursor tricks
        for line in lines:
            print(line)
        return
    if _display_line_count > 0:
        # Move cursor up to start of previous block
        sys.stdout.write(f"\033[{_display_line_count}A")
    for line in lines:
        # Clear line, then write new content
        sys.stdout.write(f"\033[2K{line}\n")
    sys.stdout.flush()
    _display_line_count = len(lines)
```

Display 4 lines each tick:
```
DUST Signal Logger — elapsed: 14.2s
pos   x=  312.4  y= -850.1  z=   12.3  cm
sig   strength= -34.7
keys  W A S D   throttle= 100.0  steering=-1.00
```

---

## pynput Keyboard Setup

```python
from pynput import keyboard

keys_held: set = set()

def on_press(key):
    keys_held.add(key)

def on_release(key):
    keys_held.discard(key)
    try:
        if key.char == 'q':
            stop_event.set()
    except AttributeError:
        pass  # special key (shift, ctrl, etc.) — ignore

listener = keyboard.Listener(on_press=on_press, on_release=on_release)
listener.start()  # runs in its own thread automatically
```

Map keys to drive commands each main loop tick:

```python
def compute_drive(keys_held) -> tuple[float, float, bool]:
    w = keyboard.KeyCode.from_char('w') in keys_held
    s = keyboard.KeyCode.from_char('s') in keys_held
    a = keyboard.KeyCode.from_char('a') in keys_held
    d = keyboard.KeyCode.from_char('d') in keys_held

    throttle = 100.0 if (w and not s) else -100.0 if (s and not w) else 0.0
    steering = -1.0  if (a and not d) else  1.0   if (d and not a) else 0.0
    brakes   = (throttle == 0.0)
    return throttle, steering, brakes
```

---

## CSV Output

One row per ping (~1 Hz). Open with `newline=""` on Python CSV writer to avoid
double newlines on Windows.

```python
import csv, time
from pathlib import Path

def make_log_path(root="signal_logs") -> Path:
    Path(root).mkdir(parents=True, exist_ok=True)
    ts = time.strftime("%Y%m%d_%H%M%S")
    return Path(root) / f"signal_{ts}.csv"

HEADER = ["iso_time", "elapsed_s", "x_cm", "y_cm", "z_cm", "signal_strength"]

# Open file:
fh = log_path.open("w", newline="", encoding="utf-8")
writer = csv.writer(fh)
writer.writerow(HEADER)

# Write row (call after each ping cycle):
writer.writerow([
    time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),  # iso_time (UTC)
    f"{elapsed_s:.3f}",
    f"{pos['x']:.2f}",
    f"{pos['y']:.2f}",
    f"{pos['z']:.2f}",
    f"{signal:.3f}" if signal == signal else "nan",       # nan check
])
fh.flush()  # flush every row — prevents data loss on crash
```

---

## Clean Exit

On Q key or Ctrl+C:

```python
try:
    # ... main loop ...
except KeyboardInterrupt:
    stop_event.set()
finally:
    # Stop rover
    with _sock_lock:
        send_command(sock, CMD_THROTTLE, 0.0)
        send_command(sock, CMD_STEERING, 0.0)
        send_command(sock, CMD_BRAKES,   1.0)

    # Wait for ping thread to finish current iteration
    ping_thread.join(timeout=3.0)

    # Close file and socket
    fh.close()
    sock.close()
    listener.stop()

    # Print final position (lead requirement)
    print(f"\nSession ended.")
    print(f"Final position:  x={last_x:.1f}  y={last_y:.1f}  z={last_z:.1f}  cm")
    print(f"Log saved to:    {log_path}")
```

---

## uv Project Setup

```bash
uv init signal_logger
cd signal_logger
uv add pynput
```

`pyproject.toml` needs no special configuration beyond `pynput` as a dependency.
All other imports (`socket`, `struct`, `threading`, `csv`, `time`, `json`, `pathlib`)
are Python stdlib.

Suggested file layout inside the new project:

```
signal_logger/
├── pyproject.toml
├── CONTEXT.md                  ← this file
├── docs/
│   └── dust-signal-logger-design.md   ← the design spec
└── src/
    └── signal_logger/
        ├── __init__.py
        ├── config.py
        └── run.py
```

Run with:
```bash
uv run python src/signal_logger/run.py
```

---

## What NOT to implement

These exist in `rover_control.py` / `lidar_read.py` but are not needed here:

- `RemoteRoverClient` (Socket.IO remote server) — not used
- `socketio` import — not needed
- 17-sensor lidar array logging — not needed
- Pygame map window — not needed
- ML model inference — not needed
- Occupancy planner / path planning — not needed
- `GET_EVA_JSON`, `GET_LTV_ERRORS_JSON` — not needed
- `CMD_CABIN_HEATING`, `CMD_CABIN_COOLING`, `CMD_LIGHTS` — not needed
- `CMD_DEBUG_PING` (unlimited ping) — hardcode standard ping only
- `COORD`, `SMALL_RECT`, `CONSOLE_SCREEN_BUFFER_INFO` ctypes structs — Windows only, replaced by ANSI

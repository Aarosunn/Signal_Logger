# Implementation Context: DUST Signal Logger

**Last updated:** 2026-04-15 (post-implementation session)

---

## Current Status

**Implementation is complete and running.** Files are at:

```
signal_logger/
├── src/
│   ├── config.py           ← constants
│   ├── rover_control.py    ← copied from rovercontroltesting/ (includes socketio dep)
│   └── run.py              ← all logic
├── pyproject.toml
└── docs/
```

Run from PowerShell:
```powershell
cd C:\Users\sunaa\documents\CLAWS\signal_logger
uv run src/run.py
```

**Outstanding issue:** Drive command latency is still being investigated (~11s delay observed). Two-socket architecture has been implemented to address lock contention — needs further testing with stable TSS.

---

## Environment

| Component | Where it runs | Notes |
|---|---|---|
| DUST (Unreal) | Windows | The simulation |
| TSS server | WSL (`./server.exe`) | Linux binary — must run in WSL |
| signal_logger script | Windows PowerShell | Windows Python via `uv` |

### Critical: SERVER_HOST

When running the script from **Windows PowerShell**, use:
```python
SERVER_HOST = "127.0.0.1"
```
NOT `172.22.188.55`. That IP is the Windows host as seen from WSL — it doesn't route correctly when the script itself is running on Windows. WSL2 bridges `localhost` between Windows and WSL, so `127.0.0.1` reaches TSS running in WSL.

---

## Key Decisions Made During Implementation

### Two sockets (not one)

The original design spec called for one socket + `_sock_lock`. This caused severe drive latency (~11s) because the ping thread holds the lock for up to 2s (1s timeout for ping send + 1s timeout for LTV read). The main thread blocks waiting for the lock before it can send drive commands.

**Fix:** Two separate sockets — one per thread. No lock needed.

```python
sock      = rover_control.open_rover_socket()  # main thread only
ping_sock = rover_control.open_rover_socket()  # ping thread only
```

`_pos_lock` still needed to protect `_shared_pos` dict between threads.

### Fire-and-forget drive commands

`rover_control.send_float_command` waits for an ACK (`recvfrom`). For drive commands this adds a full network round trip of latency on every state change. We bypass this:

```python
def fire_drive_command(sock, cmd_id, value):
    packet = struct.pack(">IIf", rover_control.unix_timestamp(), int(cmd_id), float(value))
    sock.sendto(packet, (config.SERVER_HOST, config.SERVER_PORT))
    # No recvfrom — fire and forget
```

Pings still use `send_float_command` (ACK confirms TSS received the ping before we sleep).

### Steering sign — DO NOT NEGATE

`fire_drive_command` bypasses `rover_control.set_steering`'s internal sign flip (`STEERING_COMMAND_SIGN = -1.0`). If you negate steering again at the call site, it double-negates and A/D are reversed.

**Correct:**
```python
fire_drive_command(sock, rover_control.CMD_STEERING, steering)
```

**Wrong (flips A/D):**
```python
fire_drive_command(sock, rover_control.CMD_STEERING, -steering)
```

### Only send drive commands on change

Sending throttle/steering/brakes every tick wastes round trips. Only send when the value changes:

```python
if throttle != last_throttle:
    fire_drive_command(sock, rover_control.CMD_THROTTLE, throttle)
    last_throttle = throttle
```

### Telemetry fetch at 5 Hz not 20 Hz

Position for display and ping logging doesn't need 20 Hz updates. Fetch every 4 ticks:

```python
if tick % 4 == 0:
    telemetry = rover_control.fetch_rover_telemetry(sock)
```

### wait_for_dust doesn't catch TimeoutError

`rover_control.wait_for_dust` only catches `RuntimeError`. Socket timeouts raise `TimeoutError` (an `OSError` subclass), which propagates uncaught and crashes the script immediately. Wrap the call:

```python
try:
    connected = rover_control.wait_for_dust(sock)
except Exception:
    connected = False
```

### socketio dependency

`rover_control.py` imports `socketio` at the top level even though we don't use `RemoteRoverClient`. Must add to dependencies:

```powershell
uv add python-socketio
```

### pynput on Windows Python

pynput works correctly on Windows Python (no X11/display server needed). The WSL venv had Linux pynput backends (xorg, evdev) which don't work without a display. Deleting and recreating the venv from PowerShell gives Windows-native pynput.

### TSS EVA.json errors

If TSS logs `Failed to parse JSON from file data/EVA.json` repeatedly, fix with:
```bash
cd /mnt/c/Users/sunaa/documents/CLAWS/TSS2026
git checkout data
```
Then restart TSS. These errors slow TSS response time.

### set_lights times out

`rover_control.set_lights` times out — the lights command is not supported in this TSS/DUST version. Do not call it.

---

## Network Setup

```
TSS server:  UDP at 127.0.0.1:14141  (when script runs on Windows)
Socket:      AF_INET, SOCK_DGRAM
Timeout:     1.0 seconds (set by rover_control.open_rover_socket)
```

---

## Packet Format

All packets are big-endian (`>` in struct format strings).

### Sending a drive command (fire-and-forget)

```python
packet = struct.pack(">IIf", unix_timestamp(), command_id, float(value))
sock.sendto(packet, ("127.0.0.1", 14141))
# No recvfrom for drive commands
```

### Sending a command with ACK (ping)

```python
packet = struct.pack(">IIf", unix_timestamp(), command_id, float(value))
sock.sendto(packet, ("127.0.0.1", 14141))
response, _ = sock.recvfrom(64)
```

### Requesting telemetry (GET rover/LTV JSON)

```python
packet = struct.pack(">II", unix_timestamp(), command_id)
sock.sendto(packet, ("127.0.0.1", 14141))
response, _ = sock.recvfrom(8192)
```

### Parsing the JSON response

TSS prepends an 8-byte header. `rover_control.extract_json_bytes` handles this.

---

## Command IDs

```python
GET_ROVER_JSON = 0
GET_LTV_JSON   = 2

CMD_BRAKES   = 1107
CMD_THROTTLE = 1109
CMD_STEERING = 1110
CMD_PING     = 2050   # rover_control.CMD_PING
```

---

## JSON Telemetry Structure

### ROVER.json (GET_ROVER_JSON)

```json
{
  "pr_telemetry": {
    "dust_connected": true,
    "rover_pos_x": 5667.0,
    "rover_pos_y": 10091.9,
    "rover_pos_z": -1440.0
  }
}
```

### LTV.json (GET_LTV_JSON)

```json
{
  "signal": {
    "strength": -34.7
  }
}
```

---

## Pose Conversion

```python
POSE_UNITS_TO_CM = 100.0
POSE_OFFSET_X_CM = -566700.0
POSE_OFFSET_Y_CM = -1009190.039
POSE_OFFSET_Z_CM =  144000.006

x = raw_x * POSE_UNITS_TO_CM - POSE_OFFSET_X_CM
y = raw_y * POSE_UNITS_TO_CM - POSE_OFFSET_Y_CM
z = raw_z * POSE_UNITS_TO_CM - POSE_OFFSET_Z_CM
```

---

## Ping Workflow

```
T+0.0s  Snapshot rover position (_pos_lock)
T+0.0s  Send CMD_PING with value=1.0 (wait for ACK)
T+1.0s  Send GET_LTV_JSON
         → read signal.strength
         → write CSV row using T+0 position + T+1 signal
```

Reading signal before T+1 returns the previous ping's stale value.

---

## Threading Model

| Thread | Socket | Shared state accessed |
|---|---|---|
| Main | `sock` | `_shared_pos` (write), `_last_signal` (read) |
| Ping | `ping_sock` | `_shared_pos` (read), `_last_signal` (write) |
| pynput | none | `keys_held` (write) |

One lock: `_pos_lock` protects `_shared_pos` dict reads/writes.
No socket lock needed — each thread owns its socket exclusively.

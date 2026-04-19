import csv
import struct
import sys
import threading
import time
from pathlib import Path

from pynput import keyboard

import config
import rover_control

# --- Shared state ---

# Protects _shared_pos — held briefly for dict read/write only
_pos_lock = threading.Lock()

_shared_pos = {"x": 0.0, "y": 0.0, "z": 0.0}

# Written by ping thread, read by main thread for display
_last_signal = float("nan")

# Set by Q keypress or Ctrl+C — signals all threads to stop
stop_event = threading.Event()

# No _sock_lock needed — each thread has its own socket


# --- Drive helpers ---


def fire_drive_command(sock, cmd_id, value):
    # Send without waiting for ACK — drive commands are fire-and-forget for low latency
    packet = struct.pack(
        ">IIf", rover_control.unix_timestamp(), int(cmd_id), float(value)
    )
    sock.sendto(packet, (config.SERVER_HOST, config.SERVER_PORT))


# --- Pose conversion ---


def to_local_cm(raw_x, raw_y, raw_z):
    x = raw_x * config.POSE_UNITS_TO_CM - config.POSE_OFFSET_X_CM
    y = raw_y * config.POSE_UNITS_TO_CM - config.POSE_OFFSET_Y_CM
    z = raw_z * config.POSE_UNITS_TO_CM - config.POSE_OFFSET_Z_CM
    return x, y, z


# --- Keyboard ---

keys_held: set = set()


def on_press(key):
    keys_held.add(key)


def on_release(key):
    keys_held.discard(key)
    try:
        if key.char == "q":
            stop_event.set()
    except AttributeError:
        pass  # special key (Shift, Ctrl, etc.) — no .char attribute


def compute_drive():
    w = keyboard.KeyCode.from_char("w") in keys_held
    s = keyboard.KeyCode.from_char("s") in keys_held
    a = keyboard.KeyCode.from_char("a") in keys_held
    d = keyboard.KeyCode.from_char("d") in keys_held

    throttle = (
        config.MAX_THROTTLE
        if (w and not s)
        else -config.MAX_THROTTLE
        if (s and not w)
        else 0.0
    )
    steering = (
        -config.MAX_STEERING
        if (a and not d)
        else config.MAX_STEERING
        if (d and not a)
        else 0.0
    )
    brakes = throttle == 0.0
    return throttle, steering, brakes


# --- Display ---

_display_lines = 0


def redraw(elapsed, pos, signal, throttle, steering):
    global _display_lines
    w = keyboard.KeyCode.from_char("w") in keys_held
    a = keyboard.KeyCode.from_char("a") in keys_held
    s = keyboard.KeyCode.from_char("s") in keys_held
    d = keyboard.KeyCode.from_char("d") in keys_held

    lines = [
        f"DUST Signal Logger — elapsed: {elapsed:.1f}s",
        f"pos   x={pos['x']:8.1f}  y={pos['y']:8.1f}  z={pos['z']:8.1f}  cm",
        f"sig   strength= {signal:.1f}",
        f"keys  W={'1' if w else '0'} A={'1' if a else '0'} S={'1' if s else '0'} D={'1' if d else '0'}"
        f"   throttle={throttle:6.1f}  steering={steering:5.2f}",
    ]

    if not sys.stdout.isatty():
        for line in lines:
            print(line)
        return

    if _display_lines > 0:
        sys.stdout.write(f"\033[{_display_lines}A")
    for line in lines:
        sys.stdout.write(f"\033[2K{line}\n")
    sys.stdout.flush()
    _display_lines = len(lines)


# --- CSV ---

HEADER = ["iso_time", "elapsed_s", "x_cm", "y_cm", "z_cm", "signal_strength"]


def make_log_path() -> Path:
    Path(config.LOG_ROOT).mkdir(parents=True, exist_ok=True)
    ts = time.strftime("%Y%m%d_%H%M%S")
    return Path(config.LOG_ROOT) / f"signal_{ts}.csv"


# --- Ping thread ---
# Uses its own socket — no lock contention with main thread


def ping_loop(ping_sock, writer, fh, start_time):
    global _last_signal
    while not stop_event.is_set():
        loop_start = time.monotonic()
        # Snapshot position at T+0 — before sending ping
        with _pos_lock:
            pos = dict(_shared_pos)

        # Send ping at T+0
        try:
            rover_control.send_float_command(ping_sock, rover_control.CMD_PING, 1.0)
        except Exception:
            time.sleep(config.PING_SETTLE)
            continue

        # Wait for LTV beacon to respond — reading earlier returns stale data
        time.sleep(config.PING_SETTLE)

        # Read signal at T+1
        try:
            ltv = rover_control.fetch_ltv_json(ping_sock)
            signal = float(ltv.get("signal", {}).get("strength", float("nan")))
        except Exception:
            signal = float("nan")

        _last_signal = signal

        # Write one CSV row: position from T+0, signal from T+1
        elapsed = time.monotonic() - start_time
        writer.writerow(
            [
                time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                f"{elapsed:.3f}",
                f"{pos['x']:.2f}",
                f"{pos['y']:.2f}",
                f"{pos['z']:.2f}",
                f"{signal:.3f}" if signal == signal else "nan",
            ]
        )
        fh.flush()

        remaining = config.PING_INTERVAL - (time.monotonic() - loop_start)
        if remaining > 0:
            stop_event.wait(timeout=remaining)


# --- Main ---


def main():
    # Main thread socket — drive commands + telemetry
    sock = rover_control.open_rover_socket()

    print("Waiting for DUST connection...")
    try:
        connected = rover_control.wait_for_dust(sock)
    except Exception:
        connected = False
    if not connected:
        print("DUST not connected after 15s. Exiting.")
        rover_control.close_rover_socket(sock)
        return

    print("DUST connected.")

    # Separate socket for ping thread — eliminates lock contention with main thread
    ping_sock = rover_control.open_rover_socket()

    log_path = make_log_path()
    start_time = time.monotonic()

    fh = log_path.open("w", newline="", encoding="utf-8")
    writer = csv.writer(fh)
    writer.writerow(HEADER)

    ping_thread = threading.Thread(
        target=ping_loop,
        args=(ping_sock, writer, fh, start_time),
        daemon=True,
    )
    ping_thread.start()

    listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    listener.start()

    print("Controls: WASD to drive, Q to quit.\n")

    last_throttle: float | None = None
    last_steering: float | None = None
    last_brakes: bool | None = None
    tick = 0

    try:
        while not stop_event.is_set():
            # Fetch telemetry every 4 ticks (5 Hz) — position doesn't need 20 Hz updates
            if tick % 4 == 0:
                try:
                    telemetry = rover_control.fetch_rover_telemetry(sock)
                    raw_x = telemetry.get("rover_pos_x", 0.0)
                    raw_y = telemetry.get("rover_pos_y", 0.0)
                    raw_z = telemetry.get("rover_pos_z", 0.0)
                    x, y, z = to_local_cm(raw_x, raw_y, raw_z)
                    with _pos_lock:
                        _shared_pos["x"] = x
                        _shared_pos["y"] = y
                        _shared_pos["z"] = z
                except Exception:
                    pass  # keep last known position on network hiccup

            # Only send drive commands when they change — fire-and-forget, no ACK wait
            throttle, steering, brakes = compute_drive()
            try:
                if throttle != last_throttle:
                    fire_drive_command(sock, rover_control.CMD_THROTTLE, throttle)
                    last_throttle = throttle
                if steering != last_steering:
                    fire_drive_command(sock, rover_control.CMD_STEERING, steering)
                    last_steering = steering
                if brakes != last_brakes:
                    fire_drive_command(
                        sock, rover_control.CMD_BRAKES, 1.0 if brakes else 0.0
                    )
                    last_brakes = brakes
            except Exception:
                pass

            # Update display
            elapsed = time.monotonic() - start_time
            with _pos_lock:
                pos = dict(_shared_pos)
            redraw(elapsed, pos, _last_signal, throttle, steering)

            tick += 1
            time.sleep(1.0 / config.POLL_HZ)

    except KeyboardInterrupt:
        stop_event.set()

    finally:
        # Stop the rover
        try:
            rover_control.set_throttle(sock, 0.0)
            rover_control.set_steering(sock, 0.0)
            rover_control.set_brakes(sock, True)
        except Exception:
            pass

        ping_thread.join(timeout=3.0)
        listener.stop()
        fh.close()
        rover_control.close_rover_socket(sock)
        rover_control.close_rover_socket(ping_sock)

        with _pos_lock:
            pos = dict(_shared_pos)

        print("\nSession ended.")
        print(
            f"Final position:  x={pos['x']:.1f}  y={pos['y']:.1f}  z={pos['z']:.1f}  cm"
        )
        print(f"Log saved to:    {log_path}")


if __name__ == "__main__":
    main()

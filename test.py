import csv
from pathlib import Path

path = Path("output.csv")
fh = path.open("w", newline="", encoding="utf-8")

writer = csv.writer(fh)
writer.writerow(["col1", "col2", "col3"])
writer.writerow([1.0, 2.0, 3.0])

fh.flush()
fh.close()

# import threading
# import time
# from pynput import keyboard

# keys_held = set()
# data_lock = threading.Lock()


# def on_press(key):
#     with data_lock:
#         keys_held.add(key)


# def on_release(key):
#     with data_lock:
#         if key in keys_held:
#             keys_held.remove(key)

#     if key == keyboard.Key.esc:
#         return False


# listener = keyboard.Listener(on_press=on_press)
# listener.start()

# if __name__ == "__main__":
#     try:
#         print("Starting loop... Press SPACE to test or ESC to quit.")
#         while listener.running:
#             with data_lock:
#                 if keyboard.Key.space in keys_held:
#                     print("Space is being held right now!")

#                     time.sleep(0.1)

#     except KeyboardInterrupt:
#         listener.stop()

#     print("Program exited cleanly.")

# import threading
# import time


# def print_numbers():
#     for i in range(5):
#         time.sleep(1)
#         print(f"Number: {i}")


# thread = threading.Thread(target=print_numbers, daemon=True)

# thread.start()

# thread.join()

# print("Main script has reached the end!")

# import struct

# data = struct.pack(">IIF", 123456, 67, 1.00)
# counting, meme, gpa = struct.unpack(">IIF", data)

# import socket

# sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# sock.settimeout(1.0)

# sock.sendto(bytes_data, ("172.22.188.55", 14141))

# response, address = sock.recvfrom(8192)

# sock.close()

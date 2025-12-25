import tkinter as tk
from tkinter import ttk
import serial
import serial.tools.list_ports
import threading

ser = None

# -------------------- SERIAL HANDLING --------------------
def auto_detect_leonardo():
    ports = serial.tools.list_ports.comports()
    for p in ports:
        if "Arduino Leonardo" in p.description:
            return p.device
    return None

def connect_serial():
    global ser
    port = port_combo.get()

    if port == "":
        log("ERROR: Arduino Leonardo not found!")
        return
    
    try:
        ser = serial.Serial(port, 115200, timeout=0.1)
        log(f"Connected to {port}")
        threading.Thread(target=serial_listener, daemon=True).start()
    except Exception as e:
        log(f"ERROR: {e}")

import time
def serial_listener():
    global ser
    while True:
        if ser and ser.in_waiting:
            try:
                line = ser.readline().decode(errors='ignore').strip()
                if line:
                    log(line)
            except Exception as e:
                log(f"Read Error: {e}")
        time.sleep(0.01)  # 10ms sleep

def send_command(cmd):
    global ser
    if ser:
        ser.write((cmd + "\n").encode())
        log(f">>> {cmd}")
    else:
        log("Not connected!")

def log(text):
    log_box.config(state="normal")
    log_box.insert(tk.END, text + "\n")
    log_box.see(tk.END)
    log_box.config(state="disabled")


# -------------------- GUI --------------------
root = tk.Tk()
root.title("HC-12 PID & Position Tuning Panel")
root.geometry("900x650")

# COM PORT DISPLAY
tk.Label(root, text="Searching for Arduino Leonardo...").pack()

detected_port = auto_detect_leonardo()

if detected_port:
    port_combo = ttk.Combobox(root, values=[detected_port], state="readonly")
    port_combo.set(detected_port)
else:
    port_combo = ttk.Combobox(root, values=[""], state="readonly")
    port_combo.set("")
    log("ERROR: Arduino Leonardo not found!")

port_combo.pack()

tk.Button(root, text="Connect", command=connect_serial).pack(pady=5)
tk.Button(root, text="Get All Values",
          command=lambda: send_command("getall")
         ).pack(pady=5)

# ==============================================================
#                   PID SECTION (TWO COLUMN LAYOUT)
# ==============================================================

frame_pid = tk.LabelFrame(root, text="PID Values")
frame_pid.pack(fill="x", padx=10, pady=10)

pid_grid = tk.Frame(frame_pid)
pid_grid.pack()

pid_labels = ["Kp", "Kd", "Ki"]
pid_entries = {}

for i, lbl in enumerate(pid_labels):
    row = i // 2
    col = (i % 2) * 3    # widen columns for space

    tk.Label(pid_grid, text=lbl).grid(row=row, column=col, padx=5, pady=5)
    entry = tk.Entry(pid_grid)
    entry.grid(row=row, column=col + 1, padx=5, pady=5)
    pid_entries[lbl] = entry

    tk.Button(pid_grid, text=f"Send {lbl}",
              command=lambda e=entry, l=lbl: send_command(l.lower() + ":" + e.get())
              ).grid(row=row, column=col + 2, padx=5, pady=5)


# ==============================================================
#             POSITION SECTION (TWO COLUMN LAYOUT)
# ==============================================================

frame_pos = tk.LabelFrame(root, text="Position Values")
frame_pos.pack(fill="x", padx=10, pady=10)

pos_grid = tk.Frame(frame_pos)
pos_grid.pack()

pos_entries = []

for i in range(5):
    row = i // 2
    col = (i % 2) * 3

    tk.Label(pos_grid, text=f"pos{i}").grid(row=row, column=col, padx=5, pady=5)

    e = tk.Entry(pos_grid)
    e.grid(row=row, column=col + 1, padx=5, pady=5)
    pos_entries.append(e)

    tk.Button(pos_grid, text=f"Send pos{i}",
              command=lambda idx=i, en=e: send_command("p" + str(idx) + ":" + en.get())
              ).grid(row=row, column=col + 2, padx=5, pady=5)

# ==============================================================
#                        LOG WINDOW
# ==============================================================

tk.Label(root, text="Log:").pack()
log_box = tk.Text(root, height=15, state="disabled")
log_box.pack(fill="both", expand=True, padx=10, pady=10)

root.mainloop()

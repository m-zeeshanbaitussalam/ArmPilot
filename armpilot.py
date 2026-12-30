"""
ArmPilot v2.0 — Enhanced keyboard & GUI controller for a 6-DOF Arduino/PCA9685 robotic arm.
Works with arm_firmware/arm_firmware.ino (115200 baud).

Setup (once):   pip install pyserial
Run:            python armpilot.py [PORT]

Controls:
    Left / Right  Base          Up / Down  Shoulder      W / S  Elbow
    A / D         Wrist pitch   Q / E      Wrist roll    Z / X  Gripper
    H             Home          Space      Emergency Stop
    + / -         Faster/slower Esc        Quit
"""
import json
import sys
import time
import tkinter as tk
from tkinter import filedialog, messagebox

import serial
import serial.tools.list_ports

PORT = ""             # Leave empty to auto-detect, or set e.g. "COM15"
BAUD = 115200
TICK_MS = 40
step_deg = 1

NAMES = ["Base", "Shoulder", "Elbow", "Wrist pitch", "Wrist roll", "Gripper"]
ANGLE_MIN = [0, 15, 0, 0, 0, 10]
ANGLE_MAX = [180, 165, 180, 180, 180, 90]
HOME = [90, 90, 90, 90, 90, 50]

KEYMAP = {
    "Left": (0, +1), "Right": (0, -1),
    "Up": (1, +1), "Down": (1, -1),
    "w": (2, +1), "s": (2, -1),
    "a": (3, +1), "d": (3, -1),
    "q": (4, +1), "e": (4, -1),
    "z": (5, +1), "x": (5, -1),
}


def find_port():
    if len(sys.argv) > 1:
        return sys.argv[1]
    if PORT:
        return PORT
    ports = [p for p in serial.tools.list_ports.comports()
             if "bluetooth" not in (p.description or "").lower()]
    for p in ports:
        desc = f"{p.description} {p.manufacturer or ''}".lower()
        if any(k in desc for k in ("arduino", "ch340", "usb serial", "usb-serial", "wch")):
            return p.device
    if len(ports) == 1:
        return ports[0].device
    raise RuntimeError(
        "Arduino not found (Bluetooth ports are ignored). "
        "Check the USB cable, or pass the port: python armpilot.py COM15"
    )


class ArmPilotApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("ArmPilot v2.0 — 6-DOF Robotic Arm Controller")
        self.root.resizable(False, False)

        self.ser = None
        self.port_name = ""
        self.angles = HOME[:]
        self.held = set()
        self.ready = False
        self.closing = False
        self.rx = b""
        self.last_rx_at = time.time()
        self.waypoints = []
        self.playing = False
        self.play_index = 0
        self.play_next_at = 0.0
        self.loop_playback = tk.BooleanVar(value=False)

        self._build_ui()
        self._connect()
        self.root.after(TICK_MS, self.tick)

    def _build_ui(self):
        self.status = tk.Label(
            self.root, font=("Arial", 11, "bold"), fg="white",
            bg="#b36b00", width=56, pady=6, wraplength=490
        )
        self.status.pack(fill="x")

        grid = tk.Frame(self.root, padx=12, pady=8)
        grid.pack()

        self.angle_lbls = []
        self.sliders = []
        symbol = {"Left": "←", "Right": "→", "Up": "↑", "Down": "↓"}

        for i, name in enumerate(NAMES):
            tk.Label(grid, text=f"{i}  {name}", font=("Arial", 10), width=13, anchor="w").grid(row=i, column=0)
            lbl = tk.Label(grid, font=("Consolas", 11), width=5)
            lbl.grid(row=i, column=1)
            self.angle_lbls.append(lbl)

            sl = tk.Scale(
                grid, from_=ANGLE_MIN[i], to=ANGLE_MAX[i], orient="horizontal",
                length=140, showvalue=False, takefocus=0,
                command=lambda val, ch=i: self._on_slider(ch, int(val))
            )
            sl.set(HOME[i])
            sl.grid(row=i, column=2, padx=4)
            self.sliders.append(sl)

            for col, k in enumerate([k for k, v in KEYMAP.items() if v[0] == i]):
                b = tk.Button(grid, text=symbol.get(k, k.upper()), width=4, takefocus=0)
                b.grid(row=i, column=3 + col, padx=2, pady=2)
                b.bind("<ButtonPress-1>", lambda e, k=k: self._press_btn(k))
                b.bind("<ButtonRelease-1>", lambda e, k=k: self.held.discard(k))

        ctrl = tk.Frame(self.root, padx=12, pady=4)
        ctrl.pack(fill="x")
        tk.Button(ctrl, text="Home (H)", command=self.go_home, takefocus=0).pack(side="left", padx=2)
        tk.Button(ctrl, text="STOP (Space)", bg="#a31515", fg="white", command=self.emergency_stop, takefocus=0).pack(side="left", padx=2)
        tk.Button(ctrl, text="Sync (?)", command=lambda: self.send("?") if self.ready else None, takefocus=0).pack(side="left", padx=2)
        tk.Button(ctrl, text="Reconnect", command=self._connect, takefocus=0).pack(side="right", padx=2)

        seq = tk.LabelFrame(self.root, text="Motion Recorder & Replay", padx=8, pady=6)
        seq.pack(fill="x", padx=12, pady=4)
        tk.Button(seq, text="+ Save Pose", command=self.record_pose, takefocus=0).pack(side="left", padx=2)
        tk.Button(seq, text="Play", command=self.toggle_play, takefocus=0).pack(side="left", padx=2)
        tk.Checkbutton(seq, text="Loop", variable=self.loop_playback, takefocus=0).pack(side="left", padx=2)
        tk.Button(seq, text="Clear", command=self.clear_poses, takefocus=0).pack(side="left", padx=2)
        tk.Button(seq, text="Save JSON", command=self.save_json, takefocus=0).pack(side="right", padx=2)
        tk.Button(seq, text="Load JSON", command=self.load_json, takefocus=0).pack(side="right", padx=2)
        self.seq_lbl = tk.Label(seq, text="0 poses", font=("Arial", 9))
        self.seq_lbl.pack(side="left", padx=6)

        self.speed_lbl = tk.Label(self.root, font=("Arial", 9))
        self.speed_lbl.pack()

        tk.Label(self.root, text="Messages from the Arduino:", font=("Arial", 9)).pack(anchor="w", padx=12)
        self.log = tk.Text(self.root, height=7, width=64, font=("Consolas", 9), state="disabled", takefocus=0)
        self.log.pack(padx=12, pady=(0, 10))

        self.root.bind("<KeyPress>", self.on_press)
        self.root.bind("<KeyRelease>", lambda e: self.held.discard(self._key_name(e)))
        self.root.bind("<FocusOut>", lambda e: self.held.clear() if e.widget is self.root else None)
        self.root.bind("<Button-1>", lambda e: self.root.focus_set())
        self.root.protocol("WM_DELETE_WINDOW", self.quit_app)
        self.refresh()

    def _connect(self):
        self._close_serial()
        self.ready = False
        self.held.clear()
        self.playing = False
        self.rx = b""
        try:
            self.port_name = find_port()
            self.ser = serial.Serial(self.port_name, BAUD, timeout=0, write_timeout=0.5)
            self.last_rx_at = time.time()
            self.set_status(f"Connected to {self.port_name}, waiting for Arduino...", "#b36b00")
            self.add_log(f"[info] Opened {self.port_name} at {BAUD} baud")
        except (RuntimeError, serial.SerialException, OSError) as err:
            self.ser = None
            self.set_status("Not connected. Plug in Arduino and click Reconnect.", "#a31515")
            self.add_log(f"[error] {err}")

    def _close_serial(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def _press_btn(self, key):
        if self.ready:
            self.held.add(key)

    def _on_slider(self, ch, val):
        if not self.ready:
            return
        if val != self.angles[ch]:
            self.angles[ch] = max(ANGLE_MIN[ch], min(ANGLE_MAX[ch], val))
            self.send(f"S{ch}:{self.angles[ch]}")
            self.angle_lbls[ch].config(text=f"{self.angles[ch]}°")

    def set_status(self, text, colour):
        self.status.config(text=text, bg=colour)

    def add_log(self, line):
        self.log.config(state="normal")
        self.log.insert("end", line + "\n")
        if int(self.log.index("end-1c").split(".")[0]) > 200:
            self.log.delete("1.0", "50.0")
        self.log.see("end")
        self.log.config(state="disabled")

    def refresh(self):
        for i, lbl in enumerate(self.angle_lbls):
            lbl.config(text=f"{self.angles[i]}°")
            self.sliders[i].set(self.angles[i])
        self.speed_lbl.config(
            text=f"Speed: {step_deg}  (+ / - change)   |   H = home   |   Space = STOP   |   Esc = quit"
        )
        self.seq_lbl.config(text=f"{len(self.waypoints)} poses")

    def send(self, cmd):
        if not self.ser:
            return
        try:
            self.ser.write((cmd + "\n").encode())
        except (serial.SerialException, OSError) as err:
            self.lost(err)

    def lost(self, err):
        self.ready = False
        self.playing = False
        self.held.clear()
        self._close_serial()
        self.set_status("Lost the Arduino. Check USB cable and click Reconnect.", "#a31515")
        self.add_log(f"[error] {err}")

    def handle_line(self, line):
        self.last_rx_at = time.time()
        self.add_log(line)
        if "BOOT: Arduino started" in line:
            if self.ready:
                self.add_log("[!] The Arduino RESTARTED by itself: power or ground problem")
            self.ready = False
            self.playing = False
            self.held.clear()
            self.set_status("Arduino starting ...", "#b36b00")
        elif "NOT found" in line:
            self.ready = False
            self.set_status(
                "PCA9685 NOT FOUND: check SDA-A4, SCL-A5, VCC-5V, GND-GND, then reset Arduino",
                "#a31515"
            )
        elif line.startswith("READY"):
            self.ready = True
            self.angles = HOME[:]
            self.send(f"V{min(10, max(1, step_deg * 2))}")
            self.refresh()
            self.set_status("READY: hold keys, drag sliders, or replay poses", "#1a7f37")
        elif line.startswith("ANGLES "):
            parts = line.split()[1:]
            if len(parts) == len(NAMES):
                try:
                    self.angles = [
                        max(ANGLE_MIN[i], min(ANGLE_MAX[i], int(float(parts[i]))))
                        for i in range(len(NAMES))
                    ]
                    self.refresh()
                except ValueError:
                    pass

    def go_home(self):
        if self.ready:
            self.playing = False
            self.angles = HOME[:]
            self.send("H")
            self.refresh()

    def emergency_stop(self):
        self.held.clear()
        self.playing = False
        if self.ready:
            self.send("STOP")
            self.send("?")
        self.set_status("EMERGENCY STOP sent", "#a31515")

    def record_pose(self):
        self.waypoints.append(self.angles[:])
        self.add_log(f"[rec] Pose #{len(self.waypoints)}: {self.angles}")
        self.refresh()

    def clear_poses(self):
        self.playing = False
        self.waypoints.clear()
        self.refresh()

    def toggle_play(self):
        if not self.ready or not self.waypoints:
            return
        self.playing = not self.playing
        self.play_index = 0
        self.play_next_at = time.time()
        self.add_log("[play] Started" if self.playing else "[play] Stopped")

    def save_json(self):
        if not self.waypoints:
            messagebox.showinfo("ArmPilot", "No poses recorded yet.")
            return
        path = filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("JSON", "*.json")])
        if path:
            with open(path, "w", encoding="utf-8") as f:
                json.dump(self.waypoints, f, indent=2)
            self.add_log(f"[rec] Saved {len(self.waypoints)} poses to {path}")

    def load_json(self):
        path = filedialog.askopenfilename(filetypes=[("JSON", "*.json")])
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
            if not isinstance(data, list) or not all(isinstance(p, list) and len(p) == 6 for p in data):
                raise ValueError("Expected list of 6-element angle arrays")
            self.waypoints = [
                [max(ANGLE_MIN[i], min(ANGLE_MAX[i], int(p[i]))) for i in range(6)]
                for p in data
            ]
            self.refresh()
            self.add_log(f"[rec] Loaded {len(self.waypoints)} poses from {path}")
        except Exception as err:
            messagebox.showerror("ArmPilot", f"Could not load JSON: {err}")

    def _key_name(self, event):
        k = event.keysym
        return k if len(k) > 1 else k.lower()

    def on_press(self, event):
        global step_deg
        k = self._key_name(event)
        if k in KEYMAP:
            self.held.add(k)
        elif k == "h":
            self.go_home()
        elif k == "space":
            self.emergency_stop()
        elif k in ("plus", "equal", "KP_Add"):
            step_deg = min(6, step_deg + 1)
            if self.ready:
                self.send(f"V{min(10, step_deg * 2)}")
            self.refresh()
        elif k in ("minus", "KP_Subtract"):
            step_deg = max(1, step_deg - 1)
            if self.ready:
                self.send(f"V{min(10, step_deg * 2)}")
            self.refresh()
        elif k == "Escape":
            self.quit_app()

    def tick(self):
        if self.closing:
            return
        if self.ser is not None:
            try:
                self.rx += self.ser.read(self.ser.in_waiting or 0)
            except (serial.SerialException, OSError) as err:
                self.lost(err)
            while b"\n" in self.rx:
                raw, self.rx = self.rx.split(b"\n", 1)
                line = raw.decode(errors="replace").strip()
                if line:
                    self.handle_line(line)

            if not self.ready and time.time() - self.last_rx_at > 8:
                self.set_status(
                    "No reply from Arduino: upload arm_firmware.ino and check the port",
                    "#a31515"
                )

        if self.ready:
            if self.playing and time.time() >= self.play_next_at:
                pose = self.waypoints[self.play_index]
                self.angles = pose[:]
                self.send("A " + " ".join(str(a) for a in pose))
                self.refresh()
                self.play_index += 1
                self.play_next_at = time.time() + 1.2
                if self.play_index >= len(self.waypoints):
                    if self.loop_playback.get():
                        self.play_index = 0
                    else:
                        self.playing = False
                        self.add_log("[play] Finished")

            changed = set()
            for k in list(self.held):
                ch, direction = KEYMAP[k]
                new = max(ANGLE_MIN[ch], min(ANGLE_MAX[ch], self.angles[ch] + direction * step_deg))
                if new != self.angles[ch]:
                    self.angles[ch] = new
                    changed.add(ch)
            for ch in changed:
                self.send(f"S{ch}:{self.angles[ch]}")
            if changed:
                self.refresh()

        self.root.after(TICK_MS, self.tick)

    def quit_app(self):
        self.closing = True
        self._close_serial()
        self.root.destroy()


def main():
    root = tk.Tk()
    ArmPilotApp(root)
    root.focus_force()
    root.mainloop()


if __name__ == "__main__":
    main()

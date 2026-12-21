import threading
from constants import packet as Packet
import time
import tkinter as tk
from tkinter import ttk
import queue
import numpy as np
from reader import Reader
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import socket

from scipy.spatial.transform import Rotation as R

HOST = "127.0.0.1"
PORT = 50000

# Right-handed common frame: +X forward, +Y left, +Z up.
# Every segment points along its local -Z axis in the calibrated down pose.
BONE_LOCAL_AXIS = np.array([0.0, 0.0, -1.0])


class ArmApp:
    def __init__(self, root):
        self.root = root
        self.root.title("ArmDriver Toolkit")
        self.root.geometry("950x680")
        self.root.configure(bg="#111318")

        self.quats = [[], [], []]
        # Immutable snapshot of (global correction, mounting correction) pairs.
        self.calibration = ()
        self.banner_dirty = threading.Event()
        self.relay_stop = None
        self.connected = False

        # button debouncing
        self.last_btn_seen_at = 0.0
        self.last_btn_trigger_at = 0.0
        self.btn_is_down = False
        self.pending_trigger = False

        self.cal_step = 0  # 0=ready, 1=need_down, 2=need_t, 3=need_fwd, 4=calibrated
        self.cal_complete = False

        # Setting up relay socket server

        self.driver_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.driver_sock.connect((HOST, PORT))

        self.gui_q = queue.SimpleQueue()

        self.lengths = [0.30, 0.25, 0.15]
        self._build_ui()

    def _build_ui(self):
        top = tk.Frame(self.root, bg="#181b22", padx=10, pady=8)
        top.pack(fill="x")

        tk.Label(top, text="Port:", bg="#181b22", fg="#e2e8f0").pack(side="left")
        self.port_var = tk.StringVar(value="/dev/ttyACM0")
        self.port_box = ttk.Entry(top, textvariable=self.port_var, width=16)
        self.port_box.pack(side="left", padx=6)

        self.conn_btn = tk.Button(
            top,
            text="Connect",
            command=self._connect,
            bg="#16a34a",
            fg="white",
            relief="flat",
            width=10,
        )
        self.conn_btn.pack(side="left", padx=6)

        self.status_lbl = tk.Label(top, text="Disconnected", bg="#181b22", fg="#94a3b8")
        self.status_lbl.pack(side="left", padx=8)

        self.bend_lbl = tk.Label(
            top,
            text="Arm: --",
            bg="#181b22",
            fg="#38bdf8",
            font=("Segoe UI", 11, "bold"),
        )
        self.bend_lbl.pack(side="right", padx=10)

        # ==================================================
        # Calibration prompt banner

        self.cal_banner = tk.Label(
            self.root,
            text="",
            bg="#1e293b",
            fg="#fbbf24",
            font=("Segoe UI", 11, "bold"),
            pady=8,
        )
        self.cal_banner.pack(fill="x")

        # ==================================================
        # Setting up matplotlib canvas

        self.fig = plt.figure(figsize=(8, 8))
        self.ax = self.fig.add_subplot(111, projection="3d")
        self.ax.set(xlim=(-1, 1), ylim=(-1, 1), zlim=(-1, 1))
        self.ax.set_box_aspect((1, 1, 1))
        self.lines = []

        for color, label in zip(
            ["red", "green", "blue"], ["Upper arm", "Lower arm", "Hand"]
        ):
            (line,) = self.ax.plot(
                [], [], [], linewidth=3, marker="o", color=color, label=label
            )
            self.lines.append(line)

        self.canvas = FigureCanvasTkAgg(self.fig, master=self.root)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.canvas.draw()

        self.anim = FuncAnimation(
            fig=self.fig,
            func=self._update,
            interval=15,
            cache_frame_data=False,
            blit=False,
        )
        # ==================================================

        self.info_lbl = tk.Label(
            self.root,
            text="",
            bg="#181b22",
            fg="#cbd5e1",
            font=("Consolas", 9),
            anchor="w",
            padx=10,
            pady=6,
        )
        self.info_lbl.pack(fill="x")
        # ==================================================
        self._update_cal_banner()

    def _tick(self, reader, stop):
        while not stop.is_set():
            try:
                newest = reader.q.get(timeout=0.1)
            except queue.Empty:
                continue

            # Process button edges even when several samples are queued.
            # Relay only the newest valid sample in a batch.
            last = None
            while not stop.is_set():
                if newest is not None:
                    last = newest
                    now = time.monotonic()
                    pressed = bool(newest.packet.button_pressed)
                    if pressed and not self.btn_is_down:
                        self.btn_is_down = True
                        if now - self.last_btn_trigger_at > 0.45:
                            self.last_btn_trigger_at = now
                            self._calibrate_stage(newest)
                    elif not pressed:
                        self.btn_is_down = False

                try:
                    newest = reader.q.get_nowait()
                except queue.Empty:
                    break

            if not stop.is_set() and last is not None and self.cal_complete:
                self._relay(last)

    @staticmethod
    def _raw_rotation(sensor):
        """Return the reported sensor-to-fusion-global rotation."""
        quat = np.array([sensor.q1, sensor.q2, sensor.q3, sensor.q0])
        if not np.all(np.isfinite(quat)) or np.linalg.norm(quat) < 1e-8:
            raise ValueError("Invalid sensor quaternion")
        return R.from_quat(quat)

    @staticmethod
    def _compute_calibration(samples):
        """Port the old relative-rotation algorithm to SciPy.

        The output is (fusion-global -> common-global, bone -> sensor).
        Assumes sensor-to-fusion-global quaternions and little axial twist
        during the down -> right and down -> forward movements.
        """
        down, right, forward = R.from_quat(samples)

        # For the chosen common frame:
        # down (-Z) -> right (-Y) rotates about -X;
        # down (-Z) -> forward (+X) rotates about -Y.
        x_raw = -(right * down.inv()).as_rotvec()
        y_raw = -(forward * down.inv()).as_rotvec()

        def unit(v):
            norm = np.linalg.norm(v)
            if not np.isfinite(norm) or norm < 1e-8:
                raise ValueError("Degenerate calibration rotation")
            return v / norm

        if min(np.linalg.norm(x_raw), np.linalg.norm(y_raw)) < np.deg2rad(15):
            raise ValueError("Calibration poses are too similar")

        x_axis = unit(x_raw)
        y_candidate = unit(y_raw)
        if abs(np.dot(x_axis, y_candidate)) > 0.9:
            raise ValueError("Calibration axes are nearly parallel")

        y_axis = unit(y_candidate - np.dot(y_candidate, x_axis) * x_axis)
        z_axis = unit(np.cross(x_axis, y_axis))

        # Columns: common-frame axes expressed in this IMU's fusion frame.
        fusion_from_common = R.from_matrix(np.column_stack([x_axis, y_axis, z_axis]))
        global_offset = fusion_from_common.inv()
        mount = down.inv() * fusion_from_common
        return global_offset, mount

    def _forward_kinematics(self, packet):
        positions = [np.zeros(3)]
        rotations = []
        calibration = self.calibration  # snapshot for this packet
        if len(calibration) != 3:
            return positions, rotations

        for i in range(min(packet.packet.sensor_count, 3)):
            try:
                raw = self._raw_rotation(packet.packet.sensors[i])
            except ValueError:
                break

            global_offset, mount = calibration[i]
            rotation = global_offset * raw * mount
            displacement = rotation.apply(BONE_LOCAL_AXIS) * self.lengths[i]

            positions.append(positions[-1] + displacement)
            rotations.append(rotation)

        return positions, rotations

    def _relay(self, packet):
        if not self.cal_complete or packet.packet.sensor_count < 3:
            return

        positions, rotations = self._forward_kinematics(packet)
        if len(rotations) != 3:
            return

        x, y, z = positions[2]
        qx, qy, qz, qw = rotations[2].as_quat()

        relay_packet = Packet(
            side=packet.side,
            sequence_number=packet.packet.sequence_number,
            x=x,
            y=y,
            z=z,
            qw=qw,
            qx=qx,
            qy=qy,
            qz=qz,
        )

        try:
            self.driver_sock.send(bytes(relay_packet))
        except ConnectionRefusedError:
            print("Driver socket not connected")

    def _calibrate_stage(self, packet):
        """Start/restart, then collect down, right T-pose and forward."""
        if self.cal_step in (0, 4):
            self.cal_complete = False
            self.calibration = ()
            self.quats = [[], [], []]
            self.cal_step = 1
            self.banner_dirty.set()
            return

        if packet.packet.sensor_count < 3:
            print("Calibration requires all three sensors")
            return

        try:
            raw_rotations = [
                self._raw_rotation(packet.packet.sensors[i]) for i in range(3)
            ]
        except ValueError:
            print("Calibration requires three valid quaternions")
            return

        for i, raw in enumerate(raw_rotations):
            self.quats[i].append(raw.as_quat())

        if self.cal_step == 3:
            try:
                calibration = tuple(self._compute_calibration(q) for q in self.quats)
            except ValueError as exc:
                print(f"Calibration failed: {exc}. Repeat all three poses.")
                self.quats = [[], [], []]
                self.cal_step = 1
                self.banner_dirty.set()
                return

            # Diagnostic: compare reconstructed pose directions to targets.
            targets = np.array([[0, 0, -1], [0, -1, 0], [1, 0, 0]])
            for i, (offset, mount) in enumerate(calibration):
                directions = (offset * R.from_quat(self.quats[i]) * mount).apply(
                    BONE_LOCAL_AXIS
                )
                errors = np.degrees(
                    np.arccos(np.clip(np.sum(directions * targets, axis=1), -1, 1))
                )
                print(f"Sensor {i}: pose errors (down, right, forward) = {errors}")

            self.calibration = calibration
            self.cal_complete = True

        self.cal_step += 1
        self.banner_dirty.set()

    def _packet_callback(self, packet):
        self.gui_q.put(packet)

    def _connect(self):
        if not self.connected:
            self.reader = Reader(self._packet_callback, serial_path=self.port_var.get())
            self.reader.activate()

            self.relay_stop = threading.Event()
            self.relay_thread = threading.Thread(
                target=self._tick, args=(self.reader, self.relay_stop), daemon=True
            )
            self.relay_thread.start()

            self.conn_btn.configure(text="Disconnect", bg="#dc2626")
            self.status_lbl.configure(text="Connected", fg="#fbbf24")
            self.connected = True

        else:
            self.relay_stop.set()
            self.reader.stop()
            self.relay_thread.join()
            self.cal_complete = False
            self.calibration = ()
            self.quats = [[], [], []]
            self.cal_step = 0
            self.btn_is_down = False
            self.last_btn_trigger_at = 0.0
            self.banner_dirty.set()

            self.conn_btn.configure(text="Connect", bg="#16a34a")
            self.status_lbl.configure(text="Disconnected", fg="#94a3b8")
            self.connected = False

    def _update(self, _):
        if self.banner_dirty.is_set():
            self.banner_dirty.clear()
            self._update_cal_banner()

        newest = None
        while True:
            try:
                newest = self.gui_q.get_nowait()
            except queue.Empty:
                break

        if not self.cal_complete:
            for line in self.lines:
                line.set_data_3d([], [], [])
            return self.lines

        if newest is None:
            return self.lines

        # Use the exact same corrected FK for visualization and UDP relay.
        positions, rotations = self._forward_kinematics(newest)
        for i, line in enumerate(self.lines):
            if i >= len(rotations):
                line.set_data_3d([], [], [])
                continue

            start = positions[i]
            end = positions[i + 1]
            line.set_data_3d([start[0], end[0]], [start[1], end[1]], [start[2], end[2]])

        return self.lines

    def _update_cal_banner(self):
        msgs = {
            0: (
                "Press the button to start three-pose calibration with the IMUs mounted.",
                "#1e293b",
                "#94a3b8",
            ),
            1: (
                "STEP 1/3: Hold arm STRAIGHT DOWNWARDS, then press the button.",
                "#1e3a8a",
                "#93c5fd",
            ),
            2: (
                "STEP 2/3: Hold arm in T-POSE (straight right), then press the button.",
                "#064e3b",
                "#6ee7b7",
            ),
            3: (
                "STEP 3/3: Hold arm STRAIGHT FORWARDS, then press the button.",
                "#78350f",
                "#fde68a",
            ),
            4: (
                "CALIBRATED. Press the button to recalibrate.",
                "#14532d",
                "#86efac",
            ),
        }
        text, bg, fg = msgs[self.cal_step]
        self.cal_banner.configure(text=text, bg=bg, fg=fg)


if __name__ == "__main__":
    root = tk.Tk()
    ArmApp(root)
    root.mainloop()

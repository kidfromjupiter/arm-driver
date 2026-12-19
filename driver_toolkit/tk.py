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


class ArmApp:
    def __init__(self, root):
        self.root = root
        self.root.title("ArmDriver Toolkit")
        self.root.geometry("950x680")
        self.root.configure(bg="#111318")

        self.quats = [[], [], []]
        self.connected = False

        # button debouncing
        self.last_btn_seen_at = 0.0
        self.last_btn_trigger_at = 0.0
        self.btn_is_down = False
        self.pending_trigger = False

        self.cal_step = (
            0  # 0=ready/uncal, 1=need_down, 2=need_t, 3=need_fwd, 4=calibrated
        )
        self.cal_complete = False

        # Setting up relay socket server

        self.driver_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.driver_sock.connect((HOST, PORT))

        self.gui_q = queue.SimpleQueue()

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
            blit=True,
        )
        self.ds_list = []
        # self.ds_list = [
        #    np.array([0.94767745, 0.30317943, 0.09994837]),
        #    np.array([0.24479348, 0.59314084, -0.76698116]),
        #    np.array([0.30051187, -0.76940703, -0.56365364]),
        # ]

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
        self.lengths = [0.30, 0.25, 0.15]

        # ==================================================
        self._update_cal_banner()

    def _tick(self):
        while True:
            # get directly from the reader's builtin queue
            newest = self.reader.q.get()
            while True:
                try:
                    newest = self.reader.q.get_nowait()
                except queue.Empty:
                    break

            if newest is None:
                continue

            if not self.cal_complete:
                now = time.monotonic()
                if newest.packet.button_pressed == 1:
                    self.last_btn_seen_at = now

                    # Rising-edge + 450 ms debounce so holding the button triggers once
                    if not self.btn_is_down and (now - self.last_btn_trigger_at) > 0.45:
                        self.btn_is_down = True
                        self.last_btn_trigger_at = now
                        self._calibrate_stage(newest)

                else:
                    self.btn_is_down = False
            else:
                # relay info to sock
                self._relay(newest)

    def _forward_kinematics(self, packet):
        positions = [np.zeros(3)]
        rotations = []

        for i in range(min(packet.packet.sensor_count, 3)):
            s = packet.packet.sensors[i]

            quat = np.array([s.q1, s.q2, s.q3, s.q0])

            rotation = R.from_quat(quat)

            displacement = rotation.apply(self.ds_list[i]) * self.lengths[i]

            positions.append(positions[-1] + displacement)
            rotations.append(rotation)

        return positions, rotations

    def _relay(self, packet):
        if not self.cal_complete or packet.packet.sensor_count < 3:
            return

        positions, rotations = self._forward_kinematics(packet)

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
        """Runs the required calibration stage specified in cal_step"""

        if self.cal_step in [1, 2, 3]:
            for i, s in enumerate(packet.packet.sensors):
                self.quats[i].append(np.array([s.q1, s.q2, s.q3, s.q0]))

        if self.cal_step == 3:
            r_gb = np.array(
                [
                    [0, 0, -1],  # Downward
                    [0, 1, 0],  # Sideways
                    [1, 0, 0],  # Forward
                ]
            )

            for q in self.quats:
                r_gs = R.from_quat(q)
                sensor_axes = r_gs.inv().apply(r_gb)

                ds = np.mean(sensor_axes, axis=0)
                ds /= np.linalg.norm(ds)
                self.ds_list.append(ds)
            self.cal_complete = True

        self.cal_step += 1
        self._update_cal_banner()

    def _packet_callback(self, packet):
        self.gui_q.put(packet)

    def _connect(self):
        if not self.connected:
            self.reader = Reader(self._packet_callback, serial_path=self.port_var.get())
            self.reader.activate()

            self.relay_thread = threading.Thread(target=self._tick)
            self.relay_thread.start()

            self.conn_btn.configure(text="Disconnect", bg="#dc2626")
            self.status_lbl.configure(text="Connected", fg="#fbbf24")
            self.connected = True

        else:
            self.reader.stop()

            self.conn_btn.configure(text="Connect", bg="#16a34a")
            self.status_lbl.configure(text="Disconnected", fg="#94a3b8")
            self.connected = False

    def _update(self, _):
        newest = None
        while True:
            try:
                newest = self.gui_q.get_nowait()
            except queue.Empty:
                break

        if newest is None or len(self.ds_list) == 0:
            return self.lines

        start = np.zeros(3)
        for i, line in enumerate(self.lines):
            if i >= newest.packet.sensor_count:
                for remaining in self.lines[i:]:
                    remaining.set_data_3d([], [], [])
                break

            sensor = newest.packet.sensors[i]

            quat = np.array([sensor.q1, sensor.q2, sensor.q3, sensor.q0])

            if not np.all(np.isfinite(quat)) or np.linalg.norm(quat) < 1e-8:
                for remaining in self.lines[i:]:
                    remaining.set_data_3d([], [], [])
                break

            rotation = R.from_quat(quat)

            displacement = rotation.apply(self.ds_list[i]) * self.lengths[i]

            end = start + displacement

            line.set_data_3d([start[0], end[0]], [start[1], end[1]], [start[2], end[2]])

            start = end
        return self.lines

    def _update_cal_banner(self):
        msgs = {
            0: (
                "Press the push button to start 3-pose calibration (currently using raw axes).",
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
                "CALIBRATED (Body Axes active). Press the button anytime to recalibrate.",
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

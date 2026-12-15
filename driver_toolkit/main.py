import socket
import serial
import sys
import struct
import numpy as np
import queue
import time
from reader import Reader

from constants import usb_wire_format, SERIAL_PATH, SOCK_PATH

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from scipy.spatial.transform import Rotation as R

ds_list = []
reader = None

files = ["straight_forward.txt", "straight_sideways.txt", "straight_down.txt"]


if __name__ == "__main__":

    def rotate_vector(vector, rotation_matrix):
        return np.dot(rotation_matrix, vector)

    fig = plt.figure(figsize=(8, 8))
    ax = fig.add_subplot(111, projection="3d")

    ax.set(xlim=(-1, 1), ylim=(-1, 1), zlim=(-1, 1))
    ax.set_box_aspect((1, 1, 1))

    lines = []

    for color, label in zip(
        ["red", "green", "blue"], ["Upper arm", "Lower arm", "Hand"]
    ):
        (line,) = ax.plot([], [], [], linewidth=3, marker="o", color=color, label=label)
        lines.append(line)

    try:
        # calibration

        # each of the nested arrays contain forward, sideways and downwards quarternions
        # of sensors. Three nested arrays for the 3 sensors
        quats = [[], [], []]

        for f in files:
            # Read data from serial
            reader = Reader(
                sim=True,
                sim_path=f"/home/lasan/Dev/beattest/test_data/{f}",
                file_has_magic=True,
            )
            reader.activate()
            time.sleep(0.1)
            # getting first frame
            frame = reader.q.get()

            # gettings the offset for sensor 1
            for i, s in enumerate(frame.packet.sensors):
                quats[i].append(np.array([s.q1, s.q2, s.q3, s.q0]))

        r_gb = np.array(
            [
                [1, 0, 0],  # Forward
                [0, 1, 0],  # Sideways
                [0, 0, -1],  # Downward
            ]
        )

        for q in quats:
            r_gs = R.from_quat(q)
            sensor_axes = r_gs.inv().apply(r_gb)

            ds = np.mean(sensor_axes, axis=0)
            ds /= np.linalg.norm(ds)
            ds_list.append(ds)

        reader = Reader(
            sim=True,
            sim_path="/home/lasan/Dev/beattest/test_data/simulated_received.txt",
            file_has_magic=True,
        )
        reader.activate()
        lengths = [0.30, 0.25, 0.15]

        def update(_):
            newest = None
            while True:
                try:
                    newest = reader.q.get_nowait()
                except queue.Empty:
                    break

            if newest is None:
                return lines

            start = np.zeros(3)
            for i, line in enumerate(lines):
                if i >= newest.packet.sensor_count:
                    for remaining in lines[i:]:
                        remaining.set_data_3d([], [], [])
                    break

                sensor = newest.packet.sensors[i]

                quat = np.array([sensor.q1, sensor.q2, sensor.q3, sensor.q0])

                if not np.all(np.isfinite(quat)) or np.linalg.norm(quat) < 1e-8:
                    for remaining in lines[i:]:
                        remaining.set_data_3d([], [], [])
                    break

                rotation = R.from_quat(quat)

                displacement = rotation.apply(ds_list[i]) * lengths[i]

                end = start + displacement

                line.set_data_3d(
                    [start[0], end[0]], [start[1], end[1]], [start[2], end[2]]
                )

                start = end
            return lines

        ani = FuncAnimation(
            fig=fig, func=update, interval=1, cache_frame_data=False, blit=True
        )

        ax.set_xlabel("x")
        ax.set_ylabel("y")
        ax.set_zlabel("z")

        plt.show()
        print("finished")

    except serial.SerialException as e:
        sys.stderr.write("Could not open serial port {}: {}\n".format(ser.name, e))
        sys.exit(1)

    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as s:
        s.bind(SOCK_PATH)
        s.listen()
        while True:
            conn, addr = s.accept()
            with conn:
                print("Socket connected")
                while True:
                    data = conn.send

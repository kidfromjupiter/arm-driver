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

ds = None
reader = None

world_axes = [
    ("straight_forward.txt", np.array([[1], [0], [0]])),  # = x
    ("straight_sideways.txt", np.array([[0], [1], [0]])),  # = y
    ("straight_down.txt", np.array([[0], [0], [-1]])),  # = -z
]


if __name__ == "__main__":

    def rotate_vector(vector, rotation_matrix):
        return np.dot(rotation_matrix, vector)

    start_point = np.array([0, 0, 0])

    fig, axes = plt.subplots(
        1,
        3,
        figsize=(12, 4),
        subplot_kw={"projection": "3d"},
        layout="constrained",
    )

    lines = []

    for i, ax in enumerate(axes):
        ax.set(xlim=(-1, 1), ylim=(-1, 1), zlim=(-1, 1))
        ax.set_box_aspect((1, 1, 1))
        (line,) = ax.plot([], [], [], linewidth=2)
        lines.append(line)

    try:
        # calibration
        ds_list = []
        for e in world_axes:
            # Read data from serial
            reader = Reader(
                sim=True,
                sim_path=f"/home/lasan/Dev/beattest/test_data/{e[0]}",
                file_has_magic=True,
            )
            reader.activate()
            time.sleep(0.1)
            # getting first frame
            frame = reader.q.get()

            # gettings the offset for sensor 1
            sensor = frame.packet.sensors[0]
            quat = np.array([sensor.q1, sensor.q2, sensor.q3, sensor.q0])
            rotation_matrix = R.from_quat(quat).as_matrix()
            ds_list.append(np.matmul(np.linalg.inv(rotation_matrix), e[1]))
        ds = np.array([ds_list[0], ds_list[1], ds_list[2]])

        reader = Reader(
            sim=True,
            sim_path="/home/lasan/Dev/beattest/test_data/simulated_received.txt",
            file_has_magic=True,
        )
        reader.activate()

        def update(_):
            newest = None
            while True:
                try:
                    newest = reader.q.get_nowait()
                except queue.Empty:
                    break

            if newest is None:
                return lines

            for i, line in enumerate(lines):
                if i >= newest.packet.sensor_count:
                    line.set_data_3d([], [], [])
                    continue

                sensor = newest.packet.sensors[i]
                quat = np.array([sensor.q1, sensor.q2, sensor.q3, sensor.q0])

                if not np.all(np.isfinite(quat)) or np.linalg.norm(quat) < 1e-8:
                    line.set_data_3d([], [], [])
                    continue

                rotation_matrix = R.from_quat(quat).as_matrix()

                x, y, z = R.from_quat(quat).apply([0, 0, 0.8])
                if (i == 0) and ds is not None:
                    k = np.linalg.matmul(rotation_matrix, ds)
                    print(k)
                    x, y, z = k[0][0][0], k[1][0][0], k[2][0][0]

                line.set_data_3d([0, x], [0, y], [0, z])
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

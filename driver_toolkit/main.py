import socket
import serial
import serial.threaded
import sys
import struct
import numpy as np
import queue
import time

from constants import usb_wire_format, SERIAL_PATH, SOCK_PATH

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from scipy.spatial.transform import Rotation as R

samples = queue.SimpleQueue()


class SerialReceiver(serial.threaded.Packetizer):
    def __init__(self):
        self.socket = None
        self.TERMINATOR = b"\x12\xab\xcd\xef"
        super().__init__()

    def __call__(self):
        return self

    def handle_packet(self, packet):
        fmt = "<4BI21f?3x"
        if len(packet) == struct.calcsize(fmt):
            x = usb_wire_format.from_buffer_copy(packet)
            samples.put(x)


if __name__ == "__main__":
    # Read data from serial
    ser = serial.serial_for_url(SERIAL_PATH, do_not_open=True)
    ser.baudrate = 115200
    ser.bytesize = 8
    ser.parity = serial.PARITY_NONE
    ser.stopbits = serial.STOPBITS_ONE

    def rotate_vector(vector, rotation_matrix):
        return np.dot(rotation_matrix, vector)

    def calculate_endpoint(start, a, b, c, d):
        rotation_matrix = R.from_quat([a, b, c, d]).as_matrix()
        unit_vector = np.array([0, 0, 1])
        endpoint = rotate_vector(unit_vector, rotation_matrix)
        return start + endpoint

    start_point = np.array([0, 0, 0])
    end_point = calculate_endpoint(start_point, 0.1, 0.1, 0.1, 0.1)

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

    def update(frame):
        newest = None
        while True:
            try:
                newest = samples.get_nowait()
            except queue.Empty:
                break

        if newest is None:
            return

        for i, line in enumerate(lines):
            if i >= newest.packet.sensor_count:
                line.set_data_3d([], [], [])
                continue

            sensor = newest.packet.sensors[i]
            # Firmware sends w, x, y, z. SciPy defaults to x, y, z, w.
            quat = np.array([sensor.q1, sensor.q2, sensor.q3, sensor.q0])

            if not np.all(np.isfinite(quat)) or np.linalg.norm(quat) < 1e-8:
                line.set_data_3d([], [], [])
                continue

            x, y, z = R.from_quat(quat).apply([0, 0, 0.8])
            line.set_data_3d([0, x], [0, y], [0, z])

    ani = FuncAnimation(fig=fig, func=update, interval=1, cache_frame_data=False)

    ax.set_xlabel("x")
    ax.set_ylabel("y")
    ax.set_zlabel("z")

    try:
        ser.open()
        receiver = SerialReceiver()
        worker = serial.threaded.ReaderThread(ser, receiver)
        worker.start()

        time.sleep(1)
        plt.show()
        worker.join()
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

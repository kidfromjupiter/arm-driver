import ctypes as ct
import queue
import time
import threading

import serial
import serial.threaded

from constants import usb_wire_format

SERIAL_PATH = "/dev/ttyACM0"
MAGIC = b"\x12\xab\xcd\xef"
PACKET_SIZE = ct.sizeof(usb_wire_format)


class SerialReceiver(serial.threaded.Packetizer):
    TERMINATOR = MAGIC

    def __init__(self, callback):
        super().__init__()
        self.callback = callback

    def handle_packet(self, packet):
        self.callback(packet)


def serial_callback(packet, output_queue):
    if len(packet) == PACKET_SIZE:
        output_queue.put(usb_wire_format.from_buffer_copy(packet))


class Reader:
    def __init__(
        self,
        callback,
        sim=False,
        sim_path=None,
        *,
        file_has_magic=False,
        serial_path=None,
    ):
        if sim and sim_path is None:
            raise ValueError("sim_path is required when sim=True")

        self.sim = sim
        self.sim_path = sim_path
        self.file_has_magic = file_has_magic
        self.q = queue.SimpleQueue()
        self.worker = None
        self._sim_error = None
        self.callback = callback

        if not sim:
            self.ser = serial.serial_for_url(
                serial_path,
                do_not_open=True,
                baudrate=115200,
            )

    def _enqueue_packet(self, packet):
        # added extra callback
        if self.callback is not None and len(packet) == PACKET_SIZE:
            self.callback(usb_wire_format.from_buffer_copy(packet))
        serial_callback(packet, self.q)

    def _read_file(self):
        frame_size = PACKET_SIZE + (len(MAGIC) if self.file_has_magic else 0)

        try:
            with open(self.sim_path, "rb") as source:
                while frame := source.read(frame_size):
                    if len(frame) != frame_size:
                        raise ValueError("Incomplete packet at end of capture")

                    if self.file_has_magic:
                        if not frame.startswith(MAGIC):
                            raise ValueError("Missing magic bytes at packet boundary")
                        frame = frame[len(MAGIC) :]

                    time.sleep(0.02)
                    self._enqueue_packet(frame)
        except (OSError, ValueError) as error:
            self._sim_error = error

    def activate(self):
        if self.sim:
            self.worker = threading.Thread(target=self._read_file)
        else:
            self.ser.open()
            self.worker = serial.threaded.ReaderThread(
                self.ser,
                lambda: SerialReceiver(self._enqueue_packet),
            )

        self.worker.start()

    def stop(self):
        self.worker.stop()
        self.ser.close()

    def join(self):
        if self.worker is not None:
            self.worker.join()

        if self._sim_error is not None:
            raise self._sim_error

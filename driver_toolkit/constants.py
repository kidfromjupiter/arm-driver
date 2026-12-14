import ctypes as ct

SERIAL_PATH = "/dev/ttyACM0"
SOCK_PATH = "/tmp/pose_sock"


class sensor_values_struct(ct.Structure):
    _fields_ = (
        ("q0", ct.c_float),
        ("q1", ct.c_float),
        ("q2", ct.c_float),
        ("q3", ct.c_float),
        ("accel_x", ct.c_float),
        ("accel_y", ct.c_float),
        ("accel_z", ct.c_float),
    )


class multi_sensor_packet_struct(ct.Structure):
    _fields_ = (
        ("packet_type", ct.c_uint8),
        ("button_pressed", ct.c_uint8),
        ("sensor_count", ct.c_uint8),
        ("reserved", ct.c_uint8),
        ("sequence_number", ct.c_uint32),
        ("sensors", sensor_values_struct * 3),
    )


class usb_wire_format(ct.Structure):
    _fields_ = (
        ("packet", multi_sensor_packet_struct),
        ("side", ct.c_bool),
    )

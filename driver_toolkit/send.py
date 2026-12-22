from constants import packet as Packet
import socket

HOST = "127.0.0.1"
PORT = 50000

driver_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
driver_sock.connect((HOST, PORT))
while True:
    x, y, z, qw, qx, qy, qz = 0, 0, 0, 1, 0, 0, 0

    input_str = input()

    match input_str[0]:
        case "x":
            x = float(input_str[1:])
        case "y":
            y = float(input_str[1:])
        case "z":
            z = float(input_str[1:])
        case _:
            print("default")
    match input_str[:2]:
        case "qw":
            qw = float(input_str[2:])
        case "qx":
            qx = float(input_str[2:])
        case "qy":
            qy = float(input_str[2:])
        case "qz":
            qz = float(input_str[2:])
        case _:
            print("default")

    relay_packet = Packet(
        side=0,
        sequence_number=10,
        x=x,
        y=y,
        z=z,
        qw=qw,
        qx=qx,
        qy=qy,
        qz=qz,
    )
    amnt = driver_sock.send(bytes(relay_packet))
    if amnt == len(bytes(relay_packet)):
        print("success")
    print("sent")

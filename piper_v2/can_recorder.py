"""被动监听经典 SocketCAN，内核接收时间和用户态时间分开记录。"""
import socket
import struct
import threading
import time
from pathlib import Path


def counters(interface):
    directory = Path("/sys/class/net") / interface / "statistics"
    return {key: int((directory/key).read_text()) for key in ("rx_dropped", "rx_errors", "rx_over_errors")}


class CanReader:
    def __init__(self, interface, accept, fail):
        self.interface, self.accept, self.fail = interface, accept, fail
        self.stop = threading.Event()
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            self.sock.settimeout(.1)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4194304)
            # Linux 64 位 SO_TIMESTAMPNS 和 SO_RXQ_OVFL。
            for option in (35, 40):
                self.sock.setsockopt(socket.SOL_SOCKET, option, 1)
            self.sock.bind((interface,))
        except Exception:
            self.sock.close()
            raise
        self.thread = threading.Thread(target=self.run)
        self.thread.start()

    def run(self):
        key = "can/"+self.interface
        try:
            while not self.stop.is_set():
                try:
                    packet, ancillary, flags, _ = self.sock.recvmsg(16, 128)
                except socket.timeout:
                    continue
                now = time.time_ns()
                stamp = drops = 0
                for level, kind, buf in ancillary:
                    if level == socket.SOL_SOCKET and kind == 35:
                        sec, ns = struct.unpack("@ll", buf)
                        stamp = sec*10**9+ns
                    if level == socket.SOL_SOCKET and kind == 40:
                        drops = struct.unpack("I", buf)[0]
                identifier, dlc, data = struct.unpack("=IB3x8s", packet)
                self.accept(key, dict(timestamp_ns=stamp, receive_ns=now, can_id=identifier & 0x1fffffff,
                                      flags=identifier >> 29, dlc=dlc, data=list(data),
                                      kernel_drops=drops, recv_flags=flags))
        except Exception as exc:
            self.fail(key, str(exc))

    def close(self):
        self.stop.set()
        self.thread.join()
        self.sock.close()

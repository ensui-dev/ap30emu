# SPDX-License-Identifier: MIT
# Copyright (c) the ap30emu contributors
"""A small client for GDB's remote protocol, for the tests of --gdb: rsp.Client(port).cmd("g")."""
import socket
import struct
import time


class Client:
    def __init__(self, port, timeout=30, noack=True):
        end = time.time() + timeout
        while True:
            try:
                self.s = socket.create_connection(("127.0.0.1", port), timeout=timeout)
                break
            except ConnectionRefusedError:
                if time.time() > end:
                    raise
                time.sleep(0.02)
        self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.buf, self.ack = b"", True
        self.cmd("qSupported:multiprocess-;vContSupported+")
        if noack:
            assert self.cmd("QStartNoAckMode") == "OK"
            self.ack = False

    def send(self, text):
        data = text if isinstance(text, bytes) else text.encode()
        self.s.sendall(b"$" + data + b"#%02x" % (sum(data) & 255))

    def recv(self):
        """the next packet's text"""
        while True:
            a = self.buf.find(b"$")
            b = self.buf.find(b"#", a) if a >= 0 else -1
            if b >= 0 and len(self.buf) >= b + 3:
                data, want = self.buf[a + 1:b], int(self.buf[b + 1:b + 3], 16)
                self.buf = self.buf[b + 3:]
                assert sum(data) & 255 == want, "checksum"
                if self.ack:
                    self.s.sendall(b"+")
                return data.decode()
            more = self.s.recv(65536)
            if not more:
                raise EOFError("the emulator closed the connection")
            self.buf += more

    def cmd(self, text):
        self.send(text)
        return self.recv()

    def reg(self, n):
        return struct.unpack("<I", bytes.fromhex(self.cmd("p%x" % n)))[0]

    def pc(self):
        return self.reg(15)

    def set_reg(self, n, v):
        assert self.cmd("P%x=%s" % (n, struct.pack("<I", v & 0xFFFFFFFF).hex())) == "OK"

    def read(self, addr, n):
        return bytes.fromhex(self.cmd("m%x,%x" % (addr, n)))

    def write(self, addr, data):
        assert self.cmd("M%x,%x:%s" % (addr, len(data), data.hex())) == "OK"

    def monitor(self, text):
        r = self.cmd("qRcmd," + text.encode().hex())
        return r if r == "OK" else bytes.fromhex(r).decode()

    def interrupt(self):
        self.s.sendall(b"\x03")
        return self.recv()

    def close(self):
        self.s.close()

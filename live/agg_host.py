"""Host-side register-bus client for the ASIC UART host_port."""
from .protocol import Reject, packet, parse

OP_ID = 0x00
OP_WRITE = 0x01
OP_READ = 0x02

MAX_WRITE = 4   # 1 address byte + up to 4 data bytes = 5-byte request body
MAX_READ = 64   # maximum reply body per READ frame


class AggHost:
    def __init__(self, transport):
        self.transport = transport
        self.tag = 0

    def command(self, opcode, payload=b"", *, bad_crc=False):
        self.tag = (self.tag + 1) & 0xFF
        request = packet(self.tag, opcode, payload)
        if bad_crc:
            request = request[:-1] + bytes([request[-1] ^ 1])
        return parse(self.transport.exchange(request), self.tag)

    def id(self):
        return self.command(OP_ID)

    def write(self, addr, data):
        data = bytes(data)
        if not 0 <= addr <= 255:
            raise ValueError("address out of range 0..255")
        offset = 0
        while offset < len(data):
            chunk = data[offset:offset + MAX_WRITE]
            self.command(OP_WRITE, bytes([(addr + offset) & 0xFF]) + chunk)
            offset += len(chunk)

    def read(self, addr, n):
        if not 0 <= addr <= 255:
            raise ValueError("address out of range 0..255")
        if n < 0:
            raise ValueError("read length must be non-negative")
        result = bytearray()
        offset = 0
        while offset < n:
            chunk = min(MAX_READ, n - offset)
            part = self.command(OP_READ, bytes([(addr + offset) & 0xFF, chunk]))
            if len(part) != chunk:
                raise ValueError(f"short read: expected {chunk} bytes, got {len(part)}")
            result.extend(part)
            offset += chunk
        return bytes(result)


__all__ = ["AggHost", "MAX_READ", "MAX_WRITE", "OP_ID", "OP_READ", "OP_WRITE", "Reject"]

"""Descriptor validation and sample host workflows; not hardware evidence."""
import unittest

from live.sensors import identify, temperature
from live.transactions import spi, i2c
from live import steps


class Registers:
    def __init__(self, replies):
        self.r = bytearray(256)
        self.r[6:10] = bytes([7]*4)
        self.r[0x31:0x33] = bytes([0x70,10])
        self.r[0xf0:0xf4] = b'AGG1'
        self.replies = iter(replies)
        self.starts = []
        self.tx = bytearray(16)

    def read(self, a, n):
        if a == 0xf8:
            off = self.r[0xf7]*8
            return self.reply[off:off+n]
        return bytes(self.r[a:a+n])

    def write(self, a, data):
        if a == 0xf8:
            off = self.r[0xf7]*8
            self.tx[off:off+len(data)] = data
        elif a == 0x35 and data[0] == 1:
            self.starts.append((bytes(self.r[0x30:0x35]),bytes(self.tx[:self.r[0x33]])))
            self.reply = next(self.replies)
            self.r[0x36] = 0xa0
            self.r[0x37] = len(self.reply)
        elif a == 0x30:
            self.r[a] = data[0]
            self.r[0x36] = data[0] & 128
        else:
            self.r[a:a+len(data)] = data


class Descriptors(unittest.TestCase):
    def test_sensors(self):
        host = Registers([bytes.fromhex('00 00 ad 1d f2'),b'\xcb',b'\xff\x87'])
        self.assertEqual(identify(host),(bytes.fromhex('ad 1d f2'),203))
        self.assertEqual(temperature(host),-1)
        self.assertEqual([cmd[1] for cmd in host.starts], [bytes.fromhex('0b00000000'),b'\x0b',b'\0'])
        self.assertEqual(host.r[7],0x27)

    def test_pages(self):
        data = bytes(range(16))
        host = Registers([data[::-1]])
        self.assertEqual(spi(data,bits=16,mode=3,cs=1).run(host),data[::-1])
        self.assertEqual(host.tx,data)
        self.assertEqual(host.starts[0][0],bytes([0x80,0xfb,10,8,0]))
        self.assertTrue(host.r[5] & 1)

    def test_unavailable(self):
        for a in (6,7,8,9,0x2a,0x36):
            host = Registers([])
            host.r[a] = 128 if a == 0x36 else 1
            with self.assertRaises(RuntimeError):
                spi(b'1').run(host)
            self.assertFalse(host.starts)

    def test_program_revision_guard(self):
        class Legacy(Registers):
            def write(self, a, data):
                super().write(a, data)
                self.r[0xf4] &= 0x1f
        host = Legacy([])
        with self.assertRaisesRegex(RuntimeError, 'not supported'):
            steps.reply().run(host)
        self.assertEqual(host.r[0x30], 0)
        self.assertFalse(host.starts)
        self.assertEqual(host.tx, bytes(16))

    def test_program_bank_and_return_to_native(self):
        host = Registers([b'\xca', b'\xff'])
        self.assertEqual(steps.reply().run(host), b'\xca')
        self.assertEqual(host.tx.hex(), '545034608005065450073a1087000101')
        self.assertEqual(host.r[7], 0x27)
        self.assertEqual(host.r[0xf4], 128)
        self.assertEqual(spi(b'\x37').run(host), b'\xff')
        self.assertEqual(host.r[0xf4], 0)

    def test_program_bounds(self):
        for fn in [lambda: steps.program([],0), lambda: steps.program(bytes(17),0),
                   lambda: steps.program([0],17), lambda: steps.program([0],1,skip=2),
                   lambda: steps.program([0],0,native=i2c(2,target=True)),
                   lambda: steps.groups(0), lambda: steps.groups(17), lambda: steps.delay(17),
                   lambda: steps.loop(16), lambda: steps.when(4,0), lambda: steps.drive(4)]:
            with self.assertRaises(ValueError):
                fn()

    def test_humidity(self):
        self.assertEqual(steps.dht22().data.hex(), '144e4e1054505450c454406050895400')
        self.assertEqual(steps.decode_dht22(bytes.fromhex('02a680365e')), (67.8,-5.4))
        self.assertEqual(steps.decode_dht22(bytes.fromhex('022b00f320')), (55.5,24.3))
        for malformed in ('', '022b00f321', 'ffff0000fe', '000080fffF'):
            with self.assertRaises(ValueError):
                steps.decode_dht22(bytes.fromhex(malformed))

    def test_reject(self):
        for fn in [lambda: spi(b''), lambda: spi(b'x',bits=9), lambda: spi(b'x',half=5),
                   lambda: spi(b'0',mode=4), lambda: spi(bytes(17)), lambda: i2c(128),
                   lambda: i2c(1,read=17), lambda: spi(b'a',target=True,period=1),
                   lambda: i2c(1,route=6), lambda: i2c(1,target=True,route=0)]:
            with self.assertRaises(ValueError):
                fn()

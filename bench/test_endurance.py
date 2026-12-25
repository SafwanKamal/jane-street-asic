"""Run with python bench/test_endurance.py. No board or live feed access."""
from binascii import crc_hqx
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from struct import pack

from stream import score_wire
import sensor_feed as feed


def capture(n):
    data = bytes((j*13+89)%256 for j in range(n*3))
    raw = bytearray()
    for i in range(n//4):
        frames=[]
        for p in range(3):
            offset=p*n+4*i
            body = bytes([(p<<5)|3,i&255,(i>>4)&240])+data[offset:offset+4]
            frames.append(body+crc_hqx(body,0xffff).to_bytes(2,'little'))
        for j,triplet in enumerate(zip(*frames)):
            for p,byte in enumerate(triplet):
                raw.extend(pack('<IBB',(i*9+j)*45+140,p+3,byte))
    return data,raw


class Stream(unittest.TestCase):
    def test_rollover_and_controls(self):
        n = 4099*4
        data,raw = capture(n)
        self.assertEqual(score_wire(raw,data,n)['sequence_wraps'],[1,1,1])
        with self.assertRaises(ValueError):
            score_wire(raw[:-6],data,n)
        with self.assertRaisesRegex(ValueError,'source mismatch'):
            score_wire(raw,bytes([data[0]^1])+data[1:],n)
        raw[3*18+5]^=1
        with self.assertRaisesRegex(ValueError,'CRC'):
            score_wire(raw,data,n)


class Peer:
    def __init__(self):
        self.power=0
        self.selected=False
        self.cfg={}
        self.rx=b''
        self.board=b'B14\x01'+bytes(5)

    def id(self):
        return b'AGG1'

    def write(self,addr,data):
        data=bytes(data)
        if addr==15:
            self.selected=data==b'\xa5'
            return
        for i,b in enumerate(data):
            self.cfg[addr+i]=b
        if addr==0x35 and data==b'\x01':
            if self.cfg[0x30]&32:
                self.rx={0x0b:b'\xcb',0:b'\xfb\x00'}[self.cfg[0xf8]]
            else:
                cmd=self.cfg[0xf8]
                reg=self.cfg[0xf9]
                if cmd==10:
                    self.assert_power(reg)
                    self.power=self.cfg[0xfa]
                    self.rx=bytes(3)
                else:
                    self.rx=b'\0\0'+{0:b'\xad\x1d\xf2',0x2d:bytes([self.power]),0x0e:b'\xff\xff\x01\x00\x00\x04'}[reg]

    @staticmethod
    def assert_power(reg):
        if reg!=0x2d:
            raise AssertionError('write outside POWER_CTL')

    def read(self,a,n):
        if self.selected:
            return self.board[:n]
        if a==0xf0:
            return self.id()
        if a==0x30 and n==3 and not self.cfg:
            return b'\x00\x70\x0a'
        if a==0x36:
            return bytes([0x20 if self.rx else 0])
        if a==0x37:
            return bytes([len(self.rx)])
        if a==0xf8:
            return self.rx[:n]
        return bytes(self.cfg.get(a+i,7 if 6<=a+i<=9 else 0) for i in range(n))


class Sensor(unittest.TestCase):
    def setUp(self):
        self.host=Peer()
        self.t=0

    def run_feed(self,callback):
        def advance(t):
            self.t+=t
        feed.collect(self.host,2,.25,callback,lambda:self.t,advance)

    def test_fresh_reads(self):
        rows=[]
        self.run_feed(rows.append)
        self.assertEqual(len(rows),8)
        self.assertEqual([rows[0][k] for k in ('x','y','z','temp_c')],[-1,1,1024,-10])
        self.assertIsNone(rows[1]['temp_c'])
        self.assertEqual(self.host.power,0)

    def test_abort(self):
        with self.assertRaises(KeyboardInterrupt):
            self.run_feed(lambda row: (_ for _ in ()).throw(KeyboardInterrupt()))
        self.assertEqual(self.host.power,0)

    def test_wrong_image(self):
        self.host.board=bytes(9)
        with self.assertRaisesRegex(RuntimeError,'fixture'):
            self.run_feed(self.fail)
        self.assertFalse(self.host.selected)
        self.assertEqual(self.host.cfg,{})

    def test_stale(self):
        with TemporaryDirectory() as d:
            base=Path(d)
            self.assertEqual(feed.view(base)['status'],'idle')
            path=base/'current.json'
            path.write_text(json.dumps(dict(feed.empty(),status='recording')))
            os.utime(path,(1,1))
            self.assertEqual(feed.view(base)['status'],'stale')


if __name__=='__main__':
    unittest.main()

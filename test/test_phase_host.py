import unittest

from live.phases import Phase, transfer
from test_transaction_host import Registers


class PhaseHost(unittest.TestCase):
    def test_turnaround(self):
        desc = transfer([Phase('tx',9), Phase('tx',1), Phase('shared',12,True), Phase('rx',3)],
                        [0x136,1], count=2, mode=3, lsb=True, cs=1)
        self.assertEqual(desc.data, bytes.fromhex('36 01 01') + bytes(9) + bytes.fromhex('18 10 6b b2'))
        self.assertEqual(desc.descriptor,bytes.fromhex('0f 05 02 00'))
        self.assertEqual((desc.control,desc.result_size,desc.skip),(128,5,64))
        host = Registers([bytes.fromhex('31 0b 7a 04 05')])
        self.assertEqual(desc.run(host),bytes.fromhex('31 0b 7a 04 05'))
        self.assertEqual(host.tx,desc.data)

    def test_maximum_banks(self):
        desc = transfer([Phase('duplex',16,True), Phase('rx',16), Phase('shared',16)],
                        [0x1234]*6,count=6,period=0,route=5,skip=2)
        self.assertEqual(desc.result_size,16)
        self.assertEqual(desc.control,0x9d)
        self.assertEqual(desc.data,bytes.fromhex('3412')*6+bytes.fromhex('4f 3f af 00'))
        self.assertEqual(desc.skip,66)

    def test_open_drain_image(self):
        desc = transfer([Phase('address',8), Phase('write',12), Phase('address',8),
                         Phase('read',12,True)], [0x90,0xabc,0x91],count=3,framed=True,fast=True)
        self.assertEqual(desc.control,0xa0)
        self.assertEqual(desc.descriptor,bytes.fromhex('80 05 03 00'))
        self.assertEqual(desc.data,bytes.fromhex('90 bc 0a 91') + bytes(8) + bytes.fromhex('07 1b 07 eb'))
        self.assertEqual(desc.result_size,6)
        for phases in [[Phase('continue',3)], [Phase('read',3),Phase('write',2)],
                       [Phase('address',8,True)], [Phase('duplex',8)]]:
            with self.assertRaises(ValueError):
                transfer(phases,framed=True)

    def test_legacy_guard(self):
        class Older(Registers):
            def write(self,a,data):
                super().write(a,data)
                self.r[0xf4] &= 0x9f
        host = Older([])
        with self.assertRaisesRegex(RuntimeError, 'not supported'):
            transfer([Phase('rx',8)]).arm(host)
        self.assertEqual((host.r[0x30],host.starts,host.tx),(0,[],bytes(16)))

    def test_invalid(self):
        tx = Phase('tx',5)
        rx = Phase('rx',16,True)
        for phases,words,kw in [([],[],{}), ([tx]*5,[1]*5,{}),([tx],[],{}),([tx],[32],{}),
                               ([tx],[-1],{}), ([tx],[0,0],{}), ([rx],[],dict(count=9)),
                               ([rx],[],dict(count=0)), ([rx],[],dict(half=4)),
                               ([Phase('duplex',16,True)],[1]*7,dict(count=7)),
                               ([Phase('shared',17)],[],{}), ([Phase('rx',0)],[],{}),
                               ([Phase('invalid',6)],[],{}),([tx],[1],dict(route=1)),
                               ([rx],[],dict(skip=3)), ([rx],[],dict(route=6))]:
            with self.subTest(phases=phases,words=words,kw=kw), self.assertRaises(ValueError):
                transfer(phases,words,**kw)

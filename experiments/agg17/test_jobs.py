"""No board, no I/O. Check encoding, bank limits and rejection on older chips."""
import unittest
from experiments.agg17.jobs import paired_read


class Encoding(unittest.TestCase):
    def test_actual_peer_image(self):
        job=paired_read(bytes.fromhex('0b0e000000000000'),0x4b,b'\0',2,skip=2)
        self.assertEqual(job.data.hex(),'97e49f004b01020b0e00000000000000')
        self.assertEqual(job.descriptor.hex(),'70190800')
        self.assertEqual((job.control,job.skip,job.result_size),(0x8a,0xa2,10))

    def test_reverse_order(self):
        job=paired_read(bytes.fromhex('0b0e000000000000'),0x4b,b'\0',2,i2c_first=True)
        self.assertEqual(job.data.hex(),'e49f97004b01020b0e00000000000000')
        self.assertEqual((job.control,job.skip,job.result_size),(0x8a,0xa0,10))
        self.assertEqual(paired_read(b'x',0x4b,b'',3,i2c_first=True,skip=3).skip,0xa3)
        for opts in [dict(i2c_first='false'),dict(skip=4),dict(skip=-1)]:
            with self.assertRaises(ValueError):
                paired_read(b'x',0x4b,b'',3,**opts)

    def test_independent_lengths(self):
        job=paired_read(b'123',0x48,b'\x08\x81',5,fast=True,mode=3,lsb=True,route=4)
        self.assertEqual(job.data[:12],bytes.fromhex('97 e4 9a 00 c8 02 05 31 32 33 08 81'))
        self.assertEqual((job.control,job.descriptor[0]),(0x8c,0x77))
        pure=paired_read(bytes(9),0x45,b'',7)
        self.assertEqual(pure.data[2],0x90)
        self.assertEqual(pure.result_size,16)

    def test_invalid(self):
        for command,reg,n in [(bytes(10),b'',1),(bytes(9),b'x',1),(bytes(9),b'',8),(b'x',b'',0)]:
            with self.assertRaises(ValueError):
                paired_read(command,0x40,reg,n)

    def test_old_device_never_starts(self):
        class Legacy:
            def __init__(self):
                self.regs=bytearray(256);self.regs[6:10]=bytes([7]*4)
            def read(self,addr,n):return self.regs[addr:addr+n]
            def write(self,addr,data):
                if (addr==0x30 and data[0]) or (addr==0x35 and data[0]==1):
                    raise AssertionError('legacy device activated')
                self.regs[addr:addr+len(data)]=bytes(data)
                self.regs[0xf4]&=0xdf
        with self.assertRaisesRegex(RuntimeError,'not supported'):
            paired_read(b'x',0x45,b'',1).listen(Legacy(),gpio=True)


if __name__=='__main__':unittest.main()

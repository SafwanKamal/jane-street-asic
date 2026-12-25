"""Nexys 4 DDR sensor fixture. No USB I/O without explicit --board."""
import argparse
import time

from .agg_host import AggHost
from .transactions import spi, i2c


def accel_read(host, reg, count):
    # ADXL362 READ_REGISTER, one address byte, then clocks for the reply.
    return spi(bytes((0x0b, reg)) + bytes(count), half=25).run(host)[2:]


def identify(host):
    if host.read(0xf0, 4) != b'AGG1' or host.read(0x30, 3) != b'\x00\x70\x0a':
        raise RuntimeError('Expected a freshly reset aggregator sensor fixture')
    accel = accel_read(host, 0, 3)
    if accel != bytes.fromhex('ad 1d f2'):
        raise RuntimeError(f'Unexpected ADXL362 identity: {accel.hex()}')
    temp = i2c(0x4b, b'\x0b', 1).run(host)[0]
    if temp & 0xf8 != 0xc8:
        raise RuntimeError(f'Unexpected ADT7420 identity: {temp:02x}')
    return accel, temp


def temperature(host):
    # Default 13-bit mode: bottom three bits are flags, not fractional bits.
    raw = i2c(0x4b, b'\x00', 2).run(host)
    return (int.from_bytes(raw, 'big', signed=True) >> 3) / 16


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--board', action='store_true', help='open the Nexys UART; requires the sensor fixture')
    parser.add_argument('--samples', type=int, default=0, help='temporarily enable acceleration measurement after ID checks')
    args = parser.parse_args()
    if not args.board or not 0 <= args.samples <= 1000:
        parser.error('use --board and 0..1000 samples only on the verified fixture')
    from .usb import USB
    with USB() as link:
        host = AggHost(link)
        accel, temp = identify(host)
        print(f'ADXL362 SPI: {accel.hex()}  ADT7420 I2C: {temp:02x}')
        if args.samples:
            old = accel_read(host, 0x2d, 1)[0]
            try:
                spi(bytes((0x0a, 0x2d, (old & 0xfc) | 2)), half=25).run(host)
                for _ in range(args.samples):
                    time.sleep(0.25)
                    xyz = accel_read(host, 0x0e, 6)
                    axes = [int.from_bytes(xyz[i:i+2], 'little', signed=True) for i in (0, 2, 4)]
                    print(f'XYZ raw={axes}  temperature={temperature(host):.3f} C')
            finally:
                spi(bytes((0x0a, 0x2d, old)), half=25).run(host)


if __name__ == '__main__':
    main()

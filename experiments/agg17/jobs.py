"""Offline builder for an opt-in two-controller AGG17 job. Not for the AGG14 board fixture."""
from dataclasses import replace
from live import steps
from live.transactions import spi, i2c


def paired_read(command, address, register, count, *, route=2, skip=0, half=25, mode=0,
                lsb=False, fast=False, i2c_first=False):
    """Build a one-shot descriptor for .listen(host, ethernet=True) or gpio=True.

    Only a staged AGG17 image with UO5 as an active-high I2C isolation switch
    may execute it. Callers must own/verify that switch, CS0 and the shared
    pads before arming. No command data can come from the triggering packet.
    Skip removes a prefix of the combined result, not of an individual bus.
    In I2C-first order the SPI command responses follow the I2C reply.
    """
    if not isinstance(i2c_first,bool):
        raise ValueError('i2c_first must be a bool')
    first=spi(command, half=half, mode=mode, lsb=lsb)
    second=i2c(address,register,count,fast=fast)
    if not count or route is None or not 0 <= skip < len(first.data)+count:
        raise ValueError('a paired read must return data to a reserved queue')
    pos=7+len(first.data)
    if pos+len(second.data)>16 or len(first.data)+count>16:
        raise ValueError('paired job exceeds a 16-byte slot bank')
    # The compact override takes three literal bytes. A pure read with zero
    # outgoing bytes needs no pointer, even if the SPI command ends at 15.
    override=bytes([address | (0x80 if fast else 0),len(second.data),count])
    spi_call=bytes([steps.call(7)])
    i2c_call=bytes([0xe4,steps.call(pos if second.data else 0)])
    code=(i2c_call+spi_call if i2c_first else spi_call+i2c_call)+bytes([steps.END])
    desc=steps.program(code+override+first.data+second.data,len(first.data)+count,
                       native=first,route=route,skip=skip)
    # Transaction.arm checks the complete mode byte while inactive, before
    # enabling the slot. An older core reads the opt-in bit back as zero.
    return replace(desc,skip=desc.skip|0x20)

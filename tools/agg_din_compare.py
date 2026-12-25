"""Check the exact agg10a -> agg10c change in the step-45 OpenROAD netlist.

This intentionally rejects changes to unrelated cells, numbering or formatting.
Use the unpowered .nl.v views, before antenna and filler insertion.
"""
import argparse
from hashlib import sha256
from pathlib import Path
import re


def compare(before, after):
    for port, bits in ((1, (5, 6, 12, 13, 14, 15)), (3, (3, 5, 8, 10, 11, 12, 14))):
        for bit in bits:
            after = collapse(before, after, port, bit)
    if before != after:
        raise ValueError('Other netlist differences remain after collapsing the 13 repeaters')


def collapse(before, after, port, bit):
        # The original delay cell must still drive this bit's new net. Match
        # the SRAM data source, not a hardcoded resizer instance number.
        source = re.escape(rf'\port[{port}].store.din[{bit}]')
        delay = rf' sg13cmos5l_dlygate4sd3_1 hold\d+ \(\.A\({source} \),\n    \.X\((\w+)\)\);'
        old, = re.findall(delay, before)
        new, = re.findall(delay, after)
        if new != f'agg_din{port}_net_{bit}' or after.count(new) != 3:
            raise ValueError(f'Unexpected DIN {bit} split net or fanout')
        buffer = (rf' sg13cmos5l_buf_4 agg_din{port}_{bit} \(\.X\({old}\),\n'
                  rf'    \.A\({new}\)\);\n')
        after, n = re.subn(buffer, '', after)
        if n != 1 or after.count(f' wire {new};\n') != 1:
            raise ValueError(f'Expected one non-inverting DIN {bit} repeater and one wire')
        return after.replace(f' wire {new};\n', '').replace(new, old)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('before', type=Path)
    parser.add_argument('after', type=Path)
    args = parser.parse_args()
    for path in (args.before, args.after):
        print(sha256(path.read_bytes()).hexdigest(), path)
    compare(args.before.read_text(), args.after.read_text())
    print('Only 13 port 1/3 DIN buffers added; all other netlist text identical.')

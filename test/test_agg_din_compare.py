"""Require a bit-preserving, three-buffer physical-only change at post-GRT."""
import unittest

from tools.agg_din_compare import compare


def view(modified):
    lines = ['module example;\n']
    pins = [(1, b) for b in (5, 6, 12, 13, 14, 15)] + [(3, b) for b in (3, 5, 8, 10, 11, 12, 14)]
    for p, bit in pins:
        old = f'net{bit}' if p == 3 else f'net1_{bit}'
        net = f'agg_din{p}_net_{bit}' if modified else old
        if modified:
            lines.append(f' wire {net};\n')
            lines.append(f' sg13cmos5l_buf_4 agg_din{p}_{bit} (.X({old}),\n    .A({net}));\n')
        lines.append(f' sg13cmos5l_dlygate4sd3_1 hold{bit} (.A(\\port[{p}].store.din[{bit}] ),\n    .X({net}));\n')
    return ''.join(lines) + 'endmodule\n'


class DinDelta(unittest.TestCase):
    def test_only_expected_repeaters(self):
        before, after = view(False), view(True)
        compare(before, after)
        mutations = [before,
                     after.replace('buf_4', 'inv_4', 1),
                     after.replace('.X(net10)', '.X(net8)'),
                     after.replace('.A(agg_din3_net_10)', '.A(agg_din3_net_11)'),
                     after.replace('hold8', 'other_driver'),
                     after.replace('endmodule', 'wire extra;\nendmodule')]
        for i, wrong in enumerate(mutations):
            with self.subTest(index=i), self.assertRaises(ValueError):
                compare(before, wrong)

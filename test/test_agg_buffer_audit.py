"""Controls for signal connectivity after rebuilding a physical fanout tree."""
import unittest

from tools.agg_buffer_audit import compare


def design(rebuild=False):
    buf = 'new' if rebuild else 'old'
    strength = 4 if rebuild else 1
    tie = 'renumbered' if rebuild else 'tie'
    other = f'( {buf} X ) ( flop D )' if rebuild else f'( {buf} X ) ( gate A )'
    near = '( gate A )' if rebuild else '( flop D )'
    return f'''COMPONENTS 4 ;
    - {buf} sg13cmos5l_buf_{strength} ;
    - {tie} sg13cmos5l_tiehi ;
    - gate sg13cmos5l_inv_1 ;
    - flop sg13cmos5l_dfrbpq_1 ;
END COMPONENTS
PINS 2 ;
    - in + NET in + DIRECTION INPUT + USE SIGNAL ;
    - out + NET out + DIRECTION OUTPUT + USE SIGNAL ;
END PINS
NETS 4 ;
    - in ( PIN in ) ( {buf} A ) {near} + USE SIGNAL ;
    - middle {other} + USE SIGNAL ;
    - out ( gate Y ) ( PIN out ) + USE SIGNAL ;
    - high ( {tie} L_HI ) ( flop RESET_B ) + USE SIGNAL ;
END NETS
'''


class BufferAudit(unittest.TestCase):
    def test_same_logic_after_tree_reorder(self):
        result = compare(design(), design(True))
        self.assertEqual(result['contracted_signal_nets'], 3)
        self.assertEqual(result['buffers_after'], {'sg13cmos5l_buf_4': 1})

    def test_wrong_net(self):
        changed = design(True).replace('( flop D )','').replace('( PIN out )','( PIN out ) ( flop D )')
        with self.assertRaisesRegex(ValueError, 'connectivity'):
            compare(design(), changed)

    def test_reversed_buffer(self):
        changed = design(True).replace('new X','new TEMP').replace('new A','new X').replace('new TEMP','new A')
        with self.assertRaisesRegex(ValueError, 'one driver'):
            compare(design(), changed)

    def test_reject_changes(self):
        for old,new in [('tiehi','tielo'),('inv_1','nand2_1'),('new X','new Z'),
                        ('NETS 4','NETS 3'), ('( flop D )','( flop D ) ( flop D )')]:
            with self.subTest(old=old), self.assertRaises(ValueError):
                compare(design(),design(True).replace(old,new))

    def test_allow_drive_only_change(self):
        self.assertEqual(compare(design(),design(True).replace('inv_1','inv_2'))['same_family_resizes'],1)

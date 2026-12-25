"""Check the staged mixed slot with real bytecode control and arbitrary link replies."""
from pathlib import Path
import argparse
import subprocess

PROPS=r'''
    reg checked = 0;
    always @(posedge clk) begin
        checked <= 1;
        if (checked) begin
            if (!active) assert(!looping && !queued && !launch && !pending && !publishing && !i2c_connect);
            if (mixed) assert(scripted && !profile);
            if (mixed_active) begin
                if (publishing) assert(!launch && !pending && !busy);
                assert(use5 && spi_owned && !i2c && !target && scripted && !profile && !format[3]);
                if (i2c_connect) assert(pad_cs==3 && pad_data==0);
                if (!$past(active)) assert($past(mixed_idle && io_free && spi_free && p5_free));
                if (i2c_connect && !$past(i2c_connect)) assert(pad_oe==0);
                if (lent && call_link) assert(open_drain);
                if (publish_commit) assert(!pending && !busy && !abort_slot);
            end
            if ($past(mixed_active && i2c_connect) && !i2c_connect)
                assert(!pad_oe && pad_cs==3);
            if ($past(abort_slot || !rst_n)) assert(!active && !i2c_connect && !pad_oe);
        end
    end
'''
SCRIPT='''read_verilog -formal -mem2reg slot.v agg_steps.v
proc
delete t:agg_link
expose -input agg_transaction/elapsed agg_transaction/link_stb agg_transaction/link_busy agg_transaction/link_done agg_transaction/link_error agg_transaction/dout agg_transaction/oe agg_transaction/cs agg_transaction/sck agg_transaction/scl_low agg_transaction/sda_low agg_transaction/link_tx agg_transaction/link_pos agg_transaction/link_rx
# Cut the interpreter read byte, not the interpreter FSM. No constraints on
# program bytes, synchronized pins, host access, timebase or link replies.
expose -input agg_transaction/tx_byte
delete -output agg_transaction/rdata agg_transaction/payload
hierarchy -check -top agg_transaction
flatten
opt -full
async2sync
chformal -lower
opt_clean -purge
check -assert
sat -verify -set-at 1 rst_n 0 -prove-asserts -tempinduct -maxsteps 10 -show-ports
'''


def prove(src,dest,yosys):
    slot=(src/'src/agg_transaction.v').read_text()
    if slot.count('endmodule')!=1 or 'mixed_idle' not in slot:
        raise ValueError('expected the integrated mixed slot')
    dest.mkdir(parents=True,exist_ok=False)
    (dest/'slot.v').write_text(slot.replace('endmodule',PROPS+'endmodule'))
    # Strengthen induction with the actual lending lifecycle. These are
    # assertions to prove, not assumptions about the controller's state.
    steps=(src/'src/agg_steps.v').read_text()
    steps_proof='''
    reg valid_state=0;
    always @(posedge clk) begin
        valid_state<=1;
        if(valid_state && lent)
            assert(state==ENTER || state==LEAVE || state==PRIME || state==ISSUE || state==TRANSFER);
    end
'''
    (dest/'agg_steps.v').write_text(steps.replace('endmodule',steps_proof+'endmodule'))
    (dest/'prove.ys').write_text(SCRIPT)
    with (dest/'proof.log').open('w') as log:
        subprocess.run([yosys,'prove.ys'],cwd=dest,stdout=log,stderr=subprocess.STDOUT,check=True)
    if 'Induction step proven: SUCCESS!' not in (dest/'proof.log').read_text():
        raise ValueError('proof incomplete')
    print('Mixed slot isolation assertions proved')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('src',type=Path);p.add_argument('dest',type=Path)
    p.add_argument('--yosys',default='yowasp-yosys')
    prove(**vars(p.parse_args()))

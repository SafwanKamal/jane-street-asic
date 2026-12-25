"""Inductively check the in-flight result count, plus a deliberately omitted-refill control.

Usage: python experiments/agg17/prove_queue.py STAGED_INFLIGHT_TREE NEW_WORK --yosys PATH
Proof is of queue accounting only. Payload values and execution timing are not proved.
"""
import argparse
from pathlib import Path
import subprocess

PROPERTIES=r'''
    reg pv=0;
    wire [10:0] visible = {2'b0,stored}+head_count;
    wire [10:0] exposed = (do_commit ? {2'b0,uncomm} : 11'b0)+spill_comm;
    always @(posedge clk) begin
        pv <= 1;
        if (pv) begin
            assert(oc<=2);
            if (reading) assert(oc==0);
            if (!marked) assert(uncomm==0 && !staged_spec);
            assert({2'b0,stored}+uncomm+staged <= 384);
            assert(visible <= 386);
            if (!$past(rst_n)) assert(visible==0);
            else begin
                assert(visible == $past(visible + exposed - take));
                if ($past(do_rollback)) assert(visible <= $past(visible)+1);
            end
        end
    end
'''
SCRIPT='''read_verilog -formal store.v
hierarchy -check -top port_store
proc
# No path from SRAM data to control. Drop payload-only outputs before
# expanding the memory, keeping the full 384-byte address/count range.
delete -output port_store/instruction port_store/head
opt_clean -purge
opt -full
memory_map
opt -full
async2sync
chformal -lower
opt_clean -purge
check -assert
sat -verify -set-at 1 rst_n 0 -tempinduct -maxsteps 8 -prove-asserts -show-ports
'''


def prove(src, dest, yosys):
    gate=(src/'src/port_store.v').read_text()
    original='assign head_count = reading ? {pair, !pair} : oc;'
    if gate.count(original)!=1 or gate.count('endmodule')!=1:
        raise ValueError('expected the staged inflight candidate')
    dest.mkdir(parents=True,exist_ok=False)
    for tag in ('inflight','ignore_refill'):
        d=dest/tag;d.mkdir()
        text=gate if tag=='inflight' else gate.replace(original,'assign head_count = oc;')
        (d/'store.v').write_text(text.replace('endmodule',PROPERTIES+'endmodule'))
        (d/'prove.ys').write_text(SCRIPT)
        with (d/'proof.log').open('w') as log:
            p=subprocess.run([yosys,'prove.ys'],cwd=d,stdout=log,stderr=subprocess.STDOUT)
        report=(d/'proof.log').read_text()
        if tag=='inflight':
            ok=p.returncode==0 and 'Induction step proven: SUCCESS!' in report
        else:
            ok=p.returncode!=0 and 'proof did fail' in report and 'model found for base case: FAIL!' in report
        if not ok: raise ValueError(f'Unexpected {tag} result: inspect {d}/proof.log')
        print(tag, 'proved' if tag=='inflight' else 'rejected')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('src',type=Path);p.add_argument('dest',type=Path)
    p.add_argument('--yosys',default='yowasp-yosys')
    prove(**vars(p.parse_args()))

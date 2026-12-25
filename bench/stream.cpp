// Verilated ASIC only, no internal probes. Drive the framed host and three
// 8N1 sources. Archive wire bytes with their eighth rising edge for scoring.
#include "Vdut.h"
#include <array>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

static Vdut dut;
static std::ofstream trace("wire.bin", std::ios::binary), replies("host.bin", std::ios::binary);
static uint32_t cycle;
static unsigned previous, rx_phase, rx_bit, rx_byte, rx_count;
static unsigned bits[3], value[3], last[3];
static bool measuring;
static void require(bool ok, const char *why) {
    if (!ok) throw std::runtime_error(why);
}
static void clock_one(unsigned ui) {
    dut.ui_in = ui;
    dut.clk = 0; dut.eval(); dut.clk = 1; dut.eval();
    if (!dut.rst_n) return;
    const unsigned tx = dut.uo_out >> 7;
    if (!rx_phase) {
        if (!tx) { rx_phase = 25; rx_bit = 0; rx_byte = 0; }
    } else if (!--rx_phase) {
        if (rx_bit == 9) {
            require(tx, "bad host stop"); replies.put(char(rx_byte)); ++rx_count;
        } else {
            if (!rx_bit) require(!tx, "bad host start");
            else rx_byte |= tx << (rx_bit-1);
            ++rx_bit; rx_phase = 50;
        }
    }
    unsigned rise = dut.uio_out & ~previous & 0x38;
    previous = dut.uio_out;
    if (rise) {
        require(measuring, "unexpected output before/after window");
        require((rise & dut.uio_oe) == rise, "unowned clock edge");
        for (unsigned f=0; f<3; ++f) if (rise & (8u<<f)) {
            require(!bits[f] || cycle-last[f]==4, "wrong clock pitch");
            last[f]=cycle;
            value[f]=(value[f]<<1) | ((dut.uo_out>>(3+f))&1);
            if (++bits[f]==8) {
                for (int n=0;n<4;n++) trace.put(char(cycle>>(8*n)));
                trace.put(char(3+f)); trace.put(char(value[f])); bits[f]=0;
            }
        }
    }
    ++cycle;
}
static void idle(unsigned n) { while(n--) clock_one(255); }
static void host(const char *path) {
    std::ifstream cmds(path); unsigned wait,len,count,b;
    require(cmds.good(), "missing command file");
    while (cmds >> std::dec >> wait >> len >> count) {
        idle(wait); unsigned goal = rx_count+count;
        while(len--) {
            require(bool(cmds >> std::hex >> b),"short request");
            unsigned word=(b<<1)|512;
            for(int bit=0;bit<10;bit++)
                for(int t=0;t<50;t++) clock_one(127 | (((word>>bit)&1)<<7));
        }
        for(unsigned t=0;rx_count<goal && t<50000;t++) clock_one(255);
        require(rx_count==goal,"missing host reply"); idle(100);
    }
}
int main(int argc,char**argv) try {
    Verilated::commandArgs(argc,argv);
    std::ifstream in("stimulus.bin",std::ios::binary|std::ios::ate);
    require(in.good() && in.tellg()>0 && in.tellg()<=3*16000000 && in.tellg()%3==0,"bad input");
    size_t size = size_t(in.tellg())/3;
    std::vector<unsigned char> src(3*size);
    in.seekg(0); in.read(reinterpret_cast<char*>(src.data()),src.size());
    require(bool(in),"short stimulus");
    dut.rst_n=0; dut.ena=1; dut.uio_in=255; idle(10);
    dut.rst_n=1; idle(16); host("setup.txt"); idle(40);
    cycle=0; measuring=true;
    for(size_t i=0;i<size;i++) {
        for(int bit=0;bit<10;bit++) {
            unsigned ui=248;
            for(int f=0;f<3;f++) ui |= ((((src[f*size+i]<<1)|512)>>bit)&1)<<f;
            for(int tick=0;tick<10;tick++) clock_one(ui);
        }
        if ((i+1)%16384==0) {
            trace.flush(); require(trace.good(),"trace write failed");
            std::cout << "offered=" << 3*(i+1) << " clocks=" << cycle << std::endl;
        }
    }
    idle(120000); measuring=false;
    for(auto n:bits) require(!n,"partial byte");
    host("finish.txt"); idle(1000); dut.final();
    trace.flush(); replies.flush(); require(trace.good() && replies.good(),"missing trace");
    std::cout << "CAPTURE COMPLETE bytes=" << 3*size << std::endl;
    return 0;
} catch (const std::exception& e) {std::cerr << e.what() << std::endl; return 1;}

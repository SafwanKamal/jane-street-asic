`default_nettype none

// Six-port pin router, extension-pin crossbar, and aligned-pair gang mux for
// the Tiny Tapeout aggregator (aggregator-pinmap.md sections 1.2, 1.3, 2.1,
// 2.2, and 3.2).
//
// Latency contract:
// - Inputs (ui_in[6:0], uio_in[7:0] -> eng_sense): two-clock synchronizer
//   latency (one shared two-flop synchronizer per physical pad, placed ahead
//   of the bidir_p0 / gang / extension input muxes).
// - Outputs (eng_pins, eng_oe -> uo_out[6:0], uio_out[7:0], uio_oe[7:0]):
//   one-clock output register latency at the pad boundary so combinational
//   mux select skew cannot glitch pad outputs or OE on silicon.
//
// Host pins ui[7] and uo[7] belong exclusively to host_port and are neither
// accepted nor driven by this module.
//
// Configuration register map (cfg_addr[3:0]):
//   0..5 : PORT_PIN_CFG[0..5] (reset 8'h00; bit 7 RAZ; bits 6:5 RAZ on odd
//          ports 1,3,5; gang_mode 2'b11 normalized to 2'b00 on even ports)
//   6..9 : EXT_PIN_CFG[0..3]  (reset 8'h07; e=0:ui[6], 1:uo[6], 2:uio[6],
//          3:uio[7]; unused upper bits RAZ on e=0,1)
//   10   : Status / W1C clear for sticky cfg_reject ({7'b0, cfg_reject})
module port_pins (
    input  wire        clk,
    input  wire        rst_n,

    // Six wire_engine interfaces: port k uses slice [3*k +: 3]
    input  wire [17:0] eng_pins,
    input  wire [17:0] eng_oe,
    input  wire [5:0]  eng_busy,
    output wire [17:0] eng_sense,

    // Physical pads (ui[7] and uo[7] belong to host_port)
    input  wire [6:0]  ui_in,
    input  wire [7:0]  uio_in,
    output reg  [6:0]  uo_out,
    output reg  [7:0]  uio_out,
    output reg  [7:0]  uio_oe,

    // Internal configuration register write/read port
    input  wire        cfg_we,
    input  wire [3:0]  cfg_addr,
    input  wire [7:0]  cfg_wdata,
    output reg  [7:0]  cfg_rdata,
    output reg         cfg_reject,

    // Live configuration mirror for peer modules (gang_mode, etc.)
    output wire [47:0] port_cfg,
    output wire [31:0] ext_cfg,
    output wire        event_pin
);
    // -------------------------------------------------------------------------
    // 1. Shared two-flop input synchronizers (one per physical input pad)
    // -------------------------------------------------------------------------
    reg [6:0] ui_sync1,  ui_sync2;
    // Passive event tap on the existing two-flop UI4 input synchronizer.
    assign event_pin = ui_sync2[4];
    reg [7:0] uio_sync1, uio_sync2;

    always @(posedge clk) begin
        ui_sync1  <= ui_in;
        uio_sync1 <= uio_in;
        if (!rst_n) begin
            ui_sync2  <= 7'd0;
            uio_sync2 <= 8'd0;
        end else begin
            ui_sync2  <= ui_sync1;
            uio_sync2 <= uio_sync1;
        end
    end

    // -------------------------------------------------------------------------
    // 2. Configuration registers & write-gating
    // -------------------------------------------------------------------------
    // Minimal storage: RAZ bits are tied to 0 rather than flopped.
    reg [6:0] pcfg0, pcfg2, pcfg4; // even ports: [6:5]=gang_mode, [4:0]=port bits
    reg [4:0] pcfg1, pcfg3, pcfg5; // odd ports:  [4:0]=port bits ([7:5]=0)
    reg [4:0] ecfg0;               // ui[6]:  [4:3]=role, [2:0]=owner
    reg [5:0] ecfg1;               // uo[6]:  [5]=idle, [4:3]=role, [2:0]=owner
    reg [7:0] ecfg2;               // uio[6]: [7]=hold, [6]=od, [5]=idle, [4:3]=role, [2:0]=owner
    reg [7:0] ecfg3;               // uio[7]: [7]=hold, [6]=od, [5]=idle, [4:3]=role, [2:0]=owner

    wire [7:0] p_cfg [0:5];
    assign p_cfg[0] = {1'b0,   pcfg0};
    assign p_cfg[1] = {3'b000, pcfg1};
    assign p_cfg[2] = {1'b0,   pcfg2};
    assign p_cfg[3] = {3'b000, pcfg3};
    assign p_cfg[4] = {1'b0,   pcfg4};
    assign p_cfg[5] = {3'b000, pcfg5};

    wire [7:0] e_cfg [0:3];
    assign e_cfg[0] = {3'b000, ecfg0};
    assign e_cfg[1] = {2'b00,  ecfg1};
    assign e_cfg[2] = ecfg2;
    assign e_cfg[3] = ecfg3;

    assign port_cfg = {p_cfg[5], p_cfg[4], p_cfg[3], p_cfg[2], p_cfg[1], p_cfg[0]};
    assign ext_cfg  = {e_cfg[3], e_cfg[2], e_cfg[1], e_cfg[0]};

    // Readback mux (read scalar regs directly to avoid Icarus array @* warnings)
    always @* begin
        case (cfg_addr)
            4'd0:    cfg_rdata = {1'b0,   pcfg0};
            4'd1:    cfg_rdata = {3'b000, pcfg1};
            4'd2:    cfg_rdata = {1'b0,   pcfg2};
            4'd3:    cfg_rdata = {3'b000, pcfg3};
            4'd4:    cfg_rdata = {1'b0,   pcfg4};
            4'd5:    cfg_rdata = {3'b000, pcfg5};
            4'd6:    cfg_rdata = {3'b000, ecfg0};
            4'd7:    cfg_rdata = {2'b00,  ecfg1};
            4'd8:    cfg_rdata = ecfg2;
            4'd9:    cfg_rdata = ecfg3;
            4'd10:   cfg_rdata = {7'b0, cfg_reject};
            default: cfg_rdata = 8'h00;
        endcase
    end

    // Gang mode decode per aligned pair g in {0:(0,1), 1:(2,3), 2:(4,5)}
    wire [1:0] gm [0:2];
    assign gm[0] = pcfg0[6:5];
    assign gm[1] = pcfg2[6:5];
    assign gm[2] = pcfg4[6:5];

    wire [2:0] pair_g1, pair_g2, pair_gang;
    assign pair_g1[0] = (gm[0] == 2'b01);
    assign pair_g1[1] = (gm[1] == 2'b01);
    assign pair_g1[2] = (gm[2] == 2'b01);
    assign pair_g2[0] = (gm[0] == 2'b10);
    assign pair_g2[1] = (gm[1] == 2'b10);
    assign pair_g2[2] = (gm[2] == 2'b10);
    assign pair_gang  = pair_g1 | pair_g2;

    // Normalized gang_mode for incoming writes to even PORT_PIN_CFG[a]
    wire [1:0] wdata_gm    = (cfg_wdata[6:5] == 2'b11) ? 2'b00 : cfg_wdata[6:5];
    wire       wdata_gm_en = (wdata_gm != 2'b00);

    // Helper: check if an owner code (0..5) points to a currently busy engine
    function automatic owner_is_busy;
        input [2:0] own;
        input [5:0] busy_vec;
        begin
            case (own)
                3'd0:    owner_is_busy = busy_vec[0];
                3'd1:    owner_is_busy = busy_vec[1];
                3'd2:    owner_is_busy = busy_vec[2];
                3'd3:    owner_is_busy = busy_vec[3];
                3'd4:    owner_is_busy = busy_vec[4];
                3'd5:    owner_is_busy = busy_vec[5];
                default: owner_is_busy = 1'b0;
            endcase
        end
    endfunction

    // Write-gating check (reuses cfg_rdata[2:0] for old ext owner)
    wire p_a_busy = (cfg_addr[2:1] == 2'd0) ? eng_busy[0]
                  : (cfg_addr[2:1] == 2'd1) ? eng_busy[2]
                  : eng_busy[4];
    wire p_b_busy = (cfg_addr[2:1] == 2'd0) ? eng_busy[1]
                  : (cfg_addr[2:1] == 2'd1) ? eng_busy[3]
                  : eng_busy[5];
    wire p_g_en   = (cfg_addr[2:1] == 2'd0) ? pair_gang[0]
                  : (cfg_addr[2:1] == 2'd1) ? pair_gang[1]
                  : pair_gang[2];

    wire port_blocked = cfg_addr[0]
                      ? (p_b_busy || (p_g_en && p_a_busy))
                      : (p_a_busy || ((p_g_en || wdata_gm_en) && p_b_busy));
    wire ext_blocked  = owner_is_busy(cfg_rdata[2:0], eng_busy)
                     || owner_is_busy(cfg_wdata[2:0], eng_busy);

    wire write_blocked = (cfg_addr < 4'd6)  ? port_blocked
                       : (cfg_addr < 4'd10) ? ext_blocked
                       : 1'b0;

    wire wr_accept = cfg_we && !write_blocked;

    // Shared 1-hot write enables for registers 0..10
    wire [10:0] wr_en;
    assign wr_en[0]  = wr_accept && (cfg_addr == 4'd0);
    assign wr_en[1]  = wr_accept && (cfg_addr == 4'd1);
    assign wr_en[2]  = wr_accept && (cfg_addr == 4'd2);
    assign wr_en[3]  = wr_accept && (cfg_addr == 4'd3);
    assign wr_en[4]  = wr_accept && (cfg_addr == 4'd4);
    assign wr_en[5]  = wr_accept && (cfg_addr == 4'd5);
    assign wr_en[6]  = wr_accept && (cfg_addr == 4'd6);
    assign wr_en[7]  = wr_accept && (cfg_addr == 4'd7);
    assign wr_en[8]  = wr_accept && (cfg_addr == 4'd8);
    assign wr_en[9]  = wr_accept && (cfg_addr == 4'd9);
    assign wr_en[10] = wr_accept && (cfg_addr == 4'd10);

    always @(posedge clk) begin
        if (!rst_n) begin
            pcfg0      <= 7'd0;
            pcfg1      <= 5'd0;
            pcfg2      <= 7'd0;
            pcfg3      <= 5'd0;
            pcfg4      <= 7'd0;
            pcfg5      <= 5'd0;
            ecfg0      <= 5'h07;
            ecfg1      <= 6'h07;
            ecfg2      <= 8'h07;
            ecfg3      <= 8'h07;
            cfg_reject <= 1'b0;
        end else begin
            if (wr_en[0]) pcfg0 <= {wdata_gm, cfg_wdata[4:0]};
            if (wr_en[1]) pcfg1 <= cfg_wdata[4:0];
            if (wr_en[2]) pcfg2 <= {wdata_gm, cfg_wdata[4:0]};
            if (wr_en[3]) pcfg3 <= cfg_wdata[4:0];
            if (wr_en[4]) pcfg4 <= {wdata_gm, cfg_wdata[4:0]};
            if (wr_en[5]) pcfg5 <= cfg_wdata[4:0];
            if (wr_en[6]) ecfg0 <= cfg_wdata[4:0];
            if (wr_en[7]) ecfg1 <= cfg_wdata[5:0];
            if (wr_en[8]) ecfg2 <= cfg_wdata;
            if (wr_en[9]) ecfg3 <= cfg_wdata;
            if (cfg_we && write_blocked)
                cfg_reject <= 1'b1;
            else if (wr_en[10] && cfg_wdata[0])
                cfg_reject <= 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    // 3. Engine OE masking (Mode G2 partner silencing: partner OE forced 0)
    // -------------------------------------------------------------------------
    wire [5:0] partner_silenced = {pair_g2[2], 1'b0, pair_g2[1], 1'b0, pair_g2[0], 1'b0};

    wire [2:0] ep [0:5];
    wire [2:0] eo [0:5];
    genvar k;
    generate
        for (k = 0; k < 6; k = k + 1) begin : unpack_eng
            assign ep[k] = eng_pins[3*k +: 3];
            assign eo[k] = partner_silenced[k] ? 3'b000 : eng_oe[3*k +: 3];
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 4. Native & Gang Output Muxes (uo_next[5:0], uio_out_next[5:0], uio_oe_next[5:0])
    // -------------------------------------------------------------------------
    wire [6:0] uo_next;
    wire [7:0] uio_out_next;
    wire [7:0] uio_oe_next;

    genvar g;
    generate
        for (g = 0; g < 3; g = g + 1) begin : pair_out
            localparam integer A = 2 * g;
            localparam integer B = 2 * g + 1;

            // Independent-mode native equations (Section 1.3) for port A
            wire a_bidir   = p_cfg[A][1];
            wire a_od      = p_cfg[A][2];
            wire a_hold    = p_cfg[A][3];
            wire a_idle_uo = p_cfg[A][0];
            wire a_idle_io = p_cfg[A][4];

            wire a_raw_uo_p  = a_bidir ? ep[A][1] : ep[A][0];
            wire a_raw_uo_oe = a_bidir ? eo[A][1] : eo[A][0];
            wire a_raw_io_p  = a_bidir ? ep[A][0] : ep[A][1];
            wire a_raw_io_oe = a_bidir ? eo[A][0] : eo[A][1];

            wire a_uo_nat     = a_raw_uo_oe ? a_raw_uo_p : a_idle_uo;
            wire a_io_out_nat = a_od ? 1'b0 : (a_raw_io_oe ? a_raw_io_p : a_idle_io);
            wire a_io_oe_nat  = a_od ? (a_raw_io_oe && !a_raw_io_p)
                              : (a_hold ? 1'b1 : a_raw_io_oe);

            // Independent-mode native equations (Section 1.3) for port B
            wire b_bidir   = p_cfg[B][1];
            wire b_od      = p_cfg[B][2];
            wire b_hold    = p_cfg[B][3];
            wire b_idle_uo = p_cfg[B][0];
            wire b_idle_io = p_cfg[B][4];

            wire b_raw_uo_p  = b_bidir ? ep[B][1] : ep[B][0];
            wire b_raw_uo_oe = b_bidir ? eo[B][1] : eo[B][0];
            wire b_raw_io_p  = b_bidir ? ep[B][0] : ep[B][1];
            wire b_raw_io_oe = b_bidir ? eo[B][0] : eo[B][1];

            wire b_uo_nat     = b_raw_uo_oe ? b_raw_uo_p : b_idle_uo;
            wire b_io_out_nat = b_od ? 1'b0 : (b_raw_io_oe ? b_raw_io_p : b_idle_io);
            wire b_io_oe_nat  = b_od ? (b_raw_io_oe && !b_raw_io_p)
                              : (b_hold ? 1'b1 : b_raw_io_oe);

            // Gang-mode RMII TX source (Section 3.2):
            //   G1: engine B drives {uo[A]=TXEN(p2), uo[B]=TXD0(p0), uio[B]=TXD1(p1)}
            //   G2: engine A drives {uo[A]=TXEN(p2), uo[B]=TXD0(p0), uio[B]=TXD1(p1)}
            //   Both G1 and G2: uio[A] is RXD1 input (oe=0), uio[B] hold=1 idle=0, uo idle=0.
            wire [2:0] tx_p  = pair_g1[g] ? ep[B] : ep[A];
            wire [2:0] tx_oe = pair_g1[g] ? eo[B] : eo[A];

            wire gang_uo_a     = tx_oe[2] ? tx_p[2] : 1'b0;
            wire gang_uo_b     = tx_oe[0] ? tx_p[0] : 1'b0;
            wire gang_io_out_a = 1'b0;
            wire gang_io_oe_a  = 1'b0;
            wire gang_io_out_b = tx_oe[1] ? tx_p[1] : 1'b0;
            wire gang_io_oe_b  = 1'b1;

            assign uo_next[A]      = pair_gang[g] ? gang_uo_a     : a_uo_nat;
            assign uo_next[B]      = pair_gang[g] ? gang_uo_b     : b_uo_nat;
            assign uio_out_next[A] = pair_gang[g] ? gang_io_out_a : a_io_out_nat;
            assign uio_oe_next[A]  = pair_gang[g] ? gang_io_oe_a  : a_io_oe_nat;
            assign uio_out_next[B] = pair_gang[g] ? gang_io_out_b : b_io_out_nat;
            assign uio_oe_next[B]  = pair_gang[g] ? gang_io_oe_b  : b_io_oe_nat;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 5. Extension Output Muxes (e=1: uo[6], e=2: uio[6], e=3: uio[7])
    // -------------------------------------------------------------------------
    // 6-to-1 engine select (codes 6,7 gated separately by e*_active)
    function automatic [2:0] sel_eng3_dc;
        input [2:0]  own;
        input [17:0] bus;
        begin
            if (own[2])
                sel_eng3_dc = own[0] ? bus[17:15] : bus[14:12];
            else if (own[1])
                sel_eng3_dc = own[0] ? bus[11:9]  : bus[8:6];
            else
                sel_eng3_dc = own[0] ? bus[5:3]   : bus[2:0];
        end
    endfunction

    // Role select: 00->bit 2, 01->bit 1, 10->bit 0 (11 gated by e*_active)
    function automatic sel_role_dc;
        input [1:0] role;
        input [2:0] vec;
        begin
            sel_role_dc = role[1] ? vec[0] : (role[0] ? vec[1] : vec[2]);
        end
    endfunction

    // Fast partner_silenced check (only odd ports 1, 3, 5 can be G2-silenced)
    function automatic is_silenced;
        input [2:0] own;
        input [2:0] g2;
        begin
            is_silenced = own[0] && (own[2] ? g2[2] : (own[1] ? g2[1] : g2[0]));
        end
    endfunction

    wire [17:0] eff_oe_bus = {eo[5], eo[4], eo[3], eo[2], eo[1], eo[0]};

    // e = 1: uo[6]
    wire [2:0] e1_own    = ecfg1[2:0];
    wire [1:0] e1_role   = ecfg1[4:3];
    wire       e1_idle   = ecfg1[5];
    wire       e1_active = !(e1_own[2] && e1_own[1]) && !is_silenced(e1_own, pair_g2)
                        && !(e1_role[1] && e1_role[0]);
    wire       e1_raw_p  = sel_role_dc(e1_role, sel_eng3_dc(e1_own, eng_pins));
    wire       e1_raw_oe = e1_active && sel_role_dc(e1_role, sel_eng3_dc(e1_own, eff_oe_bus));
    assign     uo_next[6] = e1_raw_oe ? e1_raw_p : e1_idle;

    // e = 2: uio[6]
    wire [2:0] e2_own    = ecfg2[2:0];
    wire [1:0] e2_role   = ecfg2[4:3];
    wire       e2_idle   = ecfg2[5];
    wire       e2_od     = ecfg2[6];
    wire       e2_hold   = ecfg2[7];
    wire       e2_active = !(e2_own[2] && e2_own[1]) && !is_silenced(e2_own, pair_g2)
                        && !(e2_role[1] && e2_role[0]);
    wire       e2_raw_p  = sel_role_dc(e2_role, sel_eng3_dc(e2_own, eng_pins));
    wire       e2_raw_oe = e2_active && sel_role_dc(e2_role, sel_eng3_dc(e2_own, eff_oe_bus));

    assign uio_out_next[6] = (!e2_active || e2_od) ? 1'b0
                           : (e2_raw_oe ? e2_raw_p : e2_idle);
    assign uio_oe_next[6]  = !e2_active ? 1'b0
                           : (e2_od ? (e2_raw_oe && !e2_raw_p)
                           : (e2_hold ? 1'b1 : e2_raw_oe));

    // e = 3: uio[7]
    wire [2:0] e3_own    = ecfg3[2:0];
    wire [1:0] e3_role   = ecfg3[4:3];
    wire       e3_idle   = ecfg3[5];
    wire       e3_od     = ecfg3[6];
    wire       e3_hold   = ecfg3[7];
    wire       e3_active = !(e3_own[2] && e3_own[1]) && !is_silenced(e3_own, pair_g2)
                        && !(e3_role[1] && e3_role[0]);
    wire       e3_raw_p  = sel_role_dc(e3_role, sel_eng3_dc(e3_own, eng_pins));
    wire       e3_raw_oe = e3_active && sel_role_dc(e3_role, sel_eng3_dc(e3_own, eff_oe_bus));

    assign uio_out_next[7] = (!e3_active || e3_od) ? 1'b0
                           : (e3_raw_oe ? e3_raw_p : e3_idle);
    assign uio_oe_next[7]  = !e3_active ? 1'b0
                           : (e3_od ? (e3_raw_oe && !e3_raw_p)
                           : (e3_hold ? 1'b1 : e3_raw_oe));

    // -------------------------------------------------------------------------
    // 6. Pad-Boundary Output Registers (one-clock latency, OD-safe on cfg write)
    // -------------------------------------------------------------------------
    // Release uio[j] to safe Hi-Z (oe=0, out=0) on any accepted config write
    // that enables open-drain on uio[j] (or exits gang mode into an OD port),
    // preventing a 1-clock stale push-pull high from overlapping od==1.
    wire [7:0] od_clear;
    assign od_clear[0] = wr_en[0] && cfg_wdata[2];
    assign od_clear[1] = (wr_en[1] && cfg_wdata[2]) || (wr_en[0] && !wdata_gm_en && pcfg1[2]);
    assign od_clear[2] = wr_en[2] && cfg_wdata[2];
    assign od_clear[3] = (wr_en[3] && cfg_wdata[2]) || (wr_en[2] && !wdata_gm_en && pcfg3[2]);
    assign od_clear[4] = wr_en[4] && cfg_wdata[2];
    assign od_clear[5] = (wr_en[5] && cfg_wdata[2]) || (wr_en[4] && !wdata_gm_en && pcfg5[2]);
    assign od_clear[6] = wr_en[8] && cfg_wdata[6];
    assign od_clear[7] = wr_en[9] && cfg_wdata[6];

    always @(posedge clk) begin
        if (!rst_n) begin
            uo_out  <= 7'd0;
            uio_out <= 8'd0;
            uio_oe  <= 8'd0;
        end else begin
            uo_out  <= uo_next;
            uio_out <= uio_out_next & ~od_clear;
            uio_oe  <= uio_oe_next  & ~od_clear;
        end
    end

    // -------------------------------------------------------------------------
    // 7. Input Routing (eng_sense[3*k +: 3]) with Deterministic Priority:
    //    uio[7] > uio[6] > ui[6] > gang_input > native_port_k
    // -------------------------------------------------------------------------
    wire [2:0] e0_own  = ecfg0[2:0];
    wire [1:0] e0_role = ecfg0[4:3];

    // Hoisted extension input role decodes (shared across all 6 ports)
    wire e0_r0 = (e0_role == 2'b00);
    wire e0_r1 = (e0_role == 2'b01);
    wire e0_r2 = (e0_role == 2'b10);

    wire e2_r0 = (e2_role == 2'b10);
    wire e2_r1 = e2_role[0]; // 2'b01 or 2'b11
    wire e2_r2 = (e2_role == 2'b00) && !uio_oe[6];

    wire e3_r0 = (e3_role == 2'b10);
    wire e3_r1 = e3_role[0]; // 2'b01 or 2'b11
    wire e3_r2 = (e3_role == 2'b00) && !uio_oe[7];

    wire [2:0] base_s [0:5];
    generate
        for (g = 0; g < 3; g = g + 1) begin : pair_in
            localparam integer A = 2 * g;
            localparam integer B = 2 * g + 1;

            // Independent native inputs (Section 1.2)
            wire a_nat_s0 = p_cfg[A][1] ? uio_sync2[A] : ui_sync2[A];
            wire a_nat_s1 = p_cfg[A][1] ? ui_sync2[A]  : uio_sync2[A];
            wire b_nat_s0 = p_cfg[B][1] ? uio_sync2[B] : ui_sync2[B];
            wire b_nat_s1 = p_cfg[B][1] ? ui_sync2[B]  : uio_sync2[B];

            // Gang inputs (Section 3.2):
            //   eng[A]: sense[0]=ui[B] (RXD0), sense[1]=uio[A] (RXD1), sense[2]=ui[A] (CRS_DV)
            //   eng[B]: 3'b000 (TX-only in G1, halted in G2)
            assign base_s[A] = pair_gang[g] ? {ui_sync2[A], uio_sync2[A], ui_sync2[B]}
                                            : {1'b0, a_nat_s1, a_nat_s0};
            assign base_s[B] = pair_gang[g] ? 3'b000
                                            : {1'b0, b_nat_s1, b_nat_s0};
        end
    endgenerate

    generate
        for (k = 0; k < 6; k = k + 1) begin : ext_in_mux
            localparam [2:0] K3 = k;

            wire e0_own_k = (e0_own == K3);
            wire e2_own_k = (e2_own == K3);
            wire e3_own_k = (e3_own == K3);

            wire [2:0] s_raw;
            assign s_raw[0] = (e3_own_k && e3_r0) ? uio_sync2[7]
                            : (e2_own_k && e2_r0) ? uio_sync2[6]
                            : (e0_own_k && e0_r0) ? ui_sync2[6]
                            : base_s[k][0];

            assign s_raw[1] = (e3_own_k && e3_r1) ? uio_sync2[7]
                            : (e2_own_k && e2_r1) ? uio_sync2[6]
                            : (e0_own_k && e0_r1) ? ui_sync2[6]
                            : base_s[k][1];

            assign s_raw[2] = (e3_own_k && e3_r2) ? uio_sync2[7]
                            : (e2_own_k && e2_r2) ? uio_sync2[6]
                            : (e0_own_k && e0_r2) ? ui_sync2[6]
                            : base_s[k][2];

            assign eng_sense[3*k +: 3] = partner_silenced[k] ? 3'b000 : s_raw;
        end
    endgenerate

`ifdef PORT_PINS_FORMAL
    `include "formal/port_pins_properties.vh"
`endif
endmodule
`default_nettype wire

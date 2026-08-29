//
// This file is part of lambda-dram, an Amaranth port of LiteDRAM.
//
// SPDX-License-Identifier: BSD-2-Clause
//
// Simulation wrapper: lambda-dram core (controller + DFII + SimDDR3PHY) wired
// to the Micron DDR3 behavioral model with tristate glue.

`timescale 1ps / 1ps

module tb_top (
    input  wire        clk,
    input  wire        rst,

    // CSR bus (DFI injector, for DRAM initialization)
    input  wire [9:0]  csr_addr,
    input  wire [31:0] csr_wdata,
    input  wire        csr_wstb,
    output wire [31:0] csr_rdata,
    input  wire        csr_rstb,

    // Native user port
    input  wire         uc_valid,
    output wire         uc_ready,
    input  wire         uc_we,
    input  wire [22:0]  uc_addr,
    input  wire         uw_valid,
    output wire         uw_ready,
    input  wire [127:0] uw_data,
    input  wire [15:0]  uw_we,
    output wire         ur_valid,
    input  wire         ur_ready,
    output wire [127:0] ur_data
);

    // sys16x clock: 16x the sys clock (625 ps at 100 MHz sys), with a 200 ps
    // offset so its edges strictly follow the sys clock edges (required by
    // the PHY alignment logic). The sys clock must start its first rising
    // edge at t=0 with a 10 ns period.
    reg sys16x_clk = 0;
    initial begin
        #200;
        forever begin
            sys16x_clk = 1;
            #312;
            sys16x_clk = 0;
            #313;
        end
    end

    // DDR3 pads
    wire        ddram_ck;
    wire        ddram_ck_n;
    wire        ddram_reset_n;
    wire        ddram_cke;
    wire        ddram_odt;
    wire        ddram_cs_n;
    wire        ddram_ras_n;
    wire        ddram_cas_n;
    wire        ddram_we_n;
    wire [2:0]  ddram_ba;
    wire [12:0] ddram_a;
    wire [15:0] ddram_dq_o;
    wire        ddram_dq_oe;
    wire [15:0] ddram_dq_i;
    wire        ddram_dqs_o;
    wire        ddram_dqs_oe;
    wire [1:0]  ddram_dm_o;

    sim_core core (
        .clk       (clk),
        .rst       (rst),
        .sys16x_clk(sys16x_clk),

        .csr_addr  (csr_addr),
        .csr_wdata (csr_wdata),
        .csr_wstb  (csr_wstb),
        .csr_rdata (csr_rdata),
        .csr_rstb  (csr_rstb),

        .uc_valid  (uc_valid),
        .uc_ready  (uc_ready),
        .uc_we     (uc_we),
        .uc_addr   (uc_addr),
        .uw_valid  (uw_valid),
        .uw_ready  (uw_ready),
        .uw_data   (uw_data),
        .uw_we     (uw_we),
        .ur_valid  (ur_valid),
        .ur_ready  (ur_ready),
        .ur_data   (ur_data),

        .ddram_ck     (ddram_ck),
        .ddram_ck_n   (ddram_ck_n),
        .ddram_reset_n(ddram_reset_n),
        .ddram_cke    (ddram_cke),
        .ddram_odt    (ddram_odt),
        .ddram_cs_n   (ddram_cs_n),
        .ddram_ras_n  (ddram_ras_n),
        .ddram_cas_n  (ddram_cas_n),
        .ddram_we_n   (ddram_we_n),
        .ddram_ba     (ddram_ba),
        .ddram_a      (ddram_a),
        .ddram_dq_o   (ddram_dq_o),
        .ddram_dq_oe  (ddram_dq_oe),
        .ddram_dq_i   (ddram_dq_i),
        .ddram_dqs_o  (ddram_dqs_o),
        .ddram_dqs_oe (ddram_dqs_oe),
        .ddram_dm_o   (ddram_dm_o)
    );

    // Tristate glue
    wire [15:0] dq;
    wire [1:0]  dqs;
    wire [1:0]  dqs_n;
    wire [1:0]  dm_tdqs;

    assign dq      = ddram_dq_oe  ? ddram_dq_o        : 16'hzzzz;
    assign dqs     = ddram_dqs_oe ? {2{ ddram_dqs_o}} : 2'bzz;
    assign dqs_n   = ddram_dqs_oe ? {2{~ddram_dqs_o}} : 2'bzz;
    assign dm_tdqs = ddram_dq_oe  ? ddram_dm_o        : 2'b00;
    assign ddram_dq_i = dq;

    // Micron DDR3 model (den1024Mb / x16 / sg25 selected via defines)
    ddr3 dram (
        .rst_n  (ddram_reset_n),
        .ck     (ddram_ck),
        .ck_n   (ddram_ck_n),
        .cke    (ddram_cke),
        .cs_n   (ddram_cs_n),
        .ras_n  (ddram_ras_n),
        .cas_n  (ddram_cas_n),
        .we_n   (ddram_we_n),
        .dm_tdqs(dm_tdqs),
        .ba     (ddram_ba),
        .addr   (ddram_a),
        .dq     (dq),
        .dqs    (dqs),
        .dqs_n  (dqs_n),
        .tdqs_n (),
        .odt    (ddram_odt)
    );

endmodule

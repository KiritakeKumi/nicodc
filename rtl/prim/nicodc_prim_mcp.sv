// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_prim_mcp.sv
// Multi-Cycle Path (MCP) closed-loop toggle-ack synchronizer for multi-bit buses across
// asynchronous clock domains.
//
// Protocol:
//   - Source domain asserts src_send with src_data while src_ready == 1.
//   - On posedge src_clk when (src_send && src_ready), src_data is latched into src_data_hold,
//     src_req_tog toggles, and src_ready immediately deasserts until the destination acknowledges.
//   - Destination synchronizes src_req_tog via nicodc_prim_sync, captures the stable src_data_hold
//     into dst_data, pulses dst_valid for 1 dst_clk cycle, and toggles dst_ack_tog.
//   - Source synchronizes dst_ack_tog via nicodc_prim_sync; once src_ack_sync == src_req_tog,
//     src_ready reasserts for the next transfer. Back-to-back sends are safely serialized with
//     zero data tearing.

module nicodc_prim_mcp #(
    parameter int               WIDTH   = 32,
    parameter logic [WIDTH-1:0] RST_VAL = '0
) (
    input  logic             src_clk,
    input  logic             src_rst_n,
    input  logic             src_send,
    input  logic [WIDTH-1:0] src_data,
    output logic             src_ready,

    input  logic             dst_clk,
    input  logic             dst_rst_n,
    output logic             dst_valid,
    output logic [WIDTH-1:0] dst_data
);

    // -------------------------------------------------------------------------
    // Source Domain
    // -------------------------------------------------------------------------
    logic             src_req_tog;
    logic [WIDTH-1:0] src_data_hold;
    logic             src_ack_sync;
    logic             dst_ack_tog;

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_sync_ack_to_src (
        .clk   (src_clk),
        .rst_n (src_rst_n),
        .d     (dst_ack_tog),
        .q     (src_ack_sync)
    );

    assign src_ready = (src_req_tog == src_ack_sync);

    always_ff @(posedge src_clk or negedge src_rst_n) begin
        if (!src_rst_n) begin
            src_req_tog   <= 1'b0;
            src_data_hold <= RST_VAL;
        end else if (src_send && src_ready) begin
            src_req_tog   <= ~src_req_tog;
            src_data_hold <= src_data;
        end
    end

    // -------------------------------------------------------------------------
    // Destination Domain
    // -------------------------------------------------------------------------
    logic             dst_req_sync;
    logic             dst_valid_r;
    logic [WIDTH-1:0] dst_data_r;

    nicodc_prim_sync #(
        .STAGES  (2),
        .WIDTH   (1),
        .RST_VAL (1'b0)
    ) u_sync_req_to_dst (
        .clk   (dst_clk),
        .rst_n (dst_rst_n),
        .d     (src_req_tog),
        .q     (dst_req_sync)
    );

    wire dst_req_pulse = (dst_req_sync ^ dst_ack_tog);

    always_ff @(posedge dst_clk or negedge dst_rst_n) begin
        if (!dst_rst_n) begin
            dst_ack_tog <= 1'b0;
            dst_valid_r <= 1'b0;
            dst_data_r  <= RST_VAL;
        end else begin
            dst_valid_r <= dst_req_pulse;
            if (dst_req_pulse) begin
                dst_ack_tog <= dst_req_sync;
                dst_data_r  <= src_data_hold;
            end
        end
    end

    assign dst_valid = dst_valid_r;
    assign dst_data  = dst_data_r;

endmodule

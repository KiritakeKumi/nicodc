// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_avmm_to_axil.sv
// Synchronous 32-bit Avalon-MM slave to 32-bit AXI4-Lite master bridge.
// Designed for Intel Arria 10 PCIe BAR2 / Platform Designer CSR interconnect
// connecting directly to nicodc_core's 16-bit byte-addressed AXI4-Lite slave.
//
// Features:
//   - 100% registered outputs on both Avalon-MM and AXI4-Lite sides (zero comb loops)
//   - Asserts avm_waitrequest during reset and while any AXI transaction is in flight
//   - Cleanly handles back-to-back reads, back-to-back writes, and mixed traffic
//   - 1-cycle pipelined avm_readdatavalid pulse upon AXI R handshake

module nicodc_avmm_to_axil (
    input  logic        clk,
    input  logic        rst_n,

    // ---- 32-bit Avalon-MM Slave (16-bit BYTE address) ----
    input  logic [15:0] avm_addr,
    input  logic        avm_read,
    input  logic        avm_write,
    input  logic [31:0] avm_writedata,
    input  logic [3:0]  avm_byteenable,
    output logic [31:0] avm_readdata,
    output logic        avm_readdatavalid,
    output logic        avm_waitrequest,

    // ---- 32-bit AXI4-Lite Master (16-bit BYTE address) ----
    output logic        m_axil_awvalid,
    input  logic        m_axil_awready,
    output logic [15:0] m_axil_awaddr,
    output logic        m_axil_wvalid,
    input  logic        m_axil_wready,
    output logic [31:0] m_axil_wdata,
    output logic [3:0]  m_axil_wstrb,
    input  logic        m_axil_bvalid,
    output logic        m_axil_bready,
    input  logic [1:0]  m_axil_bresp,
    output logic        m_axil_arvalid,
    input  logic        m_axil_arready,
    output logic [15:0] m_axil_araddr,
    input  logic        m_axil_rvalid,
    output logic        m_axil_rready,
    input  logic [31:0] m_axil_rdata,
    input  logic [1:0]  m_axil_rresp
);

    typedef enum logic [1:0] {
        ST_RST  = 2'd0,
        ST_IDLE = 2'd1,
        ST_WR   = 2'd2,
        ST_RD   = 2'd3
    } state_t;

    state_t st;

    // Purely state-derived outputs: zero combinational paths between interfaces
    assign avm_waitrequest = (st != ST_IDLE);
    assign m_axil_bready   = (st == ST_WR);
    assign m_axil_rready   = (st == ST_RD);

    // Absorb AXI response status cleanly for strict lint
    logic unused_resp;
    assign unused_resp = &{1'b0, m_axil_bresp, m_axil_rresp};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st                <= ST_RST;
            m_axil_awvalid    <= 1'b0;
            m_axil_awaddr     <= 16'd0;
            m_axil_wvalid     <= 1'b0;
            m_axil_wdata      <= 32'd0;
            m_axil_wstrb      <= 4'd0;
            m_axil_arvalid    <= 1'b0;
            m_axil_araddr     <= 16'd0;
            avm_readdata      <= 32'd0;
            avm_readdatavalid <= 1'b0;
        end else begin
            // Default: readdatavalid is a single-cycle pulse
            avm_readdatavalid <= 1'b0;

            case (st)
                ST_RST: begin
                    st <= ST_IDLE;
                end

                ST_IDLE: begin
                    if (avm_write) begin
                        m_axil_awvalid <= 1'b1;
                        m_axil_awaddr  <= avm_addr;
                        m_axil_wvalid  <= 1'b1;
                        m_axil_wdata   <= avm_writedata;
                        m_axil_wstrb   <= avm_byteenable;
                        st             <= ST_WR;
                    end else if (avm_read) begin
                        m_axil_arvalid <= 1'b1;
                        m_axil_araddr  <= avm_addr;
                        st             <= ST_RD;
                    end
                end

                ST_WR: begin
                    if (m_axil_awvalid && m_axil_awready) begin
                        m_axil_awvalid <= 1'b0;
                    end
                    if (m_axil_wvalid && m_axil_wready) begin
                        m_axil_wvalid <= 1'b0;
                    end
                    if (m_axil_bvalid && m_axil_bready) begin
                        m_axil_awvalid <= 1'b0;
                        m_axil_wvalid  <= 1'b0;
                        st             <= ST_IDLE;
                    end
                end

                ST_RD: begin
                    if (m_axil_arvalid && m_axil_arready) begin
                        m_axil_arvalid <= 1'b0;
                    end
                    if (m_axil_rvalid && m_axil_rready) begin
                        m_axil_arvalid    <= 1'b0;
                        avm_readdata      <= m_axil_rdata;
                        avm_readdatavalid <= 1'b1;
                        st                <= ST_IDLE;
                    end
                end

                default: begin
                    st <= ST_IDLE;
                end
            endcase
        end
    end

endmodule

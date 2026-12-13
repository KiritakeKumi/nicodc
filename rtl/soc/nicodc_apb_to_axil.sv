// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc_apb_to_axil.sv
// Zero-wait-overhead APB3/APB4 slave (32-bit data, 16-bit byte addr) to AXI4-Lite master bridge.
//
// Features:
//   - Launches AXI4-Lite AW+W or AR right during the APB Setup phase (psel && !penable),
//     allowing fast AXI4-Lite slaves (such as nicodc_regfile) to finish in 2 APB cycles
//     (0 wait states, 100% peak APB3 bandwidth).
//   - Fully compliant with AXI4-Lite valid/ready rules:
//       * m_axil_*valid never depends combinationally on m_axil_*ready.
//       * m_axil_bready / m_axil_rready are held low during APB Setup and only asserted
//         during APB Access once address/write handshakes have completed.
//   - Handles staggered AWREADY / WREADY, multi-cycle slave stalls, back-to-back transfers,
//     byte write strobes (pstrb, defaulting to 4'hF for pure APB3 masters), and SLVERR/DECERR
//     propagation onto pslverr.

module nicodc_apb_to_axil #(
    parameter int ADDR_W = 16,
    parameter int DATA_W = 32
) (
    input  logic                  clk,
    input  logic                  rst_n,

    // ---- APB3 / APB4 Slave Interface ----
    input  logic [ADDR_W-1:0]     paddr,
    input  logic                  psel,
    input  logic                  penable,
    input  logic                  pwrite,
    input  logic [DATA_W-1:0]     pwdata,
    input  logic [(DATA_W/8)-1:0] pstrb = {(DATA_W/8){1'b1}},
    output logic [DATA_W-1:0]     prdata,
    output logic                  pready,
    output logic                  pslverr,

    // ---- AXI4-Lite Master Interface ----
    output logic                  m_axil_awvalid,
    input  logic                  m_axil_awready,
    output logic [ADDR_W-1:0]     m_axil_awaddr,
    output logic                  m_axil_wvalid,
    input  logic                  m_axil_wready,
    output logic [DATA_W-1:0]     m_axil_wdata,
    output logic [(DATA_W/8)-1:0] m_axil_wstrb,
    input  logic                  m_axil_bvalid,
    output logic                  m_axil_bready,
    input  logic [1:0]            m_axil_bresp,
    output logic                  m_axil_arvalid,
    input  logic                  m_axil_arready,
    output logic [ADDR_W-1:0]     m_axil_araddr,
    input  logic                  m_axil_rvalid,
    output logic                  m_axil_rready,
    input  logic [DATA_W-1:0]     m_axil_rdata,
    input  logic [1:0]            m_axil_rresp
);

    typedef enum logic [1:0] {
        ST_IDLE = 2'd0,
        ST_WR   = 2'd1,
        ST_RD   = 2'd2
    } state_t;

    state_t                st;
    logic [ADDR_W-1:0]     addr_q;
    logic [DATA_W-1:0]     wdata_q;
    logic [(DATA_W/8)-1:0] wstrb_q;
    logic                  aw_done;
    logic                  w_done;
    logic                  ar_done;

    wire setup_fire = (st == ST_IDLE) && psel && !penable;
    wire setup_wr   = setup_fire && pwrite;
    wire setup_rd   = setup_fire && !pwrite;

    always_comb begin
        m_axil_awvalid = 1'b0;
        m_axil_awaddr  = addr_q;
        m_axil_wvalid  = 1'b0;
        m_axil_wdata   = wdata_q;
        m_axil_wstrb   = wstrb_q;
        m_axil_bready  = 1'b0;

        m_axil_arvalid = 1'b0;
        m_axil_araddr  = addr_q;
        m_axil_rready  = 1'b0;

        pready         = 1'b0;
        prdata         = {DATA_W{1'b0}};
        pslverr        = 1'b0;

        case (st)
            ST_IDLE: begin
                if (setup_wr) begin
                    m_axil_awvalid = 1'b1;
                    m_axil_awaddr  = paddr;
                    m_axil_wvalid  = 1'b1;
                    m_axil_wdata   = pwdata;
                    m_axil_wstrb   = pstrb;
                end else if (setup_rd) begin
                    m_axil_arvalid = 1'b1;
                    m_axil_araddr  = paddr;
                end
            end

            ST_WR: begin
                m_axil_awvalid = !aw_done;
                m_axil_awaddr  = addr_q;
                m_axil_wvalid  = !w_done;
                m_axil_wdata   = wdata_q;
                m_axil_wstrb   = wstrb_q;
                m_axil_bready  = aw_done && w_done;

                pready         = aw_done && w_done && m_axil_bvalid;
                pslverr        = (m_axil_bresp != 2'b00);
            end

            ST_RD: begin
                m_axil_arvalid = !ar_done;
                m_axil_araddr  = addr_q;
                m_axil_rready  = ar_done;

                pready         = ar_done && m_axil_rvalid;
                prdata         = m_axil_rdata;
                pslverr        = (m_axil_rresp != 2'b00);
            end

            default: begin
                // Safe idle defaults above
            end
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st      <= ST_IDLE;
            addr_q  <= {ADDR_W{1'b0}};
            wdata_q <= {DATA_W{1'b0}};
            wstrb_q <= {(DATA_W/8){1'b1}};
            aw_done <= 1'b0;
            w_done  <= 1'b0;
            ar_done <= 1'b0;
        end else begin
            case (st)
                ST_IDLE: begin
                    if (setup_wr) begin
                        addr_q  <= paddr;
                        wdata_q <= pwdata;
                        wstrb_q <= pstrb;
                        aw_done <= m_axil_awready;
                        w_done  <= m_axil_wready;
                        st      <= ST_WR;
                    end else if (setup_rd) begin
                        addr_q  <= paddr;
                        ar_done <= m_axil_arready;
                        st      <= ST_RD;
                    end
                end

                ST_WR: begin
                    if (!aw_done && m_axil_awready) begin
                        aw_done <= 1'b1;
                    end
                    if (!w_done && m_axil_wready) begin
                        w_done <= 1'b1;
                    end
                    if (aw_done && w_done && m_axil_bvalid) begin
                        aw_done <= 1'b0;
                        w_done  <= 1'b0;
                        st      <= ST_IDLE;
                    end
                end

                ST_RD: begin
                    if (!ar_done && m_axil_arready) begin
                        ar_done <= 1'b1;
                    end
                    if (ar_done && m_axil_rvalid) begin
                        ar_done <= 1'b0;
                        st      <= ST_IDLE;
                    end
                end

                default: begin
                    st      <= ST_IDLE;
                    aw_done <= 1'b0;
                    w_done  <= 1'b0;
                    ar_done <= 1'b0;
                end
            endcase
        end
    end

endmodule

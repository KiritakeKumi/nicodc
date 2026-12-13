// SPDX-License-Identifier: CERN-OHL-S-2.0 OR LicenseRef-NICOWORKS-Commercial
// Copyright (c) 2026 Kiritake Kumi

// nicodc parameterized N-to-1 64-bit AXI4 Read Arbiter
// Supports urgent ARQoS[3] priority, round-robin fairness, multiple bursts in flight,
// and true RID-based out-of-order / beat-interleaved R-channel routing across masters.

module nicodc_axi_rd_arb #(
  parameter int N               = 4,
  parameter int MAX_OUTSTANDING = 8,
  parameter int ID_W            = (N > 1) ? $clog2(N) : 1
) (
  input  logic                    clk,
  input  logic                    rst_n,

  // N Slave-facing ports (from plane fetch masters)
  input  logic [N-1:0]            s_arvalid,
  output logic [N-1:0]            s_arready,
  input  logic [N-1:0][47:0]      s_araddr,
  input  logic [N-1:0][7:0]       s_arlen,
  input  logic [N-1:0][2:0]       s_arsize,
  input  logic [N-1:0][1:0]       s_arburst,
  input  logic [N-1:0][3:0]       s_arqos,

  output logic [N-1:0]            s_rvalid,
  input  logic [N-1:0]            s_rready,
  output logic [N-1:0][63:0]      s_rdata,
  output logic [N-1:0]            s_rlast,
  output logic [N-1:0][1:0]       s_rresp,

  // 1 Master-facing port (to memory interconnect / DDR)
  output logic                    m_arvalid,
  input  logic                    m_arready,
  output logic [ID_W-1:0]         m_arid,
  output logic [47:0]             m_araddr,
  output logic [7:0]              m_arlen,
  output logic [2:0]              m_arsize,
  output logic [1:0]              m_arburst,
  output logic [3:0]              m_arqos,

  input  logic                    m_rvalid,
  output logic                    m_rready,
  input  logic [ID_W-1:0]         m_rid,
  input  logic [63:0]             m_rdata,
  input  logic                    m_rlast,
  input  logic [1:0]              m_rresp
);

  localparam int CNT_W = $clog2(MAX_OUTSTANDING + 1);
  localparam logic [CNT_W-1:0] CNT_MAX = CNT_W'(MAX_OUTSTANDING);
  localparam logic [CNT_W-1:0] CNT_ONE = CNT_W'(1);

  // Per-master and total outstanding burst trackers
  logic [CNT_W-1:0] out_cnt [0:N-1];
  logic [CNT_W-1:0] total_out;

  wire arb_full = (total_out == CNT_MAX);

  // Round-robin pointer
  logic [ID_W-1:0] rr_ptr;

  // Urgent priority (ARQOS[3]) + round-robin selection on AR channel
  logic [N-1:0]    elig_req;
  logic [N-1:0]    urgent_req;
  logic            any_urgent;
  logic [N-1:0]    cand_req;
  logic            any_cand;
  logic [ID_W-1:0] grant_idx;

  always_comb begin
    logic [ID_W:0] sum_idx;
    for (int i = 0; i < N; i++) begin
      elig_req[i]   = s_arvalid[i] && (out_cnt[i] < CNT_MAX);
      urgent_req[i] = elig_req[i]  && s_arqos[i][3]; // arqos >= 8 is urgent
    end
    any_urgent = |urgent_req;
    cand_req   = any_urgent ? urgent_req : elig_req;
    any_cand   = |cand_req;

    grant_idx = rr_ptr;
    sum_idx   = {(ID_W+1){1'b0}};
    for (int offset = N - 1; offset >= 0; offset--) begin
      sum_idx = {1'b0, rr_ptr} + offset[ID_W:0];
      if (sum_idx >= N[ID_W:0]) begin
        sum_idx = sum_idx - N[ID_W:0];
      end
      if (cand_req[sum_idx[ID_W-1:0]]) begin
        grant_idx = sum_idx[ID_W-1:0];
      end
    end
  end

  // AR channel acceptance into 1-stage registered output
  logic ar_can_load;
  logic ar_accept;
  assign ar_can_load = (!m_arvalid || m_arready) && !arb_full;
  assign ar_accept   = ar_can_load && any_cand;

  always_comb begin
    s_arready = {N{1'b0}};
    if (ar_accept) begin
      s_arready[grant_idx] = 1'b1;
    end
  end

  // R channel: true RID-based routing (supports arbitrary OOO and beat interleaving)
  logic rid_ok;
  logic m_rready_mux;
  logic r_last_fire;

  always_comb begin
    rid_ok       = 1'b0;
    m_rready_mux = 1'b0;
    for (int i = 0; i < N; i++) begin
      if (m_rid == i[ID_W-1:0]) begin
        if (out_cnt[i] != {CNT_W{1'b0}}) begin
          rid_ok       = 1'b1;
          m_rready_mux = s_rready[i];
        end
      end
    end

    m_rready = m_rready_mux;

    for (int i = 0; i < N; i++) begin
      s_rvalid[i] = (rid_ok && (m_rid == i[ID_W-1:0])) ? m_rvalid : 1'b0;
      s_rdata[i]  = m_rdata;
      s_rlast[i]  = m_rlast;
      s_rresp[i]  = m_rresp;
    end
  end

  assign r_last_fire = rid_ok && m_rvalid && m_rready && m_rlast;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      m_arvalid <= 1'b0;
      m_arid    <= {ID_W{1'b0}};
      m_araddr  <= 48'd0;
      m_arlen   <= 8'd0;
      m_arsize  <= 3'd0;
      m_arburst <= 2'd0;
      m_arqos   <= 4'd0;
      rr_ptr    <= {ID_W{1'b0}};
      total_out <= {CNT_W{1'b0}};
      for (int i = 0; i < N; i++) begin
        out_cnt[i] <= {CNT_W{1'b0}};
      end
    end else begin
      // AR output register
      if (ar_accept) begin
        m_arvalid <= 1'b1;
        m_arid    <= grant_idx;
        m_araddr  <= s_araddr[grant_idx];
        m_arlen   <= s_arlen[grant_idx];
        m_arsize  <= s_arsize[grant_idx];
        m_arburst <= s_arburst[grant_idx];
        m_arqos   <= s_arqos[grant_idx];
        if (int'(grant_idx) == (N - 1)) begin
          rr_ptr <= {ID_W{1'b0}};
        end else begin
          rr_ptr <= grant_idx + ID_W'(1);
        end
      end else if (m_arvalid && m_arready) begin
        m_arvalid <= 1'b0;
      end

      // Per-master outstanding burst counters (independent increment/decrement per ID)
      for (int i = 0; i < N; i++) begin
        logic inc_i, dec_i;
        inc_i = ar_accept   && (grant_idx == i[ID_W-1:0]);
        dec_i = r_last_fire && (m_rid     == i[ID_W-1:0]);
        case ({inc_i, dec_i})
          2'b10:   out_cnt[i] <= out_cnt[i] + CNT_ONE;
          2'b01:   out_cnt[i] <= out_cnt[i] - CNT_ONE;
          default: ;
        endcase
      end

      // Total outstanding burst counter
      case ({ar_accept, r_last_fire})
        2'b10:   total_out <= total_out + CNT_ONE;
        2'b01:   total_out <= total_out - CNT_ONE;
        default: ;
      endcase
    end
  end

endmodule

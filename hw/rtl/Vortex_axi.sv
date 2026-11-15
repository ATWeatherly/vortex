// Copyright © 2019-2023
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

`include "VX_define.vh"

module Vortex_axi import VX_gpu_pkg::*; #(
    parameter AXI_DATA_WIDTH = VX_MEM_DATA_WIDTH,
    parameter AXI_ADDR_WIDTH = `VX_CFG_MEM_ADDR_WIDTH,
    parameter AXI_TID_WIDTH  = VX_MEM_TAG_WIDTH,
    parameter AXI_NUM_BANKS  = 1
)(
    `SCOPE_IO_DECL

    // Clock
    input  wire                         clk,
    input  wire                         reset,

    // AXI write request address channel
    output wire                         m_axi_awvalid [AXI_NUM_BANKS],
    input wire                          m_axi_awready [AXI_NUM_BANKS],
    output wire [AXI_ADDR_WIDTH-1:0]    m_axi_awaddr [AXI_NUM_BANKS],
    output wire [AXI_TID_WIDTH-1:0]     m_axi_awid [AXI_NUM_BANKS],
    output wire [7:0]                   m_axi_awlen [AXI_NUM_BANKS],
    output wire [2:0]                   m_axi_awsize [AXI_NUM_BANKS],
    output wire [1:0]                   m_axi_awburst [AXI_NUM_BANKS],
    output wire [1:0]                   m_axi_awlock [AXI_NUM_BANKS],
    output wire [3:0]                   m_axi_awcache [AXI_NUM_BANKS],
    output wire [2:0]                   m_axi_awprot [AXI_NUM_BANKS],
    output wire [3:0]                   m_axi_awqos [AXI_NUM_BANKS],
    output wire [3:0]                   m_axi_awregion [AXI_NUM_BANKS],

    // AXI write request data channel
    output wire                         m_axi_wvalid [AXI_NUM_BANKS],
    input wire                          m_axi_wready [AXI_NUM_BANKS],
    output wire [AXI_DATA_WIDTH-1:0]    m_axi_wdata [AXI_NUM_BANKS],
    output wire [AXI_DATA_WIDTH/8-1:0]  m_axi_wstrb [AXI_NUM_BANKS],
    output wire                         m_axi_wlast [AXI_NUM_BANKS],

    // AXI write response channel
    input wire                          m_axi_bvalid [AXI_NUM_BANKS],
    output wire                         m_axi_bready [AXI_NUM_BANKS],
    input wire [AXI_TID_WIDTH-1:0]      m_axi_bid [AXI_NUM_BANKS],
    input wire [1:0]                    m_axi_bresp [AXI_NUM_BANKS],

    // AXI read request channel
    output wire                         m_axi_arvalid [AXI_NUM_BANKS],
    input wire                          m_axi_arready [AXI_NUM_BANKS],
    output wire [AXI_ADDR_WIDTH-1:0]    m_axi_araddr [AXI_NUM_BANKS],
    output wire [AXI_TID_WIDTH-1:0]     m_axi_arid [AXI_NUM_BANKS],
    output wire [7:0]                   m_axi_arlen [AXI_NUM_BANKS],
    output wire [2:0]                   m_axi_arsize [AXI_NUM_BANKS],
    output wire [1:0]                   m_axi_arburst [AXI_NUM_BANKS],
    output wire [1:0]                   m_axi_arlock [AXI_NUM_BANKS],
    output wire [3:0]                   m_axi_arcache [AXI_NUM_BANKS],
    output wire [2:0]                   m_axi_arprot [AXI_NUM_BANKS],
    output wire [3:0]                   m_axi_arqos [AXI_NUM_BANKS],
    output wire [3:0]                   m_axi_arregion [AXI_NUM_BANKS],

    // AXI read response channel
    input wire                          m_axi_rvalid [AXI_NUM_BANKS],
    output wire                         m_axi_rready [AXI_NUM_BANKS],
    input wire [AXI_DATA_WIDTH-1:0]     m_axi_rdata [AXI_NUM_BANKS],
    input wire                          m_axi_rlast [AXI_NUM_BANKS],
    input wire [AXI_TID_WIDTH-1:0]      m_axi_rid [AXI_NUM_BANKS],
    input wire [1:0]                    m_axi_rresp [AXI_NUM_BANKS],

`ifdef VX_CFG_TSU_ENABLE
    // Tile-stream AXI read masters (one per HBM pseudo-channel), read channels only
    output wire                         m_axi_str_arvalid [VX_STR_PORTS],
    input  wire                         m_axi_str_arready [VX_STR_PORTS],
    output wire [AXI_ADDR_WIDTH-1:0]    m_axi_str_araddr [VX_STR_PORTS],
    output wire [AXI_TID_WIDTH-1:0]     m_axi_str_arid [VX_STR_PORTS],
    output wire [7:0]                   m_axi_str_arlen [VX_STR_PORTS],
    output wire [2:0]                   m_axi_str_arsize [VX_STR_PORTS],
    output wire [1:0]                   m_axi_str_arburst [VX_STR_PORTS],
    input  wire                         m_axi_str_rvalid [VX_STR_PORTS],
    output wire                         m_axi_str_rready [VX_STR_PORTS],
    input  wire [AXI_DATA_WIDTH-1:0]    m_axi_str_rdata [VX_STR_PORTS],
    input  wire                         m_axi_str_rlast [VX_STR_PORTS],
    input  wire [AXI_TID_WIDTH-1:0]     m_axi_str_rid [VX_STR_PORTS],
    input  wire [1:0]                   m_axi_str_rresp [VX_STR_PORTS],
`endif
`ifdef VX_CFG_TCU_SEQ_OSTREAM
    // Output stream: the write channels of stream master 0 (VX_owr_to_axi)
    output wire                         m_axi_owr_awvalid,
    input  wire                         m_axi_owr_awready,
    output wire [AXI_ADDR_WIDTH-1:0]    m_axi_owr_awaddr,
    output wire [AXI_TID_WIDTH-1:0]     m_axi_owr_awid,
    output wire [7:0]                   m_axi_owr_awlen,
    output wire [2:0]                   m_axi_owr_awsize,
    output wire [1:0]                   m_axi_owr_awburst,
    output wire                         m_axi_owr_wvalid,
    input  wire                         m_axi_owr_wready,
    output wire [AXI_DATA_WIDTH-1:0]    m_axi_owr_wdata,
    output wire [AXI_DATA_WIDTH/8-1:0]  m_axi_owr_wstrb,
    output wire                         m_axi_owr_wlast,
    input  wire                         m_axi_owr_bvalid,
    output wire                         m_axi_owr_bready,
    input  wire [AXI_TID_WIDTH-1:0]     m_axi_owr_bid,
    input  wire [1:0]                   m_axi_owr_bresp,
`endif

    // DCR write request
    input  wire                         dcr_req_valid,
    input  wire                         dcr_req_rw,
    input  wire [VX_DCR_ADDR_WIDTH-1:0] dcr_req_addr,
    input  wire [VX_DCR_DATA_WIDTH-1:0] dcr_req_data,

    // DCR read response
    output wire                         dcr_rsp_valid,
    output wire [VX_DCR_DATA_WIDTH-1:0] dcr_rsp_data,

    // ctrl/status
    input  wire                         start,
    output wire                         busy
);
    localparam DST_LDATAW = `CLOG2(AXI_DATA_WIDTH);
    localparam SRC_LDATAW = `CLOG2(VX_MEM_DATA_WIDTH);
    localparam SUB_LDATAW = DST_LDATAW - SRC_LDATAW;
    localparam VX_MEM_TAG_A_WIDTH  = VX_MEM_TAG_WIDTH + `MAX(SUB_LDATAW, 0);
    localparam VX_MEM_ADDR_A_WIDTH = VX_MEM_ADDR_WIDTH - SUB_LDATAW;

    wire                            mem_req_valid [VX_MEM_PORTS];
    wire                            mem_req_rw [VX_MEM_PORTS];
    wire [VX_MEM_BYTEEN_WIDTH-1:0]  mem_req_byteen [VX_MEM_PORTS];
    wire [VX_MEM_ADDR_WIDTH-1:0]    mem_req_addr [VX_MEM_PORTS];
    wire [VX_MEM_DATA_WIDTH-1:0]    mem_req_data [VX_MEM_PORTS];
    wire [VX_MEM_TAG_WIDTH-1:0]     mem_req_tag [VX_MEM_PORTS];
    wire                            mem_req_ready [VX_MEM_PORTS];

    wire                            mem_rsp_valid [VX_MEM_PORTS];
    wire [VX_MEM_DATA_WIDTH-1:0]    mem_rsp_data [VX_MEM_PORTS];
    wire [VX_MEM_TAG_WIDTH-1:0]     mem_rsp_tag [VX_MEM_PORTS];
    wire                            mem_rsp_ready [VX_MEM_PORTS];

`ifdef VX_CFG_TSU_ENABLE
    wire                            str_req_valid [VX_STR_PORTS];
    wire [VX_STR_ADDR_WIDTH-1:0]    str_req_addr [VX_STR_PORTS];
    wire [VX_STR_NUM_BEATS-1:0]     str_req_beaten [VX_STR_PORTS];
    wire [VX_STR_TAG_WIDTH-1:0]     str_req_tag [VX_STR_PORTS];
    wire                            str_req_ready [VX_STR_PORTS];
    wire                            str_rsp_valid [VX_STR_PORTS];
    wire [VX_STR_BEAT_SIZE*8-1:0]   str_rsp_data [VX_STR_PORTS];
    wire [VX_STR_BEAT_WIDTH-1:0]    str_rsp_beat [VX_STR_PORTS];
    wire [VX_STR_TAG_WIDTH-1:0]     str_rsp_tag [VX_STR_PORTS];
    wire                            str_rsp_ready [VX_STR_PORTS];

    `STATIC_ASSERT(AXI_DATA_WIDTH == VX_STR_BEAT_SIZE * 8, ("stream beat must equal the AXI data width"))

    for (genvar i = 0; i < VX_STR_PORTS; ++i) begin : g_str_axi
        VX_stream_to_axi #(
            .DATA_WIDTH      (AXI_DATA_WIDTH),
            .BURST_SIZE      (VX_STR_BURST_SIZE),
            .ADDR_WIDTH_IN   (VX_STR_ADDR_WIDTH),
            .ADDR_WIDTH_OUT  (AXI_ADDR_WIDTH),
            .TAG_WIDTH_IN    (VX_STR_TAG_WIDTH),
            .TAG_WIDTH_OUT   (AXI_TID_WIDTH),
            .TAG_BUFFER_SIZE (16)
        ) str_axi (
            .clk            (clk),
            .reset          (reset),
            .str_req_valid  (str_req_valid[i]),
            .str_req_addr   (str_req_addr[i]),
            .str_req_beaten (str_req_beaten[i]),
            .str_req_tag    (str_req_tag[i]),
            .str_req_ready  (str_req_ready[i]),
            .str_rsp_valid  (str_rsp_valid[i]),
            .str_rsp_data   (str_rsp_data[i]),
            .str_rsp_beat   (str_rsp_beat[i]),
            .str_rsp_tag    (str_rsp_tag[i]),
            .str_rsp_ready  (str_rsp_ready[i]),
            .m_axi_arvalid  (m_axi_str_arvalid[i]),
            .m_axi_arready  (m_axi_str_arready[i]),
            .m_axi_araddr   (m_axi_str_araddr[i]),
            .m_axi_arid     (m_axi_str_arid[i]),
            .m_axi_arlen    (m_axi_str_arlen[i]),
            .m_axi_arsize   (m_axi_str_arsize[i]),
            .m_axi_arburst  (m_axi_str_arburst[i]),
            `UNUSED_PIN (m_axi_arlock),
            `UNUSED_PIN (m_axi_arcache),
            `UNUSED_PIN (m_axi_arprot),
            `UNUSED_PIN (m_axi_arqos),
            `UNUSED_PIN (m_axi_arregion),
            .m_axi_rvalid   (m_axi_str_rvalid[i]),
            .m_axi_rready   (m_axi_str_rready[i]),
            .m_axi_rdata    (m_axi_str_rdata[i]),
            .m_axi_rlast    (m_axi_str_rlast[i]),
            .m_axi_rid      (m_axi_str_rid[i]),
            .m_axi_rresp    (m_axi_str_rresp[i])
        );
    end
`endif

`ifdef VX_CFG_TCU_SEQ_OSTREAM
    `STATIC_ASSERT(AXI_DATA_WIDTH == VX_OWR_BEAT_SIZE * 8, ("output stream beat must equal the AXI data width"))
    wire                            owr_req_valid, owr_req_ready, owr_dat_valid, owr_dat_ready, owr_dat_last;
    wire                            owr_rsp_valid, owr_rsp_ready;
    wire [VX_OWR_ADDR_WIDTH-1:0]    owr_req_addr;
    wire [VX_OWR_LEN_WIDTH-1:0]     owr_req_len;
    wire [VX_OWR_BEAT_SIZE*8-1:0]   owr_dat_data;
    wire [VX_OWR_BEAT_SIZE-1:0]     owr_dat_strb;
    VX_owr_to_axi #(
        .DATA_WIDTH      (AXI_DATA_WIDTH),
        .ADDR_WIDTH_IN   (VX_OWR_ADDR_WIDTH),
        .ADDR_WIDTH_OUT  (AXI_ADDR_WIDTH),
        .LEN_WIDTH       (VX_OWR_LEN_WIDTH),
        .TAG_WIDTH_OUT   (AXI_TID_WIDTH),
        .MAX_OUTSTANDING (16)
    ) owr_axi (
        .clk            (clk),
        .reset          (reset),
        .owr_req_valid  (owr_req_valid),
        .owr_req_addr   (owr_req_addr),
        .owr_req_len    (owr_req_len),
        .owr_req_ready  (owr_req_ready),
        .owr_dat_valid  (owr_dat_valid),
        .owr_dat_data   (owr_dat_data),
        .owr_dat_strb   (owr_dat_strb),
        .owr_dat_last   (owr_dat_last),
        .owr_dat_ready  (owr_dat_ready),
        .owr_rsp_valid  (owr_rsp_valid),
        .owr_rsp_ready  (owr_rsp_ready),
        .m_axi_awvalid  (m_axi_owr_awvalid),
        .m_axi_awready  (m_axi_owr_awready),
        .m_axi_awaddr   (m_axi_owr_awaddr),
        .m_axi_awid     (m_axi_owr_awid),
        .m_axi_awlen    (m_axi_owr_awlen),
        .m_axi_awsize   (m_axi_owr_awsize),
        .m_axi_awburst  (m_axi_owr_awburst),
        .m_axi_wvalid   (m_axi_owr_wvalid),
        .m_axi_wready   (m_axi_owr_wready),
        .m_axi_wdata    (m_axi_owr_wdata),
        .m_axi_wstrb    (m_axi_owr_wstrb),
        .m_axi_wlast    (m_axi_owr_wlast),
        .m_axi_bvalid   (m_axi_owr_bvalid),
        .m_axi_bready   (m_axi_owr_bready),
        .m_axi_bid      (m_axi_owr_bid),
        .m_axi_bresp    (m_axi_owr_bresp)
    );
`endif

`ifdef PERF_ENABLE
    // AXI main-port counters (registered; profiling only): reads AR .. last R, writes AW .. B, held Vortex requests
    axi_perf_t axi_perf;
    reg  [7:0] ap_rd_out, ap_wr_out;
    logic [7:0] ap_rd_txn, ap_wr_txn, ap_rd_done, ap_wr_done, ap_held;
    always_comb begin
        ap_rd_txn = '0; ap_wr_txn = '0; ap_rd_done = '0; ap_wr_done = '0; ap_held = '0;
        for (integer i = 0; i < AXI_NUM_BANKS; ++i) begin
            ap_rd_txn  = ap_rd_txn  + 8'(m_axi_arvalid[i] && m_axi_arready[i]);
            ap_wr_txn  = ap_wr_txn  + 8'(m_axi_awvalid[i] && m_axi_awready[i]);
            ap_rd_done = ap_rd_done + 8'(m_axi_rvalid[i] && m_axi_rready[i] && m_axi_rlast[i]);
            ap_wr_done = ap_wr_done + 8'(m_axi_bvalid[i] && m_axi_bready[i]);
        end
        for (integer i = 0; i < VX_MEM_PORTS; ++i) ap_held = ap_held + 8'(mem_req_valid[i] && ~mem_req_ready[i]);
    end
    always @(posedge clk) begin
        if (reset) begin
            ap_rd_out <= '0; ap_wr_out <= '0; axi_perf <= '0;
        end else begin
            ap_rd_out <= ap_rd_out + ap_rd_txn - ap_rd_done;
            ap_wr_out <= ap_wr_out + ap_wr_txn - ap_wr_done;
            axi_perf.rd_txn   <= ap_rd_txn;
            axi_perf.wr_txn   <= ap_wr_txn;
            axi_perf.rd_outst <= ap_rd_out;
            axi_perf.wr_outst <= ap_wr_out;
            axi_perf.held     <= ap_held;
        end
    end
`endif

    `SCOPE_IO_SWITCH (1);

    Vortex vortex (
        `SCOPE_IO_BIND  (0)

        .clk            (clk),
        .reset          (reset),
    `ifdef PERF_ENABLE
        .axi_perf       (axi_perf),
    `endif

        .mem_req_valid  (mem_req_valid),
        .mem_req_rw     (mem_req_rw),
        .mem_req_byteen (mem_req_byteen),
        .mem_req_addr   (mem_req_addr),
        .mem_req_data   (mem_req_data),
        .mem_req_tag    (mem_req_tag),
        .mem_req_ready  (mem_req_ready),

        .mem_rsp_valid  (mem_rsp_valid),
        .mem_rsp_data   (mem_rsp_data),
        .mem_rsp_tag    (mem_rsp_tag),
        .mem_rsp_ready  (mem_rsp_ready),

    `ifdef VX_CFG_TSU_ENABLE
        .str_req_valid  (str_req_valid),
        .str_req_addr   (str_req_addr),
        .str_req_beaten (str_req_beaten),
        .str_req_tag    (str_req_tag),
        .str_req_ready  (str_req_ready),
        .str_rsp_valid  (str_rsp_valid),
        .str_rsp_data   (str_rsp_data),
        .str_rsp_beat   (str_rsp_beat),
        .str_rsp_tag    (str_rsp_tag),
        .str_rsp_ready  (str_rsp_ready),
    `endif
    `ifdef VX_CFG_TCU_SEQ_OSTREAM
        .owr_req_valid  (owr_req_valid),
        .owr_req_addr   (owr_req_addr),
        .owr_req_len    (owr_req_len),
        .owr_req_ready  (owr_req_ready),
        .owr_dat_valid  (owr_dat_valid),
        .owr_dat_data   (owr_dat_data),
        .owr_dat_strb   (owr_dat_strb),
        .owr_dat_last   (owr_dat_last),
        .owr_dat_ready  (owr_dat_ready),
        .owr_rsp_valid  (owr_rsp_valid),
        .owr_rsp_ready  (owr_rsp_ready),
    `endif

        .dcr_req_valid  (dcr_req_valid),
        .dcr_req_rw     (dcr_req_rw),
        .dcr_req_addr   (dcr_req_addr),
        .dcr_req_data   (dcr_req_data),

        .dcr_rsp_valid  (dcr_rsp_valid),
        .dcr_rsp_data   (dcr_rsp_data),

        .start          (start),
        .busy           (busy)
    );

    wire                            mem_req_valid_a [VX_MEM_PORTS];
    wire                            mem_req_rw_a [VX_MEM_PORTS];
    wire [(AXI_DATA_WIDTH/8)-1:0]   mem_req_byteen_a [VX_MEM_PORTS];
    wire [VX_MEM_ADDR_A_WIDTH-1:0]  mem_req_addr_a [VX_MEM_PORTS];
    wire [AXI_DATA_WIDTH-1:0]       mem_req_data_a [VX_MEM_PORTS];
    wire [VX_MEM_TAG_A_WIDTH-1:0]   mem_req_tag_a [VX_MEM_PORTS];
    wire                            mem_req_ready_a [VX_MEM_PORTS];

    wire                            mem_rsp_valid_a [VX_MEM_PORTS];
    wire [AXI_DATA_WIDTH-1:0]       mem_rsp_data_a [VX_MEM_PORTS];
    wire [VX_MEM_TAG_A_WIDTH-1:0]   mem_rsp_tag_a [VX_MEM_PORTS];
    wire                            mem_rsp_ready_a [VX_MEM_PORTS];

    // Adjust memory data width to match AXI interface
    for (genvar i = 0; i < VX_MEM_PORTS; i++) begin : g_mem_adapter
        VX_mem_data_adapter #(
            .SRC_DATA_WIDTH (VX_MEM_DATA_WIDTH),
            .DST_DATA_WIDTH (AXI_DATA_WIDTH),
            .SRC_ADDR_WIDTH (VX_MEM_ADDR_WIDTH),
            .DST_ADDR_WIDTH (VX_MEM_ADDR_A_WIDTH),
            .SRC_TAG_WIDTH  (VX_MEM_TAG_WIDTH),
            .DST_TAG_WIDTH  (VX_MEM_TAG_A_WIDTH),
            .REQ_OUT_BUF    (0),
            .RSP_OUT_BUF    (0)
        ) mem_data_adapter (
            .clk                (clk),
            .reset              (reset),

            .mem_req_valid_in   (mem_req_valid[i]),
            .mem_req_addr_in    (mem_req_addr[i]),
            .mem_req_rw_in      (mem_req_rw[i]),
            .mem_req_byteen_in  (mem_req_byteen[i]),
            .mem_req_data_in    (mem_req_data[i]),
            .mem_req_tag_in     (mem_req_tag[i]),
            .mem_req_ready_in   (mem_req_ready[i]),

            .mem_rsp_valid_in   (mem_rsp_valid[i]),
            .mem_rsp_data_in    (mem_rsp_data[i]),
            .mem_rsp_tag_in     (mem_rsp_tag[i]),
            .mem_rsp_ready_in   (mem_rsp_ready[i]),

            .mem_req_valid_out  (mem_req_valid_a[i]),
            .mem_req_addr_out   (mem_req_addr_a[i]),
            .mem_req_rw_out     (mem_req_rw_a[i]),
            .mem_req_byteen_out (mem_req_byteen_a[i]),
            .mem_req_data_out   (mem_req_data_a[i]),
            .mem_req_tag_out    (mem_req_tag_a[i]),
            .mem_req_ready_out  (mem_req_ready_a[i]),

            .mem_rsp_valid_out  (mem_rsp_valid_a[i]),
            .mem_rsp_data_out   (mem_rsp_data_a[i]),
            .mem_rsp_tag_out    (mem_rsp_tag_a[i]),
            .mem_rsp_ready_out  (mem_rsp_ready_a[i])
        );
    end

    VX_mem_to_axi #(
        .DATA_WIDTH     (AXI_DATA_WIDTH),
        .ADDR_WIDTH_IN  (VX_MEM_ADDR_A_WIDTH),
        .ADDR_WIDTH_OUT (AXI_ADDR_WIDTH),
        .TAG_WIDTH_IN   (VX_MEM_TAG_A_WIDTH),
        .TAG_WIDTH_OUT  (AXI_TID_WIDTH),
        .NUM_PORTS_IN   (VX_MEM_PORTS),
        .NUM_BANKS_OUT  (AXI_NUM_BANKS),
        .INTERLEAVE     (`VX_CFG_PLATFORM_MEMORY_INTERLEAVE),
        .REQ_OUT_BUF    ((VX_MEM_PORTS > 1) ? 2 : 0),
        .RSP_OUT_BUF    ((VX_MEM_PORTS > 1 || AXI_NUM_BANKS > 1) ? 2 : 0),
        .WRITE_TRACK_DEPTH (`VX_CFG_AXI_WRITE_TRACK_DEPTH),
        .READ_TRACK_DEPTH  (`VX_CFG_AXI_READ_TRACK_DEPTH)
    ) axi_adapter (
        .clk            (clk),
        .reset          (reset),

        .mem_req_valid  (mem_req_valid_a),
        .mem_req_rw     (mem_req_rw_a),
        .mem_req_byteen (mem_req_byteen_a),
        .mem_req_addr   (mem_req_addr_a),
        .mem_req_data   (mem_req_data_a),
        .mem_req_tag    (mem_req_tag_a),
        .mem_req_ready  (mem_req_ready_a),

        .mem_rsp_valid  (mem_rsp_valid_a),
        .mem_rsp_data   (mem_rsp_data_a),
        .mem_rsp_tag    (mem_rsp_tag_a),
        .mem_rsp_ready  (mem_rsp_ready_a),

        .m_axi_awvalid  (m_axi_awvalid),
        .m_axi_awready  (m_axi_awready),
        .m_axi_awaddr   (m_axi_awaddr),
        .m_axi_awid     (m_axi_awid),
        .m_axi_awlen    (m_axi_awlen),
        .m_axi_awsize   (m_axi_awsize),
        .m_axi_awburst  (m_axi_awburst),
        .m_axi_awlock   (m_axi_awlock),
        .m_axi_awcache  (m_axi_awcache),
        .m_axi_awprot   (m_axi_awprot),
        .m_axi_awqos    (m_axi_awqos),
        .m_axi_awregion (m_axi_awregion),

        .m_axi_wvalid   (m_axi_wvalid),
        .m_axi_wready   (m_axi_wready),
        .m_axi_wdata    (m_axi_wdata),
        .m_axi_wstrb    (m_axi_wstrb),
        .m_axi_wlast    (m_axi_wlast),

        .m_axi_bvalid   (m_axi_bvalid),
        .m_axi_bready   (m_axi_bready),
        .m_axi_bid      (m_axi_bid),
        .m_axi_bresp    (m_axi_bresp),

        .m_axi_arvalid  (m_axi_arvalid),
        .m_axi_arready  (m_axi_arready),
        .m_axi_araddr   (m_axi_araddr),
        .m_axi_arid     (m_axi_arid),
        .m_axi_arlen    (m_axi_arlen),
        .m_axi_arsize   (m_axi_arsize),
        .m_axi_arburst  (m_axi_arburst),
        .m_axi_arlock   (m_axi_arlock),
        .m_axi_arcache  (m_axi_arcache),
        .m_axi_arprot   (m_axi_arprot),
        .m_axi_arqos    (m_axi_arqos),
        .m_axi_arregion (m_axi_arregion),

        .m_axi_rvalid   (m_axi_rvalid),
        .m_axi_rready   (m_axi_rready),
        .m_axi_rdata    (m_axi_rdata),
        .m_axi_rlast    (m_axi_rlast),
        .m_axi_rid      (m_axi_rid),
        .m_axi_rresp    (m_axi_rresp)
    );

endmodule

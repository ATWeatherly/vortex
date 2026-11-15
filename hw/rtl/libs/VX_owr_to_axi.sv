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

`include "VX_platform.vh"

// ============================================================================
// VX_owr_to_axi — the output write stream (VX_owr_bus_if) to the write channels of one AXI4 master.
//
// A request {beat address, beats - 1} becomes one INCR burst (awlen = beats - 1); its data beats pass to W
// unchanged. Every burst carries AWID 0, so the slave returns the B responses in issue order and each one is
// forwarded as one upstream response. At most MAX_OUTSTANDING bursts are in flight (address accepted, B not yet
// received): the U50 HBM port accepts 16 transactions. The requester guarantees that a burst never crosses a
// 4 KB boundary and that its W data is ready to follow its AW without gaps. All channels are register-sliced.
// ============================================================================

`TRACING_OFF
module VX_owr_to_axi #(
    parameter DATA_WIDTH      = 512,
    parameter ADDR_WIDTH_IN   = 26,   // beat-addressable
    parameter ADDR_WIDTH_OUT  = 33,   // byte-addressable
    parameter LEN_WIDTH       = 4,
    parameter TAG_WIDTH_OUT   = 8,
    parameter MAX_OUTSTANDING = 16,
    parameter DATA_SIZE       = DATA_WIDTH / 8
) (
    input  wire                      clk,
    input  wire                      reset,

    // write stream: request, data, response
    input  wire                      owr_req_valid,
    input  wire [ADDR_WIDTH_IN-1:0]  owr_req_addr,
    input  wire [LEN_WIDTH-1:0]      owr_req_len,
    output wire                      owr_req_ready,

    input  wire                      owr_dat_valid,
    input  wire [DATA_WIDTH-1:0]     owr_dat_data,
    input  wire [DATA_SIZE-1:0]      owr_dat_strb,
    input  wire                      owr_dat_last,
    output wire                      owr_dat_ready,

    output wire                      owr_rsp_valid,
    input  wire                      owr_rsp_ready,

    // AXI write address channel
    output wire                      m_axi_awvalid,
    input  wire                      m_axi_awready,
    output wire [ADDR_WIDTH_OUT-1:0] m_axi_awaddr,
    output wire [TAG_WIDTH_OUT-1:0]  m_axi_awid,
    output wire [7:0]                m_axi_awlen,
    output wire [2:0]                m_axi_awsize,
    output wire [1:0]                m_axi_awburst,

    // AXI write data channel
    output wire                      m_axi_wvalid,
    input  wire                      m_axi_wready,
    output wire [DATA_WIDTH-1:0]     m_axi_wdata,
    output wire [DATA_SIZE-1:0]      m_axi_wstrb,
    output wire                      m_axi_wlast,

    // AXI write response channel
    input  wire                      m_axi_bvalid,
    output wire                      m_axi_bready,
    input  wire [TAG_WIDTH_OUT-1:0]  m_axi_bid,
    input  wire [1:0]                m_axi_bresp
);
    localparam LOG2_DATA_SIZE = `CLOG2(DATA_SIZE);
    localparam CNT_W          = `CLOG2(MAX_OUTSTANDING + 1);

    `STATIC_ASSERT((ADDR_WIDTH_OUT >= ADDR_WIDTH_IN + LOG2_DATA_SIZE), ("invalid address widths"))
    `STATIC_ASSERT((LEN_WIDTH <= 8), ("AXI4 bursts are at most 256 beats"))

    // ---- outstanding bursts: AW accepted into the slice .. B received
    reg  [CNT_W-1:0] outstanding;
    wire aw_in_ready;
    wire aw_fire_in = owr_req_valid && owr_req_ready;
    wire b_fire     = m_axi_bvalid && m_axi_bready;
    assign owr_req_ready = aw_in_ready && (outstanding != CNT_W'(MAX_OUTSTANDING));
    always @(posedge clk) begin
        if (reset) begin
            outstanding <= '0;
        end else begin
            outstanding <= outstanding + CNT_W'(aw_fire_in) - CNT_W'(b_fire);
        end
    end

    // ---- AW channel (register slice)
    wire [ADDR_WIDTH_IN-1:0] aw_addr_out;
    wire [LEN_WIDTH-1:0]     aw_len_out;
    VX_elastic_buffer #(
        .DATAW   (ADDR_WIDTH_IN + LEN_WIDTH),
        .SIZE    (2),
        .OUT_REG (1)
    ) aw_buf (
        .clk       (clk),
        .reset     (reset),
        .valid_in  (owr_req_valid && (outstanding != CNT_W'(MAX_OUTSTANDING))),
        .ready_in  (aw_in_ready),
        .data_in   ({owr_req_addr, owr_req_len}),
        .valid_out (m_axi_awvalid),
        .ready_out (m_axi_awready),
        .data_out  ({aw_addr_out, aw_len_out})
    );
    assign m_axi_awaddr  = ADDR_WIDTH_OUT'(aw_addr_out) << LOG2_DATA_SIZE;
    assign m_axi_awid    = '0;
    assign m_axi_awlen   = 8'(aw_len_out);
    assign m_axi_awsize  = 3'(LOG2_DATA_SIZE);
    assign m_axi_awburst = 2'b01;   // INCR

    // ---- W channel (register slice)
    VX_elastic_buffer #(
        .DATAW   (DATA_WIDTH + DATA_SIZE + 1),
        .SIZE    (2),
        .OUT_REG (1)
    ) w_buf (
        .clk       (clk),
        .reset     (reset),
        .valid_in  (owr_dat_valid),
        .ready_in  (owr_dat_ready),
        .data_in   ({owr_dat_data, owr_dat_strb, owr_dat_last}),
        .valid_out (m_axi_wvalid),
        .ready_out (m_axi_wready),
        .data_out  ({m_axi_wdata, m_axi_wstrb, m_axi_wlast})
    );

    // ---- B channel: one upstream response per burst (in order: single AWID)
    VX_elastic_buffer #(
        .DATAW   (1),
        .SIZE    (2),
        .OUT_REG (1)
    ) b_buf (
        .clk       (clk),
        .reset     (reset),
        .valid_in  (m_axi_bvalid),
        .ready_in  (m_axi_bready),
        .data_in   (1'b0),
        .valid_out (owr_rsp_valid),
        .ready_out (owr_rsp_ready),
        `UNUSED_PIN (data_out)
    );
    `RUNTIME_ASSERT(~(m_axi_bvalid && (m_axi_bresp != 2'b00)), ("*** AXI output stream write response error"))
    `UNUSED_VAR (m_axi_bid)

endmodule
`TRACING_ON

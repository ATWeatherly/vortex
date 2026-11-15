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

`ifndef VORTEX_AFU_VH
`define VORTEX_AFU_VH

// Synthesis-time base offset added to every m_axi_mem_<i> outgoing AXI byte
// address so that Vortex's compile-time absolute addresses (STARTUP_ADDR,
// STACK_BASE_ADDR, ...) land inside the xrt::bo allocation that XRT placed
// in that bank.
`ifndef PLATFORM_MEMORY_OFFSET
`define PLATFORM_MEMORY_OFFSET 0
`endif

`ifndef PLATFORM_MEMORY_ID_WIDTH
`define PLATFORM_MEMORY_ID_WIDTH 32
`endif

`define GEN_AXI_MEM(i) \
	output wire                                 m_axi_mem_``i``_awvalid, \
	input  wire                                 m_axi_mem_``i``_awready, \
	output wire [C_M_AXI_MEM_ADDR_WIDTH-1:0] 	m_axi_mem_``i``_awaddr, \
	output wire [C_M_AXI_MEM_ID_WIDTH-1:0]   	m_axi_mem_``i``_awid, \
	output wire [7:0]                           m_axi_mem_``i``_awlen, \
	output wire                                 m_axi_mem_``i``_wvalid, \
	input  wire                                 m_axi_mem_``i``_wready, \
	output wire [C_M_AXI_MEM_DATA_WIDTH-1:0]   	m_axi_mem_``i``_wdata, \
	output wire [C_M_AXI_MEM_DATA_WIDTH/8-1:0] 	m_axi_mem_``i``_wstrb, \
	output wire                                 m_axi_mem_``i``_wlast, \
	output wire                                 m_axi_mem_``i``_arvalid, \
	input  wire                                 m_axi_mem_``i``_arready, \
	output wire [C_M_AXI_MEM_ADDR_WIDTH-1:0]   	m_axi_mem_``i``_araddr, \
	output wire [C_M_AXI_MEM_ID_WIDTH-1:0]     	m_axi_mem_``i``_arid, \
	output wire [7:0]                           m_axi_mem_``i``_arlen, \
	input  wire                                 m_axi_mem_``i``_rvalid, \
	output wire                                 m_axi_mem_``i``_rready, \
	input  wire [C_M_AXI_MEM_DATA_WIDTH-1:0] 	m_axi_mem_``i``_rdata, \
	input  wire                                 m_axi_mem_``i``_rlast, \
	input  wire [C_M_AXI_MEM_ID_WIDTH-1:0]   	m_axi_mem_``i``_rid, \
	input  wire [1:0]                           m_axi_mem_``i``_rresp, \
	input  wire                                 m_axi_mem_``i``_bvalid, \
	output wire                                 m_axi_mem_``i``_bready, \
	input  wire [1:0]                           m_axi_mem_``i``_bresp, \
	input  wire [C_M_AXI_MEM_ID_WIDTH-1:0]   	m_axi_mem_``i``_bid

`define AXI_MEM_ARGS(i) \
    .m_axi_mem_``i``_awvalid(m_axi_mem_``i``_awvalid), \
    .m_axi_mem_``i``_awready(m_axi_mem_``i``_awready), \
    .m_axi_mem_``i``_awaddr(m_axi_mem_``i``_awaddr), \
    .m_axi_mem_``i``_awid(m_axi_mem_``i``_awid), \
    .m_axi_mem_``i``_awlen(m_axi_mem_``i``_awlen), \
    .m_axi_mem_``i``_wvalid(m_axi_mem_``i``_wvalid), \
    .m_axi_mem_``i``_wready(m_axi_mem_``i``_wready), \
    .m_axi_mem_``i``_wdata(m_axi_mem_``i``_wdata), \
    .m_axi_mem_``i``_wstrb(m_axi_mem_``i``_wstrb), \
    .m_axi_mem_``i``_wlast(m_axi_mem_``i``_wlast), \
    .m_axi_mem_``i``_arvalid(m_axi_mem_``i``_arvalid), \
    .m_axi_mem_``i``_arready(m_axi_mem_``i``_arready), \
    .m_axi_mem_``i``_araddr(m_axi_mem_``i``_araddr), \
    .m_axi_mem_``i``_arid(m_axi_mem_``i``_arid), \
    .m_axi_mem_``i``_arlen(m_axi_mem_``i``_arlen), \
    .m_axi_mem_``i``_rvalid(m_axi_mem_``i``_rvalid), \
    .m_axi_mem_``i``_rready(m_axi_mem_``i``_rready), \
    .m_axi_mem_``i``_rdata(m_axi_mem_``i``_rdata), \
    .m_axi_mem_``i``_rlast(m_axi_mem_``i``_rlast), \
    .m_axi_mem_``i``_rid(m_axi_mem_``i``_rid), \
    .m_axi_mem_``i``_rresp(m_axi_mem_``i``_rresp), \
    .m_axi_mem_``i``_bvalid(m_axi_mem_``i``_bvalid), \
    .m_axi_mem_``i``_bready(m_axi_mem_``i``_bready), \
    .m_axi_mem_``i``_bresp(m_axi_mem_``i``_bresp), \
    .m_axi_mem_``i``_bid(m_axi_mem_``i``_bid)

// Tile-stream AXI4 read master <i> (read channels only; one per HBM
// pseudo-channel, see hw/syn/xilinx/xrt/platforms.mk TSU_MASTERS).
`define GEN_AXI_STR(i) \
	output wire                                 m_axi_str_``i``_arvalid, \
	input  wire                                 m_axi_str_``i``_arready, \
	output wire [C_M_AXI_MEM_ADDR_WIDTH-1:0]   	m_axi_str_``i``_araddr, \
	output wire [C_M_AXI_MEM_ID_WIDTH-1:0]     	m_axi_str_``i``_arid, \
	output wire [7:0]                           m_axi_str_``i``_arlen, \
	output wire [2:0]                           m_axi_str_``i``_arsize, \
	output wire [1:0]                           m_axi_str_``i``_arburst, \
	input  wire                                 m_axi_str_``i``_rvalid, \
	output wire                                 m_axi_str_``i``_rready, \
	input  wire [C_M_AXI_MEM_DATA_WIDTH-1:0] 	m_axi_str_``i``_rdata, \
	input  wire                                 m_axi_str_``i``_rlast, \
	input  wire [C_M_AXI_MEM_ID_WIDTH-1:0]   	m_axi_str_``i``_rid, \
	input  wire [1:0]                           m_axi_str_``i``_rresp

// Output stream (VX_CFG_TCU_SEQ_OSTREAM): the write channels of stream master 0, so m_axi_str_0 becomes a
// read/write master on the same HBM switch port (no extra platform port).
`define GEN_AXI_STR0_W \
	output wire                                 m_axi_str_0_awvalid, \
	input  wire                                 m_axi_str_0_awready, \
	output wire [C_M_AXI_MEM_ADDR_WIDTH-1:0]   	m_axi_str_0_awaddr, \
	output wire [C_M_AXI_MEM_ID_WIDTH-1:0]     	m_axi_str_0_awid, \
	output wire [7:0]                           m_axi_str_0_awlen, \
	output wire [2:0]                           m_axi_str_0_awsize, \
	output wire [1:0]                           m_axi_str_0_awburst, \
	output wire                                 m_axi_str_0_wvalid, \
	input  wire                                 m_axi_str_0_wready, \
	output wire [C_M_AXI_MEM_DATA_WIDTH-1:0]   	m_axi_str_0_wdata, \
	output wire [C_M_AXI_MEM_DATA_WIDTH/8-1:0] 	m_axi_str_0_wstrb, \
	output wire                                 m_axi_str_0_wlast, \
	input  wire                                 m_axi_str_0_bvalid, \
	output wire                                 m_axi_str_0_bready, \
	input  wire [C_M_AXI_MEM_ID_WIDTH-1:0]   	m_axi_str_0_bid, \
	input  wire [1:0]                           m_axi_str_0_bresp

`define AXI_STR0_W_ARGS \
    .m_axi_str_0_awvalid(m_axi_str_0_awvalid), \
    .m_axi_str_0_awready(m_axi_str_0_awready), \
    .m_axi_str_0_awaddr(m_axi_str_0_awaddr), \
    .m_axi_str_0_awid(m_axi_str_0_awid), \
    .m_axi_str_0_awlen(m_axi_str_0_awlen), \
    .m_axi_str_0_awsize(m_axi_str_0_awsize), \
    .m_axi_str_0_awburst(m_axi_str_0_awburst), \
    .m_axi_str_0_wvalid(m_axi_str_0_wvalid), \
    .m_axi_str_0_wready(m_axi_str_0_wready), \
    .m_axi_str_0_wdata(m_axi_str_0_wdata), \
    .m_axi_str_0_wstrb(m_axi_str_0_wstrb), \
    .m_axi_str_0_wlast(m_axi_str_0_wlast), \
    .m_axi_str_0_bvalid(m_axi_str_0_bvalid), \
    .m_axi_str_0_bready(m_axi_str_0_bready), \
    .m_axi_str_0_bid(m_axi_str_0_bid), \
    .m_axi_str_0_bresp(m_axi_str_0_bresp)

`define AXI_STR_ARGS(i) \
    .m_axi_str_``i``_arvalid(m_axi_str_``i``_arvalid), \
    .m_axi_str_``i``_arready(m_axi_str_``i``_arready), \
    .m_axi_str_``i``_araddr(m_axi_str_``i``_araddr), \
    .m_axi_str_``i``_arid(m_axi_str_``i``_arid), \
    .m_axi_str_``i``_arlen(m_axi_str_``i``_arlen), \
    .m_axi_str_``i``_arsize(m_axi_str_``i``_arsize), \
    .m_axi_str_``i``_arburst(m_axi_str_``i``_arburst), \
    .m_axi_str_``i``_rvalid(m_axi_str_``i``_rvalid), \
    .m_axi_str_``i``_rready(m_axi_str_``i``_rready), \
    .m_axi_str_``i``_rdata(m_axi_str_``i``_rdata), \
    .m_axi_str_``i``_rlast(m_axi_str_``i``_rlast), \
    .m_axi_str_``i``_rid(m_axi_str_``i``_rid), \
    .m_axi_str_``i``_rresp(m_axi_str_``i``_rresp)

`define AXI_STR_TO_ARRAY(i) \
	assign m_axi_str_``i``_arvalid = m_axi_str_arvalid_a[i]; \
	assign m_axi_str_arready_a[i] = m_axi_str_``i``_arready; \
	assign m_axi_str_``i``_araddr = m_axi_str_araddr_a[i]; \
	assign m_axi_str_``i``_arid = m_axi_str_arid_a[i]; \
	assign m_axi_str_``i``_arlen = m_axi_str_arlen_a[i]; \
	assign m_axi_str_``i``_arsize = m_axi_str_arsize_a[i]; \
	assign m_axi_str_``i``_arburst = m_axi_str_arburst_a[i]; \
	assign m_axi_str_rvalid_a[i] = m_axi_str_``i``_rvalid; \
	assign m_axi_str_``i``_rready = m_axi_str_rready_a[i]; \
	assign m_axi_str_rdata_a[i] = m_axi_str_``i``_rdata; \
	assign m_axi_str_rlast_a[i] = m_axi_str_``i``_rlast; \
	assign m_axi_str_rid_a[i] = m_axi_str_``i``_rid; \
	assign m_axi_str_rresp_a[i] = m_axi_str_``i``_rresp

// Host-memory AXI4 master port (CP command ring + host side of DMA).
// XRT pins this kernel port to HOST[0] (see hw/syn/xilinx/xrt/platforms.mk).
`define GEN_AXI_HOST \
	output wire                                 m_axi_host_awvalid, \
	input  wire                                 m_axi_host_awready, \
	output wire [C_M_AXI_MEM_ADDR_WIDTH-1:0] 	m_axi_host_awaddr, \
	output wire [C_M_AXI_MEM_ID_WIDTH-1:0]   	m_axi_host_awid, \
	output wire [7:0]                           m_axi_host_awlen, \
	output wire                                 m_axi_host_wvalid, \
	input  wire                                 m_axi_host_wready, \
	output wire [C_M_AXI_MEM_DATA_WIDTH-1:0]   	m_axi_host_wdata, \
	output wire [C_M_AXI_MEM_DATA_WIDTH/8-1:0] 	m_axi_host_wstrb, \
	output wire                                 m_axi_host_wlast, \
	output wire                                 m_axi_host_arvalid, \
	input  wire                                 m_axi_host_arready, \
	output wire [C_M_AXI_MEM_ADDR_WIDTH-1:0]   	m_axi_host_araddr, \
	output wire [C_M_AXI_MEM_ID_WIDTH-1:0]     	m_axi_host_arid, \
	output wire [7:0]                           m_axi_host_arlen, \
	input  wire                                 m_axi_host_rvalid, \
	output wire                                 m_axi_host_rready, \
	input  wire [C_M_AXI_MEM_DATA_WIDTH-1:0] 	m_axi_host_rdata, \
	input  wire                                 m_axi_host_rlast, \
	input  wire [C_M_AXI_MEM_ID_WIDTH-1:0]   	m_axi_host_rid, \
	input  wire [1:0]                           m_axi_host_rresp, \
	input  wire                                 m_axi_host_bvalid, \
	output wire                                 m_axi_host_bready, \
	input  wire [1:0]                           m_axi_host_bresp, \
	input  wire [C_M_AXI_MEM_ID_WIDTH-1:0]   	m_axi_host_bid

`define AXI_HOST_ARGS \
    .m_axi_host_awvalid(m_axi_host_awvalid), \
    .m_axi_host_awready(m_axi_host_awready), \
    .m_axi_host_awaddr(m_axi_host_awaddr), \
    .m_axi_host_awid(m_axi_host_awid), \
    .m_axi_host_awlen(m_axi_host_awlen), \
    .m_axi_host_wvalid(m_axi_host_wvalid), \
    .m_axi_host_wready(m_axi_host_wready), \
    .m_axi_host_wdata(m_axi_host_wdata), \
    .m_axi_host_wstrb(m_axi_host_wstrb), \
    .m_axi_host_wlast(m_axi_host_wlast), \
    .m_axi_host_arvalid(m_axi_host_arvalid), \
    .m_axi_host_arready(m_axi_host_arready), \
    .m_axi_host_araddr(m_axi_host_araddr), \
    .m_axi_host_arid(m_axi_host_arid), \
    .m_axi_host_arlen(m_axi_host_arlen), \
    .m_axi_host_rvalid(m_axi_host_rvalid), \
    .m_axi_host_rready(m_axi_host_rready), \
    .m_axi_host_rdata(m_axi_host_rdata), \
    .m_axi_host_rlast(m_axi_host_rlast), \
    .m_axi_host_rid(m_axi_host_rid), \
    .m_axi_host_rresp(m_axi_host_rresp), \
    .m_axi_host_bvalid(m_axi_host_bvalid), \
    .m_axi_host_bready(m_axi_host_bready), \
    .m_axi_host_bresp(m_axi_host_bresp), \
    .m_axi_host_bid(m_axi_host_bid)

`define AXI_MEM_TO_ARRAY(i) \
	assign m_axi_mem_``i``_awvalid = m_axi_mem_awvalid_a[i]; \
	assign m_axi_mem_awready_a[i] = m_axi_mem_``i``_awready; \
	assign m_axi_mem_``i``_awaddr = m_axi_mem_awaddr_a[i]; \
	assign m_axi_mem_``i``_awid = m_axi_mem_awid_a[i]; \
	assign m_axi_mem_``i``_awlen = m_axi_mem_awlen_a[i]; \
	assign m_axi_mem_``i``_wvalid = m_axi_mem_wvalid_a[i]; \
	assign m_axi_mem_wready_a[i] = m_axi_mem_``i``_wready; \
	assign m_axi_mem_``i``_wdata = m_axi_mem_wdata_a[i]; \
	assign m_axi_mem_``i``_wstrb = m_axi_mem_wstrb_a[i]; \
	assign m_axi_mem_``i``_wlast = m_axi_mem_wlast_a[i]; \
	assign m_axi_mem_``i``_arvalid = m_axi_mem_arvalid_a[i]; \
	assign m_axi_mem_arready_a[i] = m_axi_mem_``i``_arready; \
	assign m_axi_mem_``i``_araddr = m_axi_mem_araddr_a[i]; \
	assign m_axi_mem_``i``_arid = m_axi_mem_arid_a[i]; \
	assign m_axi_mem_``i``_arlen = m_axi_mem_arlen_a[i]; \
	assign m_axi_mem_rvalid_a[i] = m_axi_mem_``i``_rvalid; \
	assign m_axi_mem_``i``_rready = m_axi_mem_rready_a[i]; \
	assign m_axi_mem_rdata_a[i] = m_axi_mem_``i``_rdata; \
	assign m_axi_mem_rlast_a[i] = m_axi_mem_``i``_rlast; \
	assign m_axi_mem_rid_a[i] = m_axi_mem_``i``_rid; \
	assign m_axi_mem_rresp_a[i] = m_axi_mem_``i``_rresp; \
	assign m_axi_mem_bvalid_a[i] = m_axi_mem_``i``_bvalid; \
	assign m_axi_mem_``i``_bready = m_axi_mem_bready_a[i]; \
	assign m_axi_mem_bresp_a[i] = m_axi_mem_``i``_bresp; \
	assign m_axi_mem_bid_a[i] = m_axi_mem_``i``_bid

`include "VX_define.vh"

`endif // VORTEX_AFU_VH

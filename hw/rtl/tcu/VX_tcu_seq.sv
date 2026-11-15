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
`include "VX_fpu_define.vh"   // FP_FLAGS_BITS (VX_CFG_TCU_SEQ_STF dequant unit): per-file preprocessing (gen_sources -P) needs it here

`ifdef VX_CFG_TCU_SEQ_ENABLE

// TCU-side sequencer (balanced-design spec phase 3, track C). Executes the tgemm ISA
// (bench docs/spec/tgemm_isa.md, normative; SimX golden model sim/simx/tcu/tcu_seq.h):
//   tgemm.i8 / tacc.st / twait / tbuf.ldx / tbuf.ldw / tcfg / tfence (CUSTOM0 funct7=5, funct3 0..6).
//
// Structure (per core):
//   front    : round-robin over the issue slices, one command per cycle. tcfg updates the per-warp config;
//              async commands (ldx, ldw, tgemm, tacc.st) are placed into a 2-deep engine queue, counted in the
//              warp's pending count and committed immediately (wb = 0); twait / tfence are parked per warp
//              (the decoder wstalls the warp) and committed + unlocked once the warp's pending count is 0
//              (tfence: and the core's stores have drained).
//   X loader : one per core; fills the 8 shared activation slots through the LSU client port.
//   per block (VX_CFG_NUM_TCU_SEQ_BLOCKS): a W loader (4 weight slots, LSU client port), a MAC engine driving one
//              VX_tcu_mac_block (M8 x N64 x K1), a drain that read-modify-writes the drained beats into the
//              block's 16 int32 accumulator tiles, and a store engine (tacc.st) writing tiles to LMEM over the
//              TCU LMEM DMA port.
//   ordering : per-slot / per-tile issue and done generation counters captured at accept implement the ISA §4
//              interlocks (RAW load->gemm, WAR gemm->load, gemm->tacc.st, tacc.st->gemm on the tile).
//
// Slot storage: 8 banks of 64-bit chunks (8 consecutive k bytes of one row), bank = (row + chunk) mod 8, so
// a 32-byte LSU response (4 chunks of one row, or one chunk of 4 rows for the SIMT8 weight pack) lands in 4
// distinct banks in one cycle, and the MAC fill reads one chunk of every row in 1 (X, 8 rows) or 8 (W, 64
// rows) cycles. Rows >= the loaded row count read as 0.
//
// v1 limits (documented in the bench perf_log entry): n_mode 0 (M8/N64) only; notify (barrier transaction) is
// not implemented (asserted); tfence (b) waits for the core-wide store drain (LSU schedulers + mem unit empty),
// which covers the LSU/L1 path used by tbuf.ld* here but NOT the phase-1/4 stream ports.

module VX_tcu_seq import VX_gpu_pkg::*, VX_tcu_pkg::*; #(
    parameter `STRING INSTANCE_ID = ""
) (
    input wire              clk,
    input wire              reset,

    // sequencer instructions, per issue slice
    input  wire [`VX_CFG_ISSUE_WIDTH-1:0] cmd_valid,
    input  tcu_execute_t                  cmd_data [`VX_CFG_ISSUE_WIDTH],
    output wire [`VX_CFG_ISSUE_WIDTH-1:0] cmd_ready,

    // commit packets, per issue slice
    output wire [`VX_CFG_ISSUE_WIDTH-1:0] res_valid,
    output tcu_result_t                   res_data [`VX_CFG_ISSUE_WIDTH],
    input  wire [`VX_CFG_ISSUE_WIDTH-1:0] res_ready,

    // twait / tfence release
    output wire                     unlock_valid,
    output wire [NW_WIDTH-1:0]      unlock_wid,

    // core store drain (tfence)
    input wire                      store_drained,

`ifdef PERF_ENABLE
    // silicon-readable accounting (class TCU, VX_CSR_MPM_TCU_SEQ_*)
    output tcu_seq_perf_t           seq_perf,
`endif

`ifdef VX_CFG_TSU_ENABLE
    // phase-4 W-slot landing from the TSU (one aligned 64 B row segment per beat; done = transfer landed)
    input  wire [VX_dxa_pkg::TSU_WL_LANES-1:0] wl_valid,
    output wire [VX_dxa_pkg::TSU_WL_LANES-1:0] wl_ready,
    output wire [VX_dxa_pkg::TSU_WL_GO_W-1:0]  wl_go,     // per {blk, slot}: a landing there may start
    input  VX_dxa_pkg::dxa_wland_beat_t [VX_dxa_pkg::TSU_WL_LANES-1:0] wl_beat,
    input  wire                         wl_done_valid,
    input  VX_dxa_pkg::dxa_wland_done_t wl_done,
`endif

`ifdef VX_CFG_TCU_SEQ_OSTREAM
    // output write stream (tacc.st fp + ctl bit 11)
    VX_owr_bus_if.master            owr_bus_if,
`endif

    // slot loads (LSU client port)
    VX_lsu_sched_if.master          mem_if,

    // tacc.st (LMEM DMA port)
    VX_mem_bus_if.master            lmem_if
);
    `UNUSED_SPARAM (INSTANCE_ID)

    localparam NS      = `VX_CFG_ISSUE_WIDTH;
    localparam NB      = `VX_CFG_NUM_TCU_SEQ_BLOCKS;
    localparam NW      = `VX_CFG_NUM_WARPS;
    localparam NT      = `VX_CFG_NUM_TCU_LANES;
    localparam NL      = `VX_CFG_NUM_LSU_LANES;
`ifdef VX_CFG_TCU_SEQ_KT_MAX
    localparam KT_MAX  = `VX_CFG_TCU_SEQ_KT_MAX;
`else
    localparam KT_MAX  = 2048;
`endif
    // Large-batch path (VX_CFG_TCU_SEQ_LBATCH; bench docs/spec/large_batch_tensor_plan.md, agent lbatch DESIGN.md §1):
    //   16 X slots of KX_MAX bytes per row (whole-K activation residency, URAM), tcfg XKOFF (X column offset of
    //   tbuf.ldx landing and tgemm X reads), tbuf.ldx X_ROWS up to 128 over consecutive slots, tgemm ctl[27:24] = S-1
    //   slabs (slab s: X slot xs+s, acc tile t+s, the W slot stationary), 32 acc tiles per block in two sets
    //   (tile bit 4 = tgemm ctl[30] / tacc.st ctl[12]), tacc.st fp ctl[31:28] = S-1 tiles as one 64 x 8S block.
    //   Off: today's RTL; S = 1 commands on an LBATCH build run cycle-identically to it.
`ifdef VX_CFG_TCU_SEQ_LBATCH
`ifndef VX_CFG_TCU_SEQ_STF
    `VX_CFG_TCU_SEQ_LBATCH_requires_VX_CFG_TCU_SEQ_STF
`endif
    localparam LB      = 1;
`ifdef VX_CFG_TCU_SEQ_KX_MAX
    localparam KX_MAX  = `VX_CFG_TCU_SEQ_KX_MAX;
`else
    localparam KX_MAX  = 12288;          // tgemm_isa §3.3 default (7B K = 11008); 6144 covers K <= 6144 in 24 URAM
`endif
    localparam NXS     = 16;             // X slots per core
    localparam NTILE   = 32;             // acc tiles per block (two sets of 16)
`else
    localparam LB      = 0;
    localparam KX_MAX  = KT_MAX;
    localparam NXS     = 8;              // X slots per core
    localparam NTILE   = 16;             // acc tiles per block
`endif
    localparam NSET    = NTILE / 16;     // acc tile sets (a multi-slab command stays inside one)
    localparam XS_W    = `CLOG2(NXS);
    localparam TL_W    = `CLOG2(NTILE);
    localparam NWS     = 4;              // W slots per block
    localparam XROWS   = 8;
    localparam WROWS   = 64;
    localparam CX      = KT_MAX / 64;    // W bank entries per row (8 banks x 8 bytes per entry)
    localparam CXX     = KX_MAX / 64;    // X bank entries per row
    localparam XD      = NXS * XROWS * CXX;
    localparam WD      = NWS * WROWS * CX;
    localparam XA_W    = `CLOG2(XD);
    localparam WA_W    = `CLOG2(WD);
    localparam KB_W    = `CLOG2(KT_MAX + 1);     // byte count / offset within a W row (tgemm K, k_off)
    localparam KBX_W   = `CLOG2(KX_MAX + 1);     // byte count / offset within a loader row (X rows up to KX_MAX)
    localparam KW_W    = `CLOG2(KX_MAX / 4);     // 32-bit word index within a loader row
    localparam CH_W    = `CLOG2(KT_MAX / 8);     // chunk index within a W row
    localparam CHX_W   = `CLOG2(KX_MAX / 8);     // chunk index within an X row
    localparam NLD     = NB + 1;                 // loaders: 0 = X, 1..NB = W of block b-1
    localparam LID_W   = `CLOG2(NLD + 1);        // + the dequant store unit's LSU id (= NLD)
`ifdef VX_CFG_TCU_SEQ_NO_LDW
    // VX_CFG_TCU_SEQ_NO_LDW: no tbuf.ldw weight loader (W slots are filled only by TSU landing, tbuf.ldws): the
    // per-block W loaders, their LSU requests / responses and their W-bank write ports are left out; tbuf.ldw is
    // an illegal command (RUNTIME_ASSERT, consumed as a no-op). tbuf.ldx, the LSU client port, STF and landing are
    // unchanged. The loader ids keep their numbering (X = 0, W = 1..NB unused, dequant = NLD).
`ifndef VX_CFG_TSU_ENABLE
    `VX_CFG_TCU_SEQ_NO_LDW_requires_VX_CFG_TSU_ENABLE
`endif
    localparam HAS_LDW = 0;
`else
    localparam HAS_LDW = 1;
`endif
`ifdef VX_CFG_TCU_SEQ_LBATCH
    localparam NCFG    = 12;                     // + WSCALE, XSCALE, LIMITS (STF) + XKOFF (large batch)
`elsif VX_CFG_TCU_SEQ_STF
    localparam NCFG    = 11;                     // + WSCALE, XSCALE, LIMITS (tacc.st fp32 dequant, G4)
`else
    localparam NCFG    = 8;
`endif
    localparam GEN_W   = 8;
    localparam SL_W    = 4;                      // slab count - 1 (multi-slab tgemm / tacc.st, LBATCH)
    localparam ACC_D   = 16 * 32;                // per acc set: 16 tiles x 32 drained beats
    localparam ACC_W   = 2 * 8 * 32;             // one beat: 2 columns x 8 rows x int32
    localparam QD      = 2;                      // engine queue depth (ISA §4)
    localparam LMEM_ROW_W = `VX_CFG_LMEM_LOG_SIZE - 5;
    localparam DMA_TAG_VW = TCU_LMEM_WG_TAG_W - UUID_WIDTH;
    localparam BK_W    = `UP(`CLOG2(NB));

    `STATIC_ASSERT ((KT_MAX % 64) == 0, ("KT_MAX must be a multiple of 64"))
    `STATIC_ASSERT (((KX_MAX % 64) == 0) && (KX_MAX >= KT_MAX), ("KX_MAX must be a multiple of 64 and >= KT_MAX"))
    `STATIC_ASSERT (NL == 8, ("VX_tcu_seq assumes 8 LSU lanes (32-byte requests)"))
    `STATIC_ASSERT (LSU_WORD_SIZE == 4, ("VX_tcu_seq assumes XLEN 32"))
    `STATIC_ASSERT (`VX_CFG_LMEM_NUM_BANKS == 8, ("VX_tcu_seq assumes a 32-byte LMEM DMA row"))
    `STATIC_ASSERT (LSU_CLIENT_TAG_WIDTH >= (LID_W + 8 + KW_W), ("LSU client tag too narrow for the sequencer"))
    `STATIC_ASSERT (DMA_TAG_VW >= BK_W, ("TCU LMEM tag too narrow for the sequencer store engines"))
    `STATIC_ASSERT (NB <= 4, ("acc_tile[5:4] addresses at most 4 blocks"))

    // ===================================================================================================
    // Front: slice arbitration
    // ===================================================================================================
    localparam NS_W = `UP(`CLOG2(NS));
    reg  [NS_W-1:0] rr_slice_r;
    wire [NS_W-1:0] fsel;
    wire            fvalid;
    begin : g_front_pick
        logic [NS_W-1:0] sel;
        logic            any;
        always_comb begin
            sel = rr_slice_r;
            any = 1'b0;
            for (integer i = 0; i < NS; ++i) begin
                automatic logic [NS_W-1:0] s = NS_W'((32'(rr_slice_r) + i) % NS);
                if (!any && cmd_valid[s]) begin
                    sel = s;
                    any = 1'b1;
                end
            end
        end
        assign fsel   = sel;
        assign fvalid = any;
    end

    tcu_execute_t fcmd;
    assign fcmd = cmd_data[fsel];
    `UNUSED_VAR (fcmd)

    // first active lane carries the warp-uniform scalar operands
    logic [`CLOG2(NT)-1:0] flane;
    always_comb begin
        flane = '0;
        for (integer i = NT-1; i >= 0; --i) begin
            if (fcmd.header.tmask[i]) flane = `CLOG2(NT)'(i);
        end
    end
    wire [31:0] f_rs1 = 32'(fcmd.rs1_data[flane]);
    wire [31:0] f_rs2 = 32'(fcmd.rs2_data[flane]);
    wire [2:0]  f_op  = fcmd.op_args.tcu.fmt_s[2:0];
    wire [NW_WIDTH-1:0] f_wid = fcmd.header.wid;

    localparam OP_GEMM = 3'd0, OP_ACCST = 3'd1, OP_WAIT = 3'd2, OP_LDX = 3'd3, OP_LDW = 3'd4, OP_CFG = 3'd5, OP_FENCE = 3'd6;
    localparam OP_LDWS = 3'd7;   // tbuf.ldws: expect one TSU stream landing into a W slot (phase 4, TSU builds)

    // ===================================================================================================
    // Per-warp configuration (tcfg)
    // ===================================================================================================
    reg [31:0] cfg_r [NW][NCFG];
    localparam CFG_KT = 0, CFG_XROWS = 1, CFG_XSTRIDE = 2, CFG_WROWS = 3, CFG_WLAYOUT = 4, CFG_WSTRIDE = 5,
               CFG_ACCSTRIDE = 6, CFG_NOTIFY = 7;
`ifdef VX_CFG_TCU_SEQ_STF
    localparam CFG_WSCALE = 8, CFG_XSCALE = 9, CFG_LIMITS = 10;
`endif
`ifdef VX_CFG_TCU_SEQ_LBATCH
    localparam CFG_XKOFF = 11;    // X column offset (bytes, multiple of 64) of tbuf.ldx landing and tgemm X reads
    wire [CHX_W-1:0] fc_xkoff_ch = CHX_W'(cfg_r[f_wid][CFG_XKOFF] >> 3);
`else
    wire [CHX_W-1:0] fc_xkoff_ch = '0;
`endif
    wire [31:0] fc_kt      = cfg_r[f_wid][CFG_KT];
    wire [31:0] fc_xrows   = cfg_r[f_wid][CFG_XROWS];
    wire [31:0] fc_xstride = cfg_r[f_wid][CFG_XSTRIDE];
    wire [31:0] fc_wrows   = cfg_r[f_wid][CFG_WROWS];
    wire [31:0] fc_wlayout = cfg_r[f_wid][CFG_WLAYOUT];
    wire [31:0] fc_wstride = cfg_r[f_wid][CFG_WSTRIDE];
    wire [31:0] fc_accstr  = cfg_r[f_wid][CFG_ACCSTRIDE];
    `UNUSED_VAR (fc_wlayout[31:1])

    // ===================================================================================================
    // Generation counters (ISA §4 interlocks)
    // ===================================================================================================
    reg [GEN_W-1:0] x_ld_iss [NXS], x_ld_done [NXS], x_rd_iss [NXS], x_rd_done [NXS];
    reg [GEN_W-1:0] w_ld_iss [NB][NWS], w_ld_done [NB][NWS], w_rd_iss [NB][NWS], w_rd_done [NB][NWS];
    reg [GEN_W-1:0] a_gm_iss [NB][NTILE], a_gm_done [NB][NTILE], a_st_iss [NB][NTILE], a_st_done [NB][NTILE];

    function automatic logic gen_ok(input logic [GEN_W-1:0] done, input logic [GEN_W-1:0] cap);
        logic [GEN_W-1:0] d;
        d = done - cap;
        gen_ok = ~d[GEN_W-1];
    endfunction

    // slots / tiles covered by a multi-slab command: start .. start + cnt-1 (cnt = 1..16), wrapping in NXS / in the set
    function automatic logic [NXS-1:0] xslot_mask(input logic [XS_W-1:0] first, input logic [4:0] cnt);
        for (integer i = 0; i < NXS; ++i)
            xslot_mask[i] = (5'(XS_W'(32'(i) - 32'(first))) < cnt);
    endfunction
    function automatic logic [15:0] tile_mask(input logic [3:0] first, input logic [4:0] cnt);
        for (integer i = 0; i < 16; ++i)
            tile_mask[i] = (5'(4'(32'(i) - 32'(first))) < cnt);
    endfunction
    // tile index (TL_W bits) of entry i of the set of base tile t
    function automatic logic [TL_W-1:0] set_tile(input logic [TL_W-1:0] t, input integer i);
        set_tile = TL_W'(((NSET > 1) ? 32'(t >> 4) * 16 : 32'd0) + 32'(i));
    endfunction

    // ===================================================================================================
    // Engine queue entries
    // ===================================================================================================
    typedef struct packed {
        logic [NW_WIDTH-1:0]   wid;
        logic [31:0]           src;
        logic [XS_W-1:0]       slot;      // first slot (rows r land in slot + r/8, row r % 8)
        logic [7:0]            rows;      // 1..8 (1..128 LBATCH)
        logic [KBX_W-1:0]      kt;
        logic [CHX_W-1:0]      xkoff;     // landing column (chunks)
        logic [31:0]           stride;
        logic [NXS-1:0]        mask;      // slots written
        logic [NXS-1:0][GEN_W-1:0] cap;   // WAR: x_rd_iss of every slot at accept (only masked ones checked)
    } ldx_cmd_t;

    typedef struct packed {
        logic [NW_WIDTH-1:0]   wid;
        logic [31:0]           src;
        logic [1:0]            slot;
        logic [6:0]            rows;      // 1..64
        logic [KB_W-1:0]       kt;
        logic                  layout;
        logic [31:0]           stride;
        logic [GEN_W-1:0]      cap;
    } ldw_cmd_t;

    typedef struct packed {
        logic [NW_WIDTH-1:0]   wid;
        logic [KB_W-1:0]       k;
        logic [KB_W-1:0]       koff;
        logic [CHX_W-1:0]      xkoff;     // X column offset (chunks)
        logic [XS_W-1:0]       xs;        // slab 0's X slot
        logic [1:0]            ws;
        logic [TL_W-1:0]       tile;      // slab 0's acc tile
        logic [SL_W-1:0]       ns;        // slabs - 1
        logic                  accum;
        logic [NXS-1:0]        xmask;     // X slots read
        logic [15:0]           tmask;     // tiles of the set written
        logic [NXS-1:0][GEN_W-1:0] capx;  // RAW: x_ld_iss of every slot at accept
        logic [GEN_W-1:0]      capw;
        logic [15:0][GEN_W-1:0] capa;     // WAR: a_st_iss of every tile of the set at accept
    } gemm_cmd_t;

    // one slab of a tgemm in the group buffers / span FIFO (completion events per slab; the command's once)
    typedef struct packed {
        logic [NW_WIDTH-1:0]   wid;
        logic [XS_W-1:0]       xs;
        logic [1:0]            ws;
        logic [TL_W-1:0]       tile;
        logic                  accum;
        logic                  last;      // the command's last slab
    } span_t;

    typedef struct packed {
        logic [NW_WIDTH-1:0]   wid;
        logic [31:0]           dst;
        logic [31:0]           stride;
        logic [TL_W-1:0]       tile;      // first tile
        logic [SL_W-1:0]       ns;        // tiles - 1 (fp only, LBATCH)
        logic [15:0][GEN_W-1:0] cap;      // RAW: a_gm_iss of every tile of the set at accept
        logic                  fp;        // tacc.st fp32 dequant to global (VX_CFG_TCU_SEQ_STF)
        logic                  nc;        // fp store bypasses the L1 data cache (ctl bit 10)
        logic                  os;        // fp results leave through the output write stream (ctl bit 11)
        logic                  cm;        // ... batch-major: C[dst + m*ACC_STRIDE + 4n] (ctl bit 13, with bit 11)
        logic [31:0]           wsp;       // &ws[n0]: 64 per-weight-row fp32 scales
        logic [31:0]           xsp;       // &xs[m0]: 8 per-batch-column fp32 scales
        logic [6:0]            nlim;      // valid weight rows 1..64
        logic [7:0]            mlim;      // valid batch columns 1..8 (1..8*S LBATCH)
    } st_cmd_t;

    // ----- queues (2-deep) -----
    ldx_cmd_t  ldx_q [QD];   reg [1:0] ldx_cnt;   reg ldx_wp, ldx_rp;
    ldw_cmd_t  ldw_q [NB][QD]; reg [1:0] ldw_cnt [NB]; reg ldw_wp [NB], ldw_rp [NB];
    gemm_cmd_t gm_q  [NB][QD]; reg [1:0] gm_cnt  [NB]; reg gm_wp  [NB], gm_rp  [NB];
    // tacc.st queue: deeper with the fp32 dequant store (STF), so a warp can queue all of its n-tiles' stores and
    // move on to its next CTA while the shared dequant unit drains them (ISA §4: the depth is back-pressure only)
    localparam STQD = QD;   // (8 measured with STF: no gain, 4096x5120 N=32 PIPE400 -10 %)
    localparam STQ_W = `CLOG2(STQD);
    st_cmd_t   st_q  [NB][STQD]; reg [STQ_W:0] st_cnt [NB]; reg [STQ_W-1:0] st_wp [NB], st_rp [NB];

    wire        ldx_pop;
    wire [NB-1:0] ldw_pop, gm_pop, st_pop;

    // ----- stream-landing expectations (tbuf.ldws), per W slot, 2-deep, in program order -----
    typedef struct packed {
        logic [NW_WIDTH-1:0]   wid;
        logic [GEN_W-1:0]      cap;      // WAR: landing may write once w_rd_done reaches cap
    } lws_ent_t;
    /* verilator lint_off UNUSEDSIGNAL */   // read only by the TSU landing path (VX_CFG_TSU_ENABLE)
    lws_ent_t  lws_q [NB][NWS][QD];
    /* verilator lint_on UNUSEDSIGNAL */
    reg [1:0]  lws_cnt [NB][NWS];
    reg        lws_wp [NB][NWS], lws_rp [NB][NWS];
    // landing completion (one transfer = one expectation)
    wire                 lws_done_ev;
    wire [1:0]           lws_done_blk, lws_done_slot;
    lws_ent_t            lws_done_head;
    `UNUSED_VAR (lws_done_head.cap)

    // ===================================================================================================
    // Front decode / accept
    // ===================================================================================================
    wire [1:0] f_ldw_blk = f_rs2[3:2];
    wire [1:0] f_gm_blk  = f_rs2[5:4];
    wire [1:0] f_st_blk  = f_rs2[5:4];

    // result FIFO (one entry per cycle at most)
    localparam RQ = 4;
    typedef struct packed {
        logic [NS_W-1:0]  slice;
        tcu_header_t      hdr;
    } res_ent_t;
    res_ent_t res_q [RQ];
    reg [`CLOG2(RQ+1)-1:0] res_cnt;
    reg [`CLOG2(RQ)-1:0]   res_wp, res_rp;
    wire res_full = (res_cnt == (`CLOG2(RQ+1))'(RQ));

    // parked twait / tfence per warp
    reg [NW-1:0]  wait_v, wait_fence;
    tcu_header_t  wait_hdr [NW];
    reg [15:0]    pending [NW];

    // wait release (one per cycle)
    logic                 wrel_v;
    logic [NW_WIDTH-1:0]  wrel_w;
    always_comb begin
        wrel_v = 1'b0;
        wrel_w = '0;
        for (integer w = NW-1; w >= 0; --w) begin
            if (wait_v[w] && (pending[w] == 16'd0) && (~wait_fence[w] || store_drained)) begin
                wrel_v = 1'b1;
                wrel_w = NW_WIDTH'(w);
            end
        end
    end
    wire wrel_fire = wrel_v && ~res_full;

    logic f_can;
    always_comb begin
        case (f_op)
        OP_LDX:   f_can = (ldx_cnt != 2'(QD));
        OP_LDW:   f_can = (HAS_LDW == 0) || ((ldw_cnt[f_ldw_blk] != 2'(QD)) && (32'(f_ldw_blk) < NB));
        OP_GEMM:  f_can = (gm_cnt[f_gm_blk] != 2'(QD)) && (32'(f_gm_blk) < NB);
        OP_ACCST: f_can = (st_cnt[f_st_blk] != (STQ_W+1)'(STQD)) && (32'(f_st_blk) < NB);
        OP_LDWS:  f_can = (32'(f_ldw_blk) < NB) && (lws_cnt[f_ldw_blk][f_rs2[1:0]] != 2'(QD));
        default:  f_can = 1'b1;
        endcase
    end
    wire f_parks  = (f_op == OP_WAIT) || (f_op == OP_FENCE);
    wire f_fire   = fvalid && f_can && ~wrel_fire && (f_parks || ~res_full);
    wire f_async  = (f_op == OP_LDX) || ((f_op == OP_LDW) && (HAS_LDW != 0)) || (f_op == OP_GEMM) || (f_op == OP_ACCST) || (f_op == OP_LDWS);

    for (genvar s = 0; s < NS; ++s) begin : g_cmd_ready
        assign cmd_ready[s] = f_fire && (fsel == NS_W'(s));
    end

    // gemm control word fields
    wire [5:0]  gc_tile_full = f_rs2[5:0];
    wire [3:0]  gc_ws    = f_rs2[12:9];
    wire [1:0]  gc_mode  = f_rs2[14:13];
    wire        gc_acc   = f_rs2[15];
    wire        gc_ntfy  = f_rs2[16];
    wire [1:0]  sc_mode  = f_rs2[7:6];
    wire        sc_ntfy  = f_rs2[8];
`ifdef VX_CFG_TCU_SEQ_LBATCH
    // tgemm: k_off16 [23:17], S-1 [27:24], x_slot bit 3 [29], acc tile bit 4 [30]; tacc.st: tile bit 4 [12], S-1 [31:28];
    // tbuf.ldx: slot [3:0]
    wire [XS_W-1:0] gc_xs   = {f_rs2[29], f_rs2[8:6]};
    wire [10:0]     gc_koff = 11'(f_rs2[23:17]);
    wire [SL_W-1:0] gc_ns   = f_rs2[27:24];
    wire [TL_W-1:0] gc_tile = {f_rs2[30], f_rs2[3:0]};
    wire [SL_W-1:0] sc_ns   = f_rs2[31:28];
    wire [TL_W-1:0] sc_tile = {f_rs2[12], f_rs2[3:0]};
    wire [XS_W-1:0] lx_slot0 = f_rs2[3:0];
    `UNUSED_VAR ({f_rs2[28], f_rs2[31]})
`else
    wire [XS_W-1:0] gc_xs   = f_rs2[8:6];
    wire [10:0]     gc_koff = f_rs2[27:17];
    wire [SL_W-1:0] gc_ns   = '0;
    wire [TL_W-1:0] gc_tile = f_rs2[3:0];
    wire [SL_W-1:0] sc_ns   = '0;
    wire [TL_W-1:0] sc_tile = f_rs2[3:0];
    wire [XS_W-1:0] lx_slot0 = f_rs2[2:0];
    `UNUSED_VAR (f_rs2[31:28])
`endif
    // slots / tiles a command covers
    wire [4:0]      lx_nsl   = 5'((32'(fc_xrows[7:0]) + 32'd7) >> 3);
    wire [NXS-1:0]  lx_mask  = xslot_mask(lx_slot0, lx_nsl);
    wire [NXS-1:0]  gc_xmask = xslot_mask(gc_xs, 5'(gc_ns) + 5'd1);
    wire [15:0]     gc_tmask = tile_mask(gc_tile[3:0], 5'(gc_ns) + 5'd1);
    wire [15:0]     sc_tmask = tile_mask(sc_tile[3:0], 5'(sc_ns) + 5'd1);
`ifdef VX_CFG_TCU_SEQ_STF
    wire        sc_fp    = f_rs2[9];
    // ctl bit 10 (with bit 9): the fp32 row stores are uncached posted writes (dcache NC bypass, attr is_addr_io)
    // instead of L1 write-allocate stores. Contract: nothing reads C through the L1 between the tacc.st and the
    // next cache flush (the runtime flushes + invalidates the caches at every kernel / stage end), and C lines are
    // not shared with data written through the L1 in the same kernel. -DVX_CFG_TCU_SEQ_STF_NC forces it on.
`ifdef VX_CFG_TCU_SEQ_STF_NC
    wire        sc_nc    = 1'b1;
    `UNUSED_VAR (f_rs2[10])
`else
    wire        sc_nc    = f_rs2[10];
`endif
    // ctl bit 11 (with bit 9): the fp32 rows leave through the output write stream as AXI write bursts
    // (VX_CFG_TCU_SEQ_OSTREAM); completion = the tile's last write response. Same contract as bit 10.
`ifdef VX_CFG_TCU_SEQ_OSTREAM
    wire        sc_os    = f_rs2[11] && f_rs2[9];
    // batch-major C (ctl bit 13 with bit 11; tgemm_isa §3.3, DESIGN.md 3.11), built with VX_CFG_TCU_SEQ_OSTREAM_CMAJ
`ifdef VX_CFG_TCU_SEQ_OSTREAM_CMAJ
    wire        sc_cm    = f_rs2[13] && sc_os;
    `RUNTIME_ASSERT(~(f_fire && (f_op == OP_ACCST)) || ~f_rs2[13] || sc_os,
        ("%t: *** %s tacc.st ctl bit 13 (batch-major C) needs bits 9 and 11", $time, INSTANCE_ID))
`else
    wire        sc_cm    = 1'b0;
    `RUNTIME_ASSERT(~(f_fire && (f_op == OP_ACCST)) || ~f_rs2[13],
        ("%t: *** %s tacc.st ctl bit 13 (batch-major C) needs VX_CFG_TCU_SEQ_OSTREAM_CMAJ", $time, INSTANCE_ID))
`endif
`else
    // without the output stream, LBATCH runs bit-11 stores through the STF unit (interim, exactness only)
    wire        sc_os    = 1'b0;
`ifndef VX_CFG_TCU_SEQ_LBATCH
    `RUNTIME_ASSERT(~(f_fire && (f_op == OP_ACCST)) || ~f_rs2[11],
        ("%t: *** %s tacc.st ctl bit 11 (output stream) needs VX_CFG_TCU_SEQ_OSTREAM", $time, INSTANCE_ID))
`endif
`endif
`else
    wire        sc_fp    = 1'b0;
    wire        sc_nc    = 1'b0;
    wire        sc_os    = 1'b0;
    `UNUSED_VAR (sc_nc)
    `UNUSED_VAR (sc_os)
    `RUNTIME_ASSERT(~(f_fire && (f_op == OP_ACCST)) || ~f_rs2[9],
        ("%t: *** %s tacc.st fp32 dequant needs VX_CFG_TCU_SEQ_STF", $time, INSTANCE_ID))
`endif
    `UNUSED_VAR (gc_tile_full)
    `RUNTIME_ASSERT(~(f_fire && (f_op == OP_GEMM)) || ((gc_mode == 2'd0) && (gc_ws[3:2] == f_gm_blk) && ~gc_ntfy),
        ("%t: *** %s tgemm: unsupported control 0x%0h (v1: n_mode 0, notify 0, w_slot block == acc block)", $time, INSTANCE_ID, f_rs2))
    `RUNTIME_ASSERT(~(f_fire && (f_op == OP_ACCST)) || ((sc_mode == 2'd0) && ~sc_ntfy),
        ("%t: *** %s tacc.st: unsupported control 0x%0h (v1: n_mode 0, notify 0)", $time, INSTANCE_ID, f_rs2))
    `RUNTIME_ASSERT(~(f_fire && (f_op == OP_GEMM)) || (((32'(gc_koff) * 16 + 32'(KB_W'(f_rs1))) <= KT_MAX)
                     && ((32'(fc_xkoff_ch) * 8 + 32'(gc_koff) * 16 + 32'(KB_W'(f_rs1))) <= KX_MAX)),
        ("%t: *** %s tgemm: k_off16 %0d + K %0d beyond the W row (%0d) or XKOFF beyond the X row (%0d)", $time, INSTANCE_ID, gc_koff, f_rs1, KT_MAX, KX_MAX))
    `RUNTIME_ASSERT(~(f_fire && (f_op == OP_ACCST)) || (sc_ns == '0) || sc_fp,
        ("%t: *** %s tacc.st: a multi-tile store (ctl[31:28] != 0) needs the fp32 form (ctl bit 9)", $time, INSTANCE_ID))
    `RUNTIME_ASSERT(~(f_fire && (f_op == OP_CFG)) || (f_rs1 < 32'(NCFG)),
        ("%t: *** %s tcfg: bad field %0d", $time, INSTANCE_ID, f_rs1))
`ifndef VX_CFG_TSU_ENABLE
    `RUNTIME_ASSERT(~(f_fire && (f_op == OP_LDWS)),
        ("%t: *** %s tbuf.ldws needs a TSU build (VX_CFG_TSU_ENABLE)", $time, INSTANCE_ID))
`endif

    // ===================================================================================================
    // Completion events (decrement pending, bump done counters)
    // ===================================================================================================
    wire                  ldx_done_ev;
    wire [NW_WIDTH-1:0]   ldx_done_wid;
    wire [NXS-1:0]        ldx_done_mask;
    wire [NB-1:0]         ldw_done_ev;
    wire [NW_WIDTH-1:0]   ldw_done_wid [NB];
    wire [1:0]            ldw_done_slot [NB];
    wire [NB-1:0]         gm_done_ev;          // a tgemm finished (its last slab drained)
    wire [NW_WIDTH-1:0]   gm_done_wid [NB];
    wire [1:0]            gm_done_ws [NB];
    wire [NB-1:0]         gm_sl_ev;            // a slab drained (x_rd_done / a_gm_done of its slot / tile)
    wire [XS_W-1:0]       gm_sl_xs [NB];
    wire [TL_W-1:0]       gm_sl_tile [NB];
    wire [NB-1:0]         st_done_ev;          // a tacc.st finished reading (its last tile): pops the store queue
    wire [NB-1:0]         st_pend_ev;          // tacc.st complete for its warp (output stream: at its last BRESP)
    wire                  os_cmpl_ev;          // output stream: a tacc.st's last write response
    wire [NW_WIDTH-1:0]   os_cmpl_wid;
    wire                  os_pf_b, os_pf_w, os_pf_a;   // output-stream perf events (burst, W stall, AW stall)
    wire [5:0]            os_pf_o;                     // ... bursts in flight
    wire [NW_WIDTH-1:0]   st_done_wid [NB];
    wire [NB-1:0]         st_tl_ev;            // one tile of a tacc.st has been read out (a_st_done)
    wire [TL_W-1:0]       st_tl_tile [NB];

    // ===================================================================================================
    // Front state update
    // ===================================================================================================
    always_ff @(posedge clk) begin
        if (reset) begin
            rr_slice_r <= '0;
            for (integer w = 0; w < NW; ++w) begin
                cfg_r[w][CFG_KT]        <= 32'd2048;
                cfg_r[w][CFG_XROWS]     <= 32'd8;
                cfg_r[w][CFG_XSTRIDE]   <= 32'd2048;
                cfg_r[w][CFG_WROWS]     <= 32'd64;
                cfg_r[w][CFG_WLAYOUT]   <= 32'd0;
                cfg_r[w][CFG_WSTRIDE]   <= 32'd2048;
                cfg_r[w][CFG_ACCSTRIDE] <= 32'd0;
                cfg_r[w][CFG_NOTIFY]    <= 32'd0;
            `ifdef VX_CFG_TCU_SEQ_STF
                cfg_r[w][CFG_WSCALE]    <= 32'd0;
                cfg_r[w][CFG_XSCALE]    <= 32'd0;
                cfg_r[w][CFG_LIMITS]    <= 32'h0000_0840;   // mlim 8, nlim 64
            `endif
            `ifdef VX_CFG_TCU_SEQ_LBATCH
                cfg_r[w][CFG_XKOFF]     <= 32'd0;
            `endif
            end
            wait_v     <= '0;
            wait_fence <= '0;
        end else begin
            if (f_fire) begin
                rr_slice_r <= NS_W'((32'(fsel) + 1) % NS);
            end
            if (f_fire && (f_op == OP_CFG)) begin
                cfg_r[f_wid][`CLOG2(NCFG)'(f_rs1)] <= f_rs2;
            end
            if (f_fire && f_parks) begin
                wait_v[f_wid]     <= 1'b1;
                wait_fence[f_wid] <= (f_op == OP_FENCE);
                wait_hdr[f_wid]   <= fcmd.header;
            end
            if (wrel_fire) begin
                wait_v[wrel_w] <= 1'b0;
            end
        end
    end

    // pending counts
    // The accept-side increment is applied one cycle late (default; opt-out -DVX_CFG_TCU_SEQ_PEND_NODELAY): the
    // front accept cone (lane-dispatch valid -> slice pick -> decode -> f_can -> f_fire) then ends at a one-hot
    // register instead of running on through the 16-bit pending adders (u50p7s routed critical path, 18 levels).
    // Exact: pending is only read for a warp parked in twait / tfence (wrel), and a warp's twait is accepted at the
    // earliest one cycle after its last async command, so its wait_v is visible no earlier than the delayed
    // increment (accept at t: increment visible at t+2; twait accept >= t+1: wait_v visible >= t+2).
`ifdef VX_CFG_TCU_SEQ_PEND_NODELAY
    wire [NW-1:0] pend_inc_w;
    for (genvar w = 0; w < NW; ++w) begin : g_pend_inc
        assign pend_inc_w[w] = f_fire && f_async && (f_wid == NW_WIDTH'(w));
    end
`else
    reg  [NW-1:0] pend_inc_w;
    always_ff @(posedge clk) begin
        if (reset) pend_inc_w <= '0;
        else for (integer w = 0; w < NW; ++w) pend_inc_w[w] <= f_fire && f_async && (f_wid == NW_WIDTH'(w));
    end
`endif
    always_ff @(posedge clk) begin
        if (reset) begin
            for (integer w = 0; w < NW; ++w) pending[w] <= '0;
        end else begin
            for (integer w = 0; w < NW; ++w) begin
                automatic logic [15:0] inc = 16'(pend_inc_w[w]);
                automatic logic [15:0] dec = 16'(ldx_done_ev && (ldx_done_wid == NW_WIDTH'(w)))
                                           + 16'(lws_done_ev && (lws_done_head.wid == NW_WIDTH'(w)))
                                           + 16'(os_cmpl_ev && (os_cmpl_wid == NW_WIDTH'(w)));
                for (integer b = 0; b < NB; ++b) begin
                    dec = dec + 16'(ldw_done_ev[b] && (ldw_done_wid[b] == NW_WIDTH'(w)))
                              + 16'(gm_done_ev[b]  && (gm_done_wid[b]  == NW_WIDTH'(w)))
                              + 16'(st_pend_ev[b]  && (st_done_wid[b]  == NW_WIDTH'(w)));
                end
                pending[w] <= pending[w] + inc - dec;
            end
        end
    end

    // generation counters
    always_ff @(posedge clk) begin
        if (reset) begin
            for (integer i = 0; i < NXS; ++i) begin
                x_ld_iss[i] <= '0; x_ld_done[i] <= '0; x_rd_iss[i] <= '0; x_rd_done[i] <= '0;
            end
            for (integer b = 0; b < NB; ++b) begin
                for (integer i = 0; i < NWS; ++i) begin
                    w_ld_iss[b][i] <= '0; w_ld_done[b][i] <= '0; w_rd_iss[b][i] <= '0; w_rd_done[b][i] <= '0;
                end
                for (integer i = 0; i < NTILE; ++i) begin
                    a_gm_iss[b][i] <= '0; a_gm_done[b][i] <= '0; a_st_iss[b][i] <= '0; a_st_done[b][i] <= '0;
                end
            end
        end else begin
            // issue side (front): every slot / tile a command covers
            for (integer i = 0; i < NXS; ++i) begin
                if (f_fire && (f_op == OP_LDX) && lx_mask[i]) x_ld_iss[i] <= x_ld_iss[i] + GEN_W'(1);
            end
            if (f_fire && (((f_op == OP_LDW) && (HAS_LDW != 0)) || (f_op == OP_LDWS))) w_ld_iss[f_ldw_blk][f_rs2[1:0]] <= w_ld_iss[f_ldw_blk][f_rs2[1:0]] + GEN_W'(1);
            if (f_fire && (f_op == OP_GEMM)) begin
                w_rd_iss[f_gm_blk][gc_ws[1:0]] <= w_rd_iss[f_gm_blk][gc_ws[1:0]] + GEN_W'(1);
            end
            for (integer i = 0; i < 16; ++i) begin
                automatic logic [TL_W-1:0] tg = set_tile(gc_tile, i);
                automatic logic [TL_W-1:0] ts = set_tile(sc_tile, i);
                if (f_fire && (f_op == OP_GEMM) && gc_tmask[i]) a_gm_iss[f_gm_blk][tg] <= a_gm_iss[f_gm_blk][tg] + GEN_W'(1);
                if (f_fire && (f_op == OP_ACCST) && sc_tmask[i]) a_st_iss[f_st_blk][ts] <= a_st_iss[f_st_blk][ts] + GEN_W'(1);
            end
            // done side (engines)
            for (integer i = 0; i < NXS; ++i) begin
                automatic logic [GEN_W-1:0] n = '0;
                for (integer b = 0; b < NB; ++b) n = n + GEN_W'(gm_sl_ev[b] && (gm_sl_xs[b] == XS_W'(i)));
                if (ldx_done_ev && ldx_done_mask[i]) x_ld_done[i] <= x_ld_done[i] + GEN_W'(1);
                x_rd_iss[i]  <= x_rd_iss[i] + GEN_W'(f_fire && (f_op == OP_GEMM) && gc_xmask[i]);
                x_rd_done[i] <= x_rd_done[i] + n;
            end
            for (integer b = 0; b < NB; ++b) begin
                for (integer i = 0; i < NWS; ++i) begin
                    w_ld_done[b][i] <= w_ld_done[b][i]
                        + GEN_W'(ldw_done_ev[b] && (ldw_done_slot[b] == 2'(i)))
                        + GEN_W'(lws_done_ev && (lws_done_blk == 2'(b)) && (lws_done_slot == 2'(i)));
                end
                if (gm_done_ev[b]) w_rd_done[b][gm_done_ws[b]] <= w_rd_done[b][gm_done_ws[b]] + GEN_W'(1);
                if (gm_sl_ev[b])   a_gm_done[b][gm_sl_tile[b]] <= a_gm_done[b][gm_sl_tile[b]] + GEN_W'(1);
                if (st_tl_ev[b])   a_st_done[b][st_tl_tile[b]] <= a_st_done[b][st_tl_tile[b]] + GEN_W'(1);
            end
        end
    end

    // ===================================================================================================
    // Queues
    // ===================================================================================================
    ldx_cmd_t f_ldx;
    always_comb begin
        f_ldx.wid    = f_wid;
        f_ldx.src    = f_rs1;
        f_ldx.slot   = lx_slot0;
        f_ldx.rows   = 8'(fc_xrows);
        f_ldx.kt     = KBX_W'(fc_kt);
        f_ldx.xkoff  = fc_xkoff_ch;
        f_ldx.stride = fc_xstride;
        f_ldx.mask   = lx_mask;
        for (integer i = 0; i < NXS; ++i) f_ldx.cap[i] = x_rd_iss[i];
    end
    ldw_cmd_t f_ldw;
    always_comb begin
        f_ldw.wid    = f_wid;
        f_ldw.src    = f_rs1;
        f_ldw.slot   = f_rs2[1:0];
        f_ldw.rows   = 7'(fc_wrows);
        f_ldw.kt     = KB_W'(fc_kt);
        f_ldw.layout = fc_wlayout[0];
        f_ldw.stride = fc_wstride;
        f_ldw.cap    = w_rd_iss[f_ldw_blk][f_rs2[1:0]];
    end
    gemm_cmd_t f_gm;
    always_comb begin
        f_gm.wid   = f_wid;
        f_gm.k     = KB_W'(f_rs1);
        f_gm.koff  = KB_W'({gc_koff, 4'b0});
        f_gm.xkoff = fc_xkoff_ch;
        f_gm.xs    = gc_xs;
        f_gm.ws    = gc_ws[1:0];
        f_gm.tile  = gc_tile;
        f_gm.ns    = gc_ns;
        f_gm.accum = gc_acc;
        f_gm.xmask = gc_xmask;
        f_gm.tmask = gc_tmask;
        for (integer i = 0; i < NXS; ++i) f_gm.capx[i] = x_ld_iss[i];
        f_gm.capw  = w_ld_iss[f_gm_blk][gc_ws[1:0]];
        for (integer i = 0; i < 16; ++i) f_gm.capa[i] = a_st_iss[f_gm_blk][set_tile(gc_tile, i)];
    end
    st_cmd_t f_st;
    always_comb begin
        f_st.wid    = f_wid;
        f_st.dst    = f_rs1;
        f_st.stride = (fc_accstr == 32'd0) ? 32'd256 : fc_accstr;
        f_st.tile   = sc_tile;
        f_st.ns     = sc_ns;
        for (integer i = 0; i < 16; ++i) f_st.cap[i] = a_gm_iss[f_st_blk][set_tile(sc_tile, i)];
        f_st.fp     = sc_fp;
        f_st.nc     = sc_nc;
        f_st.os     = sc_os;
    `ifdef VX_CFG_TCU_SEQ_OSTREAM
        f_st.cm     = sc_cm;
    `else
        f_st.cm     = 1'b0;
    `endif
    `ifdef VX_CFG_TCU_SEQ_STF
        f_st.wsp    = cfg_r[f_wid][CFG_WSCALE];
        f_st.xsp    = cfg_r[f_wid][CFG_XSCALE];
        f_st.nlim   = 7'(cfg_r[f_wid][CFG_LIMITS][6:0]);
        f_st.mlim   = (LB != 0) ? 8'(cfg_r[f_wid][CFG_LIMITS][15:8]) : 8'(cfg_r[f_wid][CFG_LIMITS][11:8]);
    `else
        f_st.wsp    = '0; f_st.xsp = '0; f_st.nlim = '0; f_st.mlim = '0;
    `endif
    end
    `RUNTIME_ASSERT(~(f_fire && (f_op == OP_LDX)) || ((fc_kt[3:0] == 4'd0) && (fc_kt <= 32'(KT_MAX)) && ((32'(fc_xkoff_ch) * 8 + fc_kt) <= 32'(KX_MAX)) && (fc_xrows >= 32'd1)
                     && (fc_xrows <= 32'(XROWS * NXS)) && ((LB != 0) || (fc_xrows <= 32'd8)) && (f_rs1[1:0] == 2'd0) && (fc_xstride[1:0] == 2'd0)
                     && (fc_xkoff_ch[2:0] == 3'd0)),
        ("%t: *** %s tbuf.ldx: illegal (src=0x%0h kt=%0d rows=%0d stride=%0d xkoff=%0d)", $time, INSTANCE_ID, f_rs1, fc_kt, fc_xrows, fc_xstride, 32'(fc_xkoff_ch) * 8))
    `RUNTIME_ASSERT(~(f_fire && (f_op == OP_LDW)) || ((fc_kt[3:0] == 4'd0) && (fc_kt <= 32'(KT_MAX)) && (fc_wrows >= 32'd1) && (fc_wrows <= 32'd64) && (f_rs1[1:0] == 2'd0) && (fc_wstride[1:0] == 2'd0)),
        ("%t: *** %s tbuf.ldw: illegal (src=0x%0h kt=%0d rows=%0d stride=%0d; v1: rows <= 64)", $time, INSTANCE_ID, f_rs1, fc_kt, fc_wrows, fc_wstride))
    `RUNTIME_ASSERT(~(f_fire && (f_op == OP_LDW) && (HAS_LDW == 0)),
        ("%t: *** %s tbuf.ldw on a VX_CFG_TCU_SEQ_NO_LDW build (W slots are filled only by tbuf.ldws stream landing)", $time, INSTANCE_ID))
    `RUNTIME_ASSERT(~(f_fire && (f_op == OP_ACCST)) || ((f_rs1[1:0] == 2'd0) && (fc_accstr[1:0] == 2'd0)),
        ("%t: *** %s tacc.st: unaligned dst 0x%0h / stride %0d", $time, INSTANCE_ID, f_rs1, fc_accstr))

    always_ff @(posedge clk) begin
        if (reset) begin
            ldx_cnt <= '0; ldx_wp <= 1'b0; ldx_rp <= 1'b0;
            for (integer b = 0; b < NB; ++b) begin
                ldw_cnt[b] <= '0; ldw_wp[b] <= 1'b0; ldw_rp[b] <= 1'b0;
                gm_cnt[b]  <= '0; gm_wp[b]  <= 1'b0; gm_rp[b]  <= 1'b0;
                st_cnt[b]  <= '0; st_wp[b]  <= '0; st_rp[b]  <= '0;
            end
        end else begin
            begin
                automatic logic push = f_fire && (f_op == OP_LDX);
                if (push) begin ldx_q[ldx_wp] <= f_ldx; ldx_wp <= ~ldx_wp; end
                if (ldx_pop) ldx_rp <= ~ldx_rp;
                ldx_cnt <= ldx_cnt + 2'(push) - 2'(ldx_pop);
            end
            for (integer b = 0; b < NB; ++b) begin
                automatic logic pw = f_fire && (f_op == OP_LDW)  && (f_ldw_blk == 2'(b)) && (HAS_LDW != 0);
                automatic logic pg = f_fire && (f_op == OP_GEMM) && (f_gm_blk  == 2'(b));
                automatic logic ps = f_fire && (f_op == OP_ACCST) && (f_st_blk == 2'(b));
                if (pw) begin ldw_q[b][ldw_wp[b]] <= f_ldw; ldw_wp[b] <= ~ldw_wp[b]; end
                if (ldw_pop[b]) ldw_rp[b] <= ~ldw_rp[b];
                ldw_cnt[b] <= ldw_cnt[b] + 2'(pw) - 2'(ldw_pop[b]);
                if (pg) begin gm_q[b][gm_wp[b]] <= f_gm; gm_wp[b] <= ~gm_wp[b]; end
                if (gm_pop[b]) gm_rp[b] <= ~gm_rp[b];
                gm_cnt[b] <= gm_cnt[b] + 2'(pg) - 2'(gm_pop[b]);
                if (ps) begin st_q[b][st_wp[b]] <= f_st; st_wp[b] <= st_wp[b] + STQ_W'(1); end
                if (st_pop[b]) st_rp[b] <= st_rp[b] + STQ_W'(1);
                st_cnt[b] <= st_cnt[b] + (STQ_W+1)'(ps) - (STQ_W+1)'(st_pop[b]);
            end
        end
    end

    // ===================================================================================================
    // Result FIFO + per-slice output
    // ===================================================================================================
    wire res_push = (f_fire && ~f_parks) || wrel_fire;
    res_ent_t res_in;
    always_comb begin
        res_in = '0;
        if (wrel_fire) begin
            res_in.hdr   = wait_hdr[wrel_w];
            res_in.slice = NS_W'(wid_to_isw(wrel_w));
        end else begin
            res_in.hdr   = fcmd.header;
            res_in.slice = fsel;
        end
        res_in.hdr.wb       = 1'b0;
        res_in.hdr.wr_xregs = '0;
        res_in.hdr.sop      = 1'b1;
        res_in.hdr.eop      = 1'b1;
    end
    wire res_head_v = (res_cnt != 0);
    res_ent_t res_head;
    assign res_head = res_q[res_rp];
    wire res_pop = res_head_v && res_ready[res_head.slice];
    always_ff @(posedge clk) begin
        if (reset) begin
            res_cnt <= '0; res_wp <= '0; res_rp <= '0;
        end else begin
            if (res_push) begin res_q[res_wp] <= res_in; res_wp <= res_wp + 1'b1; end
            if (res_pop) res_rp <= res_rp + 1'b1;
            res_cnt <= res_cnt + (`CLOG2(RQ+1))'(res_push) - (`CLOG2(RQ+1))'(res_pop);
        end
    end
    for (genvar s = 0; s < NS; ++s) begin : g_res
        assign res_valid[s]       = res_head_v && (res_head.slice == NS_W'(s));
        assign res_data[s].header = res_head.hdr;
        assign res_data[s].data   = '0;
    end
    assign unlock_valid = wrel_fire;
    assign unlock_wid   = wrel_w;

    // ===================================================================================================
    // Slot storage: X (per core) and W (per block), 8 banks x 64-bit chunks
    // ===================================================================================================
    // X banks: write port from the LSU response, read port shared by the NB MAC fills (one block per cycle)
    logic [7:0]            xb_we;
    logic [7:0][XA_W-1:0]  xb_wa;
    logic [7:0][63:0]      xb_wd;
    logic [7:0][7:0]       xb_wbe;
    logic                  xb_re;
    logic [7:0][XA_W-1:0]  xb_ra;
    logic [7:0][63:0]      xb_rd;
    // (LBATCH: 16 slots x 8 rows x KX_MAX bytes = 8 banks of XD 64-bit entries in URAM: KX_MAX 12288 -> 6 URAM per bank)
    for (genvar bk = 0; bk < 8; ++bk) begin : g_xbank
        reg [63:0] rd_r;
        if (LB != 0) begin : g_u
            // The read address and enable are registered first (XRL = 2): the grant / slot / chunk cone then ends at
            // a flip-flop instead of running on through the 6-deep URAM cascade (p8-int c12k placed worst path,
            // fl_g -> fl_w_av -> xr_sel -> address -> CAS_IN_ADDR, -1.0 ns at 5 ns). The fill uses the X data only
            // after the group's 8 W read steps, so the extra cycle is never exposed.
            (* ram_style = "ultra" *) reg [63:0] mem [XD];
            reg             re_q;
            reg [XA_W-1:0]  ra_q;
            always_ff @(posedge clk) begin
                if (xb_we[bk]) begin
                    for (integer j = 0; j < 8; ++j) begin
                        if (xb_wbe[bk][j]) mem[xb_wa[bk]][j*8 +: 8] <= xb_wd[bk][j*8 +: 8];
                    end
                end
                re_q <= xb_re;
                ra_q <= xb_ra[bk];
                if (re_q) rd_r <= mem[ra_q];
            end
        end else begin : g_b
            (* ram_style = "block" *) reg [63:0] mem [XD];
            always_ff @(posedge clk) begin
                if (xb_we[bk]) begin
                    for (integer j = 0; j < 8; ++j) begin
                        if (xb_wbe[bk][j]) mem[xb_wa[bk]][j*8 +: 8] <= xb_wd[bk][j*8 +: 8];
                    end
                end
                if (xb_re) rd_r <= mem[xb_ra[bk]];
            end
        end
        assign xb_rd[bk] = rd_r;
    end

    // ===================================================================================================
    // Phase-4 stream landing (TSU -> W slot): expectation FIFOs and beat acceptance
    // ===================================================================================================
    // A beat for (blk, slot) is accepted when that slot has an outstanding tbuf.ldws whose WAR cap is met
    // (every tgemm issued before it that reads the slot has finished) and the block's W banks are not taking
    // an LSU-loader write this cycle. The transfer's completion pulse retires the expectation exactly like a
    // tbuf.ldw completion (w_ld_done++, the issuing warp's pending count--), so tgemm's RAW interlock and
    // twait need no change.
    wire [NB-1:0] wb_lsu_busy;
`ifdef VX_CFG_TSU_ENABLE
    // One lane per TSU worker (phase-4 feed): lane l only carries blocks b with b mod WLL == l, so the lanes
    // write disjoint blocks and are accepted independently in the same cycle.
    localparam WLL = VX_dxa_pkg::TSU_WL_LANES;
    wire [WLL-1:0][1:0] wl_blk;
    wire [WLL-1:0][1:0] wl_slot;
    wire [WLL-1:0]      wl_fire;
    // Per-slot landing readiness (an expectation is queued and its WAR cap is met), registered (default; opt-out
    // -DVX_CFG_TCU_SEQ_WL_RDY_NOREG): the lws_rp -> head cap -> w_rd_done compare cone then no longer runs on
    // through the TSU worker's landing skid buffer into the W-bank URAM write port (p8-int c12k placed: -0.92 ns).
    // Exact: readiness rises long before the first beat (a transfer starts only after its wl_go, which is the same
    // condition, and its beats follow a memory round trip), and it falls only at the landing's own done, after its
    // last beat; the next transfer's beats again need a new wl_go first. Asserted below in simulation.
    logic [NB-1:0][NWS-1:0] wl_rdy_c;
    always_comb begin
        for (integer b = 0; b < NB; ++b) for (integer i = 0; i < NWS; ++i)
            wl_rdy_c[b][i] = (lws_cnt[b][i] != 2'd0) && gen_ok(w_rd_done[b][i], lws_q[b][i][lws_rp[b][i]].cap);
    end
`ifdef VX_CFG_TCU_SEQ_WL_RDY_NOREG
    wire [NB-1:0][NWS-1:0] wl_rdy = wl_rdy_c;
`else
    reg  [NB-1:0][NWS-1:0] wl_rdy;
    always_ff @(posedge clk) begin
        if (reset) wl_rdy <= '0;
        else       wl_rdy <= wl_rdy_c;
    end
`endif
    for (genvar l = 0; l < WLL; ++l) begin : g_wl_lane
        lws_ent_t wl_head;
        assign wl_blk[l]  = wl_beat[l].blk;
        assign wl_slot[l] = wl_beat[l].slot;
        assign wl_head    = lws_q[wl_blk[l]][wl_slot[l]][lws_rp[wl_blk[l]][wl_slot[l]]];
        assign wl_ready[l] = (32'(wl_blk[l]) < NB) && wl_rdy[wl_blk[l]][wl_slot[l]] && ~wb_lsu_busy[wl_blk[l]];
        assign wl_fire[l] = wl_valid[l] && wl_ready[l];
        `RUNTIME_ASSERT(~wl_fire[l] || wl_rdy_c[wl_blk[l]][wl_slot[l]],
            ("%t: *** %s landing lane %0d: beat accepted on stale readiness (blk %0d slot %0d)", $time, INSTANCE_ID, l, wl_blk[l], wl_slot[l]))
    `ifdef VX_DBG_LAND_MONITOR
        // landing race monitor (simulation): beats presented with no expectation / WAR cap not met; must stay 0
        reg [31:0] dbg_noexp, dbg_nocap;
        always @(posedge clk) begin
            if (reset) begin dbg_noexp <= 0; dbg_nocap <= 0; end
            else begin
                if (wl_valid[l] && (lws_cnt[wl_blk[l]][wl_slot[l]] == 2'd0)) dbg_noexp <= dbg_noexp + 1;
                if (wl_valid[l] && (lws_cnt[wl_blk[l]][wl_slot[l]] != 2'd0) && ~gen_ok(w_rd_done[wl_blk[l]][wl_slot[l]], wl_head.cap))
                    dbg_nocap <= dbg_nocap + 1;
                if (wl_done_valid && (32'(wl_done.blk) % WLL == l))
                    $display("%t LANDMON lane %0d done: beats waited no-exp %0d no-cap %0d", $time, l, dbg_noexp, dbg_nocap);
            end
        end
    `endif
        `UNUSED_VAR (wl_head.wid)
        `UNUSED_VAR (wl_head.cap)   // read only by the landing monitor (VX_DBG_LAND_MONITOR)
        `RUNTIME_ASSERT(~wl_valid[l] || ((32'(wl_blk[l]) % WLL) == l),
            ("%t: *** %s landing lane %0d carries block %0d (lanes own blocks b mod %0d)", $time, INSTANCE_ID, l, wl_blk[l], WLL))
        `RUNTIME_ASSERT(~wl_fire[l] || ((wl_beat[l].simt ? (32'(wl_beat[l].seg) >> 3) : 32'(wl_beat[l].seg)) < CX),
            ("%t: *** %s stream landing segment %0d beyond KT_MAX", $time, INSTANCE_ID, wl_beat[l].seg))
    end
    // Landing start gate (TSU workers hold a TILEBUF_B transfer until its bit is set): the slot's oldest expectation is
    // queued and its WAR cap is met, so every beat of that landing is accepted on arrival. Without it a transfer
    // could start before its tbuf.ldws reached this front (the TSU issue is not ordered against TCU commands) and its
    // beats would wait in the TSU; on silicon those stalled stream responses back-pressured HBM into the core's own
    // X loads that the expectation was queued behind (u50p5_1c100 hang at 4 concurrent 128 KB landings).
    for (genvar g = 0; g < VX_dxa_pkg::TSU_WL_GO_W; ++g) begin : g_wl_go
        localparam GB = g / NWS, GS = g % NWS;
        if (GB < NB) begin : g_b
            assign wl_go[g] = (lws_cnt[GB][GS] != 2'd0) && gen_ok(w_rd_done[GB][GS], lws_q[GB][GS][lws_rp[GB][GS]].cap);
        end else begin : g_nb
            assign wl_go[g] = 1'b0;
        end
    end
    assign lws_done_ev   = wl_done_valid;
    assign lws_done_blk  = wl_done.blk;
    assign lws_done_slot = wl_done.slot;
    assign lws_done_head = lws_q[wl_done.blk][wl_done.slot][lws_rp[wl_done.blk][wl_done.slot]];
    `RUNTIME_ASSERT(~wl_done_valid || (lws_cnt[wl_done.blk][wl_done.slot] != 2'd0),
        ("%t: *** %s stream landing done without a tbuf.ldws (blk=%0d slot=%0d)", $time, INSTANCE_ID, wl_done.blk, wl_done.slot))
`else
    wire       wl_fire = 1'b0;
    `UNUSED_VAR (wl_fire)
    `UNUSED_VAR (wb_lsu_busy)
    assign lws_done_ev   = 1'b0;
    assign lws_done_blk  = '0;
    assign lws_done_slot = '0;
    assign lws_done_head = '0;
`endif
    always_ff @(posedge clk) begin
        if (reset) begin
            for (integer b = 0; b < NB; ++b) for (integer i = 0; i < NWS; ++i) begin
                lws_cnt[b][i] <= '0; lws_wp[b][i] <= 1'b0; lws_rp[b][i] <= 1'b0;
            end
        end else begin
            for (integer b = 0; b < NB; ++b) for (integer i = 0; i < NWS; ++i) begin
                automatic logic push = f_fire && (f_op == OP_LDWS) && (f_ldw_blk == 2'(b)) && (f_rs2[1:0] == 2'(i));
                automatic logic pop  = lws_done_ev && (lws_done_blk == 2'(b)) && (lws_done_slot == 2'(i));
                if (push) begin
                    lws_q[b][i][lws_wp[b][i]] <= '{wid: f_wid, cap: w_rd_iss[b][i]};
                    lws_wp[b][i] <= ~lws_wp[b][i];
                end
                if (pop) lws_rp[b][i] <= ~lws_rp[b][i];
                lws_cnt[b][i] <= lws_cnt[b][i] + 2'(push) - 2'(pop);
            end
        end
    end

    // ---------------------------------------------------------------------------------------------------
    // Landed watermark (G4 feed): a tgemm may start on a W slot whose stream landing is still in flight and
    // consume it k-group by k-group as it lands. A k-group is 64 k bytes of all 64 rows = 64 beats in both
    // landing layouts (SIMT8: 8 k-chunks x 8 row-octets; row-major: one 64 B segment of each of the 64 rows).
    // Per block, one tracker follows the landing currently writing the block (one TSU worker per block, one
    // transfer at a time): a beat counter per k-group (beats may arrive in any order: masters interleave
    // bursts) and wm = the number of leading complete groups. The tracker is cleared by the landing's done.
    // A beat for a different slot while the tracker is busy is landed but not tracked (its tgemm falls back
    // to the whole-transfer wait), so the watermark only ever claims groups whose 64 beats were all written.
    // ---------------------------------------------------------------------------------------------------
    localparam LG_N   = KT_MAX / 64;              // k-groups per slot row
    localparam LWM_W  = `CLOG2(LG_N + 1);
    wire [NB-1:0]              trk_v;
    wire [1:0]                 trk_slot [NB];
    wire [LWM_W-1:0]           trk_wm   [NB];
    wire [NB-1:0]              lws_beat_ev;       // a beat landed in block b this cycle
    wire [1:0]                 lws_beat_slot [NB];
`ifdef VX_CFG_TSU_ENABLE
`ifndef VX_CFG_TCU_SEQ_NO_LAND_WM
    localparam LG_W   = `UP(`CLOG2(LG_N));
    for (genvar b = 0; b < NB; ++b) begin : g_trk
        localparam LN = b % WLL;
        wire        bt_fire = wl_fire[LN] && (wl_blk[LN] == 2'(b));
        wire [1:0]  bt_slot = wl_slot[LN];
        wire [LG_W-1:0] bt_grp = wl_beat[LN].simt ? LG_W'(32'(wl_beat[LN].seg) >> 3) : LG_W'(wl_beat[LN].seg);
        wire        dn = lws_done_ev && (lws_done_blk == 2'(b));
        reg         v_r;
        reg  [1:0]  slot_r;
        reg  [6:0]  cnt_r [LG_N];
        reg  [LWM_W-1:0] wm_r;
        // the tracked landing ends this cycle: a beat in the same cycle starts a new one
        wire        cur_v  = v_r && ~(dn && (lws_done_slot == slot_r));
        wire        start  = bt_fire && ~cur_v;
        wire        count  = bt_fire && cur_v && (bt_slot == slot_r);
        wire        wm_adv = cur_v && (32'(wm_r) < LG_N) && (cnt_r[LG_W'(wm_r)] == 7'd64);
        always_ff @(posedge clk) begin
            if (reset) begin
                v_r <= 1'b0;
            end else begin
                if (start) begin
                    v_r    <= 1'b1;
                    slot_r <= bt_slot;
                    wm_r   <= '0;
                    for (integer g = 0; g < LG_N; ++g) cnt_r[g] <= (LG_W'(g) == bt_grp) ? 7'd1 : 7'd0;
                end else begin
                    if (~cur_v) v_r <= 1'b0;
                    if (count) cnt_r[bt_grp] <= cnt_r[bt_grp] + 7'd1;
                    if (wm_adv) wm_r <= wm_r + LWM_W'(1);
                end
            end
        end
        `RUNTIME_ASSERT(~count || (cnt_r[bt_grp] != 7'd64),
            ("%t: *** %s blk%0d landing k-group %0d overflows (a second landing reached slot %0d before the first closed)", $time, INSTANCE_ID, b, bt_grp, slot_r))
        assign trk_v[b]         = v_r;
        assign trk_slot[b]      = slot_r;
        assign trk_wm[b]        = wm_r;
        assign lws_beat_ev[b]   = bt_fire;
        assign lws_beat_slot[b] = bt_slot;
    end
`else
    for (genvar b = 0; b < NB; ++b) begin : g_trk
        localparam LN = b % WLL;
        assign trk_v[b] = 1'b0; assign trk_slot[b] = '0; assign trk_wm[b] = '0;
        assign lws_beat_ev[b]   = wl_fire[LN] && (wl_blk[LN] == 2'(b));
        assign lws_beat_slot[b] = wl_slot[LN];
    end
`endif
`else
    for (genvar b = 0; b < NB; ++b) begin : g_trk
        assign trk_v[b] = 1'b0; assign trk_slot[b] = '0; assign trk_wm[b] = '0;
        assign lws_beat_ev[b] = 1'b0; assign lws_beat_slot[b] = '0;
    end
`endif

    // W banks per block
    logic [NB-1:0][7:0]            wb_we;
    logic [NB-1:0][7:0][WA_W-1:0]  wb_wa;
    logic [NB-1:0][7:0][63:0]      wb_wd;
    logic [NB-1:0][7:0][7:0]       wb_wbe;
    logic [NB-1:0]                 wb_re;
    logic [NB-1:0][7:0][WA_W-1:0]  wb_ra;
    logic [NB-1:0][7:0][63:0]      wb_rd;
    for (genvar b = 0; b < NB; ++b) begin : g_wbanks
        for (genvar bk = 0; bk < 8; ++bk) begin : g_wbank
            (* ram_style = "ultra" *) reg [63:0] mem [WD];
            reg [63:0] rd_r;
            always_ff @(posedge clk) begin
                if (wb_we[b][bk]) begin
                    for (integer j = 0; j < 8; ++j) begin
                        if (wb_wbe[b][bk][j]) mem[wb_wa[b][bk]][j*8 +: 8] <= wb_wd[b][bk][j*8 +: 8];
                    end
                end
                if (wb_re[b]) rd_r <= mem[wb_ra[b][bk]];
            end
            assign wb_rd[b][bk] = rd_r;
        end
    end

    reg [3:0] x_rows_r [NXS];   // loaded rows per X slot (0..8)
    reg [6:0] w_rows_r [NB][NWS];

    // ===================================================================================================
    // Loaders (LSU client)
    // ===================================================================================================
    // Per loader: one command at a time. Requests: 8 lanes x 4 B, lane l at word (base + l) of the run.
    //   X / row-major W: run = (row, k .. k+31) of one row.  SIMT8 W: run = chunk c of rows n0 .. n0+3.
    typedef struct packed {
        logic [LID_W-1:0] lid;
        logic [7:0]       row;
        logic [KW_W-1:0]  kw;
    } ld_tag_t;

    logic [NLD-1:0]          lq_valid;
    lsu_req_data_t           lq_req [NLD];
    wire  [NLD-1:0]          lq_grant;

    // loader state (driven inside g_ld_seq)
    wire [NLD-1:0]           ld_act;
    wire [NLD-1:0]           ld_reqs_done;
    wire [7:0]               ld_row  [NLD];   // X: m, W row-major: n, W simt: n0
    wire [KBX_W-1:0]         ld_k    [NLD];   // byte offset (row-major) or chunk*8 (simt)
    // Loader line origin (default): src + row*stride (row-major) or src + chunk*stride (SIMT8), kept incrementally
    // (+stride when the strided index advances), so the request address needs no row x stride multiply (2-core /
    // 1-core post-place 175 MHz critical path). Opt-out: -DVX_CFG_TCU_SEQ_LDADDR_MUL (the multiply).
    wire [31:0]              ld_lo   [NLD];

    // current command per loader
    wire [31:0]       lc_src    [NLD];
    wire [7:0]        lc_rows   [NLD];
    wire [KBX_W-1:0]  lc_kt     [NLD];
    wire              lc_layout [NLD];
    wire [31:0]       lc_stride [NLD];
    wire              lc_ready  [NLD];   // command present and dependencies met
    ldx_cmd_t lx_head;
    assign lx_head = ldx_q[ldx_rp];
    assign lc_src[0]    = lx_head.src;
    assign lc_rows[0]   = 8'(lx_head.rows);
    assign lc_kt[0]     = lx_head.kt;
    assign lc_layout[0] = 1'b0;
    assign lc_stride[0] = lx_head.stride;
    logic lx_war_ok;
    always_comb begin
        lx_war_ok = 1'b1;
        for (integer i = 0; i < NXS; ++i)
            if (lx_head.mask[i] && ~gen_ok(x_rd_done[i], lx_head.cap[i])) lx_war_ok = 1'b0;
    end
    assign lc_ready[0]  = (ldx_cnt != 0) && lx_war_ok;
    ldw_cmd_t lw_head [NB];
    for (genvar b = 0; b < NB; ++b) begin : g_lw_head
        assign lw_head[b]       = ldw_q[b][ldw_rp[b]];
        assign lc_src[b+1]      = lw_head[b].src;
        assign lc_rows[b+1]     = 8'(lw_head[b].rows);
        assign lc_kt[b+1]       = KBX_W'(lw_head[b].kt);
        assign lc_layout[b+1]   = lw_head[b].layout;
        assign lc_stride[b+1]   = lw_head[b].stride;
        assign lc_ready[b+1]    = (HAS_LDW != 0) && (ldw_cnt[b] != 0) && gen_ok(w_rd_done[b][lw_head[b].slot], lw_head[b].cap);
    end

`ifdef VX_CFG_LMEM_ENABLE
    localparam LMEM_WORD_LSB = `VX_CFG_LMEM_LOG_SIZE - 2;
    localparam [LSU_ADDR_WIDTH-1:0] LMEM_WORD_BASE = LSU_ADDR_WIDTH'(`VX_CFG_XLEN'(`VX_MEM_LMEM_BASE_ADDR) >> 2);
`endif

    for (genvar l = 0; l < NLD; ++l) begin : g_ld_req
        // request for the current position
        always_comb begin
            automatic logic [31:0] base;
            automatic logic [3:0]  nlanes;
            lq_req[l] = '0;
            lq_req[l].rw = 1'b0;
            if (lc_layout[l]) begin
                // SIMT8: chunk c = ld_k/8, rows n0..n0+3, 8 B each
            `ifdef VX_CFG_TCU_SEQ_LDADDR_MUL
                base   = lc_src[l] + (32'(ld_k[l]) >> 3) * lc_stride[l] + 32'(ld_row[l]) * 32'd8;
            `else
                base   = ld_lo[l] + 32'(ld_row[l]) * 32'd8;
            `endif
                nlanes = ((32'(lc_rows[l]) - 32'(ld_row[l])) >= 32'd4) ? 4'd8 : 4'(2 * (32'(lc_rows[l]) - 32'(ld_row[l])));
            end else begin
            `ifdef VX_CFG_TCU_SEQ_LDADDR_MUL
                base   = lc_src[l] + 32'(ld_row[l]) * lc_stride[l] + 32'(ld_k[l]);
            `else
                base   = ld_lo[l] + 32'(ld_k[l]);
            `endif
                nlanes = ((32'(lc_kt[l]) - 32'(ld_k[l])) >= 32'd32) ? 4'd8 : 4'((32'(lc_kt[l]) - 32'(ld_k[l])) >> 2);
            end
            for (integer i = 0; i < NL; ++i) begin
                automatic mem_bus_attr_t a;
                automatic logic [LSU_ADDR_WIDTH-1:0] wa;
                wa = LSU_ADDR_WIDTH'((base >> 2) + 32'(i));
                a = '0;
            `ifdef VX_CFG_LMEM_ENABLE
                a.is_addr_local = (wa[LSU_ADDR_WIDTH-1:LMEM_WORD_LSB] == LMEM_WORD_BASE[LSU_ADDR_WIDTH-1:LMEM_WORD_LSB]);
            `endif
                lq_req[l].mask[i]   = (4'(i) < nlanes);
                lq_req[l].addr[i]   = wa;
                lq_req[l].byteen[i] = {LSU_WORD_SIZE{1'b1}};
                lq_req[l].attr[i]   = a;
                lq_req[l].data[i]   = '0;
            end
            begin
                automatic ld_tag_t t;
                t.lid = LID_W'(l);
                t.row = ld_row[l];
                t.kw  = lc_layout[l] ? KW_W'(32'(ld_k[l]) >> 2) : KW_W'(32'(ld_k[l]) >> 2);
                lq_req[l].tag = LSU_CLIENT_TAG_WIDTH'(t);
            end
        end
        assign lq_valid[l] = ld_act[l] && ~ld_reqs_done[l];
    end

    // round-robin over loaders
    localparam LID_RR_W = `UP(LID_W);
    reg [LID_RR_W-1:0] ld_rr_r;
    logic [LID_RR_W-1:0] ld_sel;
    logic                ld_any;
    always_comb begin
        ld_sel = ld_rr_r;
        ld_any = 1'b0;
        for (integer i = 0; i < NLD; ++i) begin
            automatic logic [LID_RR_W-1:0] s = LID_RR_W'((32'(ld_rr_r) + i) % NLD);
            if (!ld_any && lq_valid[s]) begin
                ld_sel = s;
                ld_any = 1'b1;
            end
        end
    end
    // the fp32 dequant store unit (tacc.st fp) takes the LSU client port when no loader requests it
    wire           dqr_valid;
    lsu_req_data_t dqr_req;
`ifdef VX_CFG_TCU_SEQ_LDREQ_NOREG
    assign mem_if.req_valid = ld_any || dqr_valid;
    assign mem_if.req_data  = ld_any ? lq_req[ld_sel] : dqr_req;
    wire ld_req_fire = ld_any && mem_if.req_ready;
    wire dqr_fire    = ~ld_any && dqr_valid && mem_if.req_ready;
`else
    // Loader request register (default): the loaders' requests (slot loads only, never stores) pass a 2-entry
    // skid buffer before the LSU client port, so the loader address cone (queue head, row x stride, lane
    // addresses) does not chain into the LSU scheduler's request queue in one cycle (2-core post-place critical
    // path at 150 MHz). The dequant unit's stores keep the direct path (their acceptance is their completion);
    // they still yield to the loaders: the port goes to them only while the buffer is empty.
    wire           lb_valid, lb_ready_in;
    lsu_req_data_t lb_req;
    VX_elastic_buffer #(
        .DATAW   ($bits(lsu_req_data_t)),
        .SIZE    (2),
        .OUT_REG (1)
    ) ld_req_buf (
        .clk       (clk),
        .reset     (reset),
        .valid_in  (ld_any),
        .ready_in  (lb_ready_in),
        .data_in   (lq_req[ld_sel]),
        .data_out  (lb_req),
        .ready_out (mem_if.req_ready),
        .valid_out (lb_valid)
    );
    assign mem_if.req_valid = lb_valid || dqr_valid;
    assign mem_if.req_data  = lb_valid ? lb_req : dqr_req;
    wire ld_req_fire = ld_any && lb_ready_in;
    wire dqr_fire    = ~lb_valid && dqr_valid && mem_if.req_ready;
`endif
    for (genvar l = 0; l < NLD; ++l) begin : g_lq_grant
        assign lq_grant[l] = ld_req_fire && (ld_sel == LID_RR_W'(l));
    end

    always_ff @(posedge clk) begin
        if (reset) ld_rr_r <= '0;
        else if (ld_req_fire) ld_rr_r <= LID_RR_W'((32'(ld_sel) + 1) % NLD);
    end

    // responses
    assign mem_if.rsp_ready = 1'b1;
    // LSU response as seen by the loaders / bank writes / dequant unit. Default: registered once (rsp_ready is
    // always 1, so a plain pipeline register): the LSU / LMEM-switch response cone and the W/X-bank write-port
    // cone (address, bank rotation, byte enables) no longer chain into one cycle (u50p5g post-place: 156 of the
    // 300 worst kernel paths). The bank writes, wb_lsu_busy (landing interlock) and the loader word counts all
    // use the registered response, so they stay consistent. Opt-out: -DVX_CFG_TCU_SEQ_RSP_NOREG.
    wire           lrsp_valid;
    lsu_rsp_data_t lrsp_data;
`ifdef VX_CFG_TCU_SEQ_RSP_NOREG
    assign lrsp_valid = mem_if.rsp_valid;
    assign lrsp_data  = mem_if.rsp_data;
`else
    reg            lrsp_valid_r;
    lsu_rsp_data_t lrsp_data_r;
    always_ff @(posedge clk) begin
        if (reset) lrsp_valid_r <= 1'b0;
        else       lrsp_valid_r <= mem_if.rsp_valid;
        lrsp_data_r <= mem_if.rsp_data;
    end
    assign lrsp_valid = lrsp_valid_r;
    assign lrsp_data  = lrsp_data_r;
`endif
    ld_tag_t rsp_tag;
    assign rsp_tag = ld_tag_t'(lrsp_data.tag[$bits(ld_tag_t)-1:0]);
    `UNUSED_VAR (lrsp_data.sop)
    `UNUSED_VAR (lrsp_data.eop)
    if (LSU_CLIENT_TAG_WIDTH > $bits(ld_tag_t)) begin : g_tag_unused
        `UNUSED_VAR (lrsp_data.tag[LSU_CLIENT_TAG_WIDTH-1:$bits(ld_tag_t)])
    end
    wire rsp_is_dq = (rsp_tag.lid == LID_W'(NLD));
    wire rsp_fire  = lrsp_valid && ~rsp_is_dq;     // loader responses (the dequant unit's: dq_rsp_fire)
    wire dq_rsp_fire = lrsp_valid && rsp_is_dq;
    wire [3:0] rsp_nwords = 4'($countones(lrsp_data.mask));

    // loader sequencing
    wire [NLD-1:0] ld_start, ld_finish;
    for (genvar l = 0; l < NLD; ++l) begin : g_ld_seq
        reg             act_r, reqs_done_r;
        reg [7:0]       row_r;
        reg [KBX_W-1:0] k_r;
        reg [31:0]      words_exp_r, words_got_r;
        reg [31:0]      lo_r;
        assign ld_lo[l] = lo_r;
    `ifdef VX_CFG_TCU_SEQ_LDADDR_MUL
        `UNUSED_VAR (ld_lo[l])
    `endif
        wire got = rsp_fire && (rsp_tag.lid == LID_W'(l));
        assign ld_start[l]     = ~act_r && lc_ready[l];
        assign ld_act[l]       = act_r;
        assign ld_reqs_done[l] = reqs_done_r;
        assign ld_row[l]       = row_r;
        assign ld_k[l]         = k_r;
        // finish once every requested word has been written
        assign ld_finish[l]    = act_r && reqs_done_r && (words_got_r == words_exp_r);
        always_ff @(posedge clk) begin
            if (reset) begin
                act_r       <= 1'b0;
                reqs_done_r <= 1'b0;
                row_r       <= '0;
                k_r         <= '0;
                words_exp_r <= '0;
                words_got_r <= '0;
            end else begin
                if (ld_start[l]) begin
                    act_r       <= 1'b1;
                    reqs_done_r <= 1'b0;
                    row_r       <= '0;
                    k_r         <= '0;
                    words_exp_r <= (32'(lc_rows[l]) * 32'(lc_kt[l])) >> 2;
                    words_got_r <= '0;
                    lo_r        <= lc_src[l];
                end else begin
                    if (lq_grant[l]) begin
                        if (lc_layout[l]) begin
                            // advance n0 by 4; at the end of the rows go to the next chunk
                            if ((32'(row_r) + 32'd4) >= 32'(lc_rows[l])) begin
                                row_r <= '0;
                                if ((32'(k_r) + 32'd8) >= 32'(lc_kt[l])) reqs_done_r <= 1'b1;
                                k_r <= k_r + KBX_W'(8);
                                lo_r <= lo_r + lc_stride[l];
                            end else begin
                                row_r <= row_r + 8'd4;
                            end
                        end else begin
                            if ((32'(k_r) + 32'd32) >= 32'(lc_kt[l])) begin
                                k_r <= '0;
                                if ((32'(row_r) + 32'd1) >= 32'(lc_rows[l])) reqs_done_r <= 1'b1;
                                row_r <= row_r + 8'd1;
                                lo_r <= lo_r + lc_stride[l];
                            end else begin
                                k_r <= k_r + KBX_W'(32);
                            end
                        end
                    end
                    if (got) begin
                        words_got_r <= words_got_r + 32'(rsp_nwords);
                    end
                    if (ld_finish[l]) begin
                        act_r <= 1'b0;
                    end
                end
            end
        end
    end

    // response -> bank writes. Lane pair p = (2p, 2p+1) shares one 64-bit chunk.
    always_comb begin
        xb_we = '0; xb_wa = '0; xb_wd = '0; xb_wbe = '0;
        wb_we = '0; wb_wa = '0; wb_wd = '0; wb_wbe = '0;
        for (integer p = 0; p < 4; ++p) begin
            automatic logic [1:0]  m2 = lrsp_data.mask[2*p +: 2];
            automatic logic [7:0]  row;
            automatic logic [CHX_W-1:0] ch;
            automatic logic [63:0] d;
            automatic logic [7:0]  be;
            if (rsp_tag.lid == LID_W'(0)) begin
                row = rsp_tag.row;
                ch  = CHX_W'(((32'(rsp_tag.kw) + 32'(2 * p)) >> 1) + 32'(lx_head.xkoff));
            end else if ((HAS_LDW != 0) && lc_layout[rsp_is_dq ? LID_W'(0) : rsp_tag.lid]) begin
                row = rsp_tag.row + 8'(p);
                ch  = CHX_W'(32'(rsp_tag.kw) >> 1);
            end else begin
                row = rsp_tag.row;
                ch  = CHX_W'((32'(rsp_tag.kw) + 32'(2 * p)) >> 1);
            end
            d  = {lrsp_data.data[2*p+1], lrsp_data.data[2*p]};
            be = {{4{m2[1]}}, {4{m2[0]}}};
            if (rsp_fire && (m2 != 2'b00)) begin
                if (rsp_tag.lid == LID_W'(0)) begin
                    // loader row r (0..127) -> slot (first + r/8) mod NXS, row r % 8
                    automatic logic [2:0] bk = 3'(32'(row[2:0]) + 32'(ch));
                    automatic logic [XS_W-1:0] xsl = XS_W'(32'(lx_head.slot) + 32'(row >> 3));
                    xb_we[bk]  = 1'b1;
                    xb_wa[bk]  = XA_W'((32'(xsl) * XROWS + 32'(row[2:0])) * CXX + (32'(ch) >> 3));
                    xb_wd[bk]  = d;
                    xb_wbe[bk] = be;
                end else begin
                    for (integer b = 0; b < NB; ++b) begin
                        if ((HAS_LDW != 0) && (rsp_tag.lid == LID_W'(b + 1))) begin
                            automatic logic [2:0] bk = 3'(32'(row) + 32'(ch));
                            wb_we[b][bk]  = 1'b1;
                            wb_wa[b][bk]  = WA_W'((32'(lw_head[b].slot) * WROWS + 32'(row)) * CX + (32'(ch) >> 3));
                            wb_wd[b][bk]  = d;
                            wb_wbe[b][bk] = be;
                        end
                    end
                end
            end
        end
    `ifdef VX_CFG_TSU_ENABLE
        // stream landing: one 64 B row segment = chunks seg*8 .. seg*8+7 of row n -> all 8 banks, one address
        // (bank = (n + ch) mod 8, entry = (slot*64 + n)*CX + ch/8). Never overlaps an LSU write (wl_ready).
        // SIMT8 beat: 8 B piece j = chunk c (= seg) of row r0 + j (r0 = row, a multiple of 8) -> bank (r0 + j + c)
        // mod 8, entry (slot*64 + r0 + j)*CX + c/8: 8 distinct banks, one address each.
        // Block b is only ever written by lane b mod WLL (lane rule, asserted above): static lane per block, so
        // each block's bank write ports see one lane instead of a WLL-way mux (seq-area OOC: -32k LUT per core).
        // Without the LSU weight loader (NO_LDW) the landing lane is the block's only W writer: address / data /
        // byte enables follow the lane's beat unconditionally and only the write enable waits for the fire, so the
        // address cone into the URAM no longer depends on the acceptance logic.
        for (integer b = 0; b < NB; ++b) begin
            automatic integer l = b % WLL;
            automatic logic   hit = wl_fire[l] && (wl_blk[l] == 2'(b));
            if (hit || (HAS_LDW == 0)) begin
                for (integer j = 0; j < 8; ++j) begin
                    automatic logic [2:0] bk = wl_beat[l].simt ? 3'(32'(wl_beat[l].row) + 32'(j) + 32'(wl_beat[l].seg))
                                                               : 3'(32'(wl_beat[l].row) + 32'(j));
                    wb_we[b][bk]  = hit;
                    wb_wa[b][bk]  = wl_beat[l].simt
                        ? WA_W'((32'(wl_slot[l]) * WROWS + 32'(wl_beat[l].row) + 32'(j)) * CX + (32'(wl_beat[l].seg) >> 3))
                        : WA_W'((32'(wl_slot[l]) * WROWS + 32'(wl_beat[l].row)) * CX + 32'(wl_beat[l].seg));
                    wb_wd[b][bk]  = wl_beat[l].data[j*64 +: 64];
                    wb_wbe[b][bk] = 8'hFF;
                end
            end
        end
    `endif
    end
    for (genvar b = 0; b < NB; ++b) begin : g_wb_lsu_busy
        assign wb_lsu_busy[b] = (HAS_LDW != 0) && rsp_fire && (|lrsp_data.mask) && (rsp_tag.lid == LID_W'(b + 1));
    end

    // loader completion events, row-count registers
    assign ldx_pop       = ld_finish[0];
    assign ldx_done_ev   = ld_finish[0];
    assign ldx_done_wid  = lx_head.wid;
    assign ldx_done_mask = lx_head.mask;
    for (genvar b = 0; b < NB; ++b) begin : g_ldw_done
        assign ldw_pop[b]       = ld_finish[b+1];
        assign ldw_done_ev[b]   = ld_finish[b+1];
        assign ldw_done_wid[b]  = lw_head[b].wid;
        assign ldw_done_slot[b] = lw_head[b].slot;
    end
    always_ff @(posedge clk) begin
        if (reset) begin
            for (integer i = 0; i < NXS; ++i) x_rows_r[i] <= '0;
            for (integer b = 0; b < NB; ++b) for (integer i = 0; i < NWS; ++i) w_rows_r[b][i] <= '0;
        end else begin
            // slot j of the load (j = 0 .. rows/8) holds min(8, rows - 8j) rows
            for (integer i = 0; i < NXS; ++i) begin
                automatic logic [XS_W-1:0] j = XS_W'(32'(i) - 32'(lx_head.slot));
                automatic logic [8:0] rem = 9'(lx_head.rows) - 9'(32'(j) * 8);
                if (ld_start[0] && lx_head.mask[i]) x_rows_r[i] <= (rem >= 9'd8) ? 4'd8 : 4'(rem);
            end
            for (integer b = 0; b < NB; ++b) begin
                if (ld_start[b+1]) w_rows_r[b][lw_head[b].slot] <= lw_head[b].rows;
            end
            // stream landings are always full 64-row slabs
            if (lws_done_ev) w_rows_r[lws_done_blk][lws_done_slot] <= 7'd64;
            // ... and already from their first beat, for a tgemm consuming a partly landed slot (the WAR cap
            // guarantees no earlier tgemm still reads the slot once a beat is accepted)
            for (integer b = 0; b < NB; ++b) begin
                if (lws_beat_ev[b]) w_rows_r[b][lws_beat_slot[b]] <= 7'd64;
            end
        end
    end

    // ===================================================================================================
    // X read arbitration (one block per cycle reads one chunk of all 8 rows)
    // ===================================================================================================
    wire [NB-1:0]      xr_req;
    wire [NB-1:0]      xr_gnt;
    wire [XS_W-1:0]    xr_slot [NB];
    wire [CHX_W-1:0]   xr_ch   [NB];
    reg  [BK_W-1:0]    xr_rr_r;
    logic [BK_W-1:0]   xr_sel;
    logic              xr_any;
    always_comb begin
        xr_sel = xr_rr_r;
        xr_any = 1'b0;
        for (integer i = 0; i < NB; ++i) begin
            automatic logic [BK_W-1:0] s = BK_W'((32'(xr_rr_r) + i) % NB);
            if (!xr_any && xr_req[s]) begin
                xr_sel = s;
                xr_any = 1'b1;
            end
        end
    end
    always_ff @(posedge clk) begin
        if (reset) xr_rr_r <= '0;
        else if (xr_any) xr_rr_r <= BK_W'((32'(xr_sel) + 1) % NB);
    end
    for (genvar b = 0; b < NB; ++b) begin : g_xr_gnt
        assign xr_gnt[b] = xr_any && (xr_sel == BK_W'(b));
    end
    assign xb_re = xr_any;
    always_comb begin
        for (integer bk = 0; bk < 8; ++bk) begin
            automatic logic [2:0] m = 3'(bk - 32'(xr_ch[xr_sel]));
            xb_ra[bk] = XA_W'((32'(xr_slot[xr_sel]) * XROWS + 32'(m)) * CXX + (32'(xr_ch[xr_sel]) >> 3));
        end
    end
    reg [BK_W-1:0] xr_sel_d;
    reg            xr_any_d;
    reg [CHX_W-1:0] xr_ch_d;
    reg [XS_W-1:0]  xr_slot_d;
    always_ff @(posedge clk) begin
        if (reset) begin
            xr_any_d <= 1'b0;
        end else begin
            xr_any_d <= xr_any;
        end
        xr_sel_d  <= xr_sel;
        xr_ch_d   <= xr_ch[xr_sel];
        xr_slot_d <= xr_slot[xr_sel];
    end
    // X read data arrives XRL cycles after the grant: 1 (BRAM banks) or 2 (LBATCH URAM banks, registered address)
    localparam XRL = (LB != 0) ? 2 : 1;
    wire [BK_W-1:0]  xr_sel_v;
    wire             xr_any_v;
    wire [CHX_W-1:0] xr_ch_v;
    wire [XS_W-1:0]  xr_slot_v;
    if (XRL == 2) begin : g_xrl2
        reg [BK_W-1:0]  sel_r;
        reg             any_r;
        reg [CHX_W-1:0] ch_r;
        reg [XS_W-1:0]  slot_r;
        always_ff @(posedge clk) begin
            if (reset) any_r <= 1'b0;
            else       any_r <= xr_any_d;
            sel_r  <= xr_sel_d;
            ch_r   <= xr_ch_d;
            slot_r <= xr_slot_d;
        end
        assign xr_sel_v = sel_r; assign xr_any_v = any_r; assign xr_ch_v = ch_r; assign xr_slot_v = slot_r;
    end else begin : g_xrl1
        assign xr_sel_v = xr_sel_d; assign xr_any_v = xr_any_d; assign xr_ch_v = xr_ch_d; assign xr_slot_v = xr_slot_d;
    end
    // de-skewed X rows of the last read
    logic [7:0][63:0] xr_rows;
    always_comb begin
        for (integer m = 0; m < 8; ++m) begin
            automatic logic [2:0] bk = 3'(32'(m) + 32'(xr_ch_v));
            xr_rows[m] = (4'(m) < x_rows_r[xr_slot_v]) ? xb_rd[bk] : 64'd0;
        end
    end

    // ===================================================================================================
    // Per-block MAC engine, drain, store engine
    // ===================================================================================================
    // LMEM DMA requests from the store engines (round-robin)
    logic [NB-1:0]             dq_valid;
    logic [NB-1:0]             dq_rw;
    logic [NB-1:0][LMEM_ROW_W-1:0] dq_row;
    logic [NB-1:0][255:0]      dq_data;
    logic [NB-1:0][31:0]       dq_be;
    wire  [NB-1:0]             dq_grant;
    wire  [NB-1:0]             dq_rsp;

    // perf (simulation report)
    reg [63:0] perf_gemms, perf_gemm_k, perf_busy, perf_slot_wait, perf_drain, perf_ldx, perf_ldw, perf_st;
    reg [63:0] perf_lws, perf_lws_beats;   // stream landings (transfers) and landed 64 B beats

    wire [NB-1:0] perf_blk_busy, perf_blk_wait, perf_blk_drain;
    wire [NB-1:0] perf_blk_lwait, perf_blk_early;   // fill stalled on a partly landed slot; tgemm started on one
    reg  [63:0]   perf_land_wait, perf_early;
    wire [NB-1:0] perf_blk_wx, perf_blk_ww, perf_blk_wa;   // slot_wait split by the unmet interlock (X / W / acc tile)
    reg  [63:0]   perf_wait_x, perf_wait_w, perf_wait_a;
    // Cycle accounting per block inside the perf window (one category per block-cycle, in this priority):
    // exec = a tgemm in the fill/MAC/drain pipe; qwait = a tgemm queued but blocked (slot_wait);
    // st = no tgemm, tacc.st queued/active; xld = no tgemm/st, an X load queued/active (core X loader);
    // twait = none of those, a warp parked in twait/tfence; other = SIMT epilogue / issue / window tail.
    wire [NB-1:0] acb_exec, acb_qwait, acb_st, acb_xld, acb_tw, acb_oth;

    // tacc.st fp32 dequant: block store engines <-> the core's shared dequant store unit (below g_blk)
    wire [NB-1:0]        dqs_want;        // block b's store head is a tacc.st fp waiting for / owning the unit
    wire [NB-1:0]        dqb_rd;          // block b read one of its tile's beats for the unit this cycle
    wire [ACC_W-1:0]     dqb_data [NB];   // ... the beat (valid the cycle after dqb_rd)
    wire [NB-1:0]        dqs_done;        // the unit finished block b's tile
    wire                 dq_own_v;
    wire [BK_W-1:0]      dq_own;
    wire                 dq_beat_space;
    st_cmd_t             dq_sub [NB];     // block b's store head as the unit runs it (its current tile, LBATCH)

    for (genvar b = 0; b < NB; ++b) begin : g_blk
        // ------------------------------------------------ MAC fill
        gemm_cmd_t gh;
        assign gh = gm_q[b][gm_rp[b]];
        wire gh_v  = (gm_cnt[b] != 0);
        // W readiness: the slot's loads are all done, or (landed watermark) the one load still outstanding
        // is the slot's head stream landing, which the block tracker is following: then the fill consumes
        // k-group g once the watermark has passed it.
        wire gh_w_done = gen_ok(w_ld_done[b][gh.ws], gh.capw);
        wire gh_w_strm = ((gh.capw - w_ld_done[b][gh.ws]) == GEN_W'(1)) && (lws_cnt[b][gh.ws] != 2'd0)
                       && trk_v[b] && (trk_slot[b] == gh.ws);
        // a multi-slab tgemm starts once every X slot it reads is loaded and every acc tile it writes is free
        logic gh_x_ok, gh_a_ok;
        always_comb begin
            gh_x_ok = 1'b1;
            for (integer i = 0; i < NXS; ++i)
                if (gh.xmask[i] && ~gen_ok(x_ld_done[i], gh.capx[i])) gh_x_ok = 1'b0;
            gh_a_ok = 1'b1;
            for (integer i = 0; i < 16; ++i)
                if (gh.tmask[i] && ~gen_ok(a_st_done[b][set_tile(gh.tile, i)], gh.capa[i])) gh_a_ok = 1'b0;
        end
        wire gh_ok = gh_v && gh_x_ok && (gh_w_done || gh_w_strm) && gh_a_ok;

        // group buffers
        reg  [1:0]             gb_v;
        reg  [7:0][63:0]       gb_x  [2];
        reg  [63:0]            gb_w  [2][WROWS];
        reg  [1:0]             gb_first, gb_last;
        span_t                 gb_cmd [2];

        reg                    fl_act;      // filling the current command
        reg  [KB_W-1:0]        fl_g;        // group index (bytes / 8)
        reg  [3:0]             fl_t;        // 0..7 W read step, 8 = X/W reads done
        reg                    fl_buf;
        reg                    fl_xdone;
        reg  [SL_W-1:0]        fl_s;        // slab: X slot gh.xs + fl_s, acc tile gh.tile + fl_s (the W slot is stationary)
        wire                   fl_slab_last = (fl_s == gh.ns);
        wire [KB_W-1:0]        fl_groups = KB_W'(32'(gh.k) >> 3);
        wire [CH_W-1:0]        fl_ch     = CH_W'((32'(gh.koff) >> 3) + 32'(fl_g));
        // the group's W chunk has landed (whole slot loaded, or k-group fl_ch / 8 below the landed watermark)
        wire                   fl_w_av   = gh_w_done || (gh_w_strm && ((32'(fl_ch) >> 3) < 32'(trk_wm[b])));
        wire                   fl_can    = fl_act && ~gb_v[fl_buf] && fl_w_av;

        assign xr_req[b]  = fl_can && ~fl_xdone;
        assign xr_slot[b] = XS_W'(32'(gh.xs) + 32'(fl_s));
        assign xr_ch[b]   = CHX_W'(32'(gh.xkoff) + 32'(fl_ch));

        // W reads: step t reads column n = 8t + ((bk - c) mod 8) from bank bk
        wire w_rd = fl_can && (fl_t < 4'd8);
        assign wb_re[b] = w_rd;
        always_comb begin
            for (integer bk = 0; bk < 8; ++bk) begin
                automatic logic [2:0] off = 3'(bk - 32'(fl_ch));
                automatic logic [5:0] n   = 6'(32'(fl_t) * 8 + 32'(off));
                wb_ra[b][bk] = WA_W'((32'(gh.ws) * WROWS + 32'(n)) * CX + (32'(fl_ch) >> 3));
            end
        end
        reg        w_rd_d;
        reg [3:0]  w_t_d;
        `UNUSED_VAR (w_t_d[3])     // a W read step is 0..7
        reg [CH_W-1:0] w_ch_d;
        reg        w_buf_d;
        reg [1:0]  w_ws_d;
        reg        fl_last_step_d;
        reg        fl_first_g_d, fl_last_g_d;

        // X read happens with step 0; step 0 advances only once the X read is granted (or already done)
        wire step_adv  = w_rd && ((fl_t != 4'd0) || fl_xdone || xr_gnt[b]);

        // consume-side state (declared here: the buffer valid bits are cleared by the consumer)
        reg        cs_buf;
        reg [2:0]  cs_j;
        wire       cs_free;
        reg        w_buf_d_x;   // buffer that the X read granted this cycle fills
        wire       w_buf_v_x;   // ... at the time its data arrives (XRL cycles after the grant)

        always_ff @(posedge clk) begin
            if (reset) begin
                fl_act   <= 1'b0;
                fl_g     <= '0;
                fl_t     <= '0;
                fl_buf   <= 1'b0;
                fl_xdone <= 1'b0;
                fl_s     <= '0;
                w_rd_d   <= 1'b0;
                fl_last_step_d <= 1'b0;
            end else begin
                w_rd_d <= step_adv;
                fl_last_step_d <= step_adv && (fl_t == 4'd7);
                if (~fl_act) begin
                    if (gh_ok) begin
                        fl_act   <= 1'b1;
                        fl_g     <= '0;
                        fl_t     <= '0;
                        fl_xdone <= 1'b0;
                        fl_s     <= '0;
                    end
                end else begin
                    if (xr_gnt[b]) fl_xdone <= 1'b1;
                    if (step_adv) begin
                        if (fl_t == 4'd7) begin
                            fl_t     <= '0;
                            fl_xdone <= 1'b0;
                            fl_buf   <= ~fl_buf;
                            if ((32'(fl_g) + 32'd1) >= 32'(fl_groups)) begin
                                // end of a slab: the next one follows without leaving the fill (no queue pop)
                                if (fl_slab_last) begin
                                    fl_act <= 1'b0;
                                    fl_g   <= fl_g + KB_W'(1);
                                end else begin
                                    fl_s   <= fl_s + SL_W'(1);
                                    fl_g   <= '0;
                                end
                            end else begin
                                fl_g <= fl_g + KB_W'(1);
                            end
                        end else begin
                            fl_t <= fl_t + 4'd1;
                        end
                    end
                end
            end
            w_t_d   <= fl_t;
            w_ch_d  <= fl_ch;
            w_buf_d <= fl_buf;
            w_ws_d  <= gh.ws;
            fl_first_g_d <= (fl_g == '0);
            fl_last_g_d  <= ((32'(fl_g) + 32'd1) >= 32'(fl_groups));
        end
        // the command leaves the queue when its last group's reads have been issued
        assign gm_pop[b] = fl_act && step_adv && (fl_t == 4'd7) && ((32'(fl_g) + 32'd1) >= 32'(fl_groups)) && fl_slab_last;
        // the slab being read (captured with the group's last read step, as the group buffer flags)
        span_t gh_d;
        always_ff @(posedge clk) begin
            gh_d.wid   <= gh.wid;
            gh_d.xs    <= XS_W'(32'(gh.xs) + 32'(fl_s));
            gh_d.ws    <= gh.ws;
            gh_d.tile  <= TL_W'(32'(gh.tile >> 4) * 16 + 32'(4'(32'(gh.tile[3:0]) + 32'(fl_s))));
            gh_d.accum <= gh.accum;
            gh_d.last  <= fl_slab_last;
        end

        // de-skewed W read: w_rot[o] = the column of offset o (bank (o + c) mod 8)
        logic [7:0][63:0] w_rot;
        always_comb begin
            for (integer o = 0; o < 8; ++o) begin
                w_rot[o] = wb_rd[b][3'(32'(o) + 32'(w_ch_d))];
            end
        end

        // capture read data into the group buffer
        always_ff @(posedge clk) begin
            if (reset) begin
                gb_v <= '0;
            end else begin
                if (fl_last_step_d) begin
                    gb_v[w_buf_d]     <= 1'b1;
                    gb_first[w_buf_d] <= fl_first_g_d;
                    gb_last[w_buf_d]  <= fl_last_g_d;
                    gb_cmd[w_buf_d]   <= gh_d;
                end
                if (cs_free) gb_v[cs_buf] <= 1'b0;
            end
            // Step t wrote column n = 8t + o from bank (o + c) mod 8. Written per destination column (static n,
            // one shared 8-way bank rotation) rather than per source bank with a dynamic column index: the
            // latter made every buffer bit an 8-way priority write (~3 LUT per bit, ~24k LUT per block).
            if (w_rd_d) begin
                for (integer n = 0; n < WROWS; ++n) begin
                    if (w_t_d[2:0] == 3'(n >> 3)) begin
                        gb_w[w_buf_d][n] <= (7'(n) < w_rows_r[b][w_ws_d]) ? w_rot[n % 8] : 64'd0;
                    end
                end
            end
            if (xr_any_v && (xr_sel_v == BK_W'(b))) begin
                gb_x[w_buf_v_x] <= xr_rows;
            end
        end
        // X read data lands in the buffer being filled at grant time (XRL cycles later)
        reg w_buf_d_x2;
        always_ff @(posedge clk) begin
            w_buf_d_x  <= fl_buf;
            w_buf_d_x2 <= w_buf_d_x;
        end
        assign w_buf_v_x = (XRL == 2) ? w_buf_d_x2 : w_buf_d_x;

        // ------------------------------------------------ MAC consume
        wire       cs_v     = gb_v[cs_buf];
        wire       cs_first = gb_first[cs_buf] && (cs_j == 3'd0);
        wire       cs_last  = gb_last[cs_buf] && (cs_j == 3'd7);

        // span metadata FIFO (pushed on a span's first beat, popped on its last drained beat)
        localparam SQ = 4;
        span_t     sp_q [SQ];
        reg [2:0]  sp_cnt;
        reg [1:0]  sp_wp, sp_rp;
        wire       sp_full = (sp_cnt == 3'(SQ));

        wire [7:0][7:0]      in_a;
        wire [WROWS-1:0][7:0] in_b;
        for (genvar m = 0; m < 8; ++m) begin : g_in_a
            assign in_a[m] = gb_x[cs_buf][m][8*cs_j +: 8];
        end
        for (genvar n = 0; n < WROWS; ++n) begin : g_in_b
            assign in_b[n] = gb_w[cs_buf][n][8*cs_j +: 8];
        end

        wire mac_in_ready;
        wire mac_in_valid = cs_v && (~cs_first || ~sp_full);
        wire mac_in_fire  = mac_in_valid && mac_in_ready;
        assign cs_free    = mac_in_fire && (cs_j == 3'd7);

        always_ff @(posedge clk) begin
            if (reset) begin
                cs_buf <= 1'b0;
                cs_j   <= '0;
            end else if (mac_in_fire) begin
                cs_j <= cs_j + 3'd1;
                if (cs_j == 3'd7) cs_buf <= ~cs_buf;
            end
        end

        wire                    mac_out_valid;
        wire                    mac_out_ready;
        wire [1:0][7:0][31:0]   mac_out_data;
        wire [4:0]              mac_out_col;
        wire                    mac_out_last;

        VX_tcu_mac_block #(
            .ROWS     (8),
            .COLS     (WROWS),
            .OUT_COLS (2)
        ) mac (
            .clk       (clk),
            .reset     (reset),
            .in_valid  (mac_in_valid),
            .in_ready  (mac_in_ready),
            .in_first  (cs_first),
            .in_last   (cs_last),
            .in_signed (1'b1),
            .in_a      (in_a),
            .in_b      (in_b),
            .out_valid (mac_out_valid),
            .out_ready (mac_out_ready),
            .out_data  (mac_out_data),
            .out_col   (mac_out_col),
            .out_last  (mac_out_last)
        );

        // ------------------------------------------------ accumulator tiles + drain RMW
        // One physical array per tile set (LBATCH: tiles 0-15 / 16-31), each with its own read port, so the store
        // engine reads one set while the drain read-modify-writes the other; within a set the drain has priority.
        localparam ACC_A_W = `CLOG2(ACC_D);
        logic [NSET-1:0]    acc_we_s, acc_re_s;
        logic [ACC_A_W-1:0] acc_wa;
        logic [ACC_W-1:0]   acc_wd;
        logic [ACC_A_W-1:0] acc_ra_s [NSET];
        reg   [ACC_W-1:0]   acc_rd_s [NSET];
        for (genvar q = 0; q < NSET; ++q) begin : g_acc
            (* ram_style = "ultra" *) reg [ACC_W-1:0] acc_mem [ACC_D];
            always_ff @(posedge clk) begin
                if (acc_we_s[q]) acc_mem[acc_wa] <= acc_wd;
                if (acc_re_s[q]) acc_rd_s[q] <= acc_mem[acc_ra_s[q]];
            end
        end

        span_t sp_head;
        assign sp_head = sp_q[sp_rp];
        `UNUSED_VAR (sp_head)
        wire [ACC_A_W-1:0] dr_addr = ACC_A_W'(32'(sp_head.tile[3:0]) * 32 + 32'(mac_out_col));
        wire               dr_set  = (NSET > 1) && sp_head.tile[TL_W-1];
        reg  dr_rd_pend;      // accumulate: read issued last cycle for the presented beat
        wire dr_need_rd = sp_head.accum;
        wire dr_rd_issue = mac_out_valid && dr_need_rd && ~dr_rd_pend;
        assign mac_out_ready = mac_out_valid && (~dr_need_rd || dr_rd_pend);
        wire dr_fire = mac_out_valid && mac_out_ready;

        // store engine read requests (lower priority than the drain in the same set)
        wire               st_rd_req;
        wire [ACC_A_W-1:0] st_rd_addr;
        wire               st_set;
        wire               st_rd_gnt = st_rd_req && ~(dr_rd_issue && (dr_set == st_set));
        reg                st_set_d;
        always_ff @(posedge clk) begin
            if (st_rd_gnt) st_set_d <= st_set;
        end
        wire [ACC_W-1:0]   acc_rd_dr = acc_rd_s[(NSET > 1) ? 32'(dr_set) : 0];
        wire [ACC_W-1:0]   acc_rd    = acc_rd_s[(NSET > 1) ? 32'(st_set_d) : 0];   // store engine's read data

        for (genvar q = 0; q < NSET; ++q) begin : g_acc_port
            wire dr_here = (dr_set == 1'(q));
            assign acc_re_s[q] = (dr_rd_issue && dr_here) || (st_rd_gnt && (st_set == 1'(q)));
            assign acc_ra_s[q] = (dr_rd_issue && dr_here) ? dr_addr : st_rd_addr;
            assign acc_we_s[q] = dr_fire && dr_here;
        end
        assign acc_wa = dr_addr;
        always_comb begin
            for (integer j = 0; j < 2; ++j) begin
                for (integer r = 0; r < 8; ++r) begin
                    automatic logic [31:0] old = dr_need_rd ? acc_rd_dr[(j*8 + r)*32 +: 32] : 32'd0;
                    acc_wd[(j*8 + r)*32 +: 32] = old + mac_out_data[j][r];
                end
            end
        end
        always_ff @(posedge clk) begin
            if (reset) begin
                dr_rd_pend <= 1'b0;
            end else begin
                if (dr_fire) dr_rd_pend <= 1'b0;
                else if (dr_rd_issue) dr_rd_pend <= 1'b1;
            end
        end

        wire sp_push = mac_in_fire && cs_first;
        wire sp_pop  = dr_fire && mac_out_last;
        always_ff @(posedge clk) begin
            if (reset) begin
                sp_cnt <= '0; sp_wp <= '0; sp_rp <= '0;
            end else begin
                if (sp_push) begin sp_q[sp_wp] <= gb_cmd[cs_buf]; sp_wp <= sp_wp + 2'd1; end
                if (sp_pop) sp_rp <= sp_rp + 2'd1;
                sp_cnt <= sp_cnt + 3'(sp_push) - 3'(sp_pop);
            end
        end
        `RUNTIME_ASSERT(~mac_out_valid || (sp_cnt != 0), ("%t: *** %s blk%0d: drained beat without span", $time, INSTANCE_ID, b))

        assign gm_sl_ev[b]     = sp_pop;
        assign gm_sl_xs[b]     = sp_head.xs;
        assign gm_sl_tile[b]   = sp_head.tile;
        assign gm_done_ev[b]   = sp_pop && sp_head.last;
        assign gm_done_wid[b]  = sp_head.wid;
        assign gm_done_ws[b]   = sp_head.ws;

        // ------------------------------------------------ store engine (tacc.st)
        st_cmd_t sh;
        `UNUSED_VAR (sh)   // the dequant fields are read by the store unit from st_q
        assign sh = st_q[b][st_rp[b]];
        // tile so_s of the command (LBATCH fp: tiles t .. t+S-1 of one set, C columns 8s .. 8s+7); one at a time
        reg  [SL_W-1:0] so_s;
        wire [3:0]      so_ti   = 4'(32'(sh.tile[3:0]) + 32'(so_s));
        wire [TL_W-1:0] so_tl   = TL_W'(32'(sh.tile >> 4) * 16 + 32'(so_ti));
        wire            so_last = (so_s == sh.ns);
        wire [8:0]      so_mrem = 9'(sh.mlim) - 9'(32'(so_s) * 8);       // batch columns left from tile so_s on
        wire            so_skip = (so_s != '0) && (so_mrem[8] || (so_mrem == 9'd0));   // beyond mlim: nothing to store
        assign st_set = (NSET > 1) && so_tl[TL_W-1];
        always_comb begin
            dq_sub[b]      = sh;
            if (~sh.os) begin   // STF: one tile per run, the unit sees S = 1
                dq_sub[b].tile = so_tl;
                dq_sub[b].dst  = sh.dst + 32'(so_s) * 32;
                dq_sub[b].xsp  = sh.xsp + 32'(so_s) * 32;
                dq_sub[b].mlim = (so_mrem >= 9'd8) ? 8'd8 : 8'(so_mrem);
                dq_sub[b].ns   = '0;
                if ((so_s == '0) && (sh.ns == '0)) dq_sub[b].mlim = sh.mlim;   // S = 1: as today (checked by the unit)
            end
            // ostream: the whole command in one run (all S tiles, beats bi-outer / slab-inner, DESIGN.md 1.5)
        end
        // ostream: every tile of the command has its tgemms done before the run starts
        logic sh_os_ok;
        always_comb begin
            sh_os_ok = 1'b1;
            for (integer t = 0; t < 16; ++t) begin
                if (t <= 32'(sh.ns)) begin
                    automatic logic [3:0] ti = 4'(32'(sh.tile[3:0]) + t);
                    automatic logic [TL_W-1:0] tl = TL_W'(32'(sh.tile >> 4) * 16 + 32'(ti));
                    if (~gen_ok(a_gm_done[b][tl], sh.cap[ti])) sh_os_ok = 1'b0;
                end
            end
        end
        // registered (timing: the 16-tile test hangs off the queue read port): valid when the head was present and
        // not popped in the previous cycle; generations only advance, so a ready head stays ready
        reg sh_os_ok_r, sh_hd_r;
        always_ff @(posedge clk) begin
            if (reset) begin sh_os_ok_r <= 1'b0; sh_hd_r <= 1'b0; end
            else begin sh_os_ok_r <= sh_os_ok; sh_hd_r <= (st_cnt[b] != 0) && ~st_pop[b]; end
        end
        wire sh_ok = (st_cnt[b] != 0) && (sh.os ? (sh_hd_r && sh_os_ok_r) : gen_ok(a_gm_done[b][so_tl], sh.cap[so_ti]));
        wire so_tile_done;

        // phases: 0 idle, 1 read 8 beats of quarter q, 2 write 16 row chunks, 3 read-back, 4 wait rsp
        reg [2:0]  so_ph;
        reg [1:0]  so_q;
        reg [3:0]  so_i;          // read: beat index 0..7 (+1 latency) ; write: chunk index 0..15
        reg        so_half;       // unaligned chunk: second write
        reg [ACC_W-1:0] so_buf [8];
        reg        so_rd_d;
        reg [2:0]  so_rd_i_d;
        reg [LMEM_ROW_W-1:0] so_last_row;

        // phase 5 (tacc.st fp): stream the tile's 32 beats to the dequant unit once it owns this block
        // (ostream: all S tiles in one pass, for bi: for s: beat(tile t+s, bi); tile t+s is read out at its bi = 31)
        reg  [5:0] so_bi;
        reg  [SL_W-1:0] so_rs;
        wire [3:0] so_rti = 4'(32'(sh.tile[3:0]) + 32'(so_rs));
        wire [TL_W-1:0] so_rtl = TL_W'(32'(sh.tile >> 4) * 16 + 32'(so_rti));
        wire so_fp_rd = (so_ph == 3'd5) && dq_own_v && (dq_own == BK_W'(b)) && (so_bi < 6'd32) && dq_beat_space;
        assign st_rd_req  = ((so_ph == 3'd1) && (so_i < 4'd8)) || so_fp_rd;
        assign st_rd_addr = (so_ph == 3'd5) ? ACC_A_W'(32'(sh.os ? so_rti : so_ti) * 32 + 32'(so_bi))
                                            : ACC_A_W'(32'(so_ti) * 32 + 32'(so_q) * 8 + 32'(so_i));
        wire so_os_tl_ev = (so_ph == 3'd5) && sh.os && st_rd_gnt && (so_bi == 6'd31);   // tile so_rs read out
        assign dqs_want[b] = (so_ph == 3'd5);
        assign dqb_rd[b]   = st_rd_gnt && (so_ph == 3'd5);
        assign dqb_data[b] = acc_rd;

        // chunk (j, m) of quarter q: 8 int32 = beats 0..7 of the quarter, lane (j, m)
        wire       so_j = so_i[3];
        wire [2:0] so_m = so_i[2:0];
    `ifdef VX_CFG_TCU_SEQ_ST_NOAREG
        wire [31:0] so_addr = sh.dst + 32'(so_m) * sh.stride + (32'(so_j) * 32 + 32'(so_q) * 8) * 4;
    `else
        // row bases dst + m*stride, written during phase 1 (so_i passes 0..7 there before phase 2 starts), so the
        // LMEM write address in phase 2 needs no stride multiply (u50p5g: st_q stride -> LMEM BRAM paths).
        // Opt-out: -DVX_CFG_TCU_SEQ_ST_NOAREG.
        reg  [31:0] so_rb [8];
        always_ff @(posedge clk) begin
            if ((so_ph == 3'd1) && (so_i < 4'd8)) so_rb[so_i[2:0]] <= sh.dst + 32'(so_i[2:0]) * sh.stride;
        end
        wire [31:0] so_addr = so_rb[so_m] + (32'(so_j) * 32 + 32'(so_q) * 8) * 4;
    `endif
        wire [2:0]  so_off  = so_addr[4:2];
        `UNUSED_VAR (so_addr)
        logic [7:0][31:0] so_chunk;
        always_comb begin
            for (integer i = 0; i < 8; ++i) so_chunk[i] = so_buf[i][(32'(so_j) * 8 + 32'(so_m)) * 32 +: 32];
        end
        logic [7:0][31:0] so_wdata;
        logic [31:0]      so_wbe;
        logic [LMEM_ROW_W-1:0] so_wrow;
        always_comb begin
            so_wdata = '0;
            so_wbe   = '0;
            so_wrow  = LMEM_ROW_W'(so_addr[`VX_CFG_LMEM_LOG_SIZE-1:5]);
            for (integer w = 0; w < 8; ++w) begin
                if (~so_half) begin
                    // words off..7 of row r <- chunk[0 .. 7-off]
                    if (w >= 32'(so_off)) begin
                        so_wdata[w] = so_chunk[w - 32'(so_off)];
                        so_wbe[w*4 +: 4] = 4'hF;
                    end
                end else begin
                    // words 0..off-1 of row r+1 <- chunk[8-off .. 7]
                    if (w < 32'(so_off)) begin
                        so_wdata[w] = so_chunk[8 - 32'(so_off) + w];
                        so_wbe[w*4 +: 4] = 4'hF;
                    end
                end
            end
            if (so_half) so_wrow = so_wrow + LMEM_ROW_W'(1);
        end

        assign dq_valid[b] = (so_ph == 3'd2) || (so_ph == 3'd3);
        assign dq_rw[b]    = (so_ph == 3'd2);
        assign dq_row[b]   = (so_ph == 3'd3) ? so_last_row : so_wrow;
        assign dq_data[b]  = so_wdata;
        assign dq_be[b]    = (so_ph == 3'd3) ? 32'd0 : so_wbe;

        always_ff @(posedge clk) begin
            if (reset) begin
                so_ph   <= '0;
                so_q    <= '0;
                so_i    <= '0;
                so_half <= 1'b0;
                so_rd_d <= 1'b0;
                so_s    <= '0;
            end else begin
                so_rd_d <= st_rd_gnt;
                if (so_tile_done && ~sh.os) so_s <= so_last ? SL_W'(0) : so_s + SL_W'(1);
                case (so_ph)
                3'd0: if (sh_ok && ~so_skip) begin
                    so_ph <= sh.fp ? 3'd5 : 3'd1; so_q <= '0; so_i <= '0; so_bi <= '0; so_rs <= '0;
                end
                3'd1: begin
                    if (st_rd_gnt) so_i <= so_i + 4'd1;
                    if ((so_i == 4'd8) && ~so_rd_d) begin
                        so_ph <= 3'd2; so_i <= '0; so_half <= 1'b0;
                    end
                end
                3'd2: if (dq_grant[b]) begin
                    so_last_row <= so_wrow;
                    if (~so_half && (so_off != 3'd0)) begin
                        so_half <= 1'b1;
                    end else begin
                        so_half <= 1'b0;
                        if (so_i == 4'd15) begin
                            if (so_q == 2'd3) begin
                                so_ph <= 3'd3;
                            end else begin
                                so_q <= so_q + 2'd1; so_i <= '0; so_ph <= 3'd1;
                            end
                        end else begin
                            so_i <= so_i + 4'd1;
                        end
                    end
                end
                3'd3: if (dq_grant[b]) so_ph <= 3'd4;
                3'd4: if (dq_rsp[b]) so_ph <= 3'd0;
                3'd5: begin
                    if (st_rd_gnt) begin
                        if (sh.os && sh.cm) begin   // batch-major: slab-outer, bi-inner (each slab completes its 8 rows)
                            if (so_bi != 6'd31) so_bi <= so_bi + 6'd1;
                            else if (so_rs != sh.ns) begin so_bi <= '0; so_rs <= so_rs + SL_W'(1); end
                            else so_bi <= 6'd32;
                        end else if (sh.os && (so_rs != sh.ns)) so_rs <= so_rs + SL_W'(1);
                        else begin so_rs <= '0; so_bi <= so_bi + 6'd1; end
                    end
                    if (dqs_done[b]) so_ph <= 3'd0;
                end
                default: so_ph <= 3'd0;
                endcase
            end
            so_rd_i_d <= 3'(so_i);
            if (so_rd_d) so_buf[so_rd_i_d] <= acc_rd;
        end
        `UNUSED_VAR (so_rd_i_d)
        assign so_tile_done    = ((so_ph == 3'd4) && dq_rsp[b]) || ((so_ph == 3'd5) && dqs_done[b])
                              || ((so_ph == 3'd0) && sh_ok && so_skip);
        assign st_pop[b]       = so_tile_done && (so_last || sh.os);
        assign st_done_ev[b]   = st_pop[b];
        assign st_pend_ev[b]   = st_pop[b] && ~((so_ph == 3'd5) && sh.os);   // ostream tiles complete at their last BRESP
        assign st_done_wid[b]  = sh.wid;
        assign st_tl_ev[b]     = sh.os ? so_os_tl_ev : so_tile_done;
        assign st_tl_tile[b]   = sh.os ? so_rtl : so_tl;

        assign perf_blk_busy[b]  = mac_in_fire;
        assign perf_blk_wait[b]  = gh_v && ~gh_ok && ~fl_act;
        assign perf_blk_drain[b] = dr_fire;
        assign perf_blk_lwait[b] = fl_act && ~gb_v[fl_buf] && ~fl_w_av;
        assign perf_blk_early[b] = ~fl_act && gh_ok && ~gh_w_done;
        assign perf_blk_wx[b]    = perf_blk_wait[b] && ~gh_x_ok;
        assign perf_blk_ww[b]    = perf_blk_wait[b] && ~(gh_w_done || gh_w_strm);
        assign perf_blk_wa[b]    = perf_blk_wait[b] && ~gh_a_ok;
        assign acb_exec[b]  = fl_act || (|gb_v) || (sp_cnt != 0);
        assign acb_qwait[b] = ~acb_exec[b] && gh_v;
        assign acb_st[b]    = ~acb_exec[b] && ~gh_v && ((so_ph != 3'd0) || (st_cnt[b] != '0));
        assign acb_xld[b]   = ~acb_exec[b] && ~gh_v && ~acb_st[b] && ((ldx_cnt != 2'd0) || ld_act[0]);
        assign acb_tw[b]    = ~acb_exec[b] && ~gh_v && ~acb_st[b] && ~acb_xld[b] && (|wait_v);
        assign acb_oth[b]   = ~acb_exec[b] && ~gh_v && ~acb_st[b] && ~acb_xld[b] && ~(|wait_v);
    end

    // ===================================================================================================
    // tacc.st fp32 dequant store unit (VX_CFG_TCU_SEQ_STF; one per core, shared by the blocks)
    // ===================================================================================================
    // tacc.st with ctl bit 9 writes the int32 tile as fp32 straight to global memory:
    //   C[dst + n*stride + 4*m] = (0.0f + ((float)acc[m][n] * ws[n]) * xs[m])  for n < nlim, m < mlim
    // (ws = 64 fp32 at WSCALE, xs = 8 fp32 at XSCALE, stride = ACC_STRIDE bytes; IEEE RNE, the same FPU units
    // as the core: int->fp32 VX_fcvt_unit, two VX_fma_unit multiplies, +0.0 turns -0 into +0), i.e. the host's
    // rescale order bit for bit, so no SIMT epilogue is needed. Per tile: fetch the 64 + 8 scales (9 LSU reads),
    // stream the 32 accumulator beats from the owning block, 2 values per cycle through the pipe, one 32 B LSU
    // store per weight row (8 batch columns). Completion = the last row's store accepted by the LSU.
`ifdef VX_CFG_TCU_SEQ_STF
    localparam DQ_LC  = `VX_CFG_FCVT_LATENCY;
    localparam DQ_LM  = `VX_CFG_FMA_LATENCY;
    localparam DQ_LAT = DQ_LC + 2 * DQ_LM;
    localparam DQ_SFD = 8;                       // store FIFO rows
    localparam [LID_W-1:0] DQ_LID = LID_W'(NLD);

    // ---- two tile contexts: one may fetch its scales while the other runs (tag row[7] = context)
    reg  [1:0]       cx_v;                       // context holds a tile
    reg  [1:0]       cx_rdy;                     // its scales have arrived
    reg  [BK_W-1:0]  cx_b   [2];
    st_cmd_t         cx_cmd [2];
    reg  [4:0]       cx_k   [2];                 // next scale request: 0..7 ws, 8 .. 8+ns xs (9+ns = all issued)
    reg  [7:0]       cx_wexp [2], cx_wgot [2];
    reg  [31:0]      cx_ws  [2][64];
    // xs: 8 banks (bank = batch column % 8), entry {context, slab}: one write per bank per scale response, and all
    // lanes read one entry {running context, slab} from every bank (LUTRAM, no 256:1 read muxes)
    wire [4:0]       xsb_ra;
    wire [31:0]      xsb_rd [8];
    for (genvar q = 0; q < 8; ++q) begin : g_xsb
        reg [31:0] mem [32];
        always_ff @(posedge clk) begin
            if (dq_rsp_fire && lrsp_data.mask[q] && (rsp_tag.row[4:0] >= 5'd8))
                mem[{rsp_tag.row[7], rsp_tag.row[3:0] - 4'd8}] <= lrsp_data.data[q];
        end
        assign xsb_rd[q] = mem[xsb_ra];
    end
    wire [4:0]       cx_kend [2];
    for (genvar c = 0; c < 2; ++c) begin : g_cx_kend
        assign cx_kend[c] = 5'd9 + 5'(cx_cmd[c].ns);   // ns = 0 except an ostream multi-slab tacc.st
    end
    reg              cx_old;                     // the context assigned first (runs first)
    reg              dq_run;                     // a context is running
    reg              dq_rc;                      // ... which one

    // assignment: a block whose store head is a tacc.st fp and that holds no context yet
    logic [NB-1:0]   dq_cand;
    always_comb begin
        for (integer b = 0; b < NB; ++b)
            dq_cand[b] = dqs_want[b] && ~(cx_v[0] && (cx_b[0] == BK_W'(b))) && ~(cx_v[1] && (cx_b[1] == BK_W'(b)));
    end
    reg  [BK_W-1:0]  dq_rr;
    logic [BK_W-1:0] dq_pick;
    logic            dq_wany;
    always_comb begin
        dq_pick = dq_rr;
        dq_wany = 1'b0;
        for (integer i = 0; i < NB; ++i) begin
            automatic logic [BK_W-1:0] c = BK_W'((32'(dq_rr) + i) % NB);
            if (!dq_wany && dq_cand[c]) begin dq_pick = c; dq_wany = 1'b1; end
        end
    end
    wire dq_free_ctx = cx_v[0] ? 1'b1 : 1'b0;    // index of a free context (0 if both free)
    wire dq_assign   = dq_wany && ~(&cx_v);

    // ---- scale fetch: the oldest context still fetching
    wire  dq_fc_v = (cx_v[cx_old] && ~cx_rdy[cx_old] && (cx_k[cx_old] < cx_kend[cx_old])) || (cx_v[~cx_old] && ~cx_rdy[~cx_old] && (cx_k[~cx_old] < cx_kend[~cx_old]));
    wire  dq_fc   = (cx_v[cx_old] && ~cx_rdy[cx_old] && (cx_k[cx_old] < cx_kend[cx_old])) ? cx_old : ~cx_old;
    wire [4:0]  dq_k  = cx_k[dq_fc];
    wire        dq_kx = (dq_k >= 5'd8);                     // an xs group (8 batch columns of slab dq_k - 8)
    wire [6:0]  dq_k8 = {1'b0, dq_k[2:0], 3'b000};
    wire [7:0]  dq_xg = {1'b0, dq_k[3:0] - 4'd8, 3'b000};         // xs group's first batch column (k = 8..23)
    logic [7:0] dq_kmask;
    always_comb begin
        for (integer l = 0; l < 8; ++l)
            dq_kmask[l] = dq_kx ? ((32'(dq_xg) + l) < 32'(cx_cmd[dq_fc].mlim)) : ((32'(dq_k8) + l) < 32'(cx_cmd[dq_fc].nlim));
    end
    wire dq_scl_req  = dq_fc_v && (|dq_kmask);
    wire dq_scl_skip = dq_fc_v && ~(|dq_kmask);

    // ---- running context
    st_cmd_t     dq_cmd;
    assign dq_cmd   = cx_cmd[dq_rc];
    `UNUSED_VAR (dq_cmd)
    assign dq_own_v = dq_run;
    assign dq_own   = cx_b[dq_rc];

    // ---- beat FIFO (2 deep) fed by the running context's block
    reg  [ACC_W-1:0] dq_bf [2];
    reg  [1:0]       dq_bf_cnt;
    reg              dq_bf_wp, dq_bf_rp;
    reg              dq_rd_d;
    wire             dq_bf_push = dq_rd_d;
    assign dq_beat_space = (32'(dq_bf_cnt) + 32'(dq_rd_d)) < 2;

    // ---- issue: beat bi, sub-cycle c = {j, mp}: values (m = 2mp, 2mp+1) of weight row n = 32j + bi
    // ostream (ctl bit 11): 4 lanes, c = {j, mp} with mp 0..1: values m = 4mp .. 4mp+3; beats arrive bi-outer /
    // slab-inner (DESIGN.md 1.5), slab s of a beat = batch columns 8s .. 8s+7 (xs[8s + m]).
    wire             dq_os = dq_cmd.os;
    reg  [4:0]       dq_bi;
    reg  [SL_W-1:0]  dq_s;
    reg  [2:0]       dq_c;
    reg  [3:0]       dq_rows_fl;                 // rows started, not yet in the store FIFO / skipped
    reg  [3:0]       dq_sf_cnt;
    wire             dq_row_start = dq_os ? (dq_c[0] == 1'b0) : (dq_c[1:0] == 2'd0);
    wire             dq_beat_end  = dq_os ? (dq_c[1:0] == 2'd3) : (dq_c == 3'd7);
    wire             dq_cm = dq_os && dq_cmd.cm;
    wire             cm_room;                    // batch-major: the slab buffer of dq_s can take this beat
    wire             dq_can_issue = dq_run && (dq_bf_cnt != 2'd0)
                                 && (dq_cm ? cm_room : (~dq_row_start || ((32'(dq_sf_cnt) + 32'(dq_rows_fl)) < DQ_SFD)));
    wire [ACC_W-1:0] dq_beat = dq_bf[dq_bf_rp];
    wire             dq_j_in  = dq_os ? dq_c[1] : dq_c[2];
    wire [5:0]       dq_n_in  = {dq_j_in, dq_bi};     // beat bi holds weight columns bi (j=0) and bi + 32 (j=1)
    wire [1:0]       dq_mp_in = dq_os ? {1'b0, dq_c[0]} : dq_c[1:0];
    wire [31:0]      dq_iv [4];
    for (genvar k = 0; k < 4; ++k) begin : g_dq_iv
        assign dq_iv[k] = dq_os ? dq_beat[(32'(dq_c[1]) * 8 + 4 * 32'(dq_c[0]) + k) * 32 +: 32]
                                : dq_beat[(32'(dq_c[2]) * 8 + 2 * 32'(dq_c[1:0]) + (k & 1)) * 32 +: 32];
    end

    // metadata pipe (valid, n, mp, slab) over the full datapath latency
    reg  [DQ_LAT:0]  pv;
    reg  [5:0]       pn  [DQ_LAT+1];
    reg  [1:0]       pmp [DQ_LAT+1];
    reg  [SL_W-1:0]  ps  [DQ_LAT+1];
    always_ff @(posedge clk) begin
        if (reset) pv <= '0;
        else       pv <= {pv[DQ_LAT-1:0], dq_can_issue};
        pn[0] <= dq_n_in; pmp[0] <= dq_mp_in; ps[0] <= dq_s;
        for (integer i = 1; i <= DQ_LAT; ++i) begin pn[i] <= pn[i-1]; pmp[i] <= pmp[i-1]; ps[i] <= ps[i-1]; end
    end
    // xs index of lane k at the second multiply: 2mp + k (STF) or 8s + 4mp + k (ostream)
    wire [1:0]      dq_xmp = pmp[DQ_LC+DQ_LM-1];
    wire [SL_W-1:0] dq_xs_s = ps[DQ_LC+DQ_LM-1];
    assign xsb_ra = {dq_rc, dq_os ? dq_xs_s : SL_W'(0)};
    wire [31:0] dq_f  [4];
    wire [31:0] dq_p1 [4];
    wire [31:0] dq_p2 [4];
    for (genvar k = 0; k < 4; ++k) begin : g_dq_lane
        wire [2:0] xq = dq_os ? 3'(4 * 32'(dq_xmp[0]) + k) : 3'({dq_xmp, 1'(k & 1)});   // bank = column % 8
        wire lane_on = (k < 2) || dq_os;
        wire [`FP_FLAGS_BITS-1:0] dq_ff_c, dq_ff_1, dq_ff_2;
        `UNUSED_VAR (dq_ff_c)
        VX_fcvt_unit #(
            .LATENCY (DQ_LC),
            .FLEN    (32),
            .OUT_REG (1)      // as the core FPU: result after exactly LATENCY cycles
        ) fcvt (
            .clk (clk), .reset (reset), .enable (1'b1), .mask (dq_can_issue && lane_on),
            .frm (INST_FRM_RNE),
            .is_itof (1'b1), .is_ftoi (1'b0), .is_f2f (1'b0), .is_signed (1'b1), .is_int64 (1'b0),
            .src_fmt (1'b0), .dst_fmt (1'b0), .src_h (1'b0), .dst_h (1'b0),
            .dataa  (`VX_CFG_XLEN'(dq_iv[k])),
            .result (dq_f[k]),
            .fflags (dq_ff_c)
        );
        VX_fma_unit #(
            .LATENCY (DQ_LM), .MAN_BITS (23), .EXP_BITS (8), .USE_DSP (1)
        ) mul1 (
            .clk (clk), .reset (reset), .enable (1'b1), .mask (pv[DQ_LC-1] && lane_on),
            .op_type (INST_FPU_BITS'(INST_FPU_MUL)), .fmt ('0), .frm (INST_FRM_RNE),
            .dataa (dq_f[k]), .datab (cx_ws[dq_rc][pn[DQ_LC-1]]), .datac ('0),
            .result (dq_p1[k]), .fflags (dq_ff_1)
        );
        VX_fma_unit #(
            .LATENCY (DQ_LM), .MAN_BITS (23), .EXP_BITS (8), .USE_DSP (1)
        ) mul2 (
            .clk (clk), .reset (reset), .enable (1'b1), .mask (pv[DQ_LC+DQ_LM-1] && lane_on),
            .op_type (INST_FPU_BITS'(INST_FPU_MUL)), .fmt ('0), .frm (INST_FRM_RNE),
            .dataa (dq_p1[k]), .datab (xsb_rd[xq]), .datac ('0),
            .result (dq_p2[k]), .fflags (dq_ff_2)
        );
        `UNUSED_VAR (dq_ff_1)
        `UNUSED_VAR (dq_ff_2)
    end
    // output: (0.0f + x) == x except -0 -> +0
    wire        dq_ov  = pv[DQ_LAT-1];
    wire [5:0]  dq_on  = pn[DQ_LAT-1];
    wire [1:0]  dq_omp = pmp[DQ_LAT-1];
    wire [SL_W-1:0] dq_os_s = ps[DQ_LAT-1];
    wire [31:0] dq_o [4];
    for (genvar k = 0; k < 4; ++k) begin : g_dq_o
        assign dq_o[k] = (dq_p2[k] == 32'h8000_0000) ? 32'd0 : dq_p2[k];
    end
    wire [31:0] dq_o0  = dq_o[0];
    wire [31:0] dq_o1  = dq_o[1];
    reg  [31:0] dq_rowb [6];
    wire        dq_row_done = dq_ov && (dq_os ? (dq_omp[0] == 1'b1) : (dq_omp == 2'd3));
    // a row piece is skipped past nlim, or (ostream) when its slab lies wholly beyond mlim
    wire        dq_row_skip = dq_row_done && ((7'(dq_on) >= dq_cmd.nlim) || (dq_os && ((32'(dq_os_s) * 8) >= 32'(dq_cmd.mlim))));

    // store FIFO
    reg  [5:0]       dq_sf_n [DQ_SFD];
    reg  [255:0]     dq_sf_d [DQ_SFD];
    reg  [31:0]      dq_sf_a [DQ_SFD];           // row store byte address dst + n*stride (computed at push)
`ifdef VX_CFG_TCU_SEQ_STF_NOAREG
    for (genvar i = 0; i < DQ_SFD; ++i) begin : g_dq_sf_a_unused
        `UNUSED_VAR (dq_sf_a[i])
    end
`else
    for (genvar i = 0; i < DQ_SFD; ++i) begin : g_dq_sf_n_unused
        `UNUSED_VAR (dq_sf_n[i])
    end
`endif
    reg  [2:0]       dq_sf_wp, dq_sf_rp;
    wire             cm_push;                    // batch-major: the slab drainer pushes a piece (8 n of one batch row)
    wire             cm_skip;                    // ... or skips one (beyond mlim / nlim)
    wire [31:0]      cm_pa;                      // ... its address
    wire [255:0]     cm_pd;                      // ... its data
    wire [7:0]       cm_pm;                      // ... its word mask (n < nlim)
    wire             cm_pj;                      // ... its open-burst slot
    wire             dq_sf_push = dq_cm ? cm_push : (dq_row_done && ~dq_row_skip);
    // the row data FIFO is a 1W1R LUTRAM (8 x 256): the source mux sits once in front of the write port
    wire [255:0]     dq_sf_wd = dq_cm ? cm_pd
                              : dq_os ? {dq_o[3], dq_o[2], dq_o[1], dq_o[0], dq_rowb[3], dq_rowb[2], dq_rowb[1], dq_rowb[0]}
                                      : {dq_o1, dq_o0, dq_rowb[5], dq_rowb[4], dq_rowb[3], dq_rowb[2], dq_rowb[1], dq_rowb[0]};
    always_ff @(posedge clk) begin
        if (dq_sf_push) dq_sf_d[dq_sf_wp] <= dq_sf_wd;
    end
    // output stream (ctl bit 11): rows leave the store FIFO to the burst writer instead of the LSU
    wire             os_pop;          // the burst writer takes the FIFO head this cycle
    wire             os_flushed;      // ... and has closed the tile's open bursts (1 when not streaming)
    reg  [DQ_SFD-1:0] dq_sf_j;        // FIFO entry's weight row is in the upper half (n >= 32): open-burst slot
    reg  [7:0]       dq_sf_m [DQ_SFD];// ... its word mask (ostream: batch columns < mlim, or batch-major n < nlim)
    wire             dq_st_req  = dq_run && (dq_sf_cnt != 4'd0) && ~dq_cmd.os;
    reg  [10:0]      dq_retired;      // row pieces done: 64 (STF) / 64 * S (ostream)
    wire [10:0]      dq_npieces = 11'(64 * (32'(dq_cmd.ns) + 1));
    wire             dq_fin     = dq_run && (dq_retired == dq_npieces) && os_flushed;

    // LSU request: a scale read (priority) or a row store
    wire dq_sel_scl = dq_scl_req;
    always_comb begin
        dqr_req = '0;
        if (dq_sel_scl) begin
            automatic ld_tag_t t;
            t = '0; t.lid = DQ_LID; t.row = {dq_fc, 2'b00, dq_k};
            dqr_req.rw = 1'b0;
            for (integer l = 0; l < 8; ++l) begin
                dqr_req.mask[l]   = dq_kmask[l];
                dqr_req.addr[l]   = LSU_ADDR_WIDTH'(((dq_kx ? cx_cmd[dq_fc].xsp : cx_cmd[dq_fc].wsp) >> 2)
                                                    + (dq_kx ? 32'(dq_xg) : 32'(dq_k8)) + 32'(l));
                dqr_req.byteen[l] = {LSU_WORD_SIZE{1'b1}};
            end
            dqr_req.tag = LSU_CLIENT_TAG_WIDTH'(t);
        end else begin
            automatic ld_tag_t t;
            automatic logic [31:0] ra;
            t = '0; t.lid = DQ_LID;
        `ifdef VX_CFG_TCU_SEQ_STF_NOAREG
            ra = dq_cmd.dst + 32'(dq_sf_n[dq_sf_rp]) * dq_cmd.stride;
        `else
            // precomputed at push (opt-out -DVX_CFG_TCU_SEQ_STF_NOAREG): the request cone from the store FIFO /
            // running context into the LSU queue has no stride multiply (2-core post-place: dq_sf_rp / dq_rc paths)
            ra = dq_sf_a[dq_sf_rp];
        `endif
            dqr_req.rw = 1'b1;
            for (integer l = 0; l < 8; ++l) begin
                dqr_req.mask[l]   = (8'(l) < dq_cmd.mlim);
                dqr_req.addr[l]   = LSU_ADDR_WIDTH'((ra >> 2) + 32'(l));
                dqr_req.byteen[l] = {LSU_WORD_SIZE{1'b1}};
                dqr_req.data[l]   = dq_sf_d[dq_sf_rp][l*32 +: 32];
                begin
                    automatic mem_bus_attr_t na = '0;
                    na.is_addr_io = dq_cmd.nc;         // uncached posted store (dcache NC bypass)
                    dqr_req.attr[l] = na;
                end
            end
            dqr_req.tag = LSU_CLIENT_TAG_WIDTH'(t);
        end
    end
    assign dqr_valid = dq_scl_req || dq_st_req;
    wire dq_scl_fire = dqr_fire && dq_sel_scl;
    wire dq_st_fire  = dqr_fire && ~dq_sel_scl;
    wire dq_rsp_ctx  = rsp_tag.row[7];

    always_ff @(posedge clk) begin
        if (reset) begin
            cx_v <= '0; cx_rdy <= '0; cx_old <= 1'b0; dq_run <= 1'b0; dq_rc <= 1'b0; dq_rr <= '0;
            dq_bf_cnt <= '0; dq_bf_wp <= 1'b0; dq_bf_rp <= 1'b0; dq_rd_d <= 1'b0;
            dq_sf_cnt <= '0; dq_sf_wp <= '0; dq_sf_rp <= '0; dq_rows_fl <= '0;
        end else begin
            dq_rd_d <= dq_run && dqb_rd[cx_b[dq_rc]];
            // assign a context
            if (dq_assign) begin
                cx_v[dq_free_ctx] <= 1'b1; cx_rdy[dq_free_ctx] <= 1'b0;
                cx_b[dq_free_ctx] <= dq_pick; cx_cmd[dq_free_ctx] <= dq_sub[dq_pick];
                cx_k[dq_free_ctx] <= '0; cx_wexp[dq_free_ctx] <= '0; cx_wgot[dq_free_ctx] <= '0;
                if (~(|cx_v)) cx_old <= dq_free_ctx;
                dq_rr <= BK_W'((32'(dq_pick) + 1) % NB);
            end
            // scale requests / responses
            if (dq_scl_fire || dq_scl_skip) begin
                cx_k[dq_fc] <= cx_k[dq_fc] + 5'd1;
                cx_wexp[dq_fc] <= cx_wexp[dq_fc] + 8'(dq_scl_fire ? $countones(dq_kmask) : 0);
            end
            if (dq_rsp_fire) cx_wgot[dq_rsp_ctx] <= cx_wgot[dq_rsp_ctx] + 8'($countones(lrsp_data.mask));
            for (integer c = 0; c < 2; ++c) begin
                if (cx_v[c] && ~cx_rdy[c] && (cx_k[c] == cx_kend[c]) && (cx_wgot[c] == cx_wexp[c])
                    && ~(dq_rsp_fire && (dq_rsp_ctx == 1'(c)))) cx_rdy[c] <= 1'b1;
            end
            // start the oldest ready context
            if (~dq_run && cx_v[cx_old] && cx_rdy[cx_old]) begin
                dq_run <= 1'b1; dq_rc <= cx_old; dq_bi <= '0; dq_s <= '0; dq_c <= '0; dq_retired <= '0;
            end
            // run
            if (dq_can_issue) begin
                if (dq_os) begin
                    dq_c <= {1'b0, dq_c[1:0] + 2'd1};
                    if (dq_beat_end) begin
                        if (dq_cm) begin
                            dq_bi <= dq_bi + 5'd1;
                            if (dq_bi == 5'd31) dq_s <= dq_s + SL_W'(1);
                        end else if (dq_s == dq_cmd.ns) begin dq_s <= '0; dq_bi <= dq_bi + 5'd1; end
                        else dq_s <= dq_s + SL_W'(1);
                    end
                end else begin
                    dq_c <= dq_c + 3'd1;
                    if (dq_c == 3'd7) dq_bi <= dq_bi + 5'd1;
                end
            end
            if (dq_os) begin
                if (dq_ov && (dq_omp[0] == 1'b0)) begin dq_rowb[0] <= dq_o[0]; dq_rowb[1] <= dq_o[1]; dq_rowb[2] <= dq_o[2]; dq_rowb[3] <= dq_o[3]; end
            end else begin
                if (dq_ov && (dq_omp != 2'd3)) begin dq_rowb[{dq_omp, 1'b0}] <= dq_o0; dq_rowb[{dq_omp, 1'b1}] <= dq_o1; end
            end
            if (dq_run) dq_retired <= dq_retired + 11'(dq_cm ? cm_skip : dq_row_skip) + 11'(dq_st_fire) + 11'(os_pop);
            if (dq_fin) begin
                dq_run <= 1'b0; cx_v[dq_rc] <= 1'b0; cx_old <= ~dq_rc;
            end
            // beat FIFO
            if (dq_bf_push) begin dq_bf[dq_bf_wp] <= dqb_data[cx_b[dq_rc]]; dq_bf_wp <= ~dq_bf_wp; end
            if (dq_can_issue && dq_beat_end) dq_bf_rp <= ~dq_bf_rp;
            dq_bf_cnt <= dq_bf_cnt + 2'(dq_bf_push) - 2'(dq_can_issue && dq_beat_end);
            // rows in flight / store FIFO
            dq_rows_fl <= dq_rows_fl + 4'(dq_can_issue && dq_row_start) - 4'(dq_row_done);
            if (dq_sf_push) begin
                dq_sf_n[dq_sf_wp] <= dq_on;
                dq_sf_j[dq_sf_wp] <= dq_cm ? cm_pj : dq_on[5];
                for (integer i = 0; i < 8; ++i)
                    dq_sf_m[dq_sf_wp][i] <= dq_cm ? cm_pm[i] : ((32'(dq_os ? dq_os_s : '0) * 8 + i) < 32'(dq_cmd.mlim));
                dq_sf_a[dq_sf_wp] <= dq_cm ? cm_pa : (dq_cmd.dst + 32'(dq_on) * dq_cmd.stride + (dq_os ? 32'(dq_os_s) * 32 : 32'd0));
                dq_sf_wp <= dq_sf_wp + 3'd1;
            end
            if (dq_st_fire || os_pop) dq_sf_rp <= dq_sf_rp + 3'd1;
            dq_sf_cnt <= dq_sf_cnt + 4'(dq_sf_push) - 4'(dq_st_fire) - 4'(os_pop);
        end
        if (dq_rsp_fire) begin
            for (integer l = 0; l < 8; ++l) begin
                if (lrsp_data.mask[l]) begin
                    if (rsp_tag.row[4:0] < 5'd8)  cx_ws[dq_rsp_ctx][{rsp_tag.row[2:0], 3'(l)}] <= lrsp_data.data[l];
                end
            end
        end
    end
`ifndef SYNTHESIS
    // dequant-unit cycle accounting (simulation): printed every 256 finished tiles (cumulative)
    reg [63:0] dqp_run, dqp_iss, dqp_nobeat, dqp_sfdfull, dqp_stq, dqp_stport, dqp_idle_rdy, dqp_sclw, dqp_tiles, dqp_sclport;
    always_ff @(posedge clk) begin
        if (reset) begin
            dqp_run <= 0; dqp_iss <= 0; dqp_nobeat <= 0; dqp_sfdfull <= 0; dqp_stq <= 0; dqp_stport <= 0;
            dqp_idle_rdy <= 0; dqp_sclw <= 0; dqp_tiles <= 0; dqp_sclport <= 0;
        end else begin
            dqp_run     <= dqp_run + 64'(dq_run);
            dqp_iss     <= dqp_iss + 64'(dq_can_issue);
            dqp_nobeat  <= dqp_nobeat + 64'(dq_run && (dq_bf_cnt == 2'd0));
            dqp_sfdfull <= dqp_sfdfull + 64'(dq_run && (dq_bf_cnt != 2'd0) && ~dq_can_issue);
            dqp_stq     <= dqp_stq + 64'(dq_st_req);
            dqp_stport  <= dqp_stport + 64'(dq_st_req && ~dq_sel_scl && ~dqr_fire);
            dqp_sclport <= dqp_sclport + 64'(dq_scl_req && ~dqr_fire);
            dqp_idle_rdy<= dqp_idle_rdy + 64'(~dq_run && (|dqs_want));
            dqp_sclw    <= dqp_sclw + 64'(~dq_run && cx_v[cx_old] && ~cx_rdy[cx_old]);
            if (dq_fin) begin
                dqp_tiles <= dqp_tiles + 1;
                if (dqp_tiles[7:0] == 8'd255)
                    $display("%s: DQPERF tiles=%0d run=%0d issue=%0d nobeat=%0d sfdfull=%0d st_req=%0d st_port_stall=%0d scl_port_stall=%0d idle_want=%0d idle_sclwait=%0d",
                        INSTANCE_ID, dqp_tiles + 1, dqp_run, dqp_iss, dqp_nobeat, dqp_sfdfull, dqp_stq, dqp_stport, dqp_sclport, dqp_idle_rdy, dqp_sclw);
            end
        end
    end
`endif

`ifdef VX_CFG_TCU_SEQ_OSTREAM_CMAJ
    // -----------------------------------------------------------------------------------------------------------
    // Batch-major C (tacc.st ctl bit 13, DESIGN.md 3.11): beats arrive slab-outer / bi-inner. The 4 lanes' values
    // (one weight row n, batch rows m = 4mp + k of slab s) go into a slab buffer [8 m][64 n] (two, alternating
    // slabs); a full slab (its 128 output cycles) is drained as pieces of 8 n of one batch row
    // (dst + (8s + m)*ACC_STRIDE + 32q) into the store FIFO, which the burst writer merges into one run per row.
    // -----------------------------------------------------------------------------------------------------------
    reg  [1:0]       cm_st [2];                  // 0 free, 1 filling, 2 full (draining)
    reg  [SL_W-1:0]  cm_sl [2];                  // the slab a buffer holds
    reg  [7:0]       cm_oc [2];                  // output cycles written (128 = the slab is complete)
    wire             cm_ib = dq_s[0];            // buffer of the issuing slab
    assign cm_room = (cm_st[cm_ib] == 2'd0) || ((cm_st[cm_ib] == 2'd1) && (cm_sl[cm_ib] == dq_s));
    wire             cm_ob = dq_os_s[0];         // buffer of the slab leaving the pipe
    wire             cm_wr = dq_cm && dq_ov;
    // drainer
    reg              cm_db;                      // buffer drained next (slabs alternate)
    reg  [2:0]       cm_dm, cm_dq;               // batch row, 8-n group
    wire             cm_dv  = dq_run && dq_cm && (cm_st[cm_db] == 2'd2);
    wire [31:0]      cm_mab = 32'(cm_sl[cm_db]) * 8 + 32'(cm_dm);    // absolute batch row
    wire             cm_dsk = (cm_mab >= 32'(dq_cmd.mlim)) || ((32'(cm_dq) * 8) >= 32'(dq_cmd.nlim));
    assign cm_skip = cm_dv && cm_dsk;
    assign cm_push = cm_dv && ~cm_dsk && (dq_sf_cnt < 4'(DQ_SFD));
    wire             cm_adv = cm_skip || cm_push;
    assign cm_pa = dq_cmd.dst + cm_mab * dq_cmd.stride + 32'(cm_dq) * 32;
    assign cm_pj = cm_dm[0];
    // slab buffers: one LUTRAM per (batch row m, n % 8), entry {buffer, n / 8}: lane k writes row {mp, k} (one
    // write per RAM per cycle); the drainer reads entry {db, q} of the 8 RAMs of row cm_dm
    wire [31:0] cm_rd [8][8];
    for (genvar m = 0; m < 8; ++m) begin : g_cmb_m
        for (genvar i = 0; i < 8; ++i) begin : g_cmb_i
            reg [31:0] mem [16];
            wire we = cm_wr && (dq_omp[0] == 1'(m >> 2)) && (dq_on[2:0] == 3'(i));
            always_ff @(posedge clk) begin
                if (we) mem[{cm_ob, dq_on[5:3]}] <= dq_o[m & 3];
            end
            assign cm_rd[m][i] = mem[{cm_db, cm_dq}];
        end
    end
    for (genvar i = 0; i < 8; ++i) begin : g_cm_pd
        assign cm_pd[i*32 +: 32] = cm_rd[cm_dm][i];
        assign cm_pm[i] = (32'(cm_dq) * 8 + i) < 32'(dq_cmd.nlim);
    end
    always_ff @(posedge clk) begin
        if (reset || ~dq_run) begin
            cm_st[0] <= 2'd0; cm_st[1] <= 2'd0; cm_oc[0] <= '0; cm_oc[1] <= '0; cm_db <= 1'b0; cm_dm <= '0; cm_dq <= '0;
        end else begin
            if (dq_cm && dq_can_issue && (cm_st[cm_ib] == 2'd0)) begin cm_st[cm_ib] <= 2'd1; cm_sl[cm_ib] <= dq_s; end
            if (cm_wr) begin
                if (cm_oc[cm_ob] == 8'd127) begin cm_oc[cm_ob] <= '0; cm_st[cm_ob] <= 2'd2; end
                else cm_oc[cm_ob] <= cm_oc[cm_ob] + 8'd1;
            end
            if (cm_adv) begin
                cm_dq <= cm_dq + 3'd1;
                if (cm_dq == 3'd7) begin
                    cm_dm <= cm_dm + 3'd1;
                    if (cm_dm == 3'd7) begin cm_st[cm_db] <= 2'd0; cm_db <= ~cm_db; end
                end
            end
        end
    end
    `RUNTIME_ASSERT(~(cm_wr && (cm_st[cm_ob] != 2'd1)), ("%t: *** %s batch-major C: write to a slab buffer not filling", $time, INSTANCE_ID))
`else
    assign cm_room = 1'b0;
    assign cm_push = 1'b0;
    assign cm_skip = 1'b0;
    assign cm_pa   = '0;
    assign cm_pd   = '0;
    assign cm_pm   = '0;
    assign cm_pj   = 1'b0;
`endif

`ifdef VX_CFG_TCU_SEQ_OSTREAM
    // -----------------------------------------------------------------------------------------------------------
    // Output stream burst writer (tacc.st fp + ctl bit 11; agent/tmp/lbatch/DESIGN.md section 3).
    // Rows (8 fp32 = 32 B at dst + n*ACC_STRIDE) come from the store FIFO. Two open write-combining bursts,
    // one per weight-row half (n < 32 / n >= 32: the dequant order alternates them), each a 16-beat (1 KB) buffer.
    // A row extends its slot's open burst if it starts where that burst ends, stays within 16 beats and within
    // the burst's 4 KB page; otherwise the open burst is closed (queued for sending) and a new one opened in a free
    // buffer. At the end of a tile both open bursts are closed; the one closed last carries the tile's warp id and
    // a "last" flag. Bursts go out in queue order (AW, then their W beats); B responses come back in order (one
    // AXI ID), and the last one of a tile is the tacc.st's completion (warp pending count).
    // -----------------------------------------------------------------------------------------------------------
    localparam OB_N   = 4;                         // burst buffers
    localparam OB_W   = 2;
    localparam OB_BTS = 16;                        // beats per buffer
    localparam OB_AW  = VX_OWR_ADDR_WIDTH;

    reg  [OB_N-1:0]            ob_busy;            // buffer open or queued/sending
    reg  [OB_AW-1:0]           ob_base [OB_N];     // first beat address
    reg  [4:0]                 ob_nbt  [OB_N];     // beats used (1..16)
    // the words a burst writes are one contiguous range [ob_st, ob_ew) (word index from its first beat): a part
    // whose valid words stop short (a mask tail) ends its burst, so strobes never need a per-word bitmap
    reg  [3:0]                 ob_st   [OB_N];     // first written word (in the first beat)
    reg  [8:0]                 ob_ew   [OB_N];     // one past the last written word
    reg  [1:0]                 ob_ov;              // open slot valid (slot = weight-row half)
    reg  [1:0]                 ob_cont;            // ... and its last part was complete (it may be extended)
    reg  [OB_W-1:0]            ob_ob [2];          // open slot -> buffer
    reg  [31:0]                ob_end [2];         // byte address after the slot's last row
    reg  [10:0]                ob_endo [2];        // ... as a byte offset from its burst's first beat (0..1024)

    // send queue (closed bursts) and B tracking
    reg  [OB_W-1:0]            oq_buf  [OB_N];
    reg  [OB_N-1:0]            oq_last;
    reg  [NW_WIDTH-1:0]        oq_wid  [OB_N];
    reg  [OB_W:0]              oq_cnt;
    reg  [OB_W-1:0]            oq_wp, oq_rp;

    // ---- head row: words oh_skip .. 7 still to place; a part never crosses a 4 KB page (a row that does is
    // placed in two parts: up to the page end into the current burst, the rest into a new one)
    reg  [3:0]   oh_skip;
    wire [31:0]  oh_a0   = dq_sf_a[dq_sf_rp];
    wire [31:0]  oh_a    = oh_a0 + 32'(oh_skip) * 4;
    wire         oh_j    = dq_sf_j[dq_sf_rp];
    wire [255:0] oh_d    = dq_sf_d[dq_sf_rp];
    // Timing (placed 5 ns, c6k -0.88): the placement decision is kept off 32-bit carry chains. A later part
    // (oh_skip != 0) starts at a page boundary, so it never extends a burst and has 8 - oh_skip words; the first part
    // (oh_skip == 0) has 8 words unless the row starts in the page's last 32 B. Burst-relative quantities use the
    // slot's 11-bit end offset ob_endo instead of absolute beat addresses.
    wire         oh_s0   = (oh_skip == 4'd0);
    wire         oh_pgt  = (oh_a0[11:5] == 7'h7f) && (oh_a0[4:2] != 3'd0);   // first part: row crosses the page end
    wire [3:0]   oh_cnt  = ~oh_s0 ? (4'd8 - oh_skip) : (oh_pgt ? (4'd8 - 4'(oh_a0[4:2])) : 4'd8);
    wire         oh_final = ((oh_skip + oh_cnt) == 4'd8);
    wire [31:0]  oh_e    = oh_a0 + 32'(oh_skip + oh_cnt) * 4;               // byte after the part (register input)
    // valid words of the piece: a prefix (mask = word < limit); the part's valid words oh_skip .. oh_vend-1
    logic [3:0]  oh_vlen;
    always_comb begin
        oh_vlen = 4'd0;
        for (integer i = 0; i < 8; ++i) if (dq_sf_m[dq_sf_rp][i]) oh_vlen = 4'(i + 1);
    end
    wire [3:0]   oh_vend  = (oh_vlen < (oh_skip + oh_cnt)) ? oh_vlen : (oh_skip + oh_cnt);
    wire         oh_pval  = (oh_vend > oh_skip);                     // the part writes something
    wire         oh_pfull = (oh_vend == (oh_skip + oh_cnt));         // ... all of its words
    wire [3:0]   oh_w    = oh_s0 ? 4'(oh_a0[5:2]) : 4'd0;           // word offset of the part inside its first beat
    wire         oh_v    = dq_run && (dq_sf_cnt != 4'd0) && dq_cmd.os;
    // extension test against the slot's open burst: contiguous, same 4 KB page (a burst never crosses one, so this
    // is "oh_a is not a page start"), and the part's last byte within 16 beats of the burst's first
    wire [OB_W-1:0] oh_ob   = ob_ob[oh_j];
    wire [11:0]  oh_xe      = 12'(ob_endo[oh_j]) + 12'(32'(oh_cnt) * 4);   // burst offset after the part if extended
    wire         oh_ext     = ob_ov[oh_j] && ob_cont[oh_j] && oh_s0 && (ob_end[oh_j] == oh_a0)
                           && (oh_a0[11:0] != 12'd0) && (oh_xe <= 12'd1024);
    // a free buffer for a new burst
    logic [OB_W-1:0] ob_free_i;
    logic            ob_free_v;
    always_comb begin
        ob_free_i = '0; ob_free_v = 1'b0;
        for (integer i = OB_N - 1; i >= 0; --i) if (~ob_busy[i]) begin ob_free_i = OB_W'(i); ob_free_v = 1'b1; end
    end
    wire oq_full = (oq_cnt == (OB_W+1)'(OB_N));
    // a new burst: needs a free buffer and, if the slot is open, queue room to close it first
    wire oh_new  = ~oh_ext && ob_free_v && (~ob_ov[oh_j] || ~oq_full);
    // tile end: close the open slots once every row is in (dq_retired == 64 counts the popped rows)
    wire tile_rows_in = dq_run && dq_cmd.os && (dq_retired == dq_npieces);
    wire fl_close0    = tile_rows_in && ob_ov[0] && ~oq_full;
    wire fl_close1    = tile_rows_in && ~ob_ov[0] && ob_ov[1] && ~oq_full;
    // a part without valid words is consumed without touching any burst
    wire   os_place   = oh_v && ~tile_rows_in && (~oh_pval || oh_ext || oh_new);
    wire   os_wr      = os_place && oh_pval;
    assign os_pop     = os_place && oh_final;
    assign os_flushed = ~(dq_run && dq_cmd.os) || ~(|ob_ov);
    wire   close_new  = os_wr && ~oh_ext && ob_ov[oh_j];       // the part closes its slot's burst
    wire   oq_push    = close_new || fl_close0 || fl_close1;
    wire [OB_W-1:0] oq_push_buf  = close_new ? ob_ob[oh_j] : (fl_close0 ? ob_ob[0] : ob_ob[1]);
    // the flush that empties the last open slot carries the tile's completion
    wire   oq_push_last = (fl_close0 && ~ob_ov[1]) || fl_close1;

    // ---- sender: AW of the queue head, then its beats
    reg            os_snd;                          // sending the head's W beats
    reg  [4:0]     os_bt;
    wire [OB_W-1:0] os_hb = oq_buf[oq_rp];
    wire           os_aw_v = (oq_cnt != '0) && ~os_snd;
    assign owr_bus_if.req_valid     = os_aw_v;
    assign owr_bus_if.req_data.addr = ob_base[os_hb];
    assign owr_bus_if.req_data.len  = VX_OWR_LEN_WIDTH'(ob_nbt[os_hb] - 5'd1);
    wire           os_aw_fire = os_aw_v && owr_bus_if.req_ready;
    wire [5:0]     os_rd_row  = 6'(32'(os_hb) * OB_BTS + 32'(os_bt));
    logic [511:0]  os_wdata;
    logic [63:0]   os_wstrb;
    wire [31:0]    ob_rd [16];
    always_comb begin
        for (integer w = 0; w < 16; ++w) begin
            automatic logic [8:0] wi = {1'b0, os_bt[3:0], 4'(w)};
            os_wdata[w*32 +: 32] = ob_rd[w];
            os_wstrb[w*4 +: 4]   = {4{(wi >= 9'(ob_st[os_hb])) && (wi < ob_ew[os_hb])}};
        end
    end
    wire           os_w_last = (os_bt == ob_nbt[os_hb] - 5'd1);
    assign owr_bus_if.dat_valid     = os_snd;
    assign owr_bus_if.dat_data.data = os_wdata;
    assign owr_bus_if.dat_data.strb = VX_OWR_BEAT_SIZE'(os_wstrb);
    assign owr_bus_if.dat_data.last = os_w_last;
    wire           os_w_fire = os_snd && owr_bus_if.dat_ready;
    wire           os_sent   = os_w_fire && os_w_last;   // the head burst's data is out: free its buffer

    // B FIFO: {last, wid} per burst in flight (AW accepted .. B), in order
    wire           ob_b_full;
    wire           ob_b_empty;
    wire [5:0]     ob_b_size;
    wire           ob_b_last;
    wire [NW_WIDTH-1:0] ob_b_wid;
    VX_fifo_queue #(
        .DATAW (1 + NW_WIDTH),
        .DEPTH (32)
    ) ob_bq (
        .clk     (clk),
        .reset   (reset),
        .push    (os_aw_fire),
        .pop     (owr_bus_if.rsp_valid),
        .data_in ({oq_last[oq_rp], oq_wid[oq_rp]}),
        .data_out({ob_b_last, ob_b_wid}),
        .empty   (ob_b_empty),
        .full    (ob_b_full),
        `UNUSED_PIN (alm_empty),
        `UNUSED_PIN (alm_full),
        .size    (ob_b_size)
    );
    assign owr_bus_if.rsp_ready = 1'b1;
    assign os_pf_b = os_aw_fire;
    assign os_pf_o = 6'(ob_b_size);
    assign os_pf_w = owr_bus_if.dat_valid && ~owr_bus_if.dat_ready;
    assign os_pf_a = owr_bus_if.req_valid && ~owr_bus_if.req_ready;
    assign os_cmpl_ev  = owr_bus_if.rsp_valid && ob_b_last;
    assign os_cmpl_wid = ob_b_wid;
    `RUNTIME_ASSERT(~(owr_bus_if.rsp_valid && ob_b_empty), ("%t: *** %s output stream: unexpected write response", $time, INSTANCE_ID))
    `RUNTIME_ASSERT(~(os_aw_fire && ob_b_full), ("%t: *** %s output stream: B queue overflow", $time, INSTANCE_ID))

    // ---- the row's word placement: word i of the row goes to beat (oh_w + i) / 16 of the burst, word (oh_w + i) % 16
    wire [OB_W-1:0] ow_buf  = oh_ext ? oh_ob : ob_free_i;
    // part start as a byte offset from the burst's first beat: the slot's end (extension) or the in-beat offset
    wire [10:0]     ow_po   = oh_ext ? ob_endo[oh_j] : (oh_s0 ? 11'(oh_a0[5:0]) : 11'd0);
    wire [3:0]      ow_b0   = 4'(ow_po >> 6);                         // beat of the part's first word
    wire [10:0]     ow_vo   = ow_po + 11'(32'(oh_vend - oh_skip) * 4);  // ... after its last valid word
    wire [10:0]     ow_eo   = ow_po + 11'(32'(oh_cnt) * 4);             // ... after the part

    always_ff @(posedge clk) begin
        if (reset) begin
            ob_busy <= '0; ob_ov <= '0; oq_cnt <= '0; oq_wp <= '0; oq_rp <= '0; os_snd <= 1'b0; os_bt <= '0;
            oh_skip <= '0;
        end else begin
            if (os_place) oh_skip <= oh_final ? 4'd0 : (oh_skip + oh_cnt);
            // close (queue) a burst
            if (oq_push) begin
                oq_buf[oq_wp]  <= oq_push_buf;
                oq_last[oq_wp] <= oq_push_last;
                oq_wid[oq_wp]  <= dq_cmd.wid;
                oq_wp <= oq_wp + OB_W'(1);
            end
            if (fl_close0) ob_ov[0] <= 1'b0;
            if (fl_close1) ob_ov[1] <= 1'b0;
            // place a row (part)
            if (os_wr) begin
                if (~oh_ext) begin
                    ob_busy[ob_free_i] <= 1'b1;
                    ob_base[ob_free_i] <= OB_AW'(oh_a >> 6);
                    ob_st[ob_free_i]   <= oh_w;
                    ob_ov[oh_j] <= 1'b1;
                    ob_ob[oh_j] <= ob_free_i;
                end
                ob_end[oh_j]  <= oh_e;
                ob_endo[oh_j] <= ow_eo;
                ob_cont[oh_j] <= oh_pfull;
                ob_nbt[ow_buf] <= 5'((ow_vo - 11'd1) >> 6) + 5'd1;
                ob_ew[ow_buf]  <= 9'(ow_vo >> 2);
            end
            // send
            if (os_aw_fire) begin os_snd <= 1'b1; os_bt <= '0; end
            if (os_w_fire) os_bt <= os_bt + 5'd1;
            if (os_sent) begin
                os_snd <= 1'b0;
                ob_busy[os_hb] <= 1'b0;
                oq_rp <= oq_rp + OB_W'(1);
            end
            oq_cnt <= oq_cnt + (OB_W+1)'(oq_push) - (OB_W+1)'(os_sent);
        end
    end
    // burst data: one LUTRAM per word column c (64 entries = 4 buffers x 16 beats). Part position p = (c - oh_w)
    // mod 16 carries row word oh_skip + p, into beat ow_b0 (+1 if the part wrapped past column 15).
    for (genvar c = 0; c < 16; ++c) begin : g_obc
        reg  [31:0] mem [OB_N*OB_BTS];
        wire [3:0]  pc = 4'(c) - oh_w;
        wire [2:0]  wi = 3'(oh_skip + pc);
        wire        we = os_wr && (pc < oh_cnt);
        wire [3:0]  bt = ow_b0 + 4'((c < 32'(oh_w)) ? 1 : 0);
        always_ff @(posedge clk) begin
            if (we) mem[{ow_buf, bt}] <= oh_d[wi*32 +: 32];
        end
        assign ob_rd[c] = mem[os_rd_row];
    end
    // a row never needs the buffer that is being sent (sent buffers are never open), and a new burst opened in
    // the cycle its slot closes takes a different (free) buffer
`ifdef DBG_OSTREAM
    reg [15:0] dbg_n;
    always_ff @(posedge clk) begin
        if (reset) dbg_n <= '0;
        else begin
            if (os_pop && dbg_n < 400) begin dbg_n <= dbg_n + 1; $display("%t: %s OS pop a=0x%0h j=%0d ext=%0d buf=%0d retired=%0d", $time, INSTANCE_ID, oh_a, oh_j, oh_ext, ow_buf, dq_retired); end
            if (oq_push && dbg_n < 400) $display("%t: %s OS close buf=%0d last=%0d", $time, INSTANCE_ID, oq_push_buf, oq_push_last);
            if (os_aw_fire && dbg_n < 400) $display("%t: %s OS AW base=0x%0h nbt=%0d", $time, INSTANCE_ID, 32'(ob_base[os_hb]) << 6, ob_nbt[os_hb]);
            if (owr_bus_if.rsp_valid && dbg_n < 400) $display("%t: %s OS B last=%0d wid=%0d", $time, INSTANCE_ID, ob_b_last, ob_b_wid);
            if (dq_fin && dq_cmd.os && dbg_n < 400) $display("%t: %s OS tile fin", $time, INSTANCE_ID);
        end
    end
`endif
    `RUNTIME_ASSERT(~(os_wr && ~oh_ext && ~ob_free_v), ("%t: *** %s output stream: no free buffer", $time, INSTANCE_ID))
    `RUNTIME_ASSERT(~(oq_push && oq_full), ("%t: *** %s output stream: send queue overflow", $time, INSTANCE_ID))
    `RUNTIME_ASSERT(~(dq_run && dq_cmd.os && (dq_cmd.dst[1:0] != 2'd0)), ("%t: *** %s output stream: dst not 4 B aligned", $time, INSTANCE_ID))
`else
    assign os_pf_b = 1'b0; assign os_pf_o = '0; assign os_pf_w = 1'b0; assign os_pf_a = 1'b0;
    assign os_pop      = 1'b0;
    assign os_flushed  = 1'b1;
    assign os_cmpl_ev  = 1'b0;
    assign os_cmpl_wid = '0;
    `UNUSED_VAR (dq_sf_j)
    for (genvar i = 0; i < DQ_SFD; ++i) begin : g_dq_sf_m_unused
        `UNUSED_VAR (dq_sf_m[i])
    end
`endif
    for (genvar b = 0; b < NB; ++b) begin : g_dqs_done
        assign dqs_done[b] = dq_fin && (cx_b[dq_rc] == BK_W'(b));
    end
    `RUNTIME_ASSERT(~(dq_rsp_fire && ~(cx_v[dq_rsp_ctx] && ~cx_rdy[dq_rsp_ctx])), ("%t: *** %s dequant: unexpected LSU response", $time, INSTANCE_ID))
    `RUNTIME_ASSERT(~(dq_run && ((dq_cmd.dst[1:0] != 2'd0) || (dq_cmd.stride[1:0] != 2'd0) || (dq_cmd.wsp[1:0] != 2'd0) || (dq_cmd.xsp[1:0] != 2'd0)
                      || (dq_cmd.nlim == 7'd0) || (dq_cmd.nlim > 7'd64) || (dq_cmd.mlim == 8'd0) || (32'(dq_cmd.mlim) > 8 * (32'(dq_cmd.ns) + 1)))),
        ("%t: *** %s tacc.st fp: bad operands (dst/stride/scales 4 B aligned, 1 <= nlim <= 64, 1 <= mlim <= 8)", $time, INSTANCE_ID))
`else
    assign os_cmpl_ev  = 1'b0;
    assign os_cmpl_wid = '0;
    assign os_pf_b = 1'b0; assign os_pf_o = '0; assign os_pf_w = 1'b0; assign os_pf_a = 1'b0;
    assign dqr_valid = 1'b0;
    assign dqr_req   = '0;
    assign dqs_done  = '0;
    assign dq_own_v  = 1'b0;
    assign dq_own    = '0;
    assign dq_beat_space = 1'b0;
    `UNUSED_VAR (dqs_want)
    `UNUSED_VAR (dqb_rd)
    for (genvar b = 0; b < NB; ++b) begin : g_dqb_unused
        `UNUSED_VAR (dqb_data[b])
    end
    `UNUSED_VAR (dq_rsp_fire)
    `UNUSED_VAR (dqr_fire)
`endif

    // ===================================================================================================
    // LMEM DMA port (store engines, round-robin; tag value = block)
    // ===================================================================================================
    reg  [BK_W-1:0] dq_rr_r;
    logic [BK_W-1:0] dq_sel;
    logic            dq_any;
    always_comb begin
        dq_sel = dq_rr_r;
        dq_any = 1'b0;
        for (integer i = 0; i < NB; ++i) begin
            automatic logic [BK_W-1:0] s = BK_W'((32'(dq_rr_r) + i) % NB);
            if (!dq_any && dq_valid[s]) begin
                dq_sel = s;
                dq_any = 1'b1;
            end
        end
    end
    assign lmem_if.req_valid        = dq_any;
    assign lmem_if.req_data.rw      = dq_rw[dq_sel];
    assign lmem_if.req_data.addr    = dq_row[dq_sel];
    assign lmem_if.req_data.data    = dq_data[dq_sel];
    assign lmem_if.req_data.byteen  = dq_be[dq_sel];
    assign lmem_if.req_data.attr    = '0;
    assign lmem_if.req_data.tag.uuid  = '0;
    assign lmem_if.req_data.tag.value = DMA_TAG_VW'(dq_sel);
    wire dq_fire = dq_any && lmem_if.req_ready;
    always_ff @(posedge clk) begin
        if (reset) dq_rr_r <= '0;
        else if (dq_fire) dq_rr_r <= BK_W'((32'(dq_sel) + 1) % NB);
    end
    for (genvar b = 0; b < NB; ++b) begin : g_dq
        assign dq_grant[b] = dq_fire && (dq_sel == BK_W'(b));
        assign dq_rsp[b]   = lmem_if.rsp_valid && (lmem_if.rsp_data.tag.value[BK_W-1:0] == BK_W'(b));
    end
    assign lmem_if.rsp_ready = 1'b1;
    `UNUSED_VAR (lmem_if.rsp_data)

    // ===================================================================================================
    // Perf (reported at the end of simulation; CSR export is future work)
    // ===================================================================================================
    always_ff @(posedge clk) begin
        if (reset) begin
            perf_gemms <= '0; perf_gemm_k <= '0; perf_busy <= '0; perf_slot_wait <= '0; perf_drain <= '0;
            perf_ldx <= '0; perf_ldw <= '0; perf_st <= '0; perf_lws <= '0; perf_lws_beats <= '0;
            perf_land_wait <= '0; perf_early <= '0; perf_wait_x <= '0; perf_wait_w <= '0; perf_wait_a <= '0;
        end else begin
            perf_gemms     <= perf_gemms + 64'($countones(gm_done_ev));
            perf_busy      <= perf_busy + 64'($countones(perf_blk_busy));
            perf_slot_wait <= perf_slot_wait + 64'($countones(perf_blk_wait));
            perf_drain     <= perf_drain + 64'($countones(perf_blk_drain));
            perf_ldx       <= perf_ldx + 64'(ldx_done_ev);
            perf_ldw       <= perf_ldw + 64'($countones(ldw_done_ev));
            perf_lws       <= perf_lws + 64'(lws_done_ev);
            perf_lws_beats <= perf_lws_beats + 64'($countones(wl_fire));
            perf_st        <= perf_st + 64'($countones(st_done_ev));
            perf_land_wait <= perf_land_wait + 64'($countones(perf_blk_lwait));
            perf_early     <= perf_early + 64'($countones(perf_blk_early));
            perf_wait_x    <= perf_wait_x + 64'($countones(perf_blk_wx));
            perf_wait_w    <= perf_wait_w + 64'($countones(perf_blk_ww));
            perf_wait_a    <= perf_wait_a + 64'($countones(perf_blk_wa));
            perf_gemm_k    <= perf_gemm_k + ((f_fire && (f_op == OP_GEMM)) ? 64'(f_rs1) * 64'(5'(gc_ns) + 5'd1) : 64'd0);
        end
    end
`ifdef PERF_ENABLE
    // Per-cycle increments are registered first, then accumulated (no long add chains behind the event logic).
    localparam PB = `CLOG2(NB + 1);
    reg [PB-1:0] pi_mac, pi_exec, pi_wx, pi_ww, pi_wa, pi_lw, pi_early, pi_st, pi_xld, pi_tw, pi_gemm, pi_ldw, pi_stc;
    reg          pi_ldx, pi_ldws, pi_fb;
    reg          pi_osb, pi_osw, pi_osa;
    reg  [5:0]   pi_oso;
    reg [PB-1:0] pi_qw, pi_wxe, pi_wwe;
    tcu_seq_perf_t sp;
    always_ff @(posedge clk) begin
        pi_mac   <= PB'($countones(perf_blk_busy));
        pi_exec  <= PB'($countones(acb_exec));
        pi_wx    <= PB'($countones(perf_blk_wx));
        pi_ww    <= PB'($countones(perf_blk_ww));
        pi_wa    <= PB'($countones(perf_blk_wa));
        pi_lw    <= PB'($countones(perf_blk_lwait));
        pi_early <= PB'($countones(perf_blk_early));
        pi_st    <= PB'($countones(acb_st));
        pi_xld   <= PB'($countones(acb_xld));
        pi_tw    <= PB'($countones(acb_tw));
        pi_gemm  <= PB'($countones(gm_done_ev));
        pi_ldw   <= PB'($countones(ldw_done_ev));
        pi_stc   <= PB'($countones(st_done_ev));
        pi_ldx   <= ldx_done_ev;
        pi_ldws  <= lws_done_ev;
        pi_fb    <= fvalid && ~f_can;
        pi_osb   <= os_pf_b;
        pi_oso   <= os_pf_o;
        pi_osw   <= os_pf_w;
        pi_osa   <= os_pf_a;
        pi_qw    <= PB'($countones(acb_qwait));
        pi_wxe   <= PB'($countones(perf_blk_wx & ~acb_exec));
        pi_wwe   <= PB'($countones(perf_blk_ww & ~acb_exec));
        if (reset) begin
            sp <= '0;
        end else begin
            sp.mac       <= sp.mac       + PERF_CTR_BITS'(pi_mac);
            sp.exec      <= sp.exec      + PERF_CTR_BITS'(pi_exec);
            sp.wait_x    <= sp.wait_x    + PERF_CTR_BITS'(pi_wx);
            sp.wait_w    <= sp.wait_w    + PERF_CTR_BITS'(pi_ww);
            sp.wait_a    <= sp.wait_a    + PERF_CTR_BITS'(pi_wa);
            sp.land_wait <= sp.land_wait + PERF_CTR_BITS'(pi_lw);
            sp.early     <= sp.early     + PERF_CTR_BITS'(pi_early);
            sp.st_cyc    <= sp.st_cyc    + PERF_CTR_BITS'(pi_st);
            sp.xld_cyc   <= sp.xld_cyc   + PERF_CTR_BITS'(pi_xld);
            sp.tw_cyc    <= sp.tw_cyc    + PERF_CTR_BITS'(pi_tw);
            sp.n_gemm    <= sp.n_gemm    + PERF_CTR_BITS'(pi_gemm);
            sp.n_ldx     <= sp.n_ldx     + PERF_CTR_BITS'(pi_ldx);
            sp.n_ldw     <= sp.n_ldw     + PERF_CTR_BITS'(pi_ldw);
            sp.n_ldws    <= sp.n_ldws    + PERF_CTR_BITS'(pi_ldws);
            sp.n_st      <= sp.n_st      + PERF_CTR_BITS'(pi_stc);
            sp.front_blk <= sp.front_blk + PERF_CTR_BITS'(pi_fb);
            sp.qwait     <= sp.qwait     + PERF_CTR_BITS'(pi_qw);
            sp.wait_x_exp <= sp.wait_x_exp + PERF_CTR_BITS'(pi_wxe);
            sp.wait_w_exp <= sp.wait_w_exp + PERF_CTR_BITS'(pi_wwe);
            sp.os_bursts  <= sp.os_bursts  + PERF_CTR_BITS'(pi_osb);
            sp.os_outst   <= sp.os_outst   + PERF_CTR_BITS'(pi_oso);
            sp.os_wstall  <= sp.os_wstall  + PERF_CTR_BITS'(pi_osw);
            sp.os_awstall <= sp.os_awstall + PERF_CTR_BITS'(pi_osa);
        end
    end
    assign seq_perf = sp;
`endif
`ifndef SYNTHESIS
    // Hosts that never close the device skip final blocks: also print the cumulative counters each time every
    // warp's pending count has stayed zero for 4096 cycles after new work (one line per kernel call).
    reg perf_dirty;
    reg [63:0] acc_exec, acc_qwait, acc_st, acc_xld, acc_tw, acc_oth;
    always_ff @(posedge clk) begin
        if (reset) begin
            acc_exec <= '0; acc_qwait <= '0; acc_st <= '0; acc_xld <= '0; acc_tw <= '0; acc_oth <= '0;
        end else if (perf_dirty) begin
            acc_exec  <= acc_exec  + 64'($countones(acb_exec));
            acc_qwait <= acc_qwait + 64'($countones(acb_qwait));
            acc_st    <= acc_st    + 64'($countones(acb_st));
            acc_xld   <= acc_xld   + 64'($countones(acb_xld));
            acc_tw    <= acc_tw    + 64'($countones(acb_tw));
            acc_oth   <= acc_oth   + 64'($countones(acb_oth));
        end
    end
    reg [63:0] perf_win_cyc;
`ifndef VX_TCU_SEQ_PERF_IDLE_LOG2
`define VX_TCU_SEQ_PERF_IDLE_LOG2 12     // a perf window closes after 2^N idle cycles (fp32 tacc.st kernels end right after twait: use ~6)
`endif
    localparam PIL = `VX_TCU_SEQ_PERF_IDLE_LOG2;
    reg [PIL:0] perf_idle_cnt;
    always_ff @(posedge clk) begin
        automatic logic all_idle = 1'b1;
        for (integer w = 0; w < NW; ++w) if (pending[w] != 16'd0) all_idle = 1'b0;
        if (reset) begin
            perf_dirty <= 1'b0; perf_win_cyc <= '0; perf_idle_cnt <= '0;
        end else begin
            perf_win_cyc  <= perf_dirty ? perf_win_cyc + 64'd1 : 64'd0;
            perf_idle_cnt <= (all_idle && !(f_fire && f_async)) ? perf_idle_cnt + (PIL+1)'(1) : '0;
            if (f_fire && f_async) perf_dirty <= 1'b1;
            else if (perf_dirty && perf_idle_cnt[PIL]) begin
                perf_dirty <= 1'b0;
                $display("%s: TCU-SEQ perf: busy_window=%0d tgemms=%0d gemm_k=%0d mac_beats=%0d slot_wait=%0d drain_beats=%0d ldx=%0d ldw=%0d tacc_st=%0d ldws=%0d ldws_beats=%0d land_wait=%0d early=%0d wait_x=%0d wait_w=%0d wait_a=%0d acc_exec=%0d acc_qwait=%0d acc_st=%0d acc_xld=%0d acc_tw=%0d acc_oth=%0d",
                    INSTANCE_ID, perf_win_cyc, perf_gemms, perf_gemm_k, perf_busy, perf_slot_wait, perf_drain, perf_ldx, perf_ldw, perf_st, perf_lws, perf_lws_beats, perf_land_wait, perf_early, perf_wait_x, perf_wait_w, perf_wait_a,
                    acc_exec, acc_qwait, acc_st, acc_xld, acc_tw, acc_oth);
            end
        end
    end
    final begin
        if (perf_gemms != 0 || perf_ldx != 0) begin
            $display("%s: TCU-SEQ perf: tgemms=%0d gemm_k=%0d mac_beats=%0d slot_wait=%0d drain_beats=%0d ldx=%0d ldw=%0d tacc_st=%0d ldws=%0d ldws_beats=%0d",
                INSTANCE_ID, perf_gemms, perf_gemm_k, perf_busy, perf_slot_wait, perf_drain, perf_ldx, perf_ldw, perf_st, perf_lws, perf_lws_beats);
        end
    end
`endif

endmodule

`endif // VX_CFG_TCU_SEQ_ENABLE

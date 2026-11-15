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

// TCU-side sequencer intrinsics (VX_CFG_TCU_SEQ_ENABLE). Normative ISA: bench docs/spec/tgemm_isa.md.
// CUSTOM0 (0x0B), funct7 = 5. All values are warp-uniform scalars.

#ifndef __VX_TGEMM_H__
#define __VX_TGEMM_H__

#include <stdint.h>
#include <vx_intrinsics.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VX_TGEMM_FUNCT7 5

// tcfg field ids (ISA §2.3)
#define VX_TCFG_KT          0
#define VX_TCFG_X_ROWS      1
#define VX_TCFG_X_STRIDE    2
#define VX_TCFG_W_ROWS      3
#define VX_TCFG_W_LAYOUT    4
#define VX_TCFG_W_STRIDE    5
#define VX_TCFG_ACC_STRIDE  6
#define VX_TCFG_NOTIFY_BAR  7
// tacc.st fp32 dequant (VX_CFG_TCU_SEQ_STF): per-weight-row scales (64 fp32), per-batch-column scales (8 fp32),
// {mlim[11:8], nlim[6:0]} valid batch columns / weight rows of the tile; ACC_STRIDE = C row (weight row) stride, bytes
#define VX_TCFG_WSCALE      8
#define VX_TCFG_XSCALE      9
#define VX_TCFG_LIMITS      10

#define VX_TCFG_W_ROWMAJOR  0
#define VX_TCFG_W_SIMT8     1

// n_mode (ISA §3)
#define VX_TGEMM_M8N64   0
#define VX_TGEMM_M4N128  1
#define VX_TGEMM_M2N256  2

static inline uint32_t vx_tgemm_ctl(uint32_t acc_tile, uint32_t x_slot, uint32_t w_slot, uint32_t n_mode,
                                    uint32_t accumulate, uint32_t notify, uint32_t k_off16) {
  return (acc_tile & 0x3f) | ((x_slot & 7) << 6) | ((w_slot & 0xf) << 9) | ((n_mode & 3) << 13)
       | ((accumulate & 1) << 15) | ((notify & 1) << 16) | ((k_off16 & 0x7ff) << 17);
}

static inline uint32_t vx_tacc_ctl(uint32_t acc_tile, uint32_t n_mode, uint32_t notify) {
  return (acc_tile & 0x3f) | ((n_mode & 3) << 6) | ((notify & 1) << 8);
}

// tacc.st ctl bit 9: write the tile as fp32 C[dst + n*ACC_STRIDE + 4m] = 0.0f + ((float)acc[m][n] * ws[n]) * xs[m]
// to global memory (VX_CFG_TCU_SEQ_STF), instead of the int32 tile to LMEM
static inline uint32_t vx_tacc_ctl_fp(uint32_t acc_tile, uint32_t n_mode) {
  return vx_tacc_ctl(acc_tile, n_mode, 0) | (1u << 9);
}

// tacc.st ctl bit 10 (with bit 9): the fp32 row stores bypass the L1 data cache (uncached posted writes, no
// write-allocate line fills). Contract: C is not read through the L1 before the next cache flush (kernel / stage
// end) and its cache lines are not shared with data the same kernel writes through the L1. SimX ignores the bit.
static inline uint32_t vx_tacc_ctl_fp_nc(uint32_t acc_tile, uint32_t n_mode) {
  return vx_tacc_ctl_fp(acc_tile, n_mode) | (1u << 10);
}

// Large-batch path (VX_CFG_TCU_SEQ_LBATCH; tgemm_isa.md): one tgemm runs S = 1..16 slabs, slab s multiplying the W slot
// against X slot (x_slot + s) & 15 into acc tile (tile + s) & 15 of the same block; k_off16 is 7 bits. S = 1 encodes
// exactly as vx_tgemm_ctl (for k_off16 < 128, x_slot < 8).
// acc_set (0/1) = acc tile bit 4 (ctl[30]): the second set of 16 tiles per block (accumulator double buffering).
static inline uint32_t vx_tgemm_ctl_slabs(uint32_t acc_tile, uint32_t x_slot, uint32_t w_slot, uint32_t accumulate,
                                          uint32_t k_off16, uint32_t slabs, uint32_t acc_set) {
  return (acc_tile & 0x3f) | ((x_slot & 7) << 6) | ((w_slot & 0xf) << 9) | ((accumulate & 1) << 15)
       | ((k_off16 & 0x7f) << 17) | (((slabs - 1) & 0xf) << 24) | (((x_slot >> 3) & 1) << 29) | ((acc_set & 1) << 30);
}
// tcfg field 11 (LBATCH): X column offset in bytes (multiple of 64) for tbuf.ldx and tgemm (whole-K X residency)
#define VX_TCFG_XKOFF       11
// tbuf.ldx x_slot operand under LBATCH: 4-bit slot (X_ROWS up to 128 rows fill slots x_slot .. x_slot + rows/8 - 1)
#define VX_TBUF_X_SLOT(s) ((s) & 15u)
// output-stream tacc.st fp (ctl bit 11 = ostream): S tiles tile .. tile + S-1 of set acc_set (ctl[12]) as one
// 64 x (8*S) fp32 block through the output stream, LIMITS mlim = [15:8] (1..8*S)
// ctl bit 13 (with bit 11): batch-major C, C[dst + m*ACC_STRIDE + 4n] (one nlim-value run per batch row)
#define VX_TACC_CMAJ (1u << 13)
static inline uint32_t vx_tacc_ctl_fp_slabs(uint32_t acc_tile, uint32_t slabs, uint32_t acc_set) {
  return vx_tacc_ctl_fp(acc_tile, 0) | (1u << 11) | ((acc_set & 1) << 12) | (((slabs - 1) & 0xf) << 28);
}

static inline void vx_tcfg(uint32_t field, uint32_t value) {
  __asm__ volatile (".insn r %0, 5, 5, x0, %1, %2" :: "i"(RISCV_CUSTOM0), "r"(field), "r"(value) : "memory");
}

static inline void vx_tbuf_ldx(const void* src, uint32_t x_slot) {
  __asm__ volatile (".insn r %0, 3, 5, x0, %1, %2" :: "i"(RISCV_CUSTOM0), "r"(src), "r"(x_slot) : "memory");
}

static inline void vx_tbuf_ldw(const void* src, uint32_t w_slot) {
  __asm__ volatile (".insn r %0, 4, 5, x0, %1, %2" :: "i"(RISCV_CUSTOM0), "r"(src), "r"(w_slot) : "memory");
}

static inline void vx_tgemm_i8(uint32_t K, uint32_t ctl) {
  __asm__ volatile (".insn r %0, 0, 5, x0, %1, %2" :: "i"(RISCV_CUSTOM0), "r"(K), "r"(ctl) : "memory");
}

static inline void vx_tacc_st(void* lmem_dst, uint32_t ctl) {
  __asm__ volatile (".insn r %0, 1, 5, x0, %1, %2" :: "i"(RISCV_CUSTOM0), "r"(lmem_dst), "r"(ctl) : "memory");
}

static inline void vx_twait(void) {
  __asm__ volatile (".insn r %0, 2, 5, x0, x0, x0" :: "i"(RISCV_CUSTOM0) : "memory");
}

static inline void vx_tfence(void) {
  __asm__ volatile (".insn r %0, 6, 5, x0, x0, x0" :: "i"(RISCV_CUSTOM0) : "memory");
}

// Phase 4 (TSU builds): tbuf.ldws expects one tile-stream landing into W slot w_slot ({blk[1:0], slot[1:0]}).
// Issue it BEFORE the matching TSU transfer (vx_tsu_issue_wslot) so the stream never waits on the sequencer.
static inline void vx_tbuf_ldws(uint32_t w_slot) {
  __asm__ volatile (".insn r %0, 7, 5, x0, x0, %1" :: "i"(RISCV_CUSTOM0), "r"(w_slot) : "memory");
}

// W-slot landing tag carried in the TSU issue's barrier field: {lg_kt[3:0], blk[1:0], slot[1:0]}.
static inline uint32_t vx_tsu_wslot_tag(uint32_t w_slot, uint32_t kt, bool simt8 = false) {
  // {simt8[8], lg2(kt)[7:4], blk[3:2], slot[1:0]}; simt8 = the landing image is a tile-local SIMT8 W tile
  // (512 B per 8 B k-chunk of the 64 rows), else row-major (row n at n*kt)
  return ((simt8 ? 1u : 0u) << 8) | ((uint32_t)__builtin_ctz(kt) << 4) | (w_slot & 0xf);
}

#ifdef __cplusplus
}
#endif

#endif // __VX_TGEMM_H__

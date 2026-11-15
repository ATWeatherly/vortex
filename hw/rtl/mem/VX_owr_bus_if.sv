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

// Output write stream bus (VX_CFG_TCU_SEQ_OSTREAM): write-only bursts from the TCU sequencer's output unit to
// one AXI write master. A request names the first BEAT_SIZE-aligned beat and the beat count; its data beats
// follow on the data channel in order (strobe per byte, `last` on the final beat). One response per request,
// returned in request order (the bridge uses a single AXI ID), after the slave's write response.
interface VX_owr_bus_if #(
    parameter BEAT_SIZE  = 64,
    parameter ADDR_WIDTH = 32 - `CLOG2(BEAT_SIZE),   // beat address (byte address >> log2(BEAT_SIZE))
    parameter LEN_WIDTH  = 4                          // beats - 1 (16 beats = 1 KB max)
) ();

    typedef struct packed {
        logic [ADDR_WIDTH-1:0]  addr;
        logic [LEN_WIDTH-1:0]   len;
    } req_data_t;

    typedef struct packed {
        logic [BEAT_SIZE*8-1:0] data;
        logic [BEAT_SIZE-1:0]   strb;
        logic                   last;
    } dat_data_t;

    logic       req_valid;
    req_data_t  req_data;
    logic       req_ready;

    logic       dat_valid;
    dat_data_t  dat_data;
    logic       dat_ready;

    logic       rsp_valid;   // one write response per request, in order
    logic       rsp_ready;

    modport master (
        output req_valid,
        output req_data,
        input  req_ready,
        output dat_valid,
        output dat_data,
        input  dat_ready,
        input  rsp_valid,
        output rsp_ready
    );

    modport slave (
        input  req_valid,
        input  req_data,
        output req_ready,
        input  dat_valid,
        input  dat_data,
        output dat_ready,
        output rsp_valid,
        input  rsp_ready
    );

endinterface

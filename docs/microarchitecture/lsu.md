# `lsu.v` — load/store unit (subword lanes, alignment + region check)

Refinement of `docs/architecture.md` §4.1 (LSU block), cross-referencing §4.5
(the LSQ, its downstream consumer), §5.1 (internal-bus protocol + region decode),
§2.2 (halt causes), and §8 (file `core/lsu.v`). This document is the
implementation contract for the module.

## Role & placement

The LSU is the data-side transform + legality checker between the core's MEM
stage (both `CORE_ARCH` variants) and the **LSQ**:

`core (MEM) ⟷ lsu ⟷ lsq ─ [D$] ─ bus_arbiter (d_*) ─ spi_mem_ctrl ─ SPI`

It is deliberately minimal — the data-side analogue of the decoder's transform
role. It does **not** own the bus, do store→load forwarding, consult the D$, or
route peripheral vs. memory accesses; all of that is the LSQ's job (§4.5). The
LSU's entire remit:

1. **Alignment check** → `mem_misaligned` (halt cause, §2.2).
2. **Region legality check** → `mem_region_fault` (halt cause, §2.2).
3. **Store formatting** → LSB-aligned data + size to the LSQ enqueue port.
4. **Load extension** → sign/zero-extend the LSB-aligned bytes the LSQ returns.
5. **Enqueue gating** → a faulting access never enqueues (precise halt, §2.2).

## Key decision: purely combinational, no clock

Like `decoder.v`, the LSU has no clock, reset, or state. All five jobs are
combinational. Loads block the core in MEM until data returns, so the in-flight
load's `mem_size`/`mem_unsigned` are held stable by the core datapath and fed
back to the LSU's extender — no LSU-side latching needed. This matches the spec
line "the entire cost of `ENABLE_SUBWORD` is the register-side lane logic": those
registers live in the core; the lane logic is combinational here.

**Rejected alternatives.** A registered LSU stage (adds a needless cycle; the
checks are cheap combinational). The LSU latching the in-flight load's
size/sign itself (redundant — the core already holds the blocking load's
instruction). Carrying a destination tag to the LSQ (unnecessary: loads block,
so the core owns `rd`).

## Parameters

| Param | Values | Default | Meaning |
|---|---|---|---|
| `ENABLE_SUBWORD` | 0 \| 1 | 1 | 0 removes the load-extend logic (loads are word-only; subword opcodes already decode illegal). |
| `MEM_CONFIG` | `"FLASH_RAM"` \| `"RAM_ONLY"` | `"FLASH_RAM"` | Selects whether a store to the code region (`addr[31:30]==00`) is a fault. |

## Interfaces

### Core-facing (upstream)

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `mem_en` | in | 1 | Core is issuing a data access this cycle (MEM state). |
| `mem_write` | in | 1 | 1 = store, 0 = load. |
| `mem_size` | in | 2 | 00=B, 01=H, 10=W (decoder `mem_size`). |
| `mem_unsigned` | in | 1 | Zero-extend loads (decoder `mem_unsigned`). |
| `addr` | in | 32 | ALU result (byte address). |
| `wdata` | in | 32 | rs2 store data. |
| `mem_misaligned` | out | 1 | Halt cause (combinational). |
| `mem_region_fault` | out | 1 | Halt cause (combinational). |
| `mem_accept` | out | 1 | Access accepted into LSQ this cycle (`enq_valid && enq_ready`). |
| `load_valid` | out | 1 | Load data available (from LSQ). |
| `load_result` | out | 32 | Extended load value → writeback. |

Contract: for an in-flight (blocking) load, the core holds `mem_size`/
`mem_unsigned` stable until `load_valid`, since the LSU extends combinationally.

### LSQ-facing (downstream) — the contract `lsq.v` will match

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `enq_valid` | out | 1 | A legal access wants to enqueue. |
| `enq_ready` | in | 1 | LSQ has room. |
| `enq_we` | out | 1 | Store/load. |
| `enq_size` | out | 2 | = `mem_size`. |
| `enq_addr` | out | 32 | = `addr`. |
| `enq_wdata` | out | 32 | LSB-aligned store data (= `wdata`, unmasked; `size` governs byte count). |
| `load_resp_valid` | in | 1 | LSQ returning a load's raw bytes. |
| `load_resp_rdata` | in | 32 | LSB-aligned raw bytes (forward / D$ / bus). |

## Internal logic (all combinational)

```
misaligned       = (mem_size==2'b10 && addr[1:0]!=2'b00)      // word
                 || (mem_size==2'b01 && addr[0]  !=1'b0)       // halfword
region           = addr[31:30]                                 // §5.1 decode
reserved         = region==2'b11
store_ro_code    = mem_write && region==2'b00 && (MEM_CONFIG=="FLASH_RAM")

mem_misaligned   = mem_en && misaligned
mem_region_fault = mem_en && (reserved || store_ro_code)
enq_valid        = mem_en && !mem_misaligned && !mem_region_fault   // faulting access never posts
mem_accept       = enq_valid && enq_ready
load_valid       = load_resp_valid

// Store path has ZERO subword cost: byte-addressable SPI + LSB-aligned bus
// ⇒ no lane placement, no read-modify-write (§4.1).
enq_we    = mem_write;  enq_size = mem_size;  enq_addr = addr;  enq_wdata = wdata;

// Load extension — the only ENABLE_SUBWORD cost; generate-guarded.
// ENABLE_SUBWORD==1:
//   B: mem_unsigned ? {24'b0, rd[7:0]}  : {{24{rd[7]}},  rd[7:0]}
//   H: mem_unsigned ? {16'b0, rd[15:0]} : {{16{rd[15]}}, rd[15:0]}
//   W (default): rd
// ENABLE_SUBWORD==0: load_result = rd   (loads are word-only)
```

### Region map (§5.1, top two bits `addr[31:30]`)

| `region` | Range | Data-side legality |
|---|---|---|
| `00` Code | `0x0000_0000`– | Load OK; store halts iff `MEM_CONFIG=="FLASH_RAM"` (read-only code). In `RAM_ONLY` it aliases the SRAM and is writable. |
| `01` Data | `0x4000_0000`– | Load/store OK. |
| `10` Peripheral | `0x8000_0000`– | Load/store OK (MMIO). Execute-from-peripheral is a fetch-side halt (§4.4), not the LSU's concern. |
| `11` Reserved | `0xC000_0000`– | Any access halts. |

Loads/extension read the subword already LSB-aligned (§5.1 `rsp_rdata` is
"LSB-aligned, extended by the LSU"): the LSQ/controller returns the requested
bytes in the low lane, so the LSU only extends — no lane mux, no `addr[1:0]` on
the load path (symmetric with the byte-granular, RMW-free store side).

## Timing

Zero-latency, combinational. The enqueue handshake completes in the cycle the
core presents `mem_en` if `enq_ready`; a load's `load_valid`/`load_result`
appear whenever the LSQ later returns the data. A faulting access asserts its
halt cause the same cycle and never drives `enq_valid`.

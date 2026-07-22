# `cpu_core.v` — multi-cycle control + datapath

Refinement of `docs/architecture.md` §2.2 (HALTED), §4.1 (shared blocks),
§4.2 (`CORE_ARCH = "MULTICYCLE"`), and the §4.4/§4.5 prefetch/LSQ interfaces.
This document is the implementation contract for the module.

Scope of this build: **`CORE_ARCH = "MULTICYCLE"` only**. The `"PIPELINED"`
variant (§4.3) is a later `cpu_core` build; the parameter exists and its
generate branch elaborates empty for now.

## Role

`cpu_core` is the **core proper**: the FSM control path plus the datapath it
sequences. It *instantiates* the four shared datapath blocks internally —
`decoder` (combinational), `alu` (combinational, re-encoded per §4.1),
`register_file` (`USE_E_EXT = 1`, posedge write), and `lsu` (subword lanes +
alignment/region check) — and exposes only the two decoupled bus interfaces:
the **prefetch** FIFO on the instruction side and the **LSQ** on the data
side (through the internal LSU). `soc_top` wires those two plus the status
pins; it holds no core datapath itself.

*Rejected alternative:* a pure control-only FSM with `decoder`/`alu`/`rf`/`lsu`
instantiated in `soc_top`. That spreads the core's logic across two files and
forces the unit bench to re-assemble the core before it can test the FSM.

## Parameters

| Param | Default | Effect |
|---|---|---|
| `CORE_ARCH` | `"MULTICYCLE"` | Control implementation. Only `"MULTICYCLE"` is implemented in this build; `"PIPELINED"` elaborates empty. |
| `RV32E` | 1 | Passed to `decoder`: `x16`–`x31` references halt as illegal. |
| `ENABLE_SUBWORD` | 1 | Passed to `decoder` and `lsu`: byte/half loads/stores (0 → those opcodes halt illegal). |
| `MEM_CONFIG` | `"FLASH_RAM"` | Passed to `lsu`: code region read-only (store → region fault). |

`OPT_GOAL` is deliberately **not** a port here: the iterative-vs-barrel shifter
choice lives inside `alu.v`, and the multi-cycle control path is identical
either way.

## Interface

| Group | Dir | Signal | Meaning |
|---|---|---|---|
| Clock/reset | in | `clk`, `rst_n` | async active-low reset |
| Instr side (→ `prefetch`) | in | `instr_valid` | FIFO head available |
| | in | `instr[31:0]` | head word |
| | in | `instr_pc[31:0]` | head word's PC |
| | out | `instr_ready` | pop the head this cycle |
| | out | `redirect_valid` | taken branch / JAL / JALR |
| | out | `redirect_pc[31:0]` | redirect target |
| | out | `halt` | stop fetching (asserts on HALTED entry) |
| Data side (→ `lsq`, via LSU) | out | `enq_valid` | legal access wants to enqueue |
| | in | `enq_ready` | LSQ has room |
| | out | `enq_we` | 1 = store |
| | out | `enq_size[1:0]` | 00=B 01=H 10=W |
| | out | `enq_addr[31:0]` | byte address |
| | out | `enq_wdata[31:0]` | LSB-aligned store data |
| | in | `load_resp_valid` | LSQ returning load bytes |
| | in | `load_resp_rdata[31:0]` | LSB-aligned raw bytes |
| | in | `lsq_empty` | LSQ fully drained (for halt, §2.2) |
| Status | out | `halted` | HALTED **and** LSQ drained (§2.2 pin) |

`lsq_empty` wires to `lsq.v`'s existing `drained` output ("empty and nothing
outstanding — gates HALTED, §2.2"); no new LSQ signal is needed. Likewise the
core's `halt` output drives both `prefetch.halt` and `lsq.halt` at `soc_top`.

## FSM

```
        ┌──────────────────────────────────────────────────┐
        ▼                                                   │
      FETCH ─► DECODE ─► EXECUTE ─►[EXECUTE2]─►[MEM]─► WRITEBACK ┘
        (any halt cause) ───────────────────────► HALTED (exit: reset)
```

The doc's five named stages (§4.2), where EXECUTE may take a second ALU pass
(`EXECUTE2`) and MEM holds (load waits for its data, store waits for a queue
slot) until the access resolves. Seven states total (`state` is 3 bits):
`FETCH, DECODE, EXECUTE, EXECUTE2, MEM, WRITEBACK, HALTED`.

- **FETCH** — stall while `!instr_valid`. On valid: latch `ir <= instr`,
  `pc <= instr_pc`, pulse `instr_ready`. `decoder` is combinational off the now
  stable `ir` for the remainder of the instruction.
- **DECODE** — latch `rs1_val`, `rs2_val` from the regfile reads (this register
  boundary keeps the regread→ALU path out of EXECUTE). If
  `illegal | is_ecall | is_ebreak` → **HALTED**.
- **EXECUTE** (primary ALU pass) — inputs `a = alu_a_sel ? pc : rs1_val`,
  `b = alu_b_sel ? imm : rs2_val`, `op = alu_op`; latch `alu_res`.
  - ALU / LUI / AUIPC → WRITEBACK.
  - LOAD / STORE: `alu_res` = address → MEM.
  - BRANCH: the primary pass is the **compare**. Derive `branch_taken`:
    `branch_cond[2]==0` (BEQ/BNE) → use the zero flag; else (BLT/BGE/BLTU/BGEU)
    → use `alu_output[0]`; `branch_cond[0]` inverts polarity. Taken →
    EXECUTE2; not-taken → WRITEBACK (**no** redirect — the prefetch FIFO
    already holds the sequential word).
  - JAL / JALR: primary pass = target (`pc+imm` / `rs1+imm`; JALR clears bit 0,
    `& ~1`). Latch `target`. If the target **faults** — `target[1]` (misaligned
    control transfer) or `target[31]` (execute-from-peripheral/reserved, §4.4;
    `prefetch` never delivers such a word so the core raises it here) —
    → **HALTED**. Else → EXECUTE2.
- **EXECUTE2** (the one secondary pass, §4.1) — inputs `a = pc`,
  `b = is_branch ? imm : 32'd4`, `op = ADD`.
  - taken branch: `target <= alu_output`; if the target faults
    (`target[1]` or `target[31]`, as above) → **HALTED**; else WRITEBACK.
  - JAL / JALR: `alu_res <= alu_output` (link `pc+4`) → WRITEBACK. (`target`
    from EXECUTE is the redirect destination.)
- **MEM** — drive LSU (`mem_en`, `mem_write`, `mem_size`, `mem_unsigned`,
  `addr = alu_res`, `wdata = rs2_val`). LSU raises `mem_misaligned` /
  `mem_region_fault` combinationally → **HALTED**; because the LSU gates
  `enq_valid` on legality, the faulting access never posts (§4.1). Otherwise
  the core holds in MEM (`mem_en` asserted) until the access resolves:
  - store: `mem_accept` (posted into the queue) → WRITEBACK. Blocks here only
    while the queue is full.
  - load: `load_valid` → latch `load_data <= load_result` (LSU-extended) →
    WRITEBACK. `mem_en` stays asserted the whole wait; the LSQ never enqueues a
    load, so there is no double-issue, and it tracks single-outstanding
    internally.
- **WRITEBACK** — if `rd_wen`, write rf with the `result_sel` mux
  (`ALU`/`PC_PLUS_4` → `alu_res`, `MEM` → `load_data`, `IMM` → `imm`). For
  taken branch / JAL / JALR pulse `redirect_valid` with `redirect_pc = target`.
  → FETCH.
- **HALTED** — `halt` (to prefetch) asserts on entry so fetching stops
  immediately (§2.2). The `halted` status pin asserts only once
  `state == HALTED && lsq_empty`, i.e. after the LSQ has drained. Only reset
  leaves HALTED.

## Datapath detail

- **ALU operand mux** is state-driven, realizing §4.2's "same ALU, successive
  cycles, no second adder":
  - EXECUTE: decoder-selected (`alu_a_sel`/`alu_b_sel`/`alu_op`).
  - EXECUTE2: `a = pc`, `b = imm` (branch target) or `32'd4` (link), `op = ADD`.
- **Branch-taken evaluation** off the primary-pass flags:
  `taken = branch_cond[2] ? (branch_cond[0] ^ alu_output[0])
                          : (branch_cond[0] ^ alu_output_zero)`.
- **JALR target** = `(rs1 + imm) & ~32'h1` (bit 0 cleared per §2.2; an odd
  `rs1+imm` is **not** a halt cause). A **target fault** (bit 1 set → misaligned,
  or bit 31 set → peripheral/reserved region) **is** a halt cause; JAL and
  taken branches use the same `{target[1], target[31]}` check.
- **Writeback source** picked by `result_sel`; note EXECUTE2 stores the JAL/JALR
  link into `alu_res`, so both `ALU` and `PC_PLUS_4` read `alu_res`.
- `rd`/`x0` handling is left to `rf.v` (verified): writes to `x0` are dropped,
  reads return 0, `USE_E_EXT` masks to 4 bits.
- `FENCE` decodes as an all-inactive bundle (`illegal = 0`) → flows F/D/E/WB as
  a bubble with no architectural effect.

## Key registers

`state[2:0]`, `ir[31:0]`, `pc[31:0]`, `rs1_val[31:0]`, `rs2_val[31:0]`,
`alu_res[31:0]`, `target[31:0]`, `branch_taken`, `load_data[31:0]`. ~180
control/datapath flops beyond the instantiated submodules (in line with §7's
"~150 misc control/datapath flops").

## Timing / CPI

| Instruction | Cycles |
|---|---|
| ALU / LUI / AUIPC | 4 (F,D,E,WB) |
| not-taken branch | 4 |
| taken branch / JAL / JALR | 5 (F,D,E,E2,WB) |
| store | 5 (+ queue-full stalls) |
| load | 5 + SPI wait (F,D,E,MEM…,WB) |

Slightly above §4.2's stated "3–5" because WRITEBACK is a distinct cycle; by
that section's own rationale CPI is irrelevant next to 64+-SPI-clock fetches.
Folding WRITEBACK into the prior stage (to reach 3–4) is a possible later
optimization; the explicit stage is chosen here for FSM clarity.

## Halt causes (all funnel to HALTED, §2.2)

| Cause | Detected in |
|---|---|
| illegal / unimplemented (incl. `x16`–`x31`, subword when disabled) | DECODE (`illegal`) |
| `ECALL` / `EBREAK` | DECODE (`is_ecall`/`is_ebreak`) |
| misaligned control transfer (target `[1]`) or execute-from-peripheral/reserved (target `[31]`) | EXECUTE (JAL/JALR) / EXECUTE2 (branch) |
| misaligned load/store, data-region violation | MEM (`lsu` flags; access never posts) |

`halt` (to prefetch) asserts on HALTED entry; `halted` (pin) waits for
`lsq_empty`.

## Key decisions & rejected alternatives

- **No second adder** (§4.2): PC+imm and PC+4 reuse the single ALU via
  EXECUTE2. *Rejected:* dedicated target/link adders (area; contradicts §4.2).
- **Redirect only on taken branch / JAL / JALR**; sequential and not-taken
  flow straight from the prefetch FIFO. *Rejected:* redirecting every
  instruction (defeats the prefetch decoupling).
- **Latch `rs1_val`/`rs2_val` in DECODE** to shorten EXECUTE's critical path.
  *Rejected:* reading rf combinationally in EXECUTE (folds decode+regread+ALU
  into one long cycle).
- **`OPT_GOAL` not plumbed** here (see Parameters).

## Related

- Consumes: [[decoder]] control bundle, [[lsu]] data-side interface, `alu.v`
  (re-encoded), `rf.v`.
- Drives: `prefetch` (instruction side), `lsq` (data side, `lsq_empty` added).

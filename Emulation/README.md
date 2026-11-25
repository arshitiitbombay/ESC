# Emulation

This folder contains the cycle-level emulation code for a **5-stage pipelined RISC-V (`RV32IM` + `Zicsr` + Machine Trap + `custom-0`)** microprocessor, built to evaluate control-loop latency, hardware hazards, and Execute-stage accelerators for PMSM/BLDC ESC applications.

The codebase cleanly separates the **pure CPU core (`cpu/`)** from the **external simulated hardware & testbench (`hw_sim/`)** through an abstract bus interface (`BusIF`), with all cycle latencies and accelerator toggles driven by [`spec/chip_spec.txt`](spec/chip_spec.txt).

---

## 1. High-Level Pipeline & Inter-Stage Architecture

```mermaid
flowchart LR
    IMEM["IMEM (BusIF::read_imem_burst)"] --> FQ["Fetch Buffer FIFO (FetchUnitState)"]
    FQ --> IF["Stage 1: IF (stage_if.cpp)"]
    IF --> IF_ID["IF_ID_Reg"]
    IF_ID --> ID["Stage 2: ID (stage_id.cpp)"]
    ID --> ID_EX["ID_EX_Reg"]
    ID_EX --> EX["Stage 3: EX (stage_ex.cpp)"]

    subgraph EX_UNITS["Execute Sub-Units (cpu/src/ex/)"]
        ALU["ex_alu.cpp"]
        MULDIV["ex_muldiv.cpp"]
        CSR["ex_csr.cpp"]
        DSP["ex_accel_dsp.cpp (custom-0)"]
    end
    EX <--> EX_UNITS

    EX --> EX_MEM["EX_MEM_Reg"]
    EX_MEM --> MEM["Stage 4: MEM (stage_mem.cpp)"]
    MEM <--> BUS["BusIF Data / MMIO"]
    MEM --> MEM_WB["MEM_WB_Reg"]
    MEM_WB --> WB["Stage 5: WB (stage_wb.cpp)"]

    WB -->|"Reg Write"| RF["RegFile x0..x31"]
    WB -->|"CSR Commit & Trap"| CSR_FILE["CSRState"]
    RF -->|"Read rs1, rs2"| ID

    EX_MEM -->|"EX->EX Forward"| EX
    MEM_WB -->|"MEM->EX Forward"| EX

    HZ["Hazard Unit (hazard_unit.cpp)"] -->|"freeze / flush / redirect_pc"| IF
    HZ -->|"freeze / flush"| ID
    HZ -->|"freeze / flush"| EX
    HZ -->|"flush"| MEM
```

---

## 2. Stage-by-Stage Responsibilities & Inter-Stage Transfers

Each clock cycle in `RiscvCPU::step_cycle()` evaluates combinational logic in reverse pipeline order (`WB -> MEM -> EX -> ID -> IF`) using registered `curr` structs, computes hazards, and commits `curr = next` at the clock edge.

### Stage 1: Instruction Fetch (`IF` — `cpu/src/stage_if.cpp`)
* **What it contains:** `FetchUnitState` (`fetch_pc`, `imem_wait_left`, `burst_pending`, `pending_burst`, and a configurable prefetch `fifo`).
* **What it does:**
  * Requests sequential instruction bursts (`imem_burst_words`) from `BusIF::read_imem_burst` to hide multi-cycle `IMEM` latency.
  * Pops one instruction from `fifo` per cycle when not frozen/flushed.
  * On `hz.flush_fetch_q` (branch taken or trap/MRET), clears `fifo` and `pending_burst` and resets `fetch_pc = hz.redirect_pc`.
* **Transfers to `IF_ID_Reg` (`IF -> ID`):**

| Field | Type | Description |
| :--- | :--- | :--- |
| `valid` | `bool` | `false` indicates a pipeline bubble/NOP |
| `pc`, `pc_plus4` | `uint32_t` | Fetched instruction address and `pc + 4` link value |
| `insn` | `uint32_t` | Raw 32-bit instruction word |
| `exc_valid`, `exc_code` | `bool`, `uint32_t` | Fetch fault flag (e.g., `EXC_INSN_MISALIGN`) |

---

### Stage 2: Instruction Decode (`ID` — `cpu/src/stage_id.cpp`)
* **What it contains:** Combinational decoder (`id_peek_sources` + `stage_id`), immediate reconstructors (`imm_i`, `imm_s`, `imm_b`, `imm_u`, `imm_j`), and `RegFile` read ports (`x[rs1]`, `x[rs2]`).
* **What it does:**
  * Decodes all `RV32I`, `RV32M`, `Zicsr`, `MRET`/`WFI`/`ECALL`/`EBREAK`, and `CUSTOM0` instructions (`FENCE` becomes a 1-cycle NOP).
  * Assigns `ex_cycles` from `ChipSpec` (`ex_alu_cycles`, `ex_mul_cycles`, `ex_div_cycles`, `ex_csr_cycles`, `accel_dsp_cycles`).
  * Flags `EXC_ILLEGAL_INSN` if an opcode/funct combination is invalid or `accel_dsp_enabled == 0`.
* **Transfers to `ID_EX_Reg` (`ID -> EX`):**

| Field | Type | Description |
| :--- | :--- | :--- |
| `valid`, `pc`, `pc_plus4`, `insn` | `bool`, `uint32_t` | Control validity and instruction metadata |
| `opcode`, `funct3`, `funct7` | `uint8_t` | Instruction opcode slices |
| `rs1`, `rs2`, `rd` | `uint8_t` | Register indices (`rs1`, `rs2` kept for Forwarding Unit) |
| `rv1`, `rv2`, `imm` | `uint32_t` | Read register operands and sign-extended immediate / `uimm` |
| `alu_op`, `use_pc_a`, `use_imm_b` | `AluOp`, `bool` | ALU/MULDIV/Custom operation and operand-mux selects |
| `branch_op`, `mem_op` | `BranchOp`, `MemOp` | Branch/jump type and Load/Store width & signedness |
| `csr_op`, `csr_addr` | `CsrOp`, `uint16_t` | CSR operation (`RW/RS/RC/RWI/RSI/RCI/MRET/WFI`) & 12-bit CSR addr |
| `wb_en`, `is_custom`, `ex_cycles` | `bool`, `int` | Writeback flag, `custom-0` tag, and required Execute cycle count |
| `exc_valid`, `exc_code`, `exc_tval` | `bool`, `uint32_t` | Propagated `IF`/`ID` exception payload |

---

### Stage 3: Execute (`EX` — `cpu/src/stage_ex.cpp` & `cpu/src/ex/*.cpp`)
* **What it contains:** Forwarding muxes (`FWD_NONE`, `FWD_EX_MEM`, `FWD_MEM_WB`), multi-cycle stall timer (`ex_active`, `ex_cycles_left`), branch/jump evaluator, and sub-unit dispatcher (`ex_alu`, `ex_muldiv`, `ex_csr`, `ex_accel_dsp`).
* **What it does:**
  * Latches forwarded `fwd_rv1`/`fwd_rv2` back into `id_ex.rv1`/`rv2` so multi-cycle stalls never lose transient `MEM_WB` forwarded operands.
  * Evaluates branches (`BEQ..BGEU`) and jumps (`JAL`, `JALR`), driving `fb.branch_taken` and `fb.branch_target`.
  * Holds `fb.ex_busy = true` while `ex_cycles_left > 1`.
* **Transfers to `EX_MEM_Reg` (`EX -> MEM`):**

| Field | Type | Description |
| :--- | :--- | :--- |
| `valid`, `pc`, `pc_plus4`, `insn` | `bool`, `uint32_t` | Instruction metadata |
| `rd`, `wb_en` | `uint8_t`, `bool` | Destination register and writeback enable |
| `alu_res` | `uint32_t` | Computed ALU/MULDIV/Custom result, CSR old value, `pc+4`, or effective memory address |
| `mem_op`, `mem_wdata`, `is_load` | `MemOp`, `uint32_t`, `bool` | Memory access type and forwarded store data (`fwd_rv2`) |
| `csr_op`, `csr_addr`, `csr_wdata`, `csr_write` | `CsrOp`, `uint16_t`, `uint32_t`, `bool` | Deferred CSR write payload (committed in `WB` for precise exceptions) |
| `exc_valid`, `exc_code`, `exc_tval` | `bool`, `uint32_t` | Propagated or CSR-illegal exception |

---

### Stage 4: Memory Access (`MEM` — `cpu/src/stage_mem.cpp`)
* **What it contains:** Alignment checker, `BusIF::read_data` / `write_data` interface, wait-state counter (`mem_active`, `mem_cycles_left`), and load sign/zero-extension formatter (`LB`, `LH`, `LW`, `LBU`, `LHU`).
* **What it does:**
  * Suppresses speculative memory accesses immediately if `fb.wb_redirect` is asserted.
  * Checks 2-byte (`LH`/`LHU`/`SH`) and 4-byte (`LW`/`SW`) address alignment, raising `EXC_LOAD_MISALIGN` or `EXC_STORE_MISALIGN`.
  * Holds `fb.mem_busy = true` during multi-cycle `DMEM`/`MMIO` wait states.
* **Transfers to `MEM_WB_Reg` (`MEM -> WB`):**

| Field | Type | Description |
| :--- | :--- | :--- |
| `valid`, `pc`, `insn` | `bool`, `uint32_t` | Commit validity and PC (for `mepc` / trace) |
| `rd`, `wb_en`, `wb_data` | `uint8_t`, `bool`, `uint32_t` | Final writeback value (loaded word or `alu_res`) |
| `csr_op`, `csr_addr`, `csr_wdata`, `csr_write` | `CsrOp`, `uint16_t`, `uint32_t`, `bool` | CSR commit payload |
| `exc_valid`, `exc_code`, `exc_tval` | `bool`, `uint32_t` | Final precise exception status |

---

### Stage 5: Writeback & Trap/Interrupt Controller (`WB` — `cpu/src/stage_wb.cpp`)
* **What it contains:** Architectural commit logic for `regs[]` and `CSRState`, `MRET`/`WFI` execution, and prioritized Machine-mode interrupt sampling (`BusIF::sample_irqs()`).
* **What it does:**
  * On `exc_valid`: halts on `EXC_BREAKPOINT` (when `halt_on_ebreak` is true or `mtvec == 0`), otherwise saves `mepc`/`mcause`/`mtval`, pushes `MIE -> MPIE`, clears `MIE`, and jumps to `mtvec` base.
  * On normal completion: commits `regs[rd]` and `CSR`, increments `csr.minstret`, and handles `MRET` / `WFI`.
  * Samples pending interrupts (`mip & mie`); if `mstatus.MIE == 1`, traps using priority order `IRQ_FAULT_OCP (16) > IRQ_ADC_EOC (17) > IRQ_COMM_TMR (18) > IRQ_PWM_RELOAD (19) > IRQ_MTI (7) > IRQ_THROTTLE_RX (20)` and jumps to vectored `BASE + 4 * irq_id` (when `mtvec[1:0] == 1`).

---

## 3. Hazard Mitigation & Control Flow (`cpu/src/hazard_unit.cpp`)

```mermaid
flowchart TD
    FB["StageFeedback + CPUState"] --> P1{"1. wb_redirect? (Trap / IRQ / MRET)"}
    P1 -->|Yes| A1["Flush FetchQ, IF_ID, ID_EX, EX_MEM, MEM_WB; Redirect PC"]
    P1 -->|No| P2{"2. mem_busy? (Multi-cycle MEM)"}
    P2 -->|Yes| A2["Freeze FetchPop, IF_ID, ID_EX, EX_MEM; Bubble MEM_WB"]
    P2 -->|No| P3{"3. ex_busy? (MUL / DIV / Custom EX)"}
    P3 -->|Yes| A3["Freeze FetchPop, IF_ID, ID_EX; Bubble EX_MEM"]
    P3 -->|No| P4{"4. branch_taken in EX?"}
    P4 -->|Yes| A4["Flush FetchQ, IF_ID, ID_EX (2-cycle penalty); Redirect PC"]
    P4 -->|No| P5{"5. Load in ID_EX matches IF_ID rs1/rs2?"}
    P5 -->|Yes| A5["Freeze FetchPop, IF_ID; Bubble ID_EX (1-cycle Load-Use stall)"]
    P5 -->|No| A6["Normal pipeline advance + EX_MEM/MEM_WB forwarding"]
```

---

## 4. Hardware Simulation Boundary (`cpu/` vs `hw_sim/`)

```mermaid
flowchart LR
    CPU["RiscvCPU (cpu/)"] <-->|"BusIF (read_imem_burst, read_data, write_data, sample_irqs)"| BUS["BusSystem (hw_sim/src/bus_system.cpp)"]
    BUS <-->|"0x0000_0000 / 0x2000_0000"| MEM["MemRamRom (mem_ram_rom.cpp)"]
    BUS <-->|"0x4000_0000"| TMR["SYS_TIMER: MTIME / MTIMECMP"]
    BUS <-->|"0x4000_4000 + IRQ lines"| GPIO["GpioPort (gpio_port.cpp)"]
```

---

## 5. File-by-File C++ Reference

### CPU Core (`cpu/`)
| File | Brief Description |
| :--- | :--- |
| `cpu/include/isa.hpp` | Opcode enums (`OP_*`), CSR addresses (`CSR_*`), trap cause codes (`EXC_*`, `IRQ_*`), and immediate bit-slicers. |
| `cpu/include/pipeline_regs.hpp` | `ChipSpec`, `FetchUnitState`, `IF_ID_Reg`, `ID_EX_Reg`, `EX_MEM_Reg`, `MEM_WB_Reg`, `CSRState`, and `CPUState`. |
| `cpu/include/bus_if.hpp` | Pure virtual `BusIF` interface decoupling the CPU from simulated RAM/MMIO/peripherals. |
| `cpu/include/ex_unit.hpp` | `ExInput`/`ExOutput` structs and function declarations for modular `EX` sub-units. |
| `cpu/include/hazard_unit.hpp` | `FwdSrc`, `StageFeedback`, `HazardControl`, and forwarding/hazard entry points. |
| `cpu/include/cpu.hpp` | Pipeline stage declarations and the top-level `RiscvCPU` class. |
| `cpu/src/cpu.cpp` | `load_chip_spec()` parser, `RiscvCPU::reset()`, and `RiscvCPU::step_cycle()` orchestrator + flip-flop commit. |
| `cpu/src/stage_if.cpp` | Instruction Fetch stage with configurable burst prefetch FIFO and branch/trap flush handling. |
| `cpu/src/stage_id.cpp` | Instruction Decode stage, `id_peek_sources()` for load-use detection, register read, and illegal-opcode check. |
| `cpu/src/stage_ex.cpp` | Execute stage with forwarding muxes, operand latching, branch evaluation, multi-cycle wait, and sub-unit dispatch. |
| `cpu/src/stage_mem.cpp` | Memory stage handling alignment traps, `BusIF` read/write wait states, and load byte/halfword sign/zero extension. |
| `cpu/src/stage_wb.cpp` | Writeback stage committing `regs[]`/`CSRState`, `MRET`/`WFI`, exceptions, and prioritized vectored IRQs. |
| `cpu/src/hazard_unit.cpp` | Computes `EX_MEM`/`MEM_WB -> EX` forwarding and priority-ordered pipeline freeze/flush signals. |
| `cpu/src/ex/ex_alu.cpp` | Base `RV32I` integer ALU (`ADD`, `SUB`, `SLL`, `SLT`, `SLTU`, `XOR`, `SRL`, `SRA`, `OR`, `AND`, `PASS_B`). |
| `cpu/src/ex/ex_muldiv.cpp` | `RV32M` multiply/divide unit (`MUL`, `MULH`, `MULHSU`, `MULHU`, `DIV`, `DIVU`, `REM`, `REMU`). |
| `cpu/src/ex/ex_csr.cpp` | `Zicsr` CSR read/modify-write evaluation and invalid-CSR trap generation. |
| `cpu/src/ex/ex_accel_dsp.cpp` | Toggleable `custom-0` (`0x0B`) Execute-stage DSP accelerator (`Q15_MUL`, `Q15_SIMD2`, `SAT_S16`). |

### Emulated Hardware & Testbench (`hw_sim/`) and Config (`spec/`)
| File | Brief Description |
| :--- | :--- |
| `spec/chip_spec.txt` | Runtime key-value cycle configuration for `IMEM` burst/latency, `DMEM`/`MMIO` wait states, `EX` latencies, and `custom-0` enables. |
| `hw_sim/include/bus_system.hpp` | Declarations for `MemRamRom`, `GpioPort`, and `BusSystem` (implements `esc::BusIF`). |
| `hw_sim/src/mem_ram_rom.cpp` | 64 KB `IMEM` + 64 KB `DMEM` byte-addressable storage and `.bin` / word-vector loaders. |
| `hw_sim/src/gpio_port.cpp` | 16-pin `GPIO` (`DIR`/`OUT`/`IN`), `UART_TX_DATA` debug log, and W1C external IRQ line register. |
| `hw_sim/src/bus_system.cpp` | Routes `IMEM`, `DMEM`, `SYS_TIMER` (`MTIME`/`MTIMECMP` at `0x4000_0000`), and `PORTS_IO` (`0x4000_4000`). |
| `hw_sim/src/main.cpp` | Self-verifying test suite: forwarding/load-use/`RV32IM`, `IMEM` prefetch buffer speedup, vectored `IRQ_ADC_EOC` + `MRET`, and `custom-0` DSP ops. |
| `build.bat` | Builds `emulator.exe` using `g++ -std=c++14 -O2 -Wall -Wextra`. |

---

## 6. Build & Run

```bat
build.bat
emulator.exe
```

Expected verification output:
* **Test 1:** Forwarding (`EX_MEM` / `MEM_WB` $\rightarrow$ `EX`), 1-cycle load-use stall, `RV32IM` (`MUL`/`DIV`), and sign-extended `LB`
* **Test 2:** `IMEM` Prefetch Buffer speedup on 4-cycle memory (`no-buf = 154 cycles` vs `burst-4 = 85 cycles`)
* **Test 3:** Vectored `IRQ_ADC_EOC` (`mcause` 17) $\rightarrow$ `GPIO` MMIO write/ack $\rightarrow$ `MRET`
* **Test 4:** `custom-0` Execute-stage DSP accelerator (`Q15_MUL` + `SAT_S16`)

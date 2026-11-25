#include "../include/cpu.hpp"
#include <fstream>
#include <sstream>

namespace esc {

static std::string trim_str(const std::string& s) {
    size_t a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return "";
    size_t b = s.find_last_not_of(" \t\r\n");
    return s.substr(a, b - a + 1);
}

bool load_chip_spec(const std::string& path, ChipSpec& spec) {
    std::ifstream ifs(path.c_str());
    if (!ifs.is_open()) return false;

    std::string line;
    while (std::getline(ifs, line)) {
        size_t hash = line.find('#');
        if (hash != std::string::npos) line = line.substr(0, hash);
        size_t eq = line.find('=');
        if (eq == std::string::npos) continue;

        std::string key = trim_str(line.substr(0, eq));
        std::string val = trim_str(line.substr(eq + 1));
        if (key.empty() || val.empty()) continue;

        int v = std::stoi(val);
        if      (key == "imem_latency_cycles") spec.imem_latency_cycles = v;
        else if (key == "imem_burst_words")    spec.imem_burst_words    = v;
        else if (key == "fetch_buffer_depth")  spec.fetch_buffer_depth  = v;
        else if (key == "dmem_read_cycles")    spec.dmem_read_cycles    = v;
        else if (key == "dmem_write_cycles")   spec.dmem_write_cycles   = v;
        else if (key == "mmio_read_cycles")    spec.mmio_read_cycles    = v;
        else if (key == "mmio_write_cycles")   spec.mmio_write_cycles   = v;
        else if (key == "ex_alu_cycles")       spec.ex_alu_cycles       = v;
        else if (key == "ex_mul_cycles")       spec.ex_mul_cycles       = v;
        else if (key == "ex_div_cycles")       spec.ex_div_cycles       = v;
        else if (key == "ex_csr_cycles")       spec.ex_csr_cycles       = v;
        else if (key == "accel_dsp_enabled")   spec.accel_dsp_enabled   = v;
        else if (key == "accel_dsp_cycles")    spec.accel_dsp_cycles    = v;
        else if (key == "accel_dsp_lanes")     spec.accel_dsp_lanes     = v;
    }
    return true;
}

RiscvCPU::RiscvCPU(BusIF& bus, const ChipSpec& spec)
    : bus_(bus), spec_(spec) {
    reset(0x00000000u);
}

void RiscvCPU::reset(uint32_t boot_pc) {
    state_ = CPUState{};
    state_.fetch_q.fetch_pc = boot_pc;
}

void RiscvCPU::step_cycle() {
    if (state_.halted) {
        return;
    }

    state_.csr.mcycle++;

    StageFeedback fb;
    HazardControl hz;

    // 1. WB commits mem_wb (updates RegFile & CSRs) and checks Traps/IRQs
    stage_wb(state_, bus_, fb);
    if (state_.halted) {
        return;
    }

    // 2. MEM executes ex_mem load/store (suppressed if WB redirected)
    stage_mem(state_, bus_, fb);

    // 3. Peek ID sources & compute forwarding for EX
    id_peek_sources(state_, fb);
    compute_forwarding(state_, hz);

    // 4. EX executes id_ex (using forwarded operands)
    stage_ex(state_, spec_, hz, fb);

    // 5. Compute full pipeline stalls & flushes
    compute_hazards(state_, fb, hz);

    // 6. ID decodes if_id (unless frozen or flushed)
    if (!hz.freeze_id_ex && !hz.flush_id_ex) {
        stage_id(state_, spec_);
    }

    // 7. IF manages Fetch Buffer & populates if_id_next
    stage_if(state_, bus_, spec_, hz);

    // 8. Clock-edge flip-flop commit
    if (hz.flush_mem_wb) {
        state_.mem_wb = MEM_WB_Reg{};
    } else {
        state_.mem_wb = state_.mem_wb_next;
    }

    if (hz.flush_ex_mem) {
        state_.ex_mem = EX_MEM_Reg{};
    } else if (!hz.freeze_ex_mem) {
        state_.ex_mem = state_.ex_mem_next;
    }

    if (hz.flush_id_ex) {
        state_.id_ex = ID_EX_Reg{};
    } else if (!hz.freeze_id_ex) {
        state_.id_ex = state_.id_ex_next;
    }

    if (hz.flush_if_id) {
        state_.if_id = IF_ID_Reg{};
    } else if (!hz.freeze_if_id) {
        state_.if_id = state_.if_id_next;
    }

    if (hz.flush_fetch_q) {
        state_.ex_active      = false;
        state_.ex_cycles_left = 0;
        state_.stat_flushes++;
    } else if (hz.freeze_if_id || hz.freeze_id_ex || hz.freeze_ex_mem) {
        state_.stat_stalls++;
    }

    state_.regs[0] = 0; // x0 hardwired to zero
}

} // namespace esc

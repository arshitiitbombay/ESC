#include "../include/cpu.hpp"
#include <algorithm>

namespace esc {

void stage_if(CPUState& cpu, BusIF& bus, const ChipSpec& spec, const HazardControl& hz) {
    FetchUnitState& fq = cpu.fetch_q;

    // Default: bubble unless we pop a valid instruction
    cpu.if_id_next = IF_ID_Reg{}; 

    if (hz.flush_fetch_q) {  //// Checking if the fetch queue is to be flushed
        fq.fifo.clear();
        fq.pending_burst.clear();
        fq.burst_pending  = false;
        fq.imem_wait_left = 0;
        fq.fetch_pc       = hz.redirect_pc;
        return; // Redirected PC starts fetching on next clock cycle (2-cycle branch penalty)
    }

    if (cpu.wfi_sleeping) {  //// NOP, wait for interrupt
        return;
    }

    // 1. Advance active IMEM burst latency countdown
    if (fq.burst_pending) {
        if (fq.imem_wait_left > 0) {  //// If fetching time is not complete wait 
            fq.imem_wait_left--;
        }
        if (fq.imem_wait_left == 0) { ////  If fetching time is complete then push the burst into the queue
            for (size_t i = 0; i < fq.pending_burst.size(); ++i) {
                fq.fifo.push_back(fq.pending_burst[i]);
            }
            fq.pending_burst.clear();
            fq.burst_pending = false;
        }
    }

    // 2. Start a new prefetch burst if buffer has space and no burst is active
    int depth       = std::max(1, spec.fetch_buffer_depth);
    int burst_words = std::max(1, spec.imem_burst_words);
    int free_slots  = depth - static_cast<int>(fq.fifo.size()); 

    if (!fq.burst_pending && free_slots > 0 && 
        (fq.fifo.empty() || free_slots >= burst_words)) { //// If not bursts pending, free slots avaliable and more than burst_words then call the next PCs
        int req_count = std::min(burst_words, free_slots);
        std::vector<uint32_t> words(static_cast<size_t>(req_count), 0u);
        int bus_lat = spec.imem_latency_cycles;

        bool ok = bus.read_imem_burst(fq.fetch_pc, words.data(), req_count, bus_lat); ////  Calling the burst
        int effective_lat = std::max(1, std::max(spec.imem_latency_cycles, bus_lat)); 

        fq.pending_burst.clear();  //// burst pending = 0 so clearing is just a precaution  
        for (int i = 0; i < req_count; ++i) {
            FetchEntry e;
            e.pc        = fq.fetch_pc + static_cast<uint32_t>(i * 4);
            e.insn      = ok ? words[static_cast<size_t>(i)] : 0u;
            e.exc_valid = !ok || ((e.pc & 0x3u) != 0);
            e.exc_code  = EXC_INSN_MISALIGN;
            fq.pending_burst.push_back(e);
        }
        fq.fetch_pc += static_cast<uint32_t>(req_count * 4); //// Incrementing pc to pc + n*4 where n is the number of fillable pcs. 
        //// Note remember to see that Fetch queue becomes empty only when PC change is seen otherwise a hazard

        if (effective_lat <= 1) { 
            for (size_t i = 0; i < fq.pending_burst.size(); ++i) {
                fq.fifo.push_back(fq.pending_burst[i]);
            }
            fq.pending_burst.clear();
            fq.burst_pending = false;
        } else {
            fq.burst_pending  = true;
            fq.imem_wait_left = effective_lat - 1;
        }
    }

    // 3. Issue head of Fetch Buffer into IF_ID_next unless stalled/flushed
    if (!hz.freeze_fetch_pop && !hz.freeze_if_id && !hz.flush_if_id && !fq.fifo.empty()) {  
        const FetchEntry& head = fq.fifo.front();
        cpu.if_id_next.valid     = true;
        cpu.if_id_next.pc        = head.pc;
        cpu.if_id_next.pc_plus4  = head.pc + 4u;
        cpu.if_id_next.insn      = head.insn;
        cpu.if_id_next.exc_valid = head.exc_valid;
        cpu.if_id_next.exc_code  = head.exc_code;
        fq.fifo.erase(fq.fifo.begin());
    }
}

} // namespace esc

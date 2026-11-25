#ifndef ESC_HW_SIM_VALIDATION_SUITE_HPP
#define ESC_HW_SIM_VALIDATION_SUITE_HPP

#include "../../cpu/include/pipeline_regs.hpp"

namespace hw {

// 1. Cycle-by-Cycle Pipeline Trace Analyzer & Theoretical Cycle Formula Audit
void run_trace_analyzer_audit();

// 2. Exhaustive All-57-Instruction Corner-Case Suite (Lockstep vs GoldenISS)
void run_all_57_instructions_suite();

// 3. 10,000+ Instruction Random Hazard & Multi-Cycle Latency Lockstep Fuzzer
void run_lockstep_random_fuzzer();

// 4. End-to-End Fixed-Point Q15 FOC Inner-Loop Benchmark (Baseline RV32IM vs Custom-0 Accel)
void run_foc_q15_benchmark_validation();

} // namespace hw

#endif // ESC_HW_SIM_VALIDATION_SUITE_HPP

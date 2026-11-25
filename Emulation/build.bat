@echo off
setlocal
g++ -std=c++14 -O2 -Wall -Wextra ^
    -Icpu/include -Ihw_sim/include ^
    cpu/src/cpu.cpp ^
    cpu/src/stage_if.cpp ^
    cpu/src/stage_id.cpp ^
    cpu/src/stage_ex.cpp ^
    cpu/src/stage_mem.cpp ^
    cpu/src/stage_wb.cpp ^
    cpu/src/hazard_unit.cpp ^
    cpu/src/trace_analyzer.cpp ^
    cpu/src/ex/ex_alu.cpp ^
    cpu/src/ex/ex_muldiv.cpp ^
    cpu/src/ex/ex_csr.cpp ^
    cpu/src/ex/ex_accel_dsp.cpp ^
    hw_sim/src/hw_spec.cpp ^
    hw_sim/src/mem_ram_rom.cpp ^
    hw_sim/src/gpio_port.cpp ^
    hw_sim/src/periph_pwm.cpp ^
    hw_sim/src/periph_adc.cpp ^
    hw_sim/src/periph_comm_tmr.cpp ^
    hw_sim/src/motor_plant.cpp ^
    hw_sim/src/bus_system.cpp ^
    hw_sim/src/golden_iss.cpp ^
    hw_sim/src/validation_suite.cpp ^
    hw_sim/src/main.cpp ^
    -o emulator.exe

if errorlevel 1 (
    echo Build FAILED.
    exit /b 1
)
echo Build OK: emulator.exe

# ESC
1. Emulation of the microprocessor on board a ESC
   - Look for index.html in explanation for a detailed overview

## Progress :

Date : 24-11-2026
- Emulator in python/C which is cycle-efficient ------------------------------------------ Partial
    - Went ahead with Cpp
- Naive RISC-V implementation. One acceleration at a time. ------------------------------- Partial
    - On Naive Implimentation for now 
- 50,000 RPM , PMSM + BLDC --------------------------------------------------------------- 26-11-2026
    - Made tunable parameters for the values of current , voltage will be decide by equations
- Memory? Not restricted by memory. Single Hierarchy ------------------------------------- NaN
    - Implimented a Fetch Queue for faster fetching and hiding fetch latency
- Behavioural Module for PWM Generator --------------------------------------------------- 26-11-2026
    - Made , not verified ( Manual Partial )
- Behavioural model for ADC( Gaussian Noise) -> LPF -------------------------------------- 26-11-2026
    - ADC made , not verified ( Manual Partial )
- Verification --------------------------------------------------------------------------- 28-11-2026
    - cpu verification done ( Read code Manually + Fuzzer test with golden suite )
- Single algorithm -> Check -------------------------------------------------------------- 26-11-2026

Date : 27-11-2026
- Online tests for RISC V ---------------------------------------------------------------- 
- ADC clock is much slower ---------------------------------------------------------------
- Adc is off the shelf model ( see online models ) ---------------------------------------
- Write C tests to RISC Assembly to see if proper algo works -----------------------------
- Verification ( RISC V ) ----------------------------------------------------------------
- Verification ( Algorithm ) -------------------------------------------------------------
- Running all 4 on the same --------------------------------------------------------------
- Tang Nano 9k ---------------------------------------------------------------------------

/* SKR MINI E3 V3 - STM32G0B1RE: the hot paths of the motion run from RAM (firmware feature
 * `motion-in-ram`, off by default). The firmware build script links it after memory.x.
 *
 * Why: the Cortex-M0+ (64 MHz, no FPU) reads the flash with two wait states. The flash prefetch
 * hides part of them, but it stays off when the code reaches the second flash bank (errata ES0548
 * 2.2.10, see src/board_stm32g0/mod.rs), and then every fetch stalls the core. The RAM has no wait
 * states. Every float operation of the motion is a call to a soft-float routine: these routines
 * and the motion code that calls them run from RAM, as fast with the prefetch off as on. The code
 * left in the flash is shorter, further from the second bank.
 *
 * How: an output section in RAM, loaded from the flash right after `.data`. cortex-m-rt copies it
 * to RAM at start-up together with `.data` (its `__edata` follows the sections inserted after
 * `.data`). Calls between the flash and the RAM go through veneers that the linker adds. The input
 * sections of printhor are selected by the names of their functions: Rust's v0 symbol mangling
 * keeps every module of the path as `<length><name>` (`8printhor6motion` is `printhor::motion`),
 * also in the generic functions instantiated for it. The CI checks that these routines end up in RAM
 * (`.github/workflows/rust.yml`, SKR Mini E3 V3 flash layout).
 */
SECTIONS
{
    .ram_code : ALIGN(4)
    {
        /* compiler-builtins, whole (what is linked of it): soft-float (operations, comparisons,
         * conversions), `f32::min`/`max`, integer division and 64-bit arithmetic (the M0+ has no
         * divide instruction), memcpy and memset. By archive: some of its sections are named
         * after the function (`.text.__clzsi2`), others after its mangled path */
        *libcompiler_builtins-*.rlib:*(.text .text.*)
        /* Qfplib-M0, whole (its routines fall through into each other), the float routines of the
         * firmware feature `float-point-f32-qfplib-impl` in place of compiler-builtins' */
        *(.text.qfplib)
        /* printhor: the motion kernels (chaining, motion profiles, sampling, interpolation, pressure
         * advance, input shaping), the ring buffer accessors of the chaining and the step windows */
        *(.text.*8printhor6motion*)
        *(.text.*14motion_control18motion_ring_buffer*)
        *(.text.*14motion_control16motion_step_plan*)
        /* printhor-hwa-common: Real and TVector, and the float functions of num-traits they call */
        *(.text.*19printhor_hwa_common4math*)
        *(.text.*10num_traits5float9FloatCore*)
        /* The step ticker: the borrow of its state, the step and direction pins and the end-stops
         * (the board and embassy-stm32) */
        *(.text.*7RefCell*10borrow_mut*)
        *(.text.*13board_stm32g06device*12StepActuator*)
        *(.text.*13embassy_stm324gpio*)
        /* The step streams (`step-engine-dma`): their engine (the DDA of each motor, the rings, the
         * outputs at their time) and the board's timers, run by its interrupt writing the steps
         * ahead; Z's stream (its compare interrupt) */
        *(.text.*14motion_control19motion_step_streams*)
        *(.text.*13board_stm32g011step_engine*)
        /* What runs in the critical sections of embassy-time, which hold the step ticker off (up
         * to ~850 cycles in flash, Phase 0 of isr_plan.md): its alarm interrupt and the scheduling
         * of a timer (the timer queue, the time driver), and the wake of the tasks they and the
         * step ticker do (the waker registration, the executor's waker, its pender) */
        *(.text.TIM3_TIM4)
        *(.text._embassy_time_schedule_wake)
        *(.text.*24embassy_time_queue_utils*)
        *(.text.*13embassy_stm3211time_driver*)
        *(.text.*12embassy_sync9waitqueue18waker_registration*)
        *(.text.*16embassy_executor3raw5waker*)
        *(.text.__pender)
        . = ALIGN(4);
    } > RAM AT>FLASH
} INSERT AFTER .data;

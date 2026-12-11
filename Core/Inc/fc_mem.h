/**
 * @file fc_mem.h
 * @brief Place big navigation buffers outside the 512 KB AXI RAM.
 *
 * The planner and SLAM need ~636 KB of static memory, more than AXI RAM.
 * On the board some buffers go to D2 SRAM (288 KB) or DTCM (128 KB); the
 * linker script reserves the sections, main() enables the D2 SRAM clocks.
 * NOLOAD: not zeroed at start-up, so each buffer must be cleared before use.
 * On the PC (unit tests, Gazebo SIL) the macros are empty.
 */
#ifndef FC_MEM_H
#define FC_MEM_H

#if defined(__arm__)
#define FC_RAM_D2   __attribute__((section(".ram_d2"), aligned(4)))
#define FC_RAM_DTCM __attribute__((section(".dtcm_bss"), aligned(4)))
#else
#define FC_RAM_D2
#define FC_RAM_DTCM
#endif

#endif /* FC_MEM_H */

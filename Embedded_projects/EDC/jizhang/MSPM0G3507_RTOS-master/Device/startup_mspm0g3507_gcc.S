/*
 * GNU startup file for MSPM0G3507
 */

.syntax unified
.cpu cortex-m0plus
.thumb

/* Linker script symbols. */
.extern _estack

.extern _sidata
.extern _sdata
.extern _edata

.extern _siramfunc
.extern _sramfunc
.extern _eramfunc

.extern _sbss
.extern _ebss

/* C runtime entry points. */
.extern __libc_init_array
.extern main

/* Exported symbols. */
.global g_pfnVectors
.global __Vectors
.global __Vectors_End
.global __Vectors_Size
.global Reset_Handler
.global Default_Handler
.global _init
.global _fini

/* ==========================================================================
 * Interrupt vector table
 * ========================================================================== */

.section .isr_vector, "a", %progbits
.align 3
.type g_pfnVectors, %object

g_pfnVectors:
__Vectors:
    /* Cortex-M0+ core exceptions. */
    .word _estack
    .word Reset_Handler
    .word NMI_Handler
    .word HardFault_Handler
    .word 0
    .word 0
    .word 0
    .word 0
    .word 0
    .word 0
    .word 0
    .word SVC_Handler
    .word 0
    .word 0
    .word PendSV_Handler
    .word SysTick_Handler

    /* MSPM0G3507 external interrupts. */
    .word GROUP0_IRQHandler
    .word GROUP1_IRQHandler
    .word TIMG8_IRQHandler
    .word UART3_IRQHandler
    .word ADC0_IRQHandler
    .word ADC1_IRQHandler
    .word CANFD0_IRQHandler
    .word DAC0_IRQHandler
    .word 0
    .word SPI0_IRQHandler
    .word SPI1_IRQHandler
    .word 0
    .word 0
    .word UART1_IRQHandler
    .word UART2_IRQHandler
    .word UART0_IRQHandler
    .word TIMG0_IRQHandler
    .word TIMG6_IRQHandler
    .word TIMA0_IRQHandler
    .word TIMA1_IRQHandler
    .word TIMG7_IRQHandler
    .word TIMG12_IRQHandler
    .word 0
    .word 0
    .word I2C0_IRQHandler
    .word I2C1_IRQHandler
    .word 0
    .word 0
    .word AES_IRQHandler
    .word 0
    .word RTC_IRQHandler
    .word DMA_IRQHandler

__Vectors_End:

.equ __Vectors_Size, __Vectors_End - __Vectors
.size g_pfnVectors, . - g_pfnVectors

/* ==========================================================================
 * Reset handler
 * ========================================================================== */

.section .text.Reset_Handler, "ax", %progbits
.align 2
.type Reset_Handler, %function
.thumb_func

Reset_Handler:
    /*
     * Copy initialized .data variables from their Flash load address
     * to their SRAM execution address.
     */
    ldr r0, =_sidata
    ldr r1, =_sdata
    ldr r2, =_edata

.L_copy_data:
    cmp r1, r2
    bcs .L_copy_ramfunc

    ldr r3, [r0]
    str r3, [r1]

    adds r0, r0, #4
    adds r1, r1, #4
    b .L_copy_data

    /*
     * Copy functions marked .ramfunc from Flash into SRAM.
     */
.L_copy_ramfunc:
    ldr r0, =_siramfunc
    ldr r1, =_sramfunc
    ldr r2, =_eramfunc

.L_ramfunc_loop:
    cmp r1, r2
    bcs .L_clear_bss

    ldr r3, [r0]
    str r3, [r1]

    adds r0, r0, #4
    adds r1, r1, #4
    b .L_ramfunc_loop

    /*
     * Clear the .bss section.
     */
.L_clear_bss:
    ldr r0, =_sbss
    ldr r1, =_ebss
    movs r2, #0

.L_bss_loop:
    cmp r0, r1
    bcs .L_runtime_init

    str r2, [r0]
    adds r0, r0, #4
    b .L_bss_loop

    /*
     * Initialize the C runtime.
     *
     * This invokes functions from .preinit_array and .init_array.
     * It also keeps the startup compatible with C++ global constructors.
     */
.L_runtime_init:
    bl __libc_init_array

    /*
     * The original MSPM0 startup does not call SystemInit().
     * The SeekFree clock_init() function in main performs the required
     * clock and SysConfig initialization.
     */
    bl main

    /*
     * main() should never return. If it does, remain here.
     */
.L_main_returned:
    b .L_main_returned

.size Reset_Handler, . - Reset_Handler

/* ==========================================================================
 * Default interrupt handler
 * ========================================================================== */

.section .text.Default_Handler, "ax", %progbits
.align 2
.type Default_Handler, %function
.thumb_func

Default_Handler:
.L_default_loop:
    b .L_default_loop

.size Default_Handler, . - Default_Handler

/* ==========================================================================
 * Newlib initialization hooks
 *
 * -nostartfiles removes the default crti.o implementation, while
 * __libc_init_array still references _init.
 * ========================================================================== */

.section .text._init, "ax", %progbits
.align 2
.type _init, %function
.thumb_func
_init:
    bx lr
.size _init, . - _init

.section .text._fini, "ax", %progbits
.align 2
.type _fini, %function
.thumb_func
_fini:
    bx lr
.size _fini, . - _fini

/* ==========================================================================
 * Weak interrupt aliases
 *
 * User handlers in isr.c override these weak definitions automatically.
 * ========================================================================== */

.macro WEAK_DEFAULT handler
    .weak \handler
    .thumb_set \handler, Default_Handler
.endm

/* Cortex-M0+ exceptions. */
WEAK_DEFAULT NMI_Handler
WEAK_DEFAULT HardFault_Handler
WEAK_DEFAULT SVC_Handler
WEAK_DEFAULT PendSV_Handler
WEAK_DEFAULT SysTick_Handler

/* MSPM0G3507 external interrupts. */
WEAK_DEFAULT GROUP0_IRQHandler
WEAK_DEFAULT GROUP1_IRQHandler
WEAK_DEFAULT TIMG8_IRQHandler
WEAK_DEFAULT UART3_IRQHandler
WEAK_DEFAULT ADC0_IRQHandler
WEAK_DEFAULT ADC1_IRQHandler
WEAK_DEFAULT CANFD0_IRQHandler
WEAK_DEFAULT DAC0_IRQHandler
WEAK_DEFAULT SPI0_IRQHandler
WEAK_DEFAULT SPI1_IRQHandler
WEAK_DEFAULT UART1_IRQHandler
WEAK_DEFAULT UART2_IRQHandler
WEAK_DEFAULT UART0_IRQHandler
WEAK_DEFAULT TIMG0_IRQHandler
WEAK_DEFAULT TIMG6_IRQHandler
WEAK_DEFAULT TIMA0_IRQHandler
WEAK_DEFAULT TIMA1_IRQHandler
WEAK_DEFAULT TIMG7_IRQHandler
WEAK_DEFAULT TIMG12_IRQHandler
WEAK_DEFAULT I2C0_IRQHandler
WEAK_DEFAULT I2C1_IRQHandler
WEAK_DEFAULT AES_IRQHandler
WEAK_DEFAULT RTC_IRQHandler
WEAK_DEFAULT DMA_IRQHandler

/* Mark the stack as non-executable. */
.section .note.GNU-stack, "", %progbits

/*
 * GNU linker script for MSPM0G3507
 *
 * Main Flash : 128 KB, starts at 0x00000000
 * SRAM       :  32 KB, starts at 0x20200000
 * BCR config : 128 B,  starts at 0x41C00000
 * BSL config : 128 B,  starts at 0x41C00100
 */

ENTRY(Reset_Handler)

/* --------------------------------------------------------------------------
 * Memory map
 * -------------------------------------------------------------------------- */

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x00000000, LENGTH = 128K
    SRAM  (rwx) : ORIGIN = 0x20200000, LENGTH = 32K

    BCR   (r)   : ORIGIN = 0x41C00000, LENGTH = 128
    BSL   (r)   : ORIGIN = 0x41C00100, LENGTH = 128
}

/* Stack is placed at the top of SRAM. */
__StackTop   = ORIGIN(SRAM) + LENGTH(SRAM);
_estack      = __StackTop;
__initial_sp = __StackTop;

/* Reserve 4 KB for the stack. */
__StackLimit = __StackTop - 0x1000;

SECTIONS
{
    /* ----------------------------------------------------------------------
     * Interrupt vector table
     *
     * This must be the first section in Flash.
     * ---------------------------------------------------------------------- */

    .isr_vector :
    {
        . = ALIGN(8);

        __vector_table = .;

        KEEP(*(.isr_vector))
        KEEP(*(.vectors))
        KEEP(*(RESET))

        . = ALIGN(8);
        __vector_table_end = .;
    } > FLASH

    /* ----------------------------------------------------------------------
     * Executable code and read-only constants
     * ---------------------------------------------------------------------- */

    .text :
    {
        . = ALIGN(4);

        *(.text)
        *(.text.*)

        *(.rodata)
        *(.rodata.*)

        *(.glue_7)
        *(.glue_7t)

        KEEP(*(.init))
        KEEP(*(.fini))

        . = ALIGN(4);
    } > FLASH

    /* ARM exception unwinding information. */

    .ARM.extab :
    {
        . = ALIGN(4);
        *(.ARM.extab*)
        *(.gnu.linkonce.armextab.*)
        . = ALIGN(4);
    } > FLASH

    .ARM.exidx :
    {
        . = ALIGN(4);
        __exidx_start = .;

        *(.ARM.exidx*)
        *(.gnu.linkonce.armexidx.*)

        __exidx_end = .;
        . = ALIGN(4);
    } > FLASH

    /* C/C++ initialization arrays. */

    .preinit_array :
    {
        . = ALIGN(4);

        PROVIDE_HIDDEN(__preinit_array_start = .);
        KEEP(*(.preinit_array))
        PROVIDE_HIDDEN(__preinit_array_end = .);

        . = ALIGN(4);
    } > FLASH

    .init_array :
    {
        . = ALIGN(4);

        PROVIDE_HIDDEN(__init_array_start = .);
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array))
        PROVIDE_HIDDEN(__init_array_end = .);

        . = ALIGN(4);
    } > FLASH

    .fini_array :
    {
        . = ALIGN(4);

        PROVIDE_HIDDEN(__fini_array_start = .);
        KEEP(*(SORT(.fini_array.*)))
        KEEP(*(.fini_array))
        PROVIDE_HIDDEN(__fini_array_end = .);

        . = ALIGN(4);
    } > FLASH

    /*
     * End of ordinary Flash-resident content.
     * The load image for .data follows this position automatically.
     */
    _etext = .;

    /* ----------------------------------------------------------------------
     * Initialized SRAM data
     *
     * Stored in Flash, copied to SRAM by Reset_Handler.
     * ---------------------------------------------------------------------- */

    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        __data_start__ = .;

        *(.data)
        *(.data.*)

        . = ALIGN(4);
        _edata = .;
        __data_end__ = .;
    } > SRAM AT > FLASH

    _sidata = LOADADDR(.data);

    /* ----------------------------------------------------------------------
     * Functions that must execute from SRAM
     *
     * TI FlashCTL uses the .ramfunc section with GNU GCC.
     * ---------------------------------------------------------------------- */

    .ramfunc :
    {
        . = ALIGN(4);
        _sramfunc = .;
        __ramfunc_start__ = .;

        *(.ramfunc)
        *(.ramfunc.*)
        *(.TI.ramfunc)
        *(.TI.ramfunc.*)

        . = ALIGN(4);
        _eramfunc = .;
        __ramfunc_end__ = .;
    } > SRAM AT > FLASH

    _siramfunc = LOADADDR(.ramfunc);

    /* ----------------------------------------------------------------------
     * Optional SRAM interrupt vector table
     *
     * TI DriverLib requires 256-byte alignment.
     * ---------------------------------------------------------------------- */

    .vtable (NOLOAD) :
    {
        . = ALIGN(256);
        __vtable_start__ = .;

        KEEP(*(.vtable))
        KEEP(*(VTABLE))

        . = ALIGN(256);
        __vtable_end__ = .;
    } > SRAM

    /* TI factory trim data copied into SRAM when required. */

    .TrimTable (NOLOAD) :
    {
        . = ALIGN(4);
        __trim_table_start__ = .;

        *(.TrimTable)
        *(.TrimTable.*)

        . = ALIGN(4);
        __trim_table_end__ = .;
    } > SRAM

    /* ----------------------------------------------------------------------
     * Zero-initialized SRAM data
     *
     * Cleared by Reset_Handler.
     * ---------------------------------------------------------------------- */

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        __bss_start__ = .;

        *(.bss)
        *(.bss.*)
        *(COMMON)

        . = ALIGN(4);
        _ebss = .;
        __bss_end__ = .;
    } > SRAM

    /* Variables that must survive reset initialization. */

    .noinit (NOLOAD) :
    {
        . = ALIGN(4);
        __noinit_start__ = .;

        *(.noinit)
        *(.noinit.*)

        . = ALIGN(4);
        __noinit_end__ = .;
    } > SRAM

    _end = .;
    end  = .;

    /* ----------------------------------------------------------------------
     * Heap
     *
     * Matches the original MDK startup file: 0x400 bytes.
     * ---------------------------------------------------------------------- */

    .heap (NOLOAD) :
    {
        . = ALIGN(8);

        __HeapBase = .;
        __heap_start__ = .;

        . += 0x400;

        __HeapLimit = .;
        __heap_end__ = .;

        . = ALIGN(8);
    } > SRAM

    /* ----------------------------------------------------------------------
     * MSPM0 non-main-memory configuration regions
     * ---------------------------------------------------------------------- */

    .BCRConfig :
    {
        . = ALIGN(4);
        KEEP(*(.BCRConfig))
        KEEP(*(.BCRConfig.*))
        . = ALIGN(4);
    } > BCR

    .BSLConfig :
    {
        . = ALIGN(4);
        KEEP(*(.BSLConfig))
        KEEP(*(.BSLConfig.*))
        . = ALIGN(4);
    } > BSL

    /* Sections that do not need to be placed into the firmware image. */

    /DISCARD/ :
    {
        *(.note.GNU-stack)
    }
}

/* --------------------------------------------------------------------------
 * Link-time safety checks
 * -------------------------------------------------------------------------- */

ASSERT(ORIGIN(FLASH) == 0x00000000,
       "MSPM0G3507 Flash origin is incorrect")

ASSERT(__HeapLimit <= __StackLimit,
       "MSPM0G3507 SRAM overflow: heap/data collide with stack")

ASSERT(SIZEOF(.BCRConfig) <= LENGTH(BCR),
       "MSPM0G3507 BCR configuration is too large")

ASSERT(SIZEOF(.BSLConfig) <= LENGTH(BSL),
       "MSPM0G3507 BSL configuration is too large")
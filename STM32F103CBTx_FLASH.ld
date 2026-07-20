/* ==============================================================================
 * Linker script for STM32F103CBT6
 * Cortex-M3, 128 KB Flash, 20 KB SRAM
 * ============================================================================== */

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 128K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 20K
}

/* Entry Point */
ENTRY(Reset_Handler)

/* Stack and heap sizes */
_Min_Heap_Size  = 0x200;   /* 512 bytes minimum heap */
_Min_Stack_Size = 0x400;   /* 1 KB minimum stack */

/* Highest address of the user mode stack */
_estack = ORIGIN(RAM) + LENGTH(RAM); /* end of RAM */

SECTIONS
{
    /* ---------------------------------------------------------------------
     * Vector table and program code in Flash
     * --------------------------------------------------------------------- */
    .isr_vector :
    {
        . = ALIGN(4);
        KEEP(*(.isr_vector))    /* Vector table */
        . = ALIGN(4);
    } > FLASH

    .text :
    {
        . = ALIGN(4);
        *(.text)                /* .text sections (code) */
        *(.text*)               /* .text* sections */
        *(.glue_7)              /* glue ARM to Thumb code */
        *(.glue_7t)             /* glue Thumb to ARM code */
        *(.eh_frame)            /* exception handling frame */

        KEEP(*(.init))
        KEEP(*(.fini))

        . = ALIGN(4);
        _etext = .;             /* global symbols at end of code */
    } > FLASH

    /* ---------------------------------------------------------------------
     * Constant data in Flash
     * --------------------------------------------------------------------- */
    .rodata :
    {
        . = ALIGN(4);
        *(.rodata)              /* .rodata sections (constants, strings) */
        *(.rodata*)             /* .rodata* sections */
        . = ALIGN(4);
    } > FLASH

    .ARM.extab :
    {
        . = ALIGN(4);
        *(.ARM.extab*)
        . = ALIGN(4);
    } > FLASH

    .ARM.exidx :
    {
        . = ALIGN(4);
        PROVIDE(__exidx_start = .);
        *(.ARM.exidx*)
        PROVIDE(__exidx_end = .);
        . = ALIGN(4);
    } > FLASH

    .preinit_array :
    {
        . = ALIGN(4);
        PROVIDE_HIDDEN(__preinit_array_start = .);
        KEEP(*(.preinit_array*))
        PROVIDE_HIDDEN(__preinit_array_end = .);
        . = ALIGN(4);
    } > FLASH

    .init_array :
    {
        . = ALIGN(4);
        PROVIDE_HIDDEN(__init_array_start = .);
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array*))
        PROVIDE_HIDDEN(__init_array_end = .);
        . = ALIGN(4);
    } > FLASH

    .fini_array :
    {
        . = ALIGN(4);
        PROVIDE_HIDDEN(__fini_array_start = .);
        KEEP(*(SORT(.fini_array.*)))
        KEEP(*(.fini_array*))
        PROVIDE_HIDDEN(__fini_array_end = .);
        . = ALIGN(4);
    } > FLASH

    /* ---------------------------------------------------------------------
     * Initialized data sections in RAM at runtime, stored in Flash initially
     * Used by the startup code to copy from Flash to RAM
     * --------------------------------------------------------------------- */
    _sidata = LOADADDR(.data);

    .data :
    {
        . = ALIGN(4);
        _sdata = .;             /* create a global symbol at data start */
        *(.data)                /* .data sections */
        *(.data*)               /* .data* sections */

        . = ALIGN(4);
        _edata = .;             /* define a global symbol at data end */
    } > RAM AT> FLASH

    /* ---------------------------------------------------------------------
     * Uninitialized data section (BSS)
     * --------------------------------------------------------------------- */
    .bss :
    {
        . = ALIGN(4);
        _sbss = .;              /* define a global symbol at bss start */
        __bss_start__ = _sbss;
        *(.bss)
        *(.bss*)
        *(COMMON)

        . = ALIGN(4);
        _ebss = .;              /* define a global symbol at bss end */
        __bss_end__ = _ebss;
    } > RAM

    /* ---------------------------------------------------------------------
     * Heap section
     * --------------------------------------------------------------------- */
    .heap :
    {
        . = ALIGN(8);
        PROVIDE(__heap_start__ = .);
        PROVIDE(_heap_start = .);
        PROVIDE(end = .);
        PROVIDE(_end = .);
        . = . + _Min_Heap_Size;
        . = ALIGN(8);
        PROVIDE(__heap_end__ = .);
        PROVIDE(_heap_end = .);
        PROVIDE(__heap_limit = .);
    } > RAM

    /* ---------------------------------------------------------------------
     * Stack section
     * --------------------------------------------------------------------- */
    .stack :
    {
        . = ALIGN(8);
        . = . + _Min_Stack_Size;
        . = ALIGN(8);
        PROVIDE(__stack_top = .);
    } > RAM

    /* ---------------------------------------------------------------------
     * Remove information from the standard libraries
     * --------------------------------------------------------------------- */
    /DISCARD/ :
    {
        libc.a(*)
        libm.a(*)
        libgcc.a(*)
    }

    /* Check that heap + stack + BSS do not exceed available RAM */
    ASSERT(
        (_Min_Heap_Size + _Min_Stack_Size + _ebss - ORIGIN(RAM)) <= LENGTH(RAM),
        "Error: Heap + Stack + BSS exceeds available RAM. Reduce heap/stack or BSS usage."
    )
}

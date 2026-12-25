/* SPDX-License-Identifier: Apache-2.0 */
/* STM32G474CET6 and STM32G474CET3, the same chip for 85 and for 125 deg C: 512 KB flash in two banks of 256 KB, 96 KB SRAM1 and SRAM2, 32 KB
   CCM SRAM. Sizes from the order code in the BOM and from stm32g474xx.h. See README.md for the map of the flash.
   The code stays in bank 1. Then writes to bank 2 (settings, events, new firmware) do not stop the processor.
   app_offset is set with --defsym on the command line: 0 without a boot loader, 0x8000 behind one. */

ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000 + app_offset, LENGTH = 256K - app_offset
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 96K
    CCM   (rwx) : ORIGIN = 0x10000000, LENGTH = 32K
}

stack_size = 8K;

SECTIONS
{
    .isr_vector :
    {
        KEEP(*(.isr_vector))
        . = ALIGN(0x200);
        KEEP(*(.fw_info))
    } > FLASH

    .text :
    {
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(8);
    } > FLASH

    .ARM.exidx : { *(.ARM.exidx*) } > FLASH

    /* The stack is the first thing in the memory. An overflow leaves the SRAM and gives a bus fault instead of damaged data. */
    .stack (NOLOAD) :
    {
        _stack_bottom = .;
        . += stack_size;
        . = ALIGN(8);
        _stack_top = .;
    } > RAM

    /* Survives a reset, not a power cut. */
    .noinit (NOLOAD) :
    {
        *(.noinit .noinit.*)
        . = ALIGN(8);
    } > RAM

    .data :
    {
        _data_start = .;
        *(.data .data.*)
        . = ALIGN(8);
        _data_end = .;
    } > RAM AT > FLASH
    _data_load = LOADADDR(.data);

    /* Code and tables that must run without wait states: RK_CCM_CODE. */
    .ccm :
    {
        _ccm_start = .;
        *(.ccm .ccm.*)
        . = ALIGN(8);
        _ccm_end = .;
    } > CCM AT > FLASH
    _ccm_load = LOADADDR(.ccm);

    .bss (NOLOAD) :
    {
        _bss_start = .;
        *(.bss .bss.* COMMON)
        . = ALIGN(8);
        _bss_end = .;
    } > RAM

    _image_size = _ccm_load + SIZEOF(.ccm) - ORIGIN(FLASH);

    ASSERT(ORIGIN(FLASH) % 0x200 == 0, "the vector table needs an address that is a multiple of 512")
    ASSERT(_image_size <= LENGTH(FLASH), "the image does not fit into bank 1")
    ASSERT(_image_size <= 224K, "the image does not fit into the download slot")

    /DISCARD/ : { *(.comment) *(.note*) *(.ARM.attributes) *(.eh_frame*) *(.init_array*) *(.fini_array*) }
}

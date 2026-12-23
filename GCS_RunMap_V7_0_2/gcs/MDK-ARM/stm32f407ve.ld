/* Keep the program strictly inside the first 128 KiB. The tower calibration
 * occupies sector 7, starting at 0x08060000. Keep the upper sectors intact. */
ENTRY(Reset_Handler)
MEMORY {
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 128K
    RAM (xrw) : ORIGIN = 0x20000000, LENGTH = 128K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
    /* The 98 vectors end at +0x188. Make the 8 alignment bytes explicit
       so native Keil HEX and the contiguous BIN cover identical addresses. */
    .vector_pad : { LONG(0) LONG(0) } > FLASH
    .text : {
        *(.text .text.* .gnu.linkonce.t.*)
        *(.glue_7 .glue_7t)
        KEEP(*(.init))
        KEEP(*(.fini))
        *(.rodata .rodata.* .gnu.linkonce.r.*)
        . = ALIGN(4);
    } > FLASH
    .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH
    .ARM.exidx : {
        __exidx_start = .;
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
        __exidx_end = .;
    } > FLASH
    .preinit_array : {
        __preinit_array_start = .; KEEP(*(.preinit_array*)) __preinit_array_end = .;
    } > FLASH
    .init_array : {
        __init_array_start = .; KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array)) __init_array_end = .;
    } > FLASH
    .fini_array : {
        __fini_array_start = .; KEEP(*(SORT(.fini_array.*))) KEEP(*(.fini_array)) __fini_array_end = .;
    } > FLASH
    .data : {
        . = ALIGN(4);
        _sdata = .;
        *(.data .data.* .RamFunc .RamFunc.*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT> FLASH
    _sidata = LOADADDR(.data);
    .bss (NOLOAD) : {
        . = ALIGN(4);
        _sbss = .; __bss_start__ = .;
        *(.bss .bss.*) *(COMMON)
        . = ALIGN(8);
        _ebss = .; __bss_end__ = .; end = .; _end = .;
    } > RAM
    ASSERT(_end + 8192 < _estack, "Insufficient stack space")
    ASSERT(SIZEOF(.isr_vector) == 392, "Wrong vector table")
    .ARM.attributes 0 : { *(.ARM.attributes) }
}

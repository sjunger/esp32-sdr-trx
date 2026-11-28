/*
 * ESP32-C5 RAM-only image layout. The ROM loader (esptool load-ram) loads every
 * section directly and jumps to core0_start.
 *
 * The C5 has one 384 KiB HP SRAM at 0x40800000..0x4085FFFF, addressed the same
 * way for instructions and data. The ROM keeps its download-mode buffers, stack,
 * .data and .bss from 0x4084E5A0 upwards, so the image stays below that while
 * it is being loaded.
 *
 *   code      0x40800000  64 KiB
 *   data      0x40810000  16 KiB  (.rodata, .data)
 *   work      0x40814000  48 KiB  (.bss, stack)
 *   capture   0x40820000 .. 0x4084FFFF  (not loaded; see src/board.h)
 */
ENTRY(core0_start)

MEMORY {
    code (RX)  : ORIGIN = 0x40800000, LENGTH = 0x10000
    data (RW)  : ORIGIN = 0x40810000, LENGTH = 0x4000
    work (RW)  : ORIGIN = 0x40814000, LENGTH = 0xC000
    capture (RW) : ORIGIN = 0x40820000, LENGTH = 0x30000
}

SECTIONS {
    .text : ALIGN(16) {
        KEEP(*(.text.startup))
        *(.text .text.*)
        *(.core1_text .core1_text.*)  /* one core: the S3's core-1 copies are ordinary code */
        *(.iram1 .iram1.*)
    } > code

    .data : ALIGN(16) {
        *(.srodata .srodata.* .rodata .rodata.*)
        *(.data .data.* .dram1 .dram1.*)
        __global_pointer$ = . + 0x800;
        *(.sdata .sdata.*)
    } > data

    .bss (NOLOAD) : ALIGN(16) {
        _bss_start = .;
        *(.sbss .sbss.* .bss .bss.* COMMON)
        . = ALIGN(16);
        _bss_end = .;
    } > work

    .stack (NOLOAD) : ALIGN(16) {
        . += 0x4000;
        core0_stack_top = .;
    } > work

    .capture (NOLOAD) : { . += 0x30000; } > capture

    /* Debug information: kept in the ELF, never loaded. */
    .debug_info 0 : { *(.debug_info) }
    .debug_abbrev 0 : { *(.debug_abbrev) }
    .debug_aranges 0 : { *(.debug_aranges) }
    .debug_frame 0 : { *(.debug_frame) }
    .debug_line 0 : { *(.debug_line) }
    .debug_line_str 0 : { *(.debug_line_str) }
    .debug_str 0 : { *(.debug_str) }
    .debug_loc 0 : { *(.debug_loc) }
    .debug_loclists 0 : { *(.debug_loclists) }
    .debug_ranges 0 : { *(.debug_ranges) }
    .debug_rnglists 0 : { *(.debug_rnglists) }
    .riscv.attributes 0 : { *(.riscv.attributes) }

    /* The RISC-V linker lists input relocation sections as orphans; a static
     * RAM image must not end up with any dynamic relocations (checked below). */
    .rela.dyn : { *(.rela.*) }

    /DISCARD/ : { *(.comment .note.GNU-stack .eh_frame .eh_frame_hdr) }
}

ASSERT(core0_stack_top <= 0x4084E5A0, "image overlaps the ROM loader's memory")
ASSERT(core0_stack_top <= 0x4081FF00, "stack overlaps the breadcrumb at 0x4081FF00 (src/platform.c)")
ASSERT(ADDR(.capture) + SIZEOF(.capture) <= 0x4085C5A0, "capture memory overlaps the ROM's stack")
ASSERT(SIZEOF(.rela.dyn) == 0, "dynamic relocations in a static RAM image")

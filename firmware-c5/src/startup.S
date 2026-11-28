/*
 * Reset entry point. The ROM loader jumps to core0_start after loading the
 * image into RAM. Interrupts off, trap vector installed, global pointer and
 * stack set, .bss zeroed, then app_main().
 */
    .section .text.startup, "ax"
    .option norvc

    .align 2
    .global core0_start
    .type core0_start, @function
core0_start:
    csrci mstatus, 0x8          /* MIE = 0: no interrupts */
    la t0, trap_entry
    csrw mtvec, t0              /* direct mode */
    .option push
    .option norelax
    la gp, __global_pointer$
    .option pop
    la sp, core0_stack_top

    la t0, _bss_start
    la t1, _bss_end
1:  bgeu t0, t1, 2f
    sw zero, 0(t0)
    addi t0, t0, 4
    j 1b
2:  call app_main
    j fatal_error
    .size core0_start, . - core0_start

/* Any trap is fatal here: nothing uses interrupts or exceptions. The C
 * handler reports the cause over USB again and again and never returns. */
    .align 6
trap_entry:
    mv a3, ra                   /* the caller of the trapping function */
    mv a4, sp
    la sp, core0_stack_top
    csrr a0, mcause
    csrr a1, mepc
    csrr a2, mtval
    call trap_report
    j fatal_error

/* Unrecoverable error: send '!' to the host over USB-Serial-JTAG and stop. */
    .align 2
    .global fatal_error
fatal_error:
    li t0, 0x6000F000           /* USB_SERIAL_JTAG_EP1_REG */
    li t1, '!'
    sw t1, 0(t0)
    li t1, 1                    /* USB_SERIAL_JTAG_EP1_CONF_REG: WR_DONE */
    sw t1, 4(t0)
3:  j 3b

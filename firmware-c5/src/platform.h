/*
 * Freestanding runtime for the ESP32-C5: clocks, timers, USB serial.
 *
 * Takes the place of firmware/src/platform.h for the shared sources, with the
 * same functions. The C5 has a single core: CORE1_CODE is ordinary code and
 * start_core1() does nothing.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "board.h"

#define CORE1_CODE __attribute__((section(".core1_text"), noinline))

static inline void memory_barrier(void) { __asm__ volatile("fence" ::: "memory"); }

static inline uint32_t cpu_cycles(void)
{
    uint32_t cycles;
    __asm__ volatile("csrr %0, mcycle" : "=r"(cycles));
    return cycles;
}

void platform_init(void);        /* 240 MHz CPU, system timer, watchdogs off */
static inline void start_core1(void) {}
uint64_t timer_ticks(void);      /* system timer, 64 bits */
void delay_us(uint32_t us);      /* busy-wait on the cycle counter */
uint32_t cpu_mhz(void);          /* CPU clock in effect */

void serial_write(const void *data, size_t size);
int serial_read(void);              /* next received byte, or -1 */
bool serial_rx_pending(void);
bool serial_try_write(const void *data, size_t size); /* at most 64 bytes, never waits; false if the buffer was busy */

void read_mac(uint8_t mac[6]);

/* Bring-up diagnostics on the native port: lines "#C5 <text>\n". The host's
 * protocol parser skips them (they contain no response magic byte 0xB5). */
void boot_mark(const char *text);
void boot_mark_value(const char *text, uint32_t value); /* "#C5 <text> <value in hex>" */
void boot_announce(void);                               /* "#C5 start", repeated for about 2 s */
void __attribute__((noreturn)) trap_report(uint32_t cause, uint32_t pc, uint32_t value, uint32_t ra, uint32_t sp);

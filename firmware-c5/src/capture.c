/*
 * ESP32-C5 capture: placeholder until the I/Q capture exists (milestone 3).
 * Implements the interface of firmware/src/capture.h; main.c refuses ESP_RUN
 * before it gets here, because the radio reports that it is not ready.
 */
#include "capture.h"

#include "control.h"

unsigned capture_run(unsigned seconds)
{
    (void)seconds;
    return ESP_FAIL_RADIO;
}

uint32_t capture_stat(unsigned index) { return index == ESP_STAT_STATUS ? ESP_FAIL_RADIO : 0; }

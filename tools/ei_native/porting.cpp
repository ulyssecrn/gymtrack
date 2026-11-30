// Edge Impulse porting layer for running the Arduino library on a PC (tools/sim_ei).
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <chrono>
#include <thread>
#include "edge-impulse-sdk/porting/ei_classifier_porting.h"

EI_IMPULSE_ERROR ei_run_impulse_check_canceled() { return EI_IMPULSE_OK; }
EI_IMPULSE_ERROR ei_sleep(int32_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); return EI_IMPULSE_OK; }
uint64_t ei_read_timer_us() {
    return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
uint64_t ei_read_timer_ms() { return ei_read_timer_us() / 1000; }
void ei_printf(const char *format, ...) { va_list a; va_start(a, format); vfprintf(stderr, format, a); va_end(a); }
void ei_printf_float(float f) { fprintf(stderr, "%f", f); }
void ei_putchar(char c) { fputc(c, stderr); }
char ei_getchar(void) { return 0; }
void *ei_malloc(size_t size) { return malloc(size); }
void *ei_calloc(size_t n, size_t size) { return calloc(n, size); }
void ei_free(void *p) { free(p); }
void ei_serial_set_baudrate(int) {}
extern "C" void DebugLog(const char *s) { fputs(s, stderr); }
extern "C" void ei_putc(char c) { fputc(c, stderr); }

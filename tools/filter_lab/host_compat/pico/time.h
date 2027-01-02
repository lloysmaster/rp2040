#ifndef FILTER_LAB_PICO_TIME_H
#define FILTER_LAB_PICO_TIME_H
#include <stdint.h>
#include <time.h>
static inline uint32_t time_us_32(void) {
    struct timespec ts;
    timespec_get(&ts, TIME_UTC);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u);
}
#endif

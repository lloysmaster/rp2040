#ifndef HOST_STUB_PICO_MULTICORE_H
#define HOST_STUB_PICO_MULTICORE_H
static inline void multicore_launch_core1(void (*entry)(void)) { (void)entry; }
#endif

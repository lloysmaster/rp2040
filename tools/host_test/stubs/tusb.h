/* Stub minimo de TinyUSB para probar msp_usb.c en el PC. No es el driver real. */
#ifndef HOST_STUB_TUSB_H
#define HOST_STUB_TUSB_H
#include <stdbool.h>
#include <stdint.h>

extern uint8_t  host_tx[4096];
extern uint32_t host_tx_len;

static inline bool tusb_init(void) { return true; }
static inline void tud_task(void) {}
static inline bool tud_cdc_n_connected(uint8_t itf) { (void)itf; return true; }
static inline uint32_t tud_cdc_n_available(uint8_t itf) { (void)itf; return 0u; }
static inline uint32_t tud_cdc_n_read(uint8_t itf, void *buf, uint32_t n) { (void)itf; (void)buf; (void)n; return 0u; }
static inline uint32_t tud_cdc_n_write_available(uint8_t itf) { (void)itf; return 256u; }
static inline uint32_t tud_cdc_n_write_flush(uint8_t itf) { (void)itf; return 0u; }
uint32_t tud_cdc_n_write(uint8_t itf, const void *buf, uint32_t n);
#endif

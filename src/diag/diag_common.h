#ifndef DIAG_COMMON_H
#define DIAG_COMMON_H

// Utilidades de los mains de diagnostico. Muestran texto en la telemetria
// usando el campo "modo de vuelo" de CRSF (el mismo donde ves "ACRO"),
// rotando entre varias "paginas" de maximo 15 caracteres.
// No toca crossfire.c: solo usa crsf_send_flight_mode() y crsf_tx_pump().

#include <stdio.h>
#include <stdint.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/vreg.h"
#include "hal/rx/crossfire.h"
#include "config/loopConfig.h"

// Que stdio quedo enlazado en ESTE ejecutable (lo decide el CMake de cada target).
#if LIB_PICO_STDIO_USB
#include "pico/stdio_usb.h"
#define DIAG_STDIO_USB 1
#else
#define DIAG_STDIO_USB 0
#endif
#if LIB_PICO_STDIO_UART
#include "pico/stdio_uart.h"
#define DIAG_STDIO_UART 1
#else
#define DIAG_STDIO_UART 0
#endif

#define DIAG_MAX_PAGES 8
#define DIAG_TEXT_LEN  16     // 15 caracteres + NUL
#define DIAG_PAGE_MS   1000   // cuanto dura cada pagina en pantalla
#define DIAG_RESEND_MS 250    // se reenvia la pagina actual (la telemetria es best-effort)

typedef struct {
    char text[DIAG_MAX_PAGES][DIAG_TEXT_LEN];
    uint8_t count;
    uint8_t cur;
    uint32_t page_t0_ms;
    uint32_t send_t0_ms;
} diag_pages_t;

// DIAG_SET(&d, indice, "formato %u", valor)
#define DIAG_SET(d, i, ...)                                              \
    do {                                                                 \
        snprintf((d)->text[(i)], DIAG_TEXT_LEN, __VA_ARGS__);            \
        if ((uint8_t)(i) >= (d)->count) (d)->count = (uint8_t)((i) + 1); \
    } while (0)

// Llamar en cada vuelta del bucle principal.
static inline void diag_service(diag_pages_t *d) {
    crsf_tx_pump();
    if (d->count == 0) return;

    const uint32_t now = to_ms_since_boot(get_absolute_time());
    if (now - d->page_t0_ms >= DIAG_PAGE_MS) {
        d->page_t0_ms = now;
        for (uint8_t i = 0; i < d->count; ++i) {
            d->cur = (uint8_t)((d->cur + 1u) % d->count);
            if (d->text[d->cur][0] != '\0') break;
        }
        d->send_t0_ms = now - DIAG_RESEND_MS;   // enviar la pagina nueva ya
    }
    if (now - d->send_t0_ms >= DIAG_RESEND_MS) {
        d->send_t0_ms = now;
        if (d->text[d->cur][0] != '\0') {
            crsf_send_flight_mode(d->text[d->cur]);
        }
    }
}

// Mismo arranque de reloj que main.c: SPI, UART y PIO dependen de el.
static inline void diag_clock_setup(void) {
#if SYS_CLOCK_KHZ != 125000
    vreg_set_voltage(VREG_VOLTAGE_1_15);
    sleep_ms(2);
    set_sys_clock_khz(SYS_CLOCK_KHZ, true);
#endif
}

// stdio_init_all() + apagar la salida por UART. El UART0 (pines 0/1) es del
// CRSF: si el target tiene stdio por UART habilitado (es el valor por defecto
// del SDK en un target nuevo), cada printf se mezcla con las tramas de
// telemetria y el receptor las descarta. La consola sale solo por USB.
static inline void diag_stdio_init(void) {
    stdio_init_all();
#if DIAG_STDIO_UART
    stdio_set_driver_enabled(&stdio_uart, false);
#endif
}

// Espera (hasta 10 s) a que abras la consola USB, asi no te pierdes los
// primeros mensajes. Sin stdio USB enlazado no espera.
static inline void diag_wait_console(void) {
#if DIAG_STDIO_USB
    for (int i = 0; i < 100 && !stdio_usb_connected(); ++i) {
        sleep_ms(100);
    }
#endif
    sleep_ms(300);
}

// LED de la placa como latido, independiente de consola y telemetria.
static inline void diag_led_init(void) {
#ifdef PICO_DEFAULT_LED_PIN
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
#endif
}

static inline void diag_led_toggle(void) {
#ifdef PICO_DEFAULT_LED_PIN
    gpio_xor_mask(1u << PICO_DEFAULT_LED_PIN);
#endif
}

#endif // DIAG_COMMON_H
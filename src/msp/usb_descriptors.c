#include <string.h>
#include "tusb.h"

#define FC_USB_VID 0xCafeu /* VID de desarrollo TinyUSB; reemplazar antes de distribuir */
#define FC_USB_PID 0x4010u /* PID local de desarrollo */

enum {
    STR_LANG = 0,
    STR_MANUFACTURER,
    STR_PRODUCT,
    STR_SERIAL,
    STR_CDC
};

static const tusb_desc_device_t device_descriptor = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = 0x0200,
    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = FC_USB_VID,
    .idProduct          = FC_USB_PID,
    .bcdDevice          = 0x0001,
    .iManufacturer      = STR_MANUFACTURER,
    .iProduct           = STR_PRODUCT,
    .iSerialNumber      = STR_SERIAL,
    .bNumConfigurations = 1
};

static const uint8_t configuration_descriptor[] = {
    TUD_CONFIG_DESCRIPTOR(1, 2, 0, TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN,
                          TUSB_DESC_CONFIG_ATT_REMOTE_WAKEUP, 100),
    TUD_CDC_DESCRIPTOR(0, STR_CDC, 0x81, 8, 0x02, 0x82, 64)
};

static const char *const string_descriptors[] = {
    (const char[]){ 0x09, 0x04 },
    "RP2040 Flight Controller",
    "RP2040 MSP",
    "RP2040-DEV-0001",
    "MSP"
};

static uint16_t string_buffer[32];

uint8_t const *tud_descriptor_device_cb(void)
{
    return (const uint8_t *)&device_descriptor;
}

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index;
    return configuration_descriptor;
}

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    uint8_t count;

    if (index == STR_LANG) {
        string_buffer[1] = 0x0409;
        count = 1;
    } else {
        if (index >= sizeof(string_descriptors) / sizeof(string_descriptors[0])) {
            return NULL;
        }
        const char *str = string_descriptors[index];
        size_t length = strlen(str);
        if (length > 31u) length = 31u;
        for (size_t i = 0; i < length; ++i) {
            string_buffer[1u + i] = (uint8_t)str[i];
        }
        count = (uint8_t)length;
    }

    string_buffer[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2u * count + 2u));
    return string_buffer;
}

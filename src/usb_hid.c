#include "app_shared.h"

#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "tinyusb.h"
#include "tinyusb_default_config.h"
#include "class/hid/hid_device.h"

static bool usb_initialized = false;

// ============================================================
// USB HID descriptors
// ============================================================

static const uint8_t hid_report_descriptor[] = {
    TUD_HID_REPORT_DESC_KEYBOARD()
};

#define USB_HID_TOTAL_LEN \
    (TUD_CONFIG_DESC_LEN + TUD_HID_DESC_LEN)

static const uint8_t hid_configuration_descriptor[] = {

    TUD_CONFIG_DESCRIPTOR(
        1,
        1,
        0,
        USB_HID_TOTAL_LEN,
        TUSB_DESC_CONFIG_ATT_REMOTE_WAKEUP,
        100
    ),

    TUD_HID_DESCRIPTOR(
        0,
        4,
        HID_ITF_PROTOCOL_KEYBOARD,
        sizeof(hid_report_descriptor),
        0x81,
        8,
        10
    )
};

// USB string descriptors
static const char *hid_string_descriptor[] = {
    (const char[]){0x09, 0x04},
    "Marek BikeControl",
    "ESP32-S3 USB Keyboard",
    "0001",
    "HID Keyboard"
};

// ============================================================
// TinyUSB callbacks
// ============================================================

uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance)
{
    (void)instance;
    return hid_report_descriptor;
}

uint16_t tud_hid_get_report_cb(
    uint8_t instance,
    uint8_t report_id,
    hid_report_type_t report_type,
    uint8_t *buffer,
    uint16_t reqlen)
{
    (void)instance;
    (void)report_id;
    (void)report_type;
    (void)buffer;
    (void)reqlen;

    return 0;
}

void tud_hid_set_report_cb(
    uint8_t instance,
    uint8_t report_id,
    hid_report_type_t report_type,
    uint8_t const *buffer,
    uint16_t bufsize)
{
    (void)instance;
    (void)report_id;
    (void)report_type;
    (void)buffer;
    (void)bufsize;
}

// ============================================================
// USB HID initialization
// ============================================================

esp_err_t usb_hid_init(void)
{
    if (usb_initialized) {
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Initializing USB HID keyboard");

    tinyusb_config_t tusb_cfg = TINYUSB_DEFAULT_CONFIG();

    tusb_cfg.descriptor.full_speed_config =
        hid_configuration_descriptor;

    tusb_cfg.descriptor.string =
        hid_string_descriptor;

    tusb_cfg.descriptor.string_count =
        sizeof(hid_string_descriptor) /
        sizeof(hid_string_descriptor[0]);

#if TUD_OPT_HIGH_SPEED
    tusb_cfg.descriptor.high_speed_config =
        hid_configuration_descriptor;
#endif

    esp_err_t err = tinyusb_driver_install(&tusb_cfg);

    if (err != ESP_OK) {
        ESP_LOGE(TAG,
                 "TinyUSB initialization failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    usb_initialized = true;

    ESP_LOGI(TAG, "USB HID initialized");

    return ESP_OK;
}

// ============================================================
// Connection status
// ============================================================

bool usb_hid_connected(void)
{
    return usb_initialized &&
           tud_mounted() &&
           !tud_suspended();
}

// ============================================================
// Keyboard
// ============================================================

esp_err_t usb_hid_press_key(uint8_t keycode)
{
    if (!usb_hid_connected()) {
        ESP_LOGW(TAG, "USB keyboard not connected");
        return ESP_ERR_INVALID_STATE;
    }

    // Poczekaj na gotowosc endpointu
    int timeout = 50;

    while (!tud_hid_ready() && timeout-- > 0) {
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    if (!tud_hid_ready()) {
        return ESP_ERR_TIMEOUT;
    }

    uint8_t keycodes[6] = {0};
    keycodes[0] = keycode;

    // Key pressed
    if (!tud_hid_keyboard_report(0, 0, keycodes)) {
        return ESP_FAIL;
    }

    vTaskDelay(pdMS_TO_TICKS(50));

    // Key released
    timeout = 50;

    while (!tud_hid_ready() && timeout-- > 0) {
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    if (!tud_hid_ready()) {
        return ESP_ERR_TIMEOUT;
    }

    uint8_t released[6] = {0};

    if (!tud_hid_keyboard_report(0, 0, released)) {
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Key sent: 0x%02X", keycode);

    return ESP_OK;
}
#ifndef APP_SHARED_H
#define APP_SHARED_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_wifi.h"
#include "esp_err.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "host/ble_hs.h"
#include "host/ble_gatt.h"
#include "host/ble_uuid.h"

#define OBC_TCP_PORT 36867
#define BLE_MAX_CONNECTIONS 3
#define ZWIFT_MFG_ID 0x094A
#define ZWIFT_DEVICE_RIGHT 0x0A
#define ZWIFT_DEVICE_LEFT 0x0B
#define BOOT_GPIO GPIO_NUM_0
#define SHIFT_UP 0x01
#define SHIFT_DOWN 0x02
#define SHIFT_DIFFICULTY_UP 0x30
#define SHIFT_DIFFICULTY_DOWN 0x31
#define SHIFT_MENU 0x16
#define SHIFT_CHANGE_CAMERA 0x40
#define SHIFT_TURN_LEFT 0x18
#define SHIFT_TURN_RIGHT 0x19



// GEAR SHIFTING
#define SHIFT_UP                 0x01
#define SHIFT_DOWN               0x02
#define GEAR_SET                 0x03
#define CHAINRING_SET            0x04
#define CASSETTE_SET             0x05

// NAVIGATION
#define NAV_UP                   0x10
#define NAV_DOWN                 0x11
#define NAV_LEFT                 0x12
#define NAV_RIGHT                0x13
#define NAV_SELECT               0x14
#define NAV_BACK                 0x15
#define SHIFT_MENU               0x16
#define NAV_HOME                 0x17
#define SHIFT_TURN_LEFT          0x18
#define SHIFT_TURN_RIGHT         0x19
#define BRAKE                    0x1A
#define STEERING_ANGLE           0x1B

// SOCIAL
#define EMOTE                    0x20
#define PUSH_TO_TALK             0x21
#define SCREENSHOT               0x24

// TRAINING
#define SHIFT_DIFFICULTY_UP      0x30
#define SHIFT_DIFFICULTY_DOWN    0x31
#define SKIP_INTERVAL            0x32
#define PAUSE_WORKOUT            0x33
#define RESUME_WORKOUT           0x34
#define LAP                      0x35
#define PREVIOUS_INTERVAL        0x36
#define U_TURN                   0x37
#define CHANGE_MODE              0x38
#define TAKE_BREAK               0x39
#define JOIN_RIDER               0x3A
#define CHANGE_ROUTE             0x3B
#define CRUISE_CONTROL           0x3C

// CAMERA
#define SHIFT_CHANGE_CAMERA      0x40


#define MSG_BUTTON_STATE 0x01
#define LONG_PRESS_MS 1000
#define VERY_LONG_PRESS_MS 2000
#define BUTTON_POLL_MS 20
#define BUTTON_RELEASE_MS 150
#define IMPROV_RPC_BUFFER_SIZE 258
#define IMPROV_WIFI_ATTEMPTS 3
#define IMPROV_WIFI_TIMEOUT_MS 5000
#define IMPROV_AUTHORIZATION_TIMEOUT_MS 60000
#define WIFI_NVS_NAMESPACE "improv_wifi"
#define WIFI_NVS_SSID_KEY "ssid"
#define WIFI_NVS_PASSWORD_KEY "password"

#define WIFI_EVENT_GOT_IP_BIT BIT0
#define WIFI_EVENT_DISCONNECTED_BIT BIT1

#define IMPROV_STATE_AUTHORIZATION_REQUIRED 0x01
#define IMPROV_STATE_AUTHORIZED 0x02
#define IMPROV_STATE_PROVISIONING 0x03
#define IMPROV_STATE_PROVISIONED 0x04

#define IMPROV_ERROR_NONE 0x00
#define IMPROV_ERROR_INVALID_RPC 0x01
#define IMPROV_ERROR_UNKNOWN_COMMAND 0x02
#define IMPROV_ERROR_UNABLE_TO_CONNECT 0x03
#define IMPROV_ERROR_NOT_AUTHORIZED 0x04
#define IMPROV_ERROR_UNKNOWN 0xFF

// ============================================================
// USB HID Keyboard
// ============================================================

esp_err_t usb_hid_init(void);
bool usb_hid_connected(void);
esp_err_t usb_hid_press_key(uint8_t keycode);

typedef struct {
    char ssid[33];
    char password[65];
} improv_wifi_credentials_t;

extern const char *TAG;
extern QueueHandle_t click_shift_queue;
extern QueueHandle_t usb_key_queue;
extern bool tcp_connected;
extern bool ble_connected;
extern bool app_info_received;
extern bool app_supports_all;
extern uint8_t app_supported_buttons[256];
extern uint8_t app_supported_button_count;
extern uint8_t improv_state;
extern uint8_t improv_error;
extern uint8_t improv_capabilities;
extern uint8_t improv_service_data[8];
extern TickType_t improv_authorized_at;
extern uint16_t improv_state_handle;
extern uint16_t improv_error_handle;
extern uint16_t improv_rpc_result_handle;
extern uint16_t improv_capabilities_handle;
extern uint16_t improv_conn_handle;
extern uint8_t improv_rpc_frame[IMPROV_RPC_BUFFER_SIZE];
extern uint16_t improv_rpc_frame_len;
extern uint16_t improv_rpc_frame_expected;
extern uint16_t improv_rpc_owner_handle;
extern uint8_t improv_rpc_result[IMPROV_RPC_BUFFER_SIZE];
extern uint16_t improv_rpc_result_len;
extern uint8_t own_addr_type;
extern volatile bool click_led_flash;
extern volatile TickType_t click_led_flash_start;
extern uint16_t button_state_handle;
extern uint16_t current_conn_handle;
extern bool notify_enabled;
extern const ble_uuid128_t obc_service_uuid;
extern const ble_uuid128_t improv_service_uuid;


void update_connection_led(void);
void tcp_send_button(uint8_t button_id, uint8_t state);
bool parse_app_info(const uint8_t *buf, uint16_t len);
bool app_supports_button(uint8_t button_id);
void improv_set_state(uint8_t state);
void improv_authorization_maybe_expire(void);
void improv_handle_rpc_chunk(uint16_t conn_handle, const uint8_t *chunk, uint16_t len);
void network_init(void);
void button_input_init(void);
void obc_gatt_init(void);
void obc_gatt_register_cb(struct ble_gatt_register_ctxt *ctxt, void *arg);
void ble_app_init(void);
void ble_start_advertising(void);
bool ble_connection_slot_available(void);
size_t click_connection_count(void);
void click_controller_start(void);
void click_controller_start_scan(void);
void click_controller_reset(void);
int click_gap_event_handler(struct ble_gap_event *event, void *arg);
void send_shift(uint8_t shift_id);
bool usb_hid_queue_key(uint8_t keycode);
#endif

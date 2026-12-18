/*
 * ESP32-C3 BikeControl
 *
 * ESP-IDF + native NimBLE.
 *
 * Minimal OpenBikeControl controller:
 *
 *   BOOT < 1 s  -> SHIFT DOWN (Button ID 0x02)
 *   BOOT > 1 s  -> SHIFT UP   (Button ID 0x01)
 *   BOOT > 2 s  -> 3 x SHIFT UP
 *
 * Hardware:
 *   ESP32-C3-DevKitC-1
 *   BOOT button = GPIO9, active LOW
 */

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "nvs_flash.h"

#include "esp_log.h"
#include "esp_err.h"

#include "nimble/ble.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"

#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_uuid.h"

#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "mdns.h"
#include "led_strip.h"
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <errno.h>
#include "wifi_credentials.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

static QueueHandle_t click_shift_queue = NULL;
static QueueHandle_t improv_wifi_queue = NULL;
static EventGroupHandle_t wifi_event_group = NULL;

static const char *TAG = "BIKECONTROL";

#define OBC_TCP_PORT            36867
#define BOOT_GPIO               GPIO_NUM_0
#define SHIFT_UP                0x01
#define SHIFT_DOWN              0x02
#define SHIFT_DIFFICULTY_UP     0x30
#define SHIFT_DIFFICULTY_DOWN   0x31
#define SHIFT_MENU              0x16
#define SHIFT_CHANGE_CAMERA     0x40
#define SHIFT_TURN_LEFT         0x18
#define SHIFT_TURN_RIGHT        0x19
#define MSG_BUTTON_STATE        0x01
#define LONG_PRESS_MS           1000
#define VERY_LONG_PRESS_MS      2000
#define BUTTON_POLL_MS          20
#define BUTTON_RELEASE_MS       150
#define IMPROV_RPC_BUFFER_SIZE  258
#define IMPROV_WIFI_ATTEMPTS    3
#define IMPROV_WIFI_TIMEOUT_MS  5000
#define IMPROV_AUTHORIZATION_TIMEOUT_MS 60000
#define BLE_MAX_CONNECTIONS      3
#define WIFI_NVS_NAMESPACE      "improv_wifi"
#define WIFI_NVS_SSID_KEY       "ssid"
#define WIFI_NVS_PASSWORD_KEY   "password"

#define WIFI_EVENT_GOT_IP_BIT   BIT0
#define WIFI_EVENT_DISCONNECTED_BIT BIT1

#define IMPROV_STATE_AUTHORIZATION_REQUIRED 0x01
#define IMPROV_STATE_AUTHORIZED             0x02
#define IMPROV_STATE_PROVISIONING           0x03
#define IMPROV_STATE_PROVISIONED            0x04

#define IMPROV_ERROR_NONE                   0x00
#define IMPROV_ERROR_INVALID_RPC            0x01
#define IMPROV_ERROR_UNKNOWN_COMMAND        0x02
#define IMPROV_ERROR_UNABLE_TO_CONNECT      0x03
#define IMPROV_ERROR_NOT_AUTHORIZED         0x04
#define IMPROV_ERROR_UNKNOWN                0xFF

#define ZWIFT_MFG_ID       0x094A
#define ZWIFT_DEVICE_RIGHT 10

#ifndef CONFIG_LED
    #define LED_GPIO                GPIO_NUM_48
    static led_strip_handle_t led_strip;
#else
    #define LED_GPIO                GPIO_NUM_8
#endif

static bool click_scan_started = false;
static volatile int tcp_client_sock = -1;

static const ble_uuid128_t obc_service_uuid =
    BLE_UUID128_INIT(
        0x29, 0x52, 0x34, 0x72,
        0x04, 0xfa,
        0xd1, 0xb9,
        0x9d, 0x41, 0x48, 0xd5,
        0x80, 0xf6, 0x73, 0xd2);

static const ble_uuid128_t obc_button_uuid =
    BLE_UUID128_INIT(
        0x29, 0x52, 0x34, 0x72,
        0x04, 0xfa,
        0xd1, 0xb9,
        0x9d, 0x41, 0x48, 0xd5,
        0x81, 0xf6, 0x73, 0xd2);

static const ble_uuid128_t obc_haptic_uuid =
    BLE_UUID128_INIT(
        0x29, 0x52, 0x34, 0x72,
        0x04, 0xfa,
        0xd1, 0xb9,
        0x9d, 0x41, 0x48, 0xd5,
        0x82, 0xf6, 0x73, 0xd2);

static const ble_uuid128_t obc_app_info_uuid =
    BLE_UUID128_INIT(
        0x29, 0x52, 0x34, 0x72,
        0x04, 0xfa,
        0xd1, 0xb9,
        0x9d, 0x41, 0x48, 0xd5,
        0x83, 0xf6, 0x73, 0xd2);

static const ble_uuid128_t improv_service_uuid =
    BLE_UUID128_INIT(
        0x00, 0x80, 0x26, 0x78,
        0x74, 0x27,
        0x63, 0x46,
        0x72, 0x22, 0x28, 0x62,
        0x68, 0x77, 0x46, 0x00);

static const ble_uuid128_t improv_state_uuid =
    BLE_UUID128_INIT(
        0x01, 0x80, 0x26, 0x78,
        0x74, 0x27,
        0x63, 0x46,
        0x72, 0x22, 0x28, 0x62,
        0x68, 0x77, 0x46, 0x00);

static const ble_uuid128_t improv_error_uuid =
    BLE_UUID128_INIT(
        0x02, 0x80, 0x26, 0x78,
        0x74, 0x27,
        0x63, 0x46,
        0x72, 0x22, 0x28, 0x62,
        0x68, 0x77, 0x46, 0x00);

static const ble_uuid128_t improv_rpc_command_uuid =
    BLE_UUID128_INIT(
        0x03, 0x80, 0x26, 0x78,
        0x74, 0x27,
        0x63, 0x46,
        0x72, 0x22, 0x28, 0x62,
        0x68, 0x77, 0x46, 0x00);

static const ble_uuid128_t improv_rpc_result_uuid =
    BLE_UUID128_INIT(
        0x04, 0x80, 0x26, 0x78,
        0x74, 0x27,
        0x63, 0x46,
        0x72, 0x22, 0x28, 0x62,
        0x68, 0x77, 0x46, 0x00);

static const ble_uuid128_t improv_capabilities_uuid =
    BLE_UUID128_INIT(
        0x05, 0x80, 0x26, 0x78,
        0x74, 0x27,
        0x63, 0x46,
        0x72, 0x22, 0x28, 0x62,
        0x68, 0x77, 0x46, 0x00);

/* Device Information Service */
static const ble_uuid16_t dis_service_uuid =
    BLE_UUID16_INIT(0x180A);

static const ble_uuid16_t dis_model_uuid =
    BLE_UUID16_INIT(0x2A24);

static const ble_uuid16_t dis_serial_uuid =
    BLE_UUID16_INIT(0x2A25);

static const ble_uuid16_t dis_firmware_uuid =
    BLE_UUID16_INIT(0x2A26);

static const ble_uuid16_t dis_hardware_uuid =
    BLE_UUID16_INIT(0x2A27);

static const ble_uuid16_t dis_manufacturer_uuid =
    BLE_UUID16_INIT(0x2A29);

static uint16_t button_state_handle;
static uint16_t current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static ble_addr_t click_addr;
static bool click_found = false;

/*
 * OpenBikeControl Button State:
 *
 * byte 0 = message type 0x01 (button state)
 * byte 1 = button ID
 * byte 2 = state
 *
 * state:
 *   0x01 = pressed
 *   0x00 = released
 */
static uint8_t button_state[3] = { MSG_BUTTON_STATE, 0x00, 0x00 };

static uint8_t own_addr_type;
static bool notify_enabled = false;

static const char *dis_model = "ESP32-C3-BikeControl";
static const char *dis_serial = "98A3169EF04042";
static const char *dis_firmware = "1.0.0";
static const char *dis_hardware = "ESP32-C3-DevKitM-1";
static const char *dis_manufacturer = "OpenBikeControl";

static bool ble_connected = false;
static bool tcp_connected = false;
static bool app_info_received = false;
static bool app_supports_all = true;
static uint8_t app_supported_buttons[256];
static uint8_t app_supported_button_count = 0;

typedef struct {
    char ssid[33];
    char password[65];
} improv_wifi_credentials_t;

static volatile bool improv_wifi_connecting = false;
static uint8_t improv_state = IMPROV_STATE_AUTHORIZATION_REQUIRED;
static uint8_t improv_error = IMPROV_ERROR_NONE;
static uint8_t improv_capabilities = 0;
static uint8_t improv_service_data[] = {0x77, 0x46, IMPROV_STATE_AUTHORIZATION_REQUIRED, 0, 0, 0, 0, 0};
static TickType_t improv_authorized_at = 0;
static uint16_t improv_state_handle;
static uint16_t improv_error_handle;
static uint16_t improv_rpc_result_handle;
static uint16_t improv_capabilities_handle;
static uint16_t improv_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint8_t improv_rpc_frame[IMPROV_RPC_BUFFER_SIZE];
static uint16_t improv_rpc_frame_len;
static uint16_t improv_rpc_frame_expected;
static uint16_t improv_rpc_owner_handle = BLE_HS_CONN_HANDLE_NONE;
static uint8_t improv_rpc_result[IMPROV_RPC_BUFFER_SIZE];
static uint16_t improv_rpc_result_len;
static volatile bool nimble_synced = false;
static bool advertising_improv = false;
static volatile uint8_t peripheral_conn_count = 0;
static uint16_t peripheral_conn_handles[3] = {
    BLE_HS_CONN_HANDLE_NONE,
    BLE_HS_CONN_HANDLE_NONE,
    BLE_HS_CONN_HANDLE_NONE,
};

/********************************* new part  ************************************/

static bool mdns_started = false;
static bool tcp_started = false;
static bool click_connect_pending = false;
static bool click_connected = false;
static uint16_t click_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t click_ctrl_handle = 0;
#define CLICK_FLASH_MS 100

static volatile bool click_led_flash = false;
static volatile TickType_t click_led_flash_start = 0;


#ifdef CONFIG_LED
  static void update_connection_led(void) {

      bool connected = ble_connected || tcp_connected;
      gpio_set_level(LED_GPIO, connected ? 1 : 0);
  }
#else
  static void update_connection_led(void) {
    //   bool connected = ble_connected || tcp_connected;

      if (led_strip == NULL) 
          return;
      if (ble_connected) {
          // green MyWhoosh 
          led_strip_set_pixel(led_strip, 0, 0, 20, 0);
      } else {
          if (tcp_connected) {
              // only TCP
              led_strip_set_pixel(led_strip, 0, 20, 0, 20);
          } else {
              // Red = no connection
              led_strip_set_pixel(led_strip, 0, 20, 0, 0);
        }
      }
      led_strip_refresh(led_strip);
  }

  static void init_status_led(void) {
    
      led_strip_config_t strip_config = {
          .strip_gpio_num = LED_GPIO,
          .max_leds = 1,
          .led_model = LED_MODEL_WS2812,
          .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
          .flags.invert_out = false,
      };

      led_strip_rmt_config_t rmt_config = {
          .clk_src = RMT_CLK_SRC_DEFAULT,
          .resolution_hz = 10000000,
          .mem_block_symbols = 64,
          .flags.with_dma = false,
      };

      ESP_ERROR_CHECK(led_strip_new_rmt_device(
          &strip_config,
          &rmt_config,
          &led_strip
      ));

      ESP_ERROR_CHECK(led_strip_clear(led_strip));

      update_connection_led();
  }
#endif

static void mdns_init_obc(void) {
    
    ESP_ERROR_CHECK(mdns_init());
    ESP_ERROR_CHECK(mdns_hostname_set("esp32-bikecontrol"));
    ESP_ERROR_CHECK(mdns_instance_name_set("ESP32 BikeControl"));
    ESP_ERROR_CHECK(mdns_service_add( "ESP32 BikeControl", "_openbikecontrol", "_tcp", OBC_TCP_PORT, NULL, 0));
    mdns_txt_item_t txt[] = {
        {"id", "1337"},
        {"manufacturer", "ESP32"},
        {"model", "BikeControl"},
        {"name", "ESP32 BikeControl"},
        {
            "service-uuids",
            "d273f680-d548-419d-b9d1-fa0472345229"
        },
        {"version", "0x01"}
    };
    ESP_ERROR_CHECK(mdns_service_txt_set("_openbikecontrol", "_tcp",txt, sizeof(txt) / sizeof(txt[0])));
    ESP_LOGI(TAG, "mDNS: _openbikecontrol._tcp port=%d", OBC_TCP_PORT);
}

static void tcp_send_button(uint8_t button_id, uint8_t state) {

    if (tcp_client_sock < 0) {
        return;
    }
    uint8_t msg[3] = {MSG_BUTTON_STATE, button_id, state};
    ssize_t rc = send(tcp_client_sock, msg, sizeof(msg), 0);
    if (rc < 0) {
        close(tcp_client_sock);
        tcp_client_sock = -1;
    }    
    ESP_LOGI(TAG, "TCP BUTTON TX: rc=%d [%02X %02X %02X]", rc, msg[0], msg[1], msg[2]);
}

static void tcp_send_status(void) {
    
    if (tcp_client_sock < 0) {
        return;
    }
    uint8_t msg[3] = {0x02, 0xFF, 0x01}; // brak baterii / connected / ready
    ssize_t rc = send(tcp_client_sock, msg, sizeof(msg), 0);
    ESP_LOGI(TAG, "TCP STATUS TX: rc=%d [%02X %02X %02X]", rc, msg[0], msg[1], msg[2]);
}

static bool parse_app_info(const uint8_t *buf, uint16_t len)
{

    ESP_LOGI(TAG, "APP INFO received *****************************************");
    for (uint16_t i = 0; i < len; i++) {
        ESP_LOGI(TAG, "APP INFO RX[%d]: 0x%02X", i, buf[i]);
    }

    if (len < 12 || buf[0] != 0x04 || buf[1] != 0x01) {
        return false;
    }

    uint16_t pos = 2;
    uint8_t app_id_len = buf[pos++];
    if (pos + app_id_len > len) {
        return false;
    }

    char app_id[33];
    uint8_t copy_len = app_id_len < sizeof(app_id) - 1 ? app_id_len : sizeof(app_id) - 1;
    memcpy(app_id, &buf[pos], copy_len);
    app_id[copy_len] = '\0';
    pos += app_id_len;

    if (pos >= len) {
        return false;
    }
    uint8_t app_version_len = buf[pos++];
    if (pos + app_version_len > len) {
        return false;
    }

    char app_version[33];
    copy_len = app_version_len < sizeof(app_version) - 1 ? app_version_len : sizeof(app_version) - 1;
    memcpy(app_version, &buf[pos], copy_len);
    app_version[copy_len] = '\0';
    pos += app_version_len;

    if (pos >= len) {
        return false;
    }
    uint8_t button_count = buf[pos++];
    if (pos + button_count > len) {
        return false;
    }

    memset(app_supported_buttons, 0, sizeof(app_supported_buttons));
    app_supported_button_count = 0;
    app_supports_all = (button_count == 0);

    if (!app_supports_all) {
        for (uint16_t i = 0; i < button_count && i < 255; i++) {
            app_supported_buttons[buf[pos + i]] = 1;
            app_supported_button_count++;
            ESP_LOGI(TAG, "APP SUPPORTS BUTTON: 0x%02X", buf[pos + i]);
        }
    }

    app_info_received = true;
    ESP_LOGI(TAG,
             "APP INFO: id=%s version=%s supported_buttons=%u (%s)",
             app_id,
             app_version,
             button_count,
             app_supports_all ? "all" : "list");
    return true;
}

static bool app_supports_button(uint8_t button_id)
{
    if (!app_info_received || app_supports_all) {
        return true;
    }
    return app_supported_buttons[button_id] != 0;
}

static void improv_notify(uint16_t attr_handle, const void *value, uint16_t len)
{
    if (improv_conn_handle == BLE_HS_CONN_HANDLE_NONE || attr_handle == 0) {
        return;
    }

    struct os_mbuf *om = ble_hs_mbuf_from_flat(value, len);
    if (om == NULL) {
        ESP_LOGE(TAG, "[IMPROV] Failed to allocate notification buffer");
        return;
    }

    int rc = ble_gatts_notify_custom(improv_conn_handle, attr_handle, om);
    if (rc != 0) {
        ESP_LOGW(TAG, "[IMPROV] Notification failed, attr=%u rc=%d", attr_handle, rc);
    }
}

static void improv_set_state(uint8_t state)
{
    improv_state = state;
    improv_service_data[2] = state;
    if (state == IMPROV_STATE_AUTHORIZED) {
        improv_authorized_at = xTaskGetTickCount();
    } else if (state == IMPROV_STATE_AUTHORIZATION_REQUIRED ||
               state == IMPROV_STATE_PROVISIONING ||
               state == IMPROV_STATE_PROVISIONED) {
        improv_authorized_at = 0;
    }
    improv_notify(improv_state_handle, &improv_state, sizeof(improv_state));
}

static void improv_authorization_maybe_expire(void)
{
    if (improv_state != IMPROV_STATE_AUTHORIZED ||
        improv_authorized_at == 0) {
        return;
    }

    TickType_t elapsed = xTaskGetTickCount() - improv_authorized_at;
    if (pdTICKS_TO_MS(elapsed) >= IMPROV_AUTHORIZATION_TIMEOUT_MS) {
        ESP_LOGI(TAG, "[IMPROV] Authorization timeout");
        improv_set_state(IMPROV_STATE_AUTHORIZATION_REQUIRED);
    }
}

static void improv_set_error(uint8_t error)
{
    improv_error = error;
    improv_notify(improv_error_handle, &improv_error, sizeof(improv_error));
}

static void improv_set_success_result(void)
{
    static const uint8_t result[] = {0x01, 0x00, 0x01};
    memcpy(improv_rpc_result, result, sizeof(result));
    improv_rpc_result_len = sizeof(result);
    improv_notify(improv_rpc_result_handle, improv_rpc_result, improv_rpc_result_len);
}

static esp_err_t wifi_config_set_credentials(
    wifi_config_t *config,
    const char *ssid,
    const char *password)
{
    size_t ssid_len = strnlen(ssid, sizeof(config->sta.ssid) + 1);
    size_t password_len = strnlen(password, sizeof(config->sta.password) + 1);

    if (ssid_len == 0 || ssid_len > sizeof(config->sta.ssid) ||
        password_len > sizeof(config->sta.password)) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(config, 0, sizeof(*config));
    memcpy(config->sta.ssid, ssid, ssid_len);
    memcpy(config->sta.password, password, password_len);
    return ESP_OK;
}

static esp_err_t wifi_config_load(wifi_config_t *config)
{
    nvs_handle_t handle;
    esp_err_t rc = nvs_open(WIFI_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (rc == ESP_OK) {
        char ssid[33];
        char password[65];
        size_t ssid_len = sizeof(ssid);
        size_t password_len = sizeof(password);
        esp_err_t ssid_rc = nvs_get_str(handle, WIFI_NVS_SSID_KEY, ssid, &ssid_len);
        esp_err_t password_rc = nvs_get_str(handle, WIFI_NVS_PASSWORD_KEY, password, &password_len);
        nvs_close(handle);

        if (ssid_rc == ESP_OK && password_rc == ESP_OK) {
            rc = wifi_config_set_credentials(config, ssid, password);
            if (rc == ESP_OK) {
                ESP_LOGI(TAG, "[IMPROV] Using WiFi credentials stored in NVS");
                return ESP_OK;
            }
            ESP_LOGE(TAG, "[IMPROV] Stored WiFi credentials are invalid");
        } else if (ssid_rc != ESP_ERR_NVS_NOT_FOUND ||
                   password_rc != ESP_ERR_NVS_NOT_FOUND) {
            ESP_LOGW(TAG,
                     "[IMPROV] Could not read stored WiFi credentials: ssid=%s password=%s",
                     esp_err_to_name(ssid_rc),
                     esp_err_to_name(password_rc));
        }
    } else if (rc != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "[IMPROV] Could not open WiFi credential storage: %s", esp_err_to_name(rc));
    }

    ESP_LOGI(TAG, "[IMPROV] Using WiFi credentials from wifi_credentials.h");
    return wifi_config_set_credentials(config, WIFI_SSID, WIFI_PASS);
}

static esp_err_t wifi_credentials_save(const char *ssid, const char *password)
{
    nvs_handle_t handle;
    esp_err_t rc = nvs_open(WIFI_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (rc != ESP_OK) {
        return rc;
    }

    rc = nvs_set_str(handle, WIFI_NVS_SSID_KEY, ssid);
    if (rc == ESP_OK) {
        rc = nvs_set_str(handle, WIFI_NVS_PASSWORD_KEY, password);
    }
    if (rc == ESP_OK) {
        rc = nvs_commit(handle);
    }
    nvs_close(handle);
    return rc;
}

static esp_err_t wifi_restore_config(wifi_config_t *config)
{
    esp_err_t rc = esp_wifi_stop();
    if (rc != ESP_OK && rc != ESP_ERR_WIFI_NOT_STARTED) {
        improv_wifi_connecting = false;
        ESP_LOGE(TAG, "[IMPROV] Failed to stop WiFi for rollback: %s", esp_err_to_name(rc));
        return rc;
    }

    rc = esp_wifi_set_config(WIFI_IF_STA, config);
    if (rc != ESP_OK) {
        improv_wifi_connecting = false;
        ESP_LOGE(TAG, "[IMPROV] Failed to restore previous WiFi config: %s", esp_err_to_name(rc));
        return rc;
    }

    if (wifi_event_group != NULL) {
        xEventGroupClearBits(wifi_event_group,
                             WIFI_EVENT_GOT_IP_BIT | WIFI_EVENT_DISCONNECTED_BIT);
    }
    improv_wifi_connecting = false;
    rc = esp_wifi_start();
    if (rc != ESP_OK) {
        ESP_LOGE(TAG, "[IMPROV] Failed to restart WiFi after rollback: %s", esp_err_to_name(rc));
    }
    return rc;
}

static void improv_wifi_task(void *arg)
{
    (void)arg;
    improv_wifi_credentials_t credentials;

    while (true) {
        if (xQueueReceive(improv_wifi_queue, &credentials, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        wifi_config_t previous_config;
        wifi_config_t candidate_config;
        esp_err_t rc = esp_wifi_get_config(WIFI_IF_STA, &previous_config);
        if (rc == ESP_OK) {
            rc = wifi_config_set_credentials(
                &candidate_config, credentials.ssid, credentials.password);
        }
        if (rc != ESP_OK) {
            ESP_LOGE(TAG, "[IMPROV] Could not prepare WiFi credentials: %s", esp_err_to_name(rc));
            improv_set_error(IMPROV_ERROR_UNKNOWN);
            improv_set_state(IMPROV_STATE_AUTHORIZATION_REQUIRED);
            continue;
        }

        improv_wifi_connecting = true;

        rc = esp_wifi_stop();
        if (rc == ESP_OK || rc == ESP_ERR_WIFI_NOT_STARTED) {
            rc = esp_wifi_set_config(WIFI_IF_STA, &candidate_config);
        }
        if (rc == ESP_OK) {
            xEventGroupClearBits(wifi_event_group,
                                 WIFI_EVENT_GOT_IP_BIT | WIFI_EVENT_DISCONNECTED_BIT);
            rc = esp_wifi_start();
        }

        bool connected = false;
        if (rc == ESP_OK) {
            for (int attempt = 0; attempt < IMPROV_WIFI_ATTEMPTS; attempt++) {
                EventBits_t bits = xEventGroupWaitBits(
                    wifi_event_group,
                    WIFI_EVENT_GOT_IP_BIT | WIFI_EVENT_DISCONNECTED_BIT,
                    pdTRUE,
                    pdFALSE,
                    pdMS_TO_TICKS(IMPROV_WIFI_TIMEOUT_MS));

                if ((bits & WIFI_EVENT_GOT_IP_BIT) != 0) {
                    connected = true;
                    break;
                }

                if (attempt + 1 < IMPROV_WIFI_ATTEMPTS) {
                    rc = esp_wifi_connect();
                    if (rc != ESP_OK) {
                        ESP_LOGW(TAG, "[IMPROV] WiFi retry %d failed: %s",
                                 attempt + 1, esp_err_to_name(rc));
                    }
                }
            }
        }

        if (connected) {
            rc = wifi_credentials_save(credentials.ssid, credentials.password);
            if (rc == ESP_OK) {
                improv_wifi_connecting = false;
                improv_set_success_result();
                improv_set_state(IMPROV_STATE_PROVISIONED);
                vTaskDelay(pdMS_TO_TICKS(2000));
                improv_set_state(IMPROV_STATE_AUTHORIZATION_REQUIRED);
                continue;
            }
            ESP_LOGE(TAG, "[IMPROV] WiFi connected but credentials could not be saved: %s",
                     esp_err_to_name(rc));
        } else if (rc != ESP_OK) {
            ESP_LOGE(TAG, "[IMPROV] WiFi provisioning failed: %s", esp_err_to_name(rc));
        } else {
            ESP_LOGW(TAG, "[IMPROV] WiFi provisioning timed out");
        }

        esp_err_t rollback_rc = wifi_restore_config(&previous_config);
        if (rollback_rc != ESP_OK) {
            improv_set_error(IMPROV_ERROR_UNKNOWN);
        } else {
            improv_set_error(IMPROV_ERROR_UNABLE_TO_CONNECT);
        }
        improv_set_state(IMPROV_STATE_AUTHORIZATION_REQUIRED);
    }
}

static void improv_process_rpc(uint16_t conn_handle, const uint8_t *frame, uint16_t len)
{
    improv_authorization_maybe_expire();
    if (improv_state != IMPROV_STATE_AUTHORIZED) {
        improv_set_error(IMPROV_ERROR_NOT_AUTHORIZED);
        return;
    }

    uint8_t checksum = 0;
    for (uint16_t i = 0; i < len - 1; i++) {
        checksum += frame[i];
    }
    if (checksum != frame[len - 1]) {
        improv_set_error(IMPROV_ERROR_INVALID_RPC);
        return;
    }

    if (frame[0] != 0x01) {
        improv_set_error(IMPROV_ERROR_UNKNOWN_COMMAND);
        return;
    }

    uint16_t data_len = frame[1];
    if (len != data_len + 3 || data_len < 2) {
        improv_set_error(IMPROV_ERROR_INVALID_RPC);
        return;
    }

    uint16_t pos = 2;
    uint8_t ssid_len = frame[pos++];
    if (ssid_len == 0 || pos + ssid_len >= len - 1) {
        improv_set_error(IMPROV_ERROR_INVALID_RPC);
        return;
    }

    const uint8_t *ssid = &frame[pos];
    pos += ssid_len;
    uint8_t password_len = frame[pos++];
    if (pos + password_len != len - 1 ||
        ssid_len > 32 ||
        password_len > 64 ||
        memchr(ssid, '\0', ssid_len) != NULL ||
        memchr(&frame[pos], '\0', password_len) != NULL) {
        improv_set_error(IMPROV_ERROR_INVALID_RPC);
        return;
    }

    if (improv_state == IMPROV_STATE_PROVISIONING) {
        improv_set_error(IMPROV_ERROR_UNKNOWN);
        return;
    }

    improv_wifi_credentials_t credentials = {0};
    memcpy(credentials.ssid, ssid, ssid_len);
    memcpy(credentials.password, &frame[pos], password_len);

    improv_conn_handle = conn_handle;
    improv_rpc_frame_len = 0;
    improv_rpc_frame_expected = 0;
    improv_rpc_result_len = 0;
    improv_set_error(IMPROV_ERROR_NONE);
    improv_set_state(IMPROV_STATE_PROVISIONING);
    if (improv_wifi_queue == NULL ||
        xQueueSend(improv_wifi_queue, &credentials, 0) != pdTRUE) {
        ESP_LOGE(TAG, "[IMPROV] Could not queue WiFi credentials");
        improv_set_error(IMPROV_ERROR_UNKNOWN);
        improv_set_state(IMPROV_STATE_AUTHORIZATION_REQUIRED);
        return;
    }
}

static void improv_handle_rpc_chunk(uint16_t conn_handle, const uint8_t *chunk, uint16_t len)
{
    if (improv_rpc_frame_len > 0 && improv_rpc_owner_handle != conn_handle) {
        improv_rpc_frame_len = 0;
        improv_rpc_frame_expected = 0;
    }
    improv_rpc_owner_handle = conn_handle;

    if (len == 0 || len > sizeof(improv_rpc_frame) - improv_rpc_frame_len) {
        improv_rpc_frame_len = 0;
        improv_rpc_frame_expected = 0;
        improv_rpc_owner_handle = BLE_HS_CONN_HANDLE_NONE;
        improv_set_error(IMPROV_ERROR_INVALID_RPC);
        return;
    }

    memcpy(&improv_rpc_frame[improv_rpc_frame_len], chunk, len);
    improv_rpc_frame_len += len;

    if (improv_rpc_frame_len >= 2 && improv_rpc_frame_expected == 0) {
        improv_rpc_frame_expected = (uint16_t)improv_rpc_frame[1] + 3;
    }

    if (improv_rpc_frame_expected == 0 || improv_rpc_frame_len < improv_rpc_frame_expected) {
        return;
    }

    if (improv_rpc_frame_len != improv_rpc_frame_expected) {
        improv_rpc_frame_len = 0;
        improv_rpc_frame_expected = 0;
        improv_rpc_owner_handle = BLE_HS_CONN_HANDLE_NONE;
        improv_set_error(IMPROV_ERROR_INVALID_RPC);
        return;
    }

    uint16_t frame_len = improv_rpc_frame_len;
    improv_rpc_frame_len = 0;
    improv_rpc_frame_expected = 0;
    improv_rpc_owner_handle = BLE_HS_CONN_HANDLE_NONE;
    improv_process_rpc(conn_handle, improv_rpc_frame, frame_len);
}

static void tcp_server_task(void *pvParameters) {

    int listen_sock = -1;
    struct sockaddr_in server_addr;
    listen_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (listen_sock < 0) {
        ESP_LOGE(TAG, "TCP socket() failed, errno=%d", errno);
        vTaskDelete(NULL);
        return;
    }

    int opt = 1;
    setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    memset(&server_addr, 0, sizeof(server_addr));

    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    server_addr.sin_port = htons(OBC_TCP_PORT);

    int err = bind(listen_sock, (struct sockaddr *)&server_addr, sizeof(server_addr));

    if (err != 0) {
        ESP_LOGE(TAG, "TCP bind() failed, errno=%d", errno);
        close(listen_sock);
        vTaskDelete(NULL);
        return;
    }

    err = listen(listen_sock, 1);

    if (err != 0) {
        ESP_LOGE(TAG, "TCP listen() failed, errno=%d", errno);
        close(listen_sock);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "TCP server listening on port %d", OBC_TCP_PORT);

    while (1) {
        struct sockaddr_in client_addr;
        socklen_t client_len = sizeof(client_addr);
        ESP_LOGI(TAG, "TCP waiting for client...");
        int sock = accept(listen_sock, (struct sockaddr *)&client_addr, &client_len);

        if (sock < 0) {
            ESP_LOGE(TAG, "TCP accept() failed, errno=%d", errno);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        tcp_client_sock = sock;
        ESP_LOGI(TAG, "TCP client connected: %s", inet_ntoa(client_addr.sin_addr));
        tcp_connected = true;
        update_connection_led();
        tcp_send_status();        
        uint8_t rxbuf[128];
        uint8_t tcp_app_info_buffer[128];
        uint16_t tcp_app_info_len = 0;

        while (1) {
            int len = recv(sock, rxbuf, sizeof(rxbuf), 0);
            if (len > 0) {
                ESP_LOGI(TAG, "TCP RX: %d bytes",len);
                ESP_LOG_BUFFER_HEX(TAG, rxbuf, len);

                if (tcp_app_info_len > 0) {
                    uint16_t copy_len = len < (int)(sizeof(tcp_app_info_buffer) - tcp_app_info_len)
                                              ? (uint16_t)len
                                              : (uint16_t)(sizeof(tcp_app_info_buffer) - tcp_app_info_len);
                    memcpy(&tcp_app_info_buffer[tcp_app_info_len], rxbuf, copy_len);
                    tcp_app_info_len += copy_len;
                } else {
                    for (int i = 0; i < len; i++) {
                        if (rxbuf[i] == 0x04 && i + 1 < len && rxbuf[i + 1] == 0x01) {
                            tcp_app_info_len = (uint16_t)(len - i);
                            if (tcp_app_info_len > sizeof(tcp_app_info_buffer)) {
                                tcp_app_info_len = sizeof(tcp_app_info_buffer);
                            }
                            memcpy(tcp_app_info_buffer, &rxbuf[i], tcp_app_info_len);
                            break;
                        }
                    }
                }

                if (tcp_app_info_len > 0) {
                    if (parse_app_info(tcp_app_info_buffer, tcp_app_info_len)) {
                        tcp_app_info_len = 0;
                    }
                }
            } else if (len == 0) {
                ESP_LOGW(TAG, "TCP client disconnected");
                break;
            } else {
                ESP_LOGE(TAG, "TCP recv() error, errno=%d", errno);
                break;
            }
        }
        close(sock);
        tcp_client_sock = -1;
        tcp_connected = false;
        app_info_received = false;
        app_supports_all = true;
        app_supported_button_count = 0;
        memset(app_supported_buttons, 0, sizeof(app_supported_buttons));
        update_connection_led();
        ESP_LOGI(TAG, "TCP connection closed");
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data) {

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    }

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (improv_wifi_connecting) {
            xEventGroupSetBits(wifi_event_group, WIFI_EVENT_DISCONNECTED_BIT);
        } else {
            ESP_LOGW(TAG, "WiFi disconnected - reconnecting");
            esp_wifi_connect();
        }
    }

    if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "WiFi connected, IP=" IPSTR, IP2STR(&event->ip_info.ip));
        if (improv_wifi_connecting) {
            xEventGroupSetBits(wifi_event_group, WIFI_EVENT_GOT_IP_BIT);
        }
        if (!mdns_started) {
            mdns_init_obc();
            mdns_started = true;
        }
        if (!tcp_started) {
            if (xTaskCreate(tcp_server_task, "tcp_server_task", 4096, NULL, 5, NULL) == pdPASS) {
                tcp_started = true;
            }
            else {
                ESP_LOGE(TAG, "tcp_server_task create failed");
            }
        }
    }
}

static void wifi_init(void) {

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));
    wifi_config_t wifi_config;
    ESP_ERROR_CHECK(wifi_config_load(&wifi_config));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_FLASH));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
}

static void gatt_register_cb(struct ble_gatt_register_ctxt *ctxt, void *arg) {

    char uuid_str[BLE_UUID_STR_LEN];
    switch (ctxt->op) {
        case BLE_GATT_REGISTER_OP_SVC:
            ESP_LOGI(TAG, "REGISTER SVC: handle=%d uuid=%s", ctxt->svc.handle, ble_uuid_to_str(ctxt->svc.svc_def->uuid, uuid_str));
        break;
        case BLE_GATT_REGISTER_OP_CHR:
            ESP_LOGI(TAG, "REGISTER CHR: def_handle=%d val_handle=%d uuid=%s", ctxt->chr.def_handle, ctxt->chr.val_handle, ble_uuid_to_str(ctxt->chr.chr_def->uuid, uuid_str));
        break;
        case BLE_GATT_REGISTER_OP_DSC:
            ESP_LOGI(TAG, "REGISTER DSC: handle=%d uuid=%s", ctxt->dsc.handle, ble_uuid_to_str(ctxt->dsc.dsc_def->uuid, uuid_str));
        break;
    default:
        break;
    }
}    
/* ------------------------------------------------------------------ */
/* GATT access callback                                                */
/* ------------------------------------------------------------------ */

static int gatt_access_cb(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg) {

    ESP_LOGI(TAG, "GATT access: conn=%u attr=%u op=%d", conn_handle, attr_handle, ctxt->op);

    if (ctxt->chr != NULL &&
        (ble_uuid_cmp(ctxt->chr->uuid, &improv_state_uuid.u) == 0 ||
         ble_uuid_cmp(ctxt->chr->uuid, &improv_error_uuid.u) == 0 ||
         ble_uuid_cmp(ctxt->chr->uuid, &improv_rpc_command_uuid.u) == 0 ||
         ble_uuid_cmp(ctxt->chr->uuid, &improv_rpc_result_uuid.u) == 0 ||
         ble_uuid_cmp(ctxt->chr->uuid, &improv_capabilities_uuid.u) == 0)) {
        improv_conn_handle = conn_handle;
    }

    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {

        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);

        uint8_t buf[IMPROV_RPC_BUFFER_SIZE];
        if (len > sizeof(buf)) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }

        int rc = ble_hs_mbuf_to_flat(
            ctxt->om, buf, sizeof(buf), NULL
        );

        if (rc != 0) {
            return BLE_ATT_ERR_UNLIKELY;
        }

        ESP_LOGW(TAG, "GATT WRITE: attr=%u len=%u",
                attr_handle, len);

        if (ctxt->chr != NULL &&
            ble_uuid_cmp(ctxt->chr->uuid, &improv_rpc_command_uuid.u) == 0) {
            improv_handle_rpc_chunk(conn_handle, buf, len);
            return 0;
        }

        ESP_LOG_BUFFER_HEX_LEVEL(TAG, buf, len, ESP_LOG_WARN);

        if (ctxt->chr != NULL &&
            ble_uuid_cmp(ctxt->chr->uuid, &obc_app_info_uuid.u) == 0 &&
            len > 0 &&
            buf[0] == 0x04) {
            current_conn_handle = conn_handle;
            parse_app_info(buf, len);
        } else if (ctxt->chr != NULL &&
                   (ble_uuid_cmp(ctxt->chr->uuid, &obc_haptic_uuid.u) == 0 ||
                    ble_uuid_cmp(ctxt->chr->uuid, &obc_app_info_uuid.u) == 0)) {
            current_conn_handle = conn_handle;
        }

        return 0;
    }

        // uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        // ESP_LOGI(TAG, "GATT WRITE ACCEPTED: conn=%u attr=%u len=%u", conn_handle, attr_handle, len);
        // return 0;
    // }

    if (ctxt->chr != NULL) {
        if (ble_uuid_cmp(ctxt->chr->uuid, &improv_state_uuid.u) == 0) {
            return os_mbuf_append(ctxt->om, &improv_state, sizeof(improv_state)) == 0
                       ? 0
                       : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (ble_uuid_cmp(ctxt->chr->uuid, &improv_error_uuid.u) == 0) {
            return os_mbuf_append(ctxt->om, &improv_error, sizeof(improv_error)) == 0
                       ? 0
                       : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (ble_uuid_cmp(ctxt->chr->uuid, &improv_rpc_result_uuid.u) == 0) {
            if (improv_rpc_result_len == 0) {
                return 0;
            }
            return os_mbuf_append(ctxt->om, improv_rpc_result, improv_rpc_result_len) == 0
                       ? 0
                       : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (ble_uuid_cmp(ctxt->chr->uuid, &improv_capabilities_uuid.u) == 0) {
            return os_mbuf_append(
                       ctxt->om, &improv_capabilities, sizeof(improv_capabilities)) == 0
                       ? 0
                       : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        /* ---------------------------------------------------------- */
        /* OpenBikeControl - Button State                             */
        /* ---------------------------------------------------------- */
        if (ble_uuid_cmp(ctxt->chr->uuid, &obc_button_uuid.u) == 0) {
            if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
                current_conn_handle = conn_handle;
                int rc = os_mbuf_append(ctxt->om, button_state, sizeof(button_state));
                return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
            }
        }
        /* ---------------------------------------------------------- */
        /* OpenBikeControl - Haptic                                   */
        /* ---------------------------------------------------------- */
        if (ble_uuid_cmp(ctxt->chr->uuid, &obc_haptic_uuid.u) == 0) {
            if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
                ESP_LOGI(TAG, "Haptic write received (%d bytes)", OS_MBUF_PKTLEN(ctxt->om));
                return 0;
            }
        }
        /* ---------------------------------------------------------- */
        /* OpenBikeControl - App Information                          */
        /* ---------------------------------------------------------- */
        if (ble_uuid_cmp(ctxt->chr->uuid, &obc_app_info_uuid.u) == 0) {
            if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
                ESP_LOGI(TAG, "App info write received (%d bytes)", OS_MBUF_PKTLEN(ctxt->om));
                return 0;
            }
        }
        /* ---------------------------------------------------------- */
        /* Device Information - Model Number                          */
        /* ---------------------------------------------------------- */
        if (ble_uuid_cmp(ctxt->chr->uuid, &dis_model_uuid.u) == 0) {
            return os_mbuf_append(ctxt->om, dis_model, strlen(dis_model)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        /* ---------------------------------------------------------- */
        /* Device Information - Serial Number                         */
        /* ---------------------------------------------------------- */
        if (ble_uuid_cmp(ctxt->chr->uuid, &dis_serial_uuid.u) == 0) {
            return os_mbuf_append(ctxt->om, dis_serial, strlen(dis_serial)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        /* ---------------------------------------------------------- */
        /* Device Information - Firmware Revision                     */
        /* ---------------------------------------------------------- */
        if (ble_uuid_cmp(ctxt->chr->uuid, &dis_firmware_uuid.u) == 0) {
            return os_mbuf_append(ctxt->om, dis_firmware, strlen(dis_firmware)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        /* ---------------------------------------------------------- */
        /* Device Information - Hardware Revision                     */
        /* ---------------------------------------------------------- */
        if (ble_uuid_cmp(ctxt->chr->uuid, &dis_hardware_uuid.u) == 0) {
            return os_mbuf_append(ctxt->om, dis_hardware, strlen(dis_hardware)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        /* ---------------------------------------------------------- */
        /* Device Information - Manufacturer Name                     */
        /* ---------------------------------------------------------- */
        if (ble_uuid_cmp(ctxt->chr->uuid, &dis_manufacturer_uuid.u) == 0) {

            return os_mbuf_append(ctxt->om, dis_manufacturer, strlen(dis_manufacturer)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
    }

    (void)conn_handle;
    (void)attr_handle;
    (void)arg;
    ESP_LOGE(TAG, "GATT UNLIKELY ERROR: conn=%u attr=%u op=%d", conn_handle, attr_handle, ctxt->op);
    return BLE_ATT_ERR_UNLIKELY;
}

/* ------------------------------------------------------------------ */
/* GATT service table                                                   */
/* ------------------------------------------------------------------ */

static const struct ble_gatt_svc_def gatt_svr_svcs[] = {
    /* ================================================================ */
    /* OpenBikeControl Service                                         */
    /* ================================================================ */
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &obc_service_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &obc_button_uuid.u,
                .access_cb = gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ |
                         BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &button_state_handle,
            },
            {
                .uuid = &obc_haptic_uuid.u,
                .access_cb = gatt_access_cb,

                .flags = BLE_GATT_CHR_F_WRITE |
                         BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = &obc_app_info_uuid.u,
                .access_cb = gatt_access_cb,

                .flags = BLE_GATT_CHR_F_WRITE |
                         BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            { 0 }
        },
    },
    /* ================================================================ */
    /* Device Information Service                                      */
    /* ================================================================ */
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &dis_service_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                /* Model Number String - 0x2A24 */
                .uuid = &dis_model_uuid.u,
                .access_cb = gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ,
            },
            {
                /* Serial Number String - 0x2A25 */
                .uuid = &dis_serial_uuid.u,
                .access_cb = gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ,
            },
            {
                /* Firmware Revision String - 0x2A26 */
                .uuid = &dis_firmware_uuid.u,
                .access_cb = gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ,
            },
            {
                /* Hardware Revision String - 0x2A27 */
                .uuid = &dis_hardware_uuid.u,
                .access_cb = gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ,
            },
            {
                /* Manufacturer Name String - 0x2A29 */
                .uuid = &dis_manufacturer_uuid.u,
                .access_cb = gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ,
            },
            { 0 }
        },
    },
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &improv_service_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &improv_state_uuid.u,
                .access_cb = gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &improv_state_handle,
            },
            {
                .uuid = &improv_error_uuid.u,
                .access_cb = gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &improv_error_handle,
            },
            {
                .uuid = &improv_rpc_command_uuid.u,
                .access_cb = gatt_access_cb,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = &improv_rpc_result_uuid.u,
                .access_cb = gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &improv_rpc_result_handle,
            },
            {
                .uuid = &improv_capabilities_uuid.u,
                .access_cb = gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ,
                .val_handle = &improv_capabilities_handle,
            },
            { 0 }
        },
    },
    /* End of services */
    { 0 }
};

static void send_button(uint8_t button_id, uint8_t state) {
    button_state[0] = MSG_BUTTON_STATE;
    button_state[1] = button_id;
    button_state[2] = state;
    if (current_conn_handle == BLE_HS_CONN_HANDLE_NONE)
        return;
    if (!notify_enabled)
        return;
    struct os_mbuf *om = ble_hs_mbuf_from_flat(button_state, sizeof(button_state));
    if (om != NULL) {
        int rc = ble_gatts_notify_custom(current_conn_handle, button_state_handle, om);
        ESP_LOGI(TAG,"NOTIFY_CUSTOM: conn=%d attr=%d rc=%d", current_conn_handle, button_state_handle, rc);
    }
}

static void send_shift(uint8_t shift_id) {
    if (!app_supports_button(shift_id)) {
        ESP_LOGI(TAG, "BUTTON SKIPPED: app does not advertise 0x%02X", shift_id);
        return;
    }

    /* Send BLE button event */
    send_button(shift_id, 0x01);
    /* Short separation between press and release. */
    vTaskDelay(pdMS_TO_TICKS(BUTTON_RELEASE_MS));
    /* Release */
    send_button(shift_id, 0x00);
    /* Send TCP button event */
    tcp_send_button(shift_id, 0x01);
    vTaskDelay(pdMS_TO_TICKS(BUTTON_RELEASE_MS));
    tcp_send_button(shift_id, 0x00);    
}
/* ------------------------------------------------------------------ */
/* GAP / advertising                                                    */
/* ------------------------------------------------------------------ */
static void start_advertising(void);
static void start_click_scan(void);

static const ble_uuid16_t click_service_uuid =
    BLE_UUID16_INIT(0xFC82);

static int click_chr_cb(
    uint16_t conn_handle,
    const struct ble_gatt_error *error,
    const struct ble_gatt_chr *chr,
    void *arg);
    
static int click_service_cb(
    uint16_t conn_handle,
    const struct ble_gatt_error *error,
    const struct ble_gatt_svc *service,
    void *arg) {
    if (error->status == 0 && service != NULL) {

        ESP_LOGW(TAG,
            "[CLICK] FC82 FOUND! start=%u end=%u",
            service->start_handle,
            service->end_handle);
            int rc = ble_gattc_disc_all_chrs(
                conn_handle,
                service->start_handle,
                service->end_handle,
                click_chr_cb,
                NULL
            );

            ESP_LOGW(TAG,
                "[CLICK] Characteristic discovery started rc=%d",
                rc);            

    } else if (error->status == BLE_HS_EDONE) {

        ESP_LOGW(TAG,
            "[CLICK] Service discovery completed");

    } else {

        ESP_LOGE(TAG,
            "[CLICK] Service discovery status=%d",
            error->status);
    }

    return 0;
}

static int click_meas_cccd_cb(
    uint16_t conn_handle,
    const struct ble_gatt_error *error,
    struct ble_gatt_attr *attr,
    void *arg) {
    ESP_LOGW(TAG,
        "[CLICK] Measurement CCCD status=%d",
        error->status);

    return 0;
}

static int click_cccd_write_cb(
    uint16_t conn_handle,
    const struct ble_gatt_error *error,
    struct ble_gatt_attr *attr,
    void *arg)
{
    ESP_LOGW(TAG,
        "[CLICK] Response CCCD write status=%d",
        error->status);

    if (error->status == 0) {

        // Dopiero po włączeniu Indicate wysyłamy RideOn.
        const char rideon[] = "RideOn";

        int rc = ble_gattc_write_no_rsp_flat(
            conn_handle,
            click_ctrl_handle,
            rideon,
            strlen(rideon)
        );

        ESP_LOGW(TAG,
            "[CLICK] RideOn sent rc=%d", rc);
    }

    return 0;
}

static int click_dsc_cb(
    uint16_t conn_handle,
    const struct ble_gatt_error *error,
    uint16_t chr_val_handle,
    const struct ble_gatt_dsc *dsc,
    void *arg)
{
    if (error->status == 0 && dsc != NULL) {
        char uuid_str[BLE_UUID_STR_LEN];

        ESP_LOGW(TAG,
            "[CLICK] DSC chr=%u handle=%u uuid=%s",
            chr_val_handle,
            dsc->handle,
            ble_uuid_to_str(&dsc->uuid.u, uuid_str));

    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGW(TAG, "[CLICK] Descriptor discovery completed");
        // Enable Indications: 0x0002
        const uint8_t enable_indications[2] = {0x02, 0x00};

        int rc = ble_gattc_write_flat(
            conn_handle,
            33,
            enable_indications,
            sizeof(enable_indications),
            click_cccd_write_cb,
            NULL
        );
        ESP_LOGW(TAG,
            "[CLICK] Enable Response Indicate rc=%d", rc);
    } else {
        ESP_LOGE(TAG,
            "[CLICK] Descriptor discovery error=%d",
            error->status);
    }

    return 0;
}

static int click_chr_cb(
    uint16_t conn_handle,
    const struct ble_gatt_error *error,
    const struct ble_gatt_chr *chr,
    void *arg) {
    if (error->status == 0 && chr != NULL) {

        char uuid_str[BLE_UUID_STR_LEN];

        if (chr->val_handle == 30) {
            click_ctrl_handle = chr->val_handle;

            ESP_LOGW(TAG,
                "[CLICK] Control Point handle=%u",
                click_ctrl_handle);
        }
        ESP_LOGW(TAG,
            "[CLICK] CHR def=%u val=%u props=0x%02X uuid=%s",
            chr->def_handle,
            chr->val_handle,
            chr->properties,
            ble_uuid_to_str(&chr->uuid.u, uuid_str));

    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGW(TAG, "[CLICK] Characteristics discovery completed");
        if (click_ctrl_handle != 0) {
            int rc = ble_gattc_disc_all_dscs(
                click_conn_handle,
                32,
                33,
                click_dsc_cb,
                NULL
            );

            ESP_LOGW(TAG,
                "[CLICK] Response descriptor discovery rc=%d",
                rc);


            // const char rideon[] = "RideOn";
            // int rc = ble_gattc_write_no_rsp_flat(
            //     click_conn_handle,
            //     click_ctrl_handle,
            //     rideon,
            //     strlen(rideon)
            // );
            // ESP_LOGW(TAG, "[CLICK] RideOn sent rc=%d", rc);
        }
    } else {
        ESP_LOGE(TAG, "[CLICK] Characteristics discovery error=%d", error->status);
    }

    return 0;
}

static void click_flash_led(void)
{
    click_led_flash_start = xTaskGetTickCount();
    click_led_flash = true;
}

static uint32_t click_previous_map = 0xFFFFFFFF;
static bool click_button_state_initialized = false;

static void send_shift(uint8_t shift_id);

static void click_decode_buttons(const uint8_t *buf, uint16_t len) {
    if (len != 7 || buf[0] != 0x23 || buf[1] != 0x08)
        return;

    // Protobuf varint, ButtonMap
    uint32_t map = 0;

    for (int i = 0; i < 5; i++) {
        map |= (uint32_t)(buf[i + 2] & 0x7F) << (7 * i);
    }

    if (!click_button_state_initialized) {
        click_previous_map = 0xFFFFFFFF;
        click_button_state_initialized = true;
        ESP_LOGW(TAG, "[CLICK] Initial button state assumed released");
    }

    if (map == click_previous_map)
        return;

    uint32_t newly_pressed = click_previous_map & ~map;
    uint32_t newly_released = ~click_previous_map & map;
    if (newly_pressed != 0) {
        click_flash_led();
    }
    // Zwift Click RIGHT
    // Z = GEAR UP   (0x80)
    // A = GEAR DOWN (0x10)

    if (newly_pressed & 0x00000080UL) {
        uint8_t shift = SHIFT_UP;
        ESP_LOGW(TAG, "[CLICK] Z -> GEAR UP");
        if (click_shift_queue) {
            xQueueSend(click_shift_queue, &shift, 0);
        }
    }
    if (newly_pressed & 0x00000010UL) {
        uint8_t shift = SHIFT_DOWN;
        ESP_LOGW(TAG, "[CLICK] A -> GEAR DOWN");
        if (click_shift_queue) {
            xQueueSend(click_shift_queue, &shift, 0);
        }
    }
    // Y -> 
    if (newly_pressed & 0x00000040UL) {
        uint8_t shift = SHIFT_TURN_LEFT; 
        ESP_LOGW(TAG, "[CLICK] Y -> DIFFICULTY UP/TURN LEFT");
        if (click_shift_queue) {
            xQueueSend(click_shift_queue, &shift, 0);        
        }
    }

    // B -> 
    if (newly_pressed & 0x00000020UL) {
        uint8_t shift = SHIFT_TURN_RIGHT; //SHIFT_DIFFICULTY_DOWN;
        ESP_LOGW(TAG, "[CLICK] B -> DIFFICULTY DOWN/TURN RIGHT");
        if (click_shift_queue) {
            xQueueSend(click_shift_queue, &shift, 0);
        }
    }

    // + -> 
    if (newly_pressed & 0x00001000UL) {
        uint8_t shift = SHIFT_CHANGE_CAMERA;
        ESP_LOGW(TAG, "[CLICK] + -> CAMERA");
        if (click_shift_queue) {
            xQueueSend(click_shift_queue, &shift, 0);
        }
    }

    ESP_LOGW(TAG,
        "[CLICK] MAP=%08lX PRESSED=%08lX RELEASED=%08lX",
        (unsigned long)map,
        (unsigned long)newly_pressed,
        (unsigned long)newly_released);

    click_previous_map = map;
}

static void peripheral_connection_add(uint16_t conn_handle)
{
    for (size_t i = 0; i < sizeof(peripheral_conn_handles) / sizeof(peripheral_conn_handles[0]); i++) {
        if (peripheral_conn_handles[i] == conn_handle) {
            return;
        }
    }

    for (size_t i = 0; i < sizeof(peripheral_conn_handles) / sizeof(peripheral_conn_handles[0]); i++) {
        if (peripheral_conn_handles[i] == BLE_HS_CONN_HANDLE_NONE) {
            peripheral_conn_handles[i] = conn_handle;
            peripheral_conn_count++;
            return;
        }
    }

    ESP_LOGE(TAG, "[BLE] Peripheral connection tracking is full");
}

static bool peripheral_connection_remove(uint16_t conn_handle)
{
    for (size_t i = 0; i < sizeof(peripheral_conn_handles) / sizeof(peripheral_conn_handles[0]); i++) {
        if (peripheral_conn_handles[i] == conn_handle) {
            peripheral_conn_handles[i] = BLE_HS_CONN_HANDLE_NONE;
            if (peripheral_conn_count > 0) {
                peripheral_conn_count--;
            }
            return true;
        }
    }
    return false;
}

static bool ble_connection_slot_available(void)
{
    uint8_t active_connections = peripheral_conn_count + (click_connected ? 1 : 0);
    return active_connections < BLE_MAX_CONNECTIONS;
}

static void click_led_task(void *arg)
{
    bool flashing = false;

    while (1) {
        if (click_led_flash) {
            click_led_flash = false;
            flashing = true;
            led_strip_set_pixel(led_strip, 0, 0, 0, 30);
            led_strip_refresh(led_strip);
        }
        if (flashing &&
            (xTaskGetTickCount() - click_led_flash_start) >=
                pdMS_TO_TICKS(CLICK_FLASH_MS)) {
            flashing = false;
            update_connection_led();
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static int gap_event_handler(struct ble_gap_event *event, void *arg) {

    (void)arg;

    ESP_LOGI(TAG, "GAP event: type=%d", event->type);
    switch (event->type) {
        case BLE_GAP_EVENT_NOTIFY_RX: 
            if (event->notify_rx.conn_handle != click_conn_handle)
                return 0;
            uint16_t len = OS_MBUF_PKTLEN(event->notify_rx.om);

            uint8_t buf[128];

            if (len > sizeof(buf))
                return 0;
            int rc = ble_hs_mbuf_to_flat(
                event->notify_rx.om,
                buf,
                sizeof(buf),
                NULL
            );
            if (event->notify_rx.attr_handle == 27) {
                click_decode_buttons(buf, len);
            }
            if (rc != 0)
                return 0;
            if (event->notify_rx.attr_handle == 32 &&
                len == 6 &&
                memcmp(buf, "RideOn", 6) == 0) {
                ESP_LOGW(TAG, "[CLICK] Handshake confirmed!");

                const uint8_t enable_notify[2] = {0x01, 0x00};

                rc = ble_gattc_write_flat(
                    click_conn_handle,
                    28,
                    enable_notify,
                    sizeof(enable_notify),
                    click_meas_cccd_cb,
                    NULL
                );

                ESP_LOGW(TAG,
                    "[CLICK] Enable Measurement Notify rc=%d",
                    rc);
                return 0;
            }            
            ESP_LOGW(TAG,
                "[CLICK] RX attr=%u indication=%d len=%u",
                event->notify_rx.attr_handle,
                event->notify_rx.indication,
                len);
            ESP_LOG_BUFFER_HEX_LEVEL(
                TAG,
                buf,
                len,
                ESP_LOG_WARN
            );
            return 0;
        case BLE_GAP_EVENT_NOTIFY_TX:
            ESP_LOGI(TAG, "NOTIFY_TX: conn=%d attr=%d status=%d indication=%d",
                    event->notify_tx.conn_handle,
                    event->notify_tx.attr_handle,
                    event->notify_tx.status,
                    event->notify_tx.indication);
        return 0;
        case BLE_GAP_EVENT_CONNECT: 
            struct ble_gap_conn_desc desc;
            if (event->connect.status == 0) {
                if (ble_gap_conn_find(event->connect.conn_handle, &desc) == 0) {
                    if (desc.role == BLE_GAP_ROLE_MASTER) {
                        // Click
                        click_conn_handle = event->connect.conn_handle;
                        click_connected = true;
                        click_button_state_initialized = false;
                        int rc = ble_gattc_disc_svc_by_uuid(
                            click_conn_handle,
                            &click_service_uuid.u,
                            click_service_cb,
                            NULL
                        );
                        ESP_LOGW(TAG,
                            "[CLICK] GATT discovery started rc=%d",
                            rc);                        
                        ESP_LOGW(TAG,
                            "[CLICK] CONNECTED! handle=%u",
                            click_conn_handle);                        
                        if (ble_connection_slot_available() && !ble_gap_adv_active()) {
                            start_advertising();
                        }
                    } else {
                        peripheral_connection_add(event->connect.conn_handle);
                        ble_connected = true;
                        ESP_LOGI(TAG,
                            "[BLE] Peripheral client connected, handle=%u",
                            event->connect.conn_handle);
                        update_connection_led();
                        if (ble_connection_slot_available() && !ble_gap_adv_active()) {
                            start_advertising();
                        }
                    }
                }

            } else {
                ESP_LOGW(TAG,
                    "BLE connection failed, status=%d",
                    event->connect.status);
                if (ble_connection_slot_available() && !ble_gap_adv_active()) {
                    start_advertising();
                }
            }
        return 0;
        case BLE_GAP_EVENT_DISCONNECT: 

            uint16_t handle = event->disconnect.conn.conn_handle;

            // Zwift Click (BLE Central)
            if (handle == click_conn_handle) {
                ESP_LOGW(TAG,
                    "[CLICK] DISCONNECTED reason=%d",
                    event->disconnect.reason);
                click_connected = false;
                click_conn_handle = BLE_HS_CONN_HANDLE_NONE;
                click_button_state_initialized = false;
                if (ble_connection_slot_available() && !ble_gap_adv_active()) {
                    start_advertising();
                }

                return 0;
            }

            if (handle == current_conn_handle) {
                ESP_LOGW(TAG,
                    "[OBC] BLE disconnected reason=%d",
                    event->disconnect.reason);
                notify_enabled = false;
                current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
                app_info_received = false;
                app_supports_all = true;
                app_supported_button_count = 0;
                memset(app_supported_buttons, 0, sizeof(app_supported_buttons));
            }
            if (handle == improv_conn_handle) {
                improv_conn_handle = BLE_HS_CONN_HANDLE_NONE;
                improv_rpc_frame_len = 0;
                improv_rpc_frame_expected = 0;
                improv_rpc_owner_handle = BLE_HS_CONN_HANDLE_NONE;
            }

            if (peripheral_connection_remove(handle)) {
                ble_connected = peripheral_conn_count > 0;
                update_connection_led();
                if (ble_connection_slot_available() && !ble_gap_adv_active()) {
                    start_advertising();
                }
            } else {
                ESP_LOGW(TAG,
                    "Unknown BLE disconnect handle=%u reason=%d",
                    handle,
                    event->disconnect.reason);
            }

        return 0;
        case BLE_GAP_EVENT_ADV_COMPLETE:
            ESP_LOGI(TAG, "Advertising complete");
            if (ble_connection_slot_available() && !ble_gap_adv_active()) {
                start_advertising();
            }
        return 0;
        case BLE_GAP_EVENT_SUBSCRIBE:
            ESP_LOGI(TAG,
                "SUBSCRIBE: conn=%d attr=%d reason=%d prev_notify=%d cur_notify=%d",
                event->subscribe.conn_handle,
                event->subscribe.attr_handle,
                event->subscribe.reason,
                event->subscribe.prev_notify,
                event->subscribe.cur_notify);
            if (event->subscribe.attr_handle == button_state_handle) {
                current_conn_handle = event->subscribe.conn_handle;
                notify_enabled = event->subscribe.cur_notify;
                ESP_LOGI(TAG,"Button notifications %s", notify_enabled ? "ENABLED" : "DISABLED");
            }
            if (event->subscribe.attr_handle == improv_state_handle ||
                event->subscribe.attr_handle == improv_error_handle ||
                event->subscribe.attr_handle == improv_rpc_result_handle) {
                improv_conn_handle = event->subscribe.conn_handle;
            }
        return 0;
        case BLE_GAP_EVENT_MTU:
            ESP_LOGI(TAG, "MTU update: conn=%d mtu=%d",
                    event->mtu.conn_handle,
                    event->mtu.value);
        return 0;
        case BLE_GAP_EVENT_DISC: 
            struct ble_hs_adv_fields fields;
            ESP_LOGW(TAG,
                "[SCAN] RSSI=%d len=%d",
                event->disc.rssi,
                event->disc.length_data);
            
            ESP_LOG_BUFFER_HEX_LEVEL(
                TAG,
                event->disc.data,
                event->disc.length_data,
                ESP_LOG_WARN
            );
            rc = ble_hs_adv_parse_fields(
                &fields,
                event->disc.data,
                event->disc.length_data
            );

            if (rc != 0) return 0;

            if (fields.mfg_data != NULL &&
                fields.mfg_data_len >= 3) {

                uint16_t mfg_id =
                    fields.mfg_data[0] |
                    (fields.mfg_data[1] << 8);

                uint8_t device_id = fields.mfg_data[2];

                if (mfg_id == ZWIFT_MFG_ID) {

                    if (!click_found) {
                        click_addr = event->disc.addr;
                        click_found = true;

                        ESP_LOGW(TAG,
                            "[CLICK] RIGHT address saved, type=%u",
                            click_addr.type);

                        click_connect_pending = true;

                        int rc = ble_gap_disc_cancel();

                        ESP_LOGW(TAG,
                            "[CLICK] Scan cancel rc=%d", rc);
                    }                            
            
                    ESP_LOGW(TAG,
                        "[CLICK] FOUND device_id=%u RSSI=%d",
                        device_id,
                        event->disc.rssi);
                }
            }
        return 0;    
        case BLE_GAP_EVENT_DISC_COMPLETE:
            click_scan_started = false;
            ESP_LOGW(TAG,
                "[CLICK] Scan completed, reason=%d",
                event->disc_complete.reason);
        return 0;        
    default:
        return 0;
    }
}

static void click_task(void *arg) {
    while (1) {

        if (click_connect_pending && !click_connected) {

            if (!ble_gap_disc_active()) {

                click_connect_pending = false;
                click_scan_started = false;

                ESP_LOGW(TAG, "[CLICK] Connecting to RIGHT...");

                int rc = ble_gap_connect(
                    own_addr_type,
                    &click_addr,
                    10000,
                    NULL,
                    gap_event_handler,
                    NULL
                );

                ESP_LOGW(TAG,
                    "[CLICK] ble_gap_connect rc=%d", rc);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}


static void start_click_scan(void) {

    if (click_scan_started) return;

    struct ble_gap_disc_params params = {0};

    params.passive = 0;
    params.itvl = 0x0060;
    params.window = 0x0030;
    params.filter_duplicates = 1;

    int rc = ble_gap_disc(
        own_addr_type,
        BLE_HS_FOREVER,
        &params,
        gap_event_handler,
        NULL
    );

    if (rc == 0) {
        click_scan_started = true;
        ESP_LOGW(TAG, "[CLICK] Scanning started");
    } else {
        ESP_LOGE(TAG, "[CLICK] Scan failed rc=%d", rc);
    }
}

static void start_advertising(void) { 
    
    struct ble_gap_adv_params adv_params;
    struct ble_hs_adv_fields fields;
    struct ble_hs_adv_fields rsp_fields;
    static const uint8_t advertised_name[] = "ESP32 BikeControl";
    memset(&fields, 0, sizeof(fields));
    memset(&rsp_fields, 0, sizeof(rsp_fields));
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    rsp_fields.name = advertised_name;
    rsp_fields.name_len = sizeof(advertised_name) - 1;
    rsp_fields.name_is_complete = 1;

    if (advertising_improv) {
        improv_service_data[2] = improv_state;
        improv_service_data[3] = improv_capabilities;
        fields.uuids128 = &improv_service_uuid;
        fields.svc_data_uuid16 = improv_service_data;
        fields.svc_data_uuid16_len = sizeof(improv_service_data);
    } else {
        fields.uuids128 = &obc_service_uuid;
    }
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gap_adv_set_fields failed: rc=%d", rc);
        return;
    }
    rc = ble_gap_adv_rsp_set_fields(&rsp_fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gap_adv_rsp_set_fields failed: rc=%d", rc);
        return;
    }
    memset(&adv_params, 0, sizeof(adv_params));
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &adv_params, gap_event_handler, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gap_adv_start failed: rc=%d", rc);
    } else {
        ESP_LOGI(TAG, "[BLE] Advertising %s service",
                 advertising_improv ? "Improv" : "OpenBikeControl");
    }
}

static void improv_advertising_task(void *arg)
{
    (void)arg;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (!nimble_synced || !ble_connection_slot_available() ||
            !ble_gap_adv_active()) {
            continue;
        }

        int rc = ble_gap_adv_stop();
        if (rc != 0) {
            ESP_LOGW(TAG, "[BLE] Advertising rotation stop failed: rc=%d", rc);
            continue;
        }

        advertising_improv = !advertising_improv;
        if (ble_connection_slot_available() && !ble_gap_adv_active()) {
            start_advertising();
        }
    }
}
/* ------------------------------------------------------------------ */
/* NimBLE synchronization                                               */
/* ------------------------------------------------------------------ */
static void on_sync(void) {
    /*
     * Infer an address type that the controller can use for advertising.
     */
    int rc = ble_hs_id_infer_auto(0, &own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_hs_id_infer_auto failed: rc=%d", rc);
        return;
    }
    nimble_synced = true;
    start_advertising();
    start_click_scan();
}

static void on_reset(int reason) {
    ESP_LOGE(TAG, "NimBLE host reset, reason=%d", reason);
    nimble_synced = false;
    ble_connected = false;
    peripheral_conn_count = 0;
    current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    improv_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    for (size_t i = 0; i < sizeof(peripheral_conn_handles) / sizeof(peripheral_conn_handles[0]); i++) {
        peripheral_conn_handles[i] = BLE_HS_CONN_HANDLE_NONE;
    }
    update_connection_led();
}

static void nimble_host_task(void *param) {

    (void)param;
    ESP_LOGI(TAG, "NimBLE host task started");
    nimble_port_run();
    nimble_port_freertos_deinit();
    vTaskDelete(NULL);
}

/* ------------------------------------------------------------------ */
/* Button task                                                          */
/* ------------------------------------------------------------------ */
static void button_task(void *arg) {

    bool pressed = false;
    TickType_t press_start = 0;
    bool long_press_sent = false;
    bool very_long_press_sent = false;

    while (1) {
        improv_authorization_maybe_expire();

        int level = gpio_get_level(BOOT_GPIO);

        /* BOOT pressed */
        if (!pressed && level == 0) {
            vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));
            level = gpio_get_level(BOOT_GPIO);
            if (level == 0) {
                pressed = true;
                press_start = xTaskGetTickCount();
                long_press_sent = false;
                very_long_press_sent = false;
                ESP_LOGI(TAG, "BOOT pressed");
            }
        }
        if (pressed) {
            
            TickType_t elapsed = xTaskGetTickCount() - press_start;
            uint32_t elapsed_ms = pdTICKS_TO_MS(elapsed);

            // > VERY_LONG_PRESS_MS -> additional 2x SHIFT UP 
            if (elapsed_ms >= VERY_LONG_PRESS_MS && !very_long_press_sent) {
                send_shift(SHIFT_UP);
                vTaskDelay(pdMS_TO_TICKS(100));
                send_shift(SHIFT_UP);
                very_long_press_sent = true;
                ESP_LOGI(TAG, "BOOT held >%dms -> total 3x SHIFT UP", VERY_LONG_PRESS_MS);
            }

            // > LONG_PRESS_MS -> SHIFT UP 
            else if (elapsed_ms >= LONG_PRESS_MS && !long_press_sent) {
                send_shift(SHIFT_UP);
                long_press_sent = true;
                ESP_LOGI(TAG, "BOOT held >%dms -> SHIFT UP", LONG_PRESS_MS);
            }
            // Button released 
            if (level != 0) {
                pressed = false;
                // short click
                if (!long_press_sent &&
                    elapsed_ms < LONG_PRESS_MS) {
                    if (improv_state == IMPROV_STATE_AUTHORIZATION_REQUIRED) {
                        improv_set_state(IMPROV_STATE_AUTHORIZED);
                        ESP_LOGI(TAG, "[IMPROV] Authorized by BOOT button");
                    }
                    send_shift(SHIFT_DOWN);  //DOWN
                    ESP_LOGI(TAG, "BOOT held <%dms -> SHIFT DOWN", LONG_PRESS_MS);
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));
    }
}
/* ------------------------------------------------------------------ */
/* GATT init                                                            */
/* ------------------------------------------------------------------ */
static void gatt_svr_init(void) {

    int rc = ble_gatts_count_cfg(gatt_svr_svcs);
    if (rc != 0) {ESP_LOGE(TAG, "ble_gatts_count_cfg failed: rc=%d", rc);
        abort();
    }
    rc = ble_gatts_add_svcs(gatt_svr_svcs);
    if (rc != 0) {ESP_LOGE(TAG, "ble_gatts_add_svcs failed: rc=%d", rc);
        abort();
    }
}

static void click_shift_task(void *arg) {
    uint8_t shift;

    while (1) {
        if (xQueueReceive(click_shift_queue, &shift, portMAX_DELAY) == pdTRUE) {
            send_shift(shift);
        }
    }
}
/* ------------------------------------------------------------------ */
/* app_main                                                           */
/* ------------------------------------------------------------------ */
void app_main(void) {

    vTaskDelay(pdMS_TO_TICKS(1000));
    
    esp_log_level_set("*", ESP_LOG_ERROR);    //TAG
// ESP_LOG_NONE	Nic
// ESP_LOG_ERROR	Error
// ESP_LOG_WARN	Error, Warning
// ESP_LOG_INFO	Error, Warning, Info
// ESP_LOG_DEBUG	Wszystko powyżej + Debug
// ESP_LOG_VERBOSE	Wszystkie logi
    ESP_LOGE(TAG, "");
    ESP_LOGE(TAG, "====================================");
    ESP_LOGE(TAG, " ESP32 BikeControl");
    ESP_LOGE(TAG, " ESP-IDF + native NimBLE");
    ESP_LOGE(TAG, "====================================");
    ESP_LOGE(TAG, "FreeRTOS version: %s", tskKERNEL_VERSION_NUMBER);
    
    /* NVS is required by the Bluetooth stack. */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    ESP_LOGI(TAG, "NVS initialized");

    wifi_event_group = xEventGroupCreate();
    if (wifi_event_group == NULL) {
        ESP_LOGE(TAG, "[IMPROV] WiFi event group creation failed");
        abort();
    }

    improv_wifi_queue = xQueueCreate(1, sizeof(improv_wifi_credentials_t));
    if (improv_wifi_queue == NULL) {
        ESP_LOGE(TAG, "[IMPROV] WiFi credentials queue creation failed");
        abort();
    }
    if (xTaskCreate(improv_wifi_task, "improv_wifi", 4096, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "[IMPROV] WiFi task creation failed");
        abort();
    }

    wifi_init();
    /* BOOT button on ESP32-C6-DevKitC-1. */
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << BOOT_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&io));
#ifdef CONFIG_LED
    gpio_config_t led_io = {
        .pin_bit_mask = (1ULL << LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&led_io));
    gpio_set_level(LED_GPIO, 0);
#else
    init_status_led();
#endif
    if (xTaskCreate(
        click_led_task,
        "click_led",
        2048,
        NULL,
        4,
        NULL) != pdPASS) {
    ESP_LOGE(TAG, "[CLICK] LED task creation failed");}
    if (xTaskCreate(
            improv_advertising_task,
            "improv_adv",
            2048,
            NULL,
            4,
            NULL) != pdPASS) {
        ESP_LOGE(TAG, "[IMPROV] Advertising task creation failed");
        abort();
    }
    /*
     * IMPORTANT:
     * Initialize NimBLE BEFORE configuring GAP/GATT.
     */
    ESP_ERROR_CHECK(nimble_port_init());
    /*
     * GAP/GATT services.
     */
    ble_svc_gap_init();
    ble_svc_gatt_init();
    /*
     * Configure our OpenBikeControl GATT database.
     */
    gatt_svr_init();
    /*
     * Device name.
     */
    int rc = ble_svc_gap_device_name_set("ESP32 BikeControl");
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_svc_gap_device_name_set failed: rc=%d", rc);
    }
    /*
     * NimBLE host callbacks.
     */
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.gatts_register_cb = gatt_register_cb;
    /*
     * Start NimBLE host task.
     */
    nimble_port_freertos_init(nimble_host_task);
    /*
     * Start the physical BOOT button task.
     */

    rc =xTaskCreate(button_task, "button_task", 4096, NULL, 5, NULL);
    if (rc != pdPASS){
        ESP_LOGE(TAG, "button task create failed");
    }
    click_shift_queue = xQueueCreate(10, sizeof(uint8_t));

    if (click_shift_queue == NULL) {
        ESP_LOGE(TAG, "[CLICK] Shift queue creation failed");
    }    
    if (click_shift_queue != NULL) {
        if (xTaskCreate(
                click_shift_task,
                "click_shift",
                4096,
                NULL,
                5,
                NULL) != pdPASS) {

            ESP_LOGE(TAG, "[CLICK] Shift task creation failed");
        }
    }    
    if (xTaskCreate(click_task, "click_task", 4096,
                    NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "[CLICK] Task creation failed");
    }    
    else {
        ESP_LOGI(TAG, "[CLICK] Task created");
    }
}
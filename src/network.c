#include "app_shared.h"

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <errno.h>

#include "esp_log.h"
#include "esp_err.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "mdns.h"
#include "nvs_flash.h"
#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "wifi_credentials.h"

static QueueHandle_t improv_wifi_queue;
static EventGroupHandle_t wifi_event_group;
static volatile int tcp_client_sock = -1;
static volatile bool improv_wifi_connecting;
static bool mdns_started;
static bool tcp_started;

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

void tcp_send_button(uint8_t button_id, uint8_t state) {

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

bool parse_app_info(const uint8_t *buf, uint16_t len) {

    ESP_LOGI(TAG, "APP INFO received, len=%d", len);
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

bool app_supports_button(uint8_t button_id) {
    if (!app_info_received || app_supports_all) {
        return true;
    }
    return app_supported_buttons[button_id] != 0;
}

static void improv_notify(uint16_t attr_handle, const void *value, uint16_t len) {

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

void improv_set_state(uint8_t state) {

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

void improv_authorization_maybe_expire(void) {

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

static void improv_set_error(uint8_t error) {

    improv_error = error;
    improv_notify(improv_error_handle, &improv_error, sizeof(improv_error));
}

static void improv_set_success_result(void) {

    static const uint8_t result[] = {0x01, 0x00, 0x01};
    memcpy(improv_rpc_result, result, sizeof(result));
    improv_rpc_result_len = sizeof(result);
    improv_notify(improv_rpc_result_handle, improv_rpc_result, improv_rpc_result_len);
}

static esp_err_t wifi_config_set_credentials(
    wifi_config_t *config,
    const char *ssid,
    const char *password) {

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

static esp_err_t wifi_config_load(wifi_config_t *config) {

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

static esp_err_t wifi_credentials_save(const char *ssid, const char *password) {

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

static esp_err_t wifi_restore_config(wifi_config_t *config) {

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

static void improv_wifi_task(void *arg) {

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

static void improv_process_rpc(uint16_t conn_handle, const uint8_t *frame, uint16_t len) {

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

void improv_handle_rpc_chunk(uint16_t conn_handle, const uint8_t *chunk, uint16_t len) {
    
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

void network_init(void)
{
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
}


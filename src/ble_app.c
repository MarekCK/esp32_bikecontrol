#include "app_shared.h"

#include <string.h>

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
#include "freertos/task.h"

static volatile bool nimble_synced;
static bool advertising_improv;
static volatile uint8_t peripheral_conn_count;
static uint16_t peripheral_conn_handles[3] = {
    BLE_HS_CONN_HANDLE_NONE,
    BLE_HS_CONN_HANDLE_NONE,
    BLE_HS_CONN_HANDLE_NONE,
};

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

bool ble_connection_slot_available(void)
{
    uint8_t active_connections = peripheral_conn_count + click_connection_count();
    return active_connections < BLE_MAX_CONNECTIONS;
}

static int gap_event_handler(struct ble_gap_event *event, void *arg)
{
    (void)arg;

    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT: {
            struct ble_gap_conn_desc desc;
            if (event->connect.status == 0 &&
                ble_gap_conn_find(event->connect.conn_handle, &desc) == 0 &&
                desc.role == BLE_GAP_ROLE_SLAVE) {
                peripheral_connection_add(event->connect.conn_handle);
                ble_connected = peripheral_conn_count > 0;
                ESP_LOGI(TAG, "[BLE] Peripheral client connected, handle=%u",
                         event->connect.conn_handle);
                update_connection_led();
            } else if (event->connect.status != 0) {
                ESP_LOGW(TAG, "BLE peripheral connection failed, status=%d",
                         event->connect.status);
            }
            if (ble_connection_slot_available() && !ble_gap_adv_active()) {
                ble_start_advertising();
            }
            return 0;
        }
        case BLE_GAP_EVENT_DISCONNECT: {
            uint16_t handle = event->disconnect.conn.conn_handle;
            if (handle == current_conn_handle) {
                ESP_LOGW(TAG, "[OBC] BLE disconnected reason=%d",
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
                    ble_start_advertising();
                }
            }
            return 0;
        }
        case BLE_GAP_EVENT_ADV_COMPLETE:
            if (ble_connection_slot_available() && !ble_gap_adv_active()) {
                ble_start_advertising();
            }
            return 0;
        case BLE_GAP_EVENT_SUBSCRIBE:
            ESP_LOGI(TAG,
                     "SUBSCRIBE: conn=%d attr=%d reason=%d prev_notify=%d cur_notify=%d",
                     event->subscribe.conn_handle, event->subscribe.attr_handle,
                     event->subscribe.reason, event->subscribe.prev_notify,
                     event->subscribe.cur_notify);
ESP_LOGI(TAG,
         "SUBSCRIBE: conn=%d attr=%d button_handle=%d reason=%d notify=%d",
         event->subscribe.conn_handle,
         event->subscribe.attr_handle,
         button_state_handle,
         event->subscribe.reason,
         event->subscribe.cur_notify);

if (event->subscribe.attr_handle == button_state_handle) {
    current_conn_handle = event->subscribe.conn_handle;
    notify_enabled = event->subscribe.cur_notify;

    ESP_LOGI(TAG,
             "[OBC] Button State subscription: conn=%d notify=%d indicate=%d",
             event->subscribe.conn_handle,
             event->subscribe.cur_notify,
             event->subscribe.cur_indicate);
}         
            // if (event->subscribe.attr_handle == button_state_handle) {
            //     current_conn_handle = event->subscribe.conn_handle;
            //     notify_enabled = event->subscribe.cur_notify;
            //     ESP_LOGI(TAG, "Button notifications %s",
            //              notify_enabled ? "ENABLED" : "DISABLED");
            // }
             if (event->subscribe.attr_handle == improv_state_handle ||
                event->subscribe.attr_handle == improv_error_handle ||
                event->subscribe.attr_handle == improv_rpc_result_handle) {
                improv_conn_handle = event->subscribe.conn_handle;
            }
            return 0;
        case BLE_GAP_EVENT_NOTIFY_TX:
            ESP_LOGI(TAG, "NOTIFY_TX: conn=%d attr=%d status=%d indication=%d",
                     event->notify_tx.conn_handle, event->notify_tx.attr_handle,
                     event->notify_tx.status, event->notify_tx.indication);
            return 0;
        case BLE_GAP_EVENT_MTU:
            ESP_LOGI(TAG, "MTU update: conn=%d mtu=%d",
                     event->mtu.conn_handle, event->mtu.value);
            return 0;
        default:
            return 0;
    }
}

void ble_start_advertising(void) {
    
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

static void improv_advertising_task(void *arg) {
    
    (void)arg;
    uint8_t obc_advertising_seconds = 0;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (!nimble_synced || !ble_connection_slot_available() ||
            !ble_gap_adv_active()) {
            continue;
        }

        obc_advertising_seconds++;
        if ((!advertising_improv && obc_advertising_seconds < 5) ||
            (advertising_improv && obc_advertising_seconds < 1)) {
            continue;
        }
        obc_advertising_seconds = 0;

        int rc = ble_gap_adv_stop();
        if (rc != 0) {
            ESP_LOGW(TAG, "[BLE] Advertising rotation stop failed: rc=%d", rc);
            continue;
        }

        advertising_improv = !advertising_improv;
        if (ble_connection_slot_available() && !ble_gap_adv_active()) {
            ble_start_advertising();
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
    ble_start_advertising();
    click_controller_start_scan();
}

static void on_reset(int reason) {
    ESP_LOGE(TAG, "NimBLE host reset, reason=%d", reason);
    nimble_synced = false;
    click_controller_reset();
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


void ble_app_init(void) {

    if (xTaskCreate(improv_advertising_task, "improv_adv", 2048, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "[IMPROV] Advertising task creation failed");
        abort();
    }

    ESP_ERROR_CHECK(nimble_port_init());
    ble_svc_gap_init();
    ble_svc_gatt_init();
    obc_gatt_init();

    int rc = ble_svc_gap_device_name_set("ESP32 BikeControl");
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_svc_gap_device_name_set failed: rc=%d", rc);
    }

    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.gatts_register_cb = obc_gatt_register_cb;
    nimble_port_freertos_init(nimble_host_task);
}

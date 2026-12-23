#include "app_shared.h"

#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "nimble/ble.h"
#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_uuid.h"

const ble_uuid128_t obc_service_uuid =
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

const ble_uuid128_t improv_service_uuid =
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

uint16_t button_state_handle;
uint16_t current_conn_handle = BLE_HS_CONN_HANDLE_NONE;

static uint8_t button_state[3] = { MSG_BUTTON_STATE, 0x00, 0x00 };

bool notify_enabled = false;

static const char *dis_model = "ESP32-C3-BikeControl";
static const char *dis_serial = "98A3169EF04042";
static const char *dis_firmware = "1.0.0";
static const char *dis_hardware = "ESP32-C3-DevKitM-1";
static const char *dis_manufacturer = "OpenBikeControl";

void obc_gatt_register_cb(struct ble_gatt_register_ctxt *ctxt, void *arg) {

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

void send_shift(uint8_t shift_id) {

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

    if (shift_id == SHIFT_CHANGE_CAMERA) 
        tcp_send_button(shift_id, 0x03);    
    else
        tcp_send_button(shift_id, 0x01);
    vTaskDelay(pdMS_TO_TICKS(BUTTON_RELEASE_MS));
    tcp_send_button(shift_id, 0x00);    
}
void obc_gatt_init(void) {

    int rc = ble_gatts_count_cfg(gatt_svr_svcs);
    if (rc != 0) {ESP_LOGE(TAG, "ble_gatts_count_cfg failed: rc=%d", rc);
        abort();
    }
    rc = ble_gatts_add_svcs(gatt_svr_svcs);
    if (rc != 0) {ESP_LOGE(TAG, "ble_gatts_add_svcs failed: rc=%d", rc);
        abort();
    }
}


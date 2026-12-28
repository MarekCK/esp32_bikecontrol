#include "app_shared.h"

#include <string.h>

#include "esp_log.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "class/hid/hid_device.h"

#define CLICK_FLASH_MS 100

static bool click_scan_started;
static bool click_connect_pending;
static bool click_connect_in_progress;
// static bool workout_paused = false;
static uint8_t click_connect_index;

typedef struct {
    uint8_t device_id;
    const char *name;
    ble_addr_t addr;
    bool connecting;
    uint16_t conn_handle;
    uint16_t ctrl_handle;
    uint32_t previous_map;
    bool button_state_initialized;
} click_controller_t;

enum {
    CLICK_CONTROLLER_RIGHT,
    CLICK_CONTROLLER_LEFT,
    CLICK_CONTROLLER_COUNT,
};

static click_controller_t click_controllers[CLICK_CONTROLLER_COUNT] = {
    {
        .device_id = ZWIFT_DEVICE_RIGHT,
        .name = "RIGHT",
        .conn_handle = BLE_HS_CONN_HANDLE_NONE,
        .previous_map = UINT32_MAX,
    },
    {
        .device_id = ZWIFT_DEVICE_LEFT,
        .name = "LEFT",
        .conn_handle = BLE_HS_CONN_HANDLE_NONE,
        .previous_map = UINT32_MAX,
    },
};

static const ble_uuid16_t click_service_uuid =
    BLE_UUID16_INIT(0xFC82);

static click_controller_t *click_controller_for_device_id(uint8_t device_id) {
    for (size_t i = 0; i < CLICK_CONTROLLER_COUNT; i++) {
        if (click_controllers[i].device_id == device_id) {
            return &click_controllers[i];
        }
    }
    return NULL;
}

static click_controller_t *click_controller_for_conn_handle(uint16_t conn_handle) {
    for (size_t i = 0; i < CLICK_CONTROLLER_COUNT; i++) {
        if (click_controllers[i].conn_handle == conn_handle) {
            return &click_controllers[i];
        }
    }
    return NULL;
}

size_t click_connection_count(void) {
    size_t count = 0;
    for (size_t i = 0; i < CLICK_CONTROLLER_COUNT; i++) {
        if (click_controllers[i].conn_handle != BLE_HS_CONN_HANDLE_NONE) {
            count++;
        }
    }
    return count;
}

static bool click_controller_needs_connection(void) {
    for (size_t i = 0; i < CLICK_CONTROLLER_COUNT; i++) {
        if (click_controllers[i].conn_handle == BLE_HS_CONN_HANDLE_NONE &&
            !click_controllers[i].connecting) {
            return true;
        }
    }
    return false;
}

static void start_click_scan(void);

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
                arg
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
    void *arg) {

    click_controller_t *controller = arg;
    ESP_LOGW(TAG,
        "[CLICK] Response CCCD write status=%d",
        error->status);

    if (error->status == 0 && controller != NULL) {

        // Dopiero po włączeniu Indicate wysyłamy RideOn.
        const char rideon[] = "RideOn";

        int rc = ble_gattc_write_no_rsp_flat(
            conn_handle,
            controller->ctrl_handle,
            rideon,
            strlen(rideon)
        );

        ESP_LOGW(TAG,
            "[CLICK] %s RideOn sent rc=%d", controller->name, rc);
    }

    return 0;
}

static int click_dsc_cb(
    uint16_t conn_handle,
    const struct ble_gatt_error *error,
    uint16_t chr_val_handle,
    const struct ble_gatt_dsc *dsc,
    void *arg) {

    click_controller_t *controller = arg;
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
            controller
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
            click_controller_t *controller = arg;
            if (controller != NULL) {
                controller->ctrl_handle = chr->val_handle;
            }

            ESP_LOGW(TAG,
                "[CLICK] Control Point handle=%u",
                chr->val_handle);
        }
        ESP_LOGW(TAG,
            "[CLICK] CHR def=%u val=%u props=0x%02X uuid=%s",
            chr->def_handle,
            chr->val_handle,
            chr->properties,
            ble_uuid_to_str(&chr->uuid.u, uuid_str));

    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGW(TAG, "[CLICK] Characteristics discovery completed");
        click_controller_t *controller = arg;
        if (controller != NULL && controller->ctrl_handle != 0) {
            int rc = ble_gattc_disc_all_dscs(
                conn_handle,
                32,
                33,
                click_dsc_cb,
                controller
            );

            ESP_LOGW(TAG,
                "[CLICK] Response descriptor discovery rc=%d",
                rc);
            // const char rideon[] = "RideOn";
        }
    } else {
        ESP_LOGE(TAG, "[CLICK] Characteristics discovery error=%d", error->status);
    }

    return 0;
}

static void click_flash_led(void) {
    click_led_flash_start = xTaskGetTickCount();
    click_led_flash = true;
}

static void click_decode_buttons(
    click_controller_t *controller,
    const uint8_t *buf,
    uint16_t len) {

    if (len < 3 || buf[0] != 0x23 || buf[1] != 0x08)
        return;

    uint32_t map = 0;
    uint8_t shift_l = 0;
    bool map_parsed = false;
    for (uint16_t i = 2; i < len && shift_l < 35; i++) {
        uint8_t byte = buf[i];
        if (shift_l == 28 && (byte & 0xF0) != 0) {
            return;
        }
        map |= (uint32_t)(byte & 0x7F) << shift_l;
        if ((byte & 0x80) == 0) {
            map_parsed = true;
            break;
        }
        shift_l += 7;
    }
    if (!map_parsed) {
        return;
    }

    if (!controller->button_state_initialized) {
        controller->previous_map = UINT32_MAX;
        controller->button_state_initialized = true;
        ESP_LOGW(TAG, "[CLICK] %s initial button state assumed released",
                 controller->name);
    }

    if (map == controller->previous_map)
        return;

    uint32_t newly_pressed = controller->previous_map & ~map;
    uint32_t newly_released = ~controller->previous_map & map;
    if (newly_pressed != 0) {
        click_flash_led();
    }

    uint8_t cmd;
    if (controller->device_id == ZWIFT_DEVICE_LEFT) {
        //not in use
        if (newly_pressed & 0x00000001UL) {
            cmd = SHIFT_UP;
            ESP_LOGW(TAG, "[CLICK] LEFT arrow -> SHIFT UP");
            if (click_shift_queue) {
                xQueueSend(click_shift_queue, &cmd, 0);
            }
        }
        if (newly_pressed & 0x00000004UL) {
            cmd = SHIFT_DOWN;
            ESP_LOGW(TAG, "[CLICK] RIGHT arrow -> SHIFT DOWN");
            if (click_shift_queue) {
                xQueueSend(click_shift_queue, &cmd, 0);
            }
        }
        if (newly_pressed & 0x00000002UL) {
            cmd = SHIFT_TURN_LEFT;
            ESP_LOGW(TAG, "[CLICK] ^ -> TURN LEFT");
            if (click_shift_queue) {
                xQueueSend(click_shift_queue, &cmd, 0);
            }
        }
        if (newly_pressed & 0x00000008UL) {         
            cmd = SHIFT_TURN_RIGHT;
            ESP_LOGW(TAG, "[CLICK] DOWN arrow -> TURN RIGHT");
            if (click_shift_queue) {
                xQueueSend(click_shift_queue, &cmd, 0);
            }
        }
        if (newly_pressed & 0x00000100UL) {
            cmd = SHIFT_CHANGE_CAMERA;
            ESP_LOGW(TAG, "[CLICK] - -> CAMERA");
            if (click_shift_queue) {
                xQueueSend(click_shift_queue, &cmd, 0);
            }
        }
    } else {
        if (newly_pressed & 0x00000080UL) {
            if (tcp_connected) {
                cmd = SHIFT_UP;
                ESP_LOGW(TAG, "[CLICK] Z -> GEAR UP");
                if (click_shift_queue) {
                    xQueueSend(click_shift_queue, &cmd, 0);
                }
            }
            else {
                usb_hid_queue_key(HID_KEY_K);
            }
        }
        if (newly_pressed & 0x00000010UL) {
            if(tcp_connected) {
                cmd = SHIFT_DOWN;
                ESP_LOGW(TAG, "[CLICK] A -> GEAR DOWN");
                if (click_shift_queue) {
                    xQueueSend(click_shift_queue, &cmd, 0);
                }
            }
            else {
                usb_hid_queue_key(HID_KEY_I);
            }
        }
        if (newly_pressed & 0x00000040UL) {
                ESP_LOGW(TAG, "[CLICK] Y ");
                usb_hid_queue_key(HID_KEY_A);

            // cmd = SHIFT_DIFFICULTY_UP; //NAV_LEFT; //SHIFT_TURN_LEFT;
            // ESP_LOGW(TAG, "[CLICK] Y -> DIFFICULTY UP/ LEFT");
            // if (click_shift_queue) {
            //     xQueueSend(click_shift_queue, &cmd, 0);
            // }
            // cmd = SHIFT_CHANGE_CAMERA;
            // if (click_shift_queue) {
            //     xQueueSend(click_shift_queue, &cmd, 0);
            // }
        }
        if (newly_pressed & 0x00000020UL) {
                ESP_LOGW(TAG, "[CLICK] B ");
                usb_hid_queue_key(HID_KEY_D);

            // cmd = SHIFT_DIFFICULTY_DOWN; //NAV_RIGHT; //SHIFT_TURN_RIGHT;
            // ESP_LOGW(TAG, "[CLICK] B -> DIFFICULTY DOWN/TURN RIGHT");
            // if (click_shift_queue) {
            //     xQueueSend(click_shift_queue, &cmd, 0);
            // }
            // cmd = SHIFT_TURN_RIGHT;
            // if (click_shift_queue) {
            //     xQueueSend(click_shift_queue, &cmd, 0);
            // }
        }
        if (newly_pressed & 0x00001000UL) {
                ESP_LOGW(TAG, "[CLICK] + -> gestures");
                usb_hid_queue_key(HID_KEY_7);

            // if(!workout_paused) {
            //     workout_paused = true;
            //     cmd = PAUSE_WORKOUT;
            // }
            // else {
            //     workout_paused = false;
            //     cmd = RESUME_WORKOUT;
            // }
            // ESP_LOGW(TAG, "[CLICK] + -> PAUSE");
            // if (click_shift_queue) {
            //     xQueueSend(click_shift_queue, &cmd, 0);
            //     }
        }
    }

    ESP_LOGW(TAG,
        "[CLICK] %s MAP=%08lX PRESSED=%08lX RELEASED=%08lX",
        controller->name,
        (unsigned long)map,
        (unsigned long)newly_pressed,
        (unsigned long)newly_released);

    controller->previous_map = map;
}

int click_gap_event_handler(struct ble_gap_event *event, void *arg) {

    (void)arg;

    switch (event->type) {
        case BLE_GAP_EVENT_NOTIFY_RX: {
            click_controller_t *controller =
                click_controller_for_conn_handle(event->notify_rx.conn_handle);
            if (controller == NULL) {
                return 0;
            }

            uint16_t len = OS_MBUF_PKTLEN(event->notify_rx.om);
            uint8_t buf[128];
            if (len > sizeof(buf)) {
                ESP_LOGW(TAG, "[CLICK] %s notification too long: %u",
                         controller->name, len);
                return 0;
            }

            int rc = ble_hs_mbuf_to_flat(event->notify_rx.om, buf, sizeof(buf), NULL);
            if (rc != 0) {
                ESP_LOGE(TAG, "[CLICK] %s notification decode failed: %d",
                         controller->name, rc);
                return 0;
            }
            if (event->notify_rx.attr_handle == 27) {
                click_decode_buttons(controller, buf, len);
            }
            if (event->notify_rx.attr_handle == 32 &&
                len == 6 &&
                memcmp(buf, "RideOn", 6) == 0) {
                ESP_LOGW(TAG, "[CLICK] %s handshake confirmed!",
                         controller->name);
                const uint8_t enable_notify[2] = {0x01, 0x00};
                rc = ble_gattc_write_flat(
                    event->notify_rx.conn_handle,
                    28,
                    enable_notify,
                    sizeof(enable_notify),
                    click_meas_cccd_cb,
                    controller);
                ESP_LOGW(TAG,
                         "[CLICK] %s enable measurement notify rc=%d",
                         controller->name, rc);
                return 0;
            }

            ESP_LOGW(TAG,
                     "[CLICK] %s RX attr=%u indication=%d len=%u",
                     controller->name,
                     event->notify_rx.attr_handle,
                     event->notify_rx.indication,
                     len);
            ESP_LOG_BUFFER_HEX_LEVEL(TAG, buf, len, ESP_LOG_WARN);
            return 0;
        }
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status != 0) {
                ESP_LOGW(TAG, "[CLICK] BLE connection failed, status=%d",
                         event->connect.status);
                if (click_connect_in_progress &&
                    click_connect_index < CLICK_CONTROLLER_COUNT) {
                    click_controllers[click_connect_index].connecting = false;
                    click_connect_in_progress = false;
                }
                if (ble_connection_slot_available() && !ble_gap_adv_active()) {
                    ble_start_advertising();
                }
                start_click_scan();
                return 0;
            }
            if (!click_connect_in_progress ||
                click_connect_index >= CLICK_CONTROLLER_COUNT) {
                ESP_LOGE(TAG, "[CLICK] Connected without a pending controller");
                return 0;
            }

            click_controller_t *controller = &click_controllers[click_connect_index];
            controller->conn_handle = event->connect.conn_handle;
            controller->ctrl_handle = 0;
            controller->connecting = false;
            controller->button_state_initialized = false;
            click_connect_in_progress = false;

            int rc = ble_gattc_disc_svc_by_uuid(
                controller->conn_handle,
                &click_service_uuid.u,
                click_service_cb,
                controller);
            ESP_LOGW(TAG, "[CLICK] %s GATT discovery started rc=%d",
                     controller->name, rc);
            ESP_LOGW(TAG, "[CLICK] %s connected handle=%u",
                     controller->name, controller->conn_handle);
            if (ble_connection_slot_available() && !ble_gap_adv_active()) {
                ble_start_advertising();
            }
            start_click_scan();
            return 0;

        case BLE_GAP_EVENT_DISCONNECT: {
            uint16_t handle = event->disconnect.conn.conn_handle;
            click_controller_t *controller =
                click_controller_for_conn_handle(handle);
            if (controller == NULL) {
                return 0;
            }
            ESP_LOGW(TAG, "[CLICK] %s disconnected reason=%d",
                     controller->name, event->disconnect.reason);
            controller->conn_handle = BLE_HS_CONN_HANDLE_NONE;
            controller->ctrl_handle = 0;
            controller->button_state_initialized = false;
            if (ble_connection_slot_available() && !ble_gap_adv_active()) {
                ble_start_advertising();
            }
            start_click_scan();
            return 0;
        }
        case BLE_GAP_EVENT_DISC: {
            struct ble_hs_adv_fields fields;
            int rc = ble_hs_adv_parse_fields(
                &fields, event->disc.data, event->disc.length_data);
            if (rc != 0 || fields.mfg_data == NULL ||
                fields.mfg_data_len < 3) {
                return 0;
            }

            uint16_t manufacturer_id =
                fields.mfg_data[0] | ((uint16_t)fields.mfg_data[1] << 8);
            uint8_t device_id = fields.mfg_data[2];
            click_controller_t *controller =
                manufacturer_id == ZWIFT_MFG_ID
                    ? click_controller_for_device_id(device_id)
                    : NULL;
            if (controller == NULL) {
                return 0;
            }

            ESP_LOGW(TAG, "[CLICK] FOUND %s device_id=%u RSSI=%d",
                     controller->name, device_id, event->disc.rssi);
            if (controller->conn_handle == BLE_HS_CONN_HANDLE_NONE &&
                !controller->connecting &&
                !click_connect_pending &&
                !click_connect_in_progress) {
                controller->addr = event->disc.addr;
                controller->connecting = true;
                click_connect_index =
                    (uint8_t)(controller - click_controllers);
                click_connect_pending = true;
                int cancel_rc = ble_gap_disc_cancel();
                ESP_LOGW(TAG, "[CLICK] Scan cancel rc=%d", cancel_rc);
            }
            return 0;
        }
        case BLE_GAP_EVENT_DISC_COMPLETE:
            click_scan_started = false;
            ESP_LOGW(TAG, "[CLICK] Scan completed, reason=%d",
                     event->disc_complete.reason);
            return 0;
        default:
            return 0;
    }
}

static void click_task(void *arg) {

    while (1) {
        if (click_connect_pending && !click_connect_in_progress &&
            ble_connection_slot_available()) {

            if (!ble_gap_disc_active()) {

                click_connect_pending = false;
                click_scan_started = false;
                click_connect_in_progress = true;
                click_controller_t *controller =
                    &click_controllers[click_connect_index];

                ESP_LOGW(TAG, "[CLICK] Connecting to %s...",
                         controller->name);

                int rc = ble_gap_connect(
                    own_addr_type,
                    &controller->addr,
                    10000,
                    NULL,
                    click_gap_event_handler,
                    NULL
                );

                ESP_LOGW(TAG,
                    "[CLICK] ble_gap_connect rc=%d", rc);
                if (rc != 0) {
                    controller->connecting = false;
                    click_connect_in_progress = false;
                    start_click_scan();
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}


static void start_click_scan(void) {

    if (click_scan_started ||
        click_connect_pending ||
        click_connect_in_progress ||
        !click_controller_needs_connection() ||
        !ble_connection_slot_available() ||
        ble_gap_disc_active()) {
        return;
    }

    struct ble_gap_disc_params params = {0};

    params.passive = 0;
    params.itvl = 0x0060;
    params.window = 0x0030;
    params.filter_duplicates = 1;

    int rc = ble_gap_disc(
        own_addr_type,
        BLE_HS_FOREVER,
        &params,
        click_gap_event_handler,
        NULL
    );

    if (rc == 0) {
        click_scan_started = true;
        ESP_LOGW(TAG, "[CLICK] Scanning started");
    } else {
        ESP_LOGE(TAG, "[CLICK] Scan failed rc=%d", rc);
    }
}

void click_controller_start_scan(void) {

    start_click_scan();
}

void click_controller_reset(void) {

    click_scan_started = false;
    click_connect_pending = false;
    click_connect_in_progress = false;
    for (size_t i = 0; i < CLICK_CONTROLLER_COUNT; i++) {
        click_controllers[i].conn_handle = BLE_HS_CONN_HANDLE_NONE;
        click_controllers[i].ctrl_handle = 0;
        click_controllers[i].connecting = false;
        click_controllers[i].button_state_initialized = false;
    }
}

void click_controller_start(void) {
    
    if (xTaskCreate(click_task, "click_task", 4096, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "[CLICK] Task creation failed");
        return;
    }
    ESP_LOGI(TAG, "[CLICK] Task created");
}


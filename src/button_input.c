#include "app_shared.h"

#include "esp_log.h"
#include "driver/gpio.h"

QueueHandle_t click_shift_queue = NULL;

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
static void click_shift_task(void *arg) {
    uint8_t shift;

    while (1) {
        if (xQueueReceive(click_shift_queue, &shift, portMAX_DELAY) == pdTRUE) {
            send_shift(shift);
        }
    }
}

void button_input_init(void)
{
    BaseType_t rc = xTaskCreate(button_task, "button_task", 4096, NULL, 5, NULL);
    if (rc != pdPASS) {
        ESP_LOGE(TAG, "button task create failed");
    }

    click_shift_queue = xQueueCreate(10, sizeof(uint8_t));
    if (click_shift_queue == NULL) {
        ESP_LOGE(TAG, "[CLICK] Shift queue creation failed");
        return;
    }

    if (xTaskCreate(click_shift_task, "click_shift", 4096, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "[CLICK] Shift task creation failed");
    }
}

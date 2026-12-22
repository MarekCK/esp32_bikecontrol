/* Application entry point and board-specific status LED. */

#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_err.h"
#ifndef CONFIG_LED
#include "led_strip.h"
#endif
#include "app_shared.h"
#include "class/hid/hid_device.h"

QueueHandle_t click_shift_queue = NULL;


const char *TAG = "BIKECONTROL";

#ifndef CONFIG_LED
    #define LED_GPIO                GPIO_NUM_48
    static led_strip_handle_t led_strip;
#else
    #define LED_GPIO                GPIO_NUM_8
#endif

uint8_t own_addr_type;
bool ble_connected = false;
bool tcp_connected = false;
bool app_info_received = false;
bool app_supports_all = true;
uint8_t app_supported_buttons[256];
uint8_t app_supported_button_count = 0;

uint8_t improv_state = IMPROV_STATE_AUTHORIZATION_REQUIRED;
uint8_t improv_error = IMPROV_ERROR_NONE;
uint8_t improv_capabilities = 0;
uint8_t improv_service_data[] = {0x77, 0x46, IMPROV_STATE_AUTHORIZATION_REQUIRED, 0, 0, 0, 0, 0};
TickType_t improv_authorized_at = 0;
uint16_t improv_state_handle;
uint16_t improv_error_handle;
uint16_t improv_rpc_result_handle;
uint16_t improv_capabilities_handle;
uint16_t improv_conn_handle = BLE_HS_CONN_HANDLE_NONE;
uint8_t improv_rpc_frame[IMPROV_RPC_BUFFER_SIZE];
uint16_t improv_rpc_frame_len;
uint16_t improv_rpc_frame_expected;
uint16_t improv_rpc_owner_handle = BLE_HS_CONN_HANDLE_NONE;
uint8_t improv_rpc_result[IMPROV_RPC_BUFFER_SIZE];
uint16_t improv_rpc_result_len;

#define CLICK_FLASH_MS 100

volatile bool click_led_flash = false;
volatile TickType_t click_led_flash_start = 0;


#ifdef CONFIG_LED
  void update_connection_led(void) {

      bool connected = ble_connected || tcp_connected;
      gpio_set_level(LED_GPIO, connected ? 1 : 0);
  }
#else
  void update_connection_led(void) {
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

/* ------------------------------------------------------------------ */
/* Status LED                                                          */
/* ------------------------------------------------------------------ */
#ifndef CONFIG_LED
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
#endif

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

    ESP_LOGW(TAG, "[USB] Calling usb_hid_init()");
    esp_err_t usb_err = usb_hid_init();
    if (usb_err != ESP_OK) {
        ESP_LOGE(TAG, "USB HID initialization failed");
    }

    network_init();
    /* Configure the physical BOOT input. */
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
#ifndef CONFIG_LED
    if (xTaskCreate(
        click_led_task,
        "click_led",
        2048,
        NULL,
        4,
        NULL) != pdPASS) {
        ESP_LOGE(TAG, "[CLICK] LED task creation failed");
    }
#endif
    ble_app_init();
    /*
     * Start the physical BOOT button task.
     */

    button_input_init();
    click_controller_start();
}
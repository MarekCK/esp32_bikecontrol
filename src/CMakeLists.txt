idf_component_register(
    SRCS
        "main.c"
        "network.c"
        "button_input.c"
        "obc_ble.c"
        "zwift_click.c"
        "ble_app.c"
        "usb_hid.c"
    INCLUDE_DIRS "."
    REQUIRES
        nvs_flash
        esp_wifi
        esp_event
        esp_netif
        mdns
        espressif__esp_tinyusb
)
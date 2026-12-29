# ESP32 BikeControl

OpenBikeControl controller for ESP32 based on ESP-IDF and native NimBLE.
The firmware connects a Zwift Click to an app over Bluetooth and a local TCP connection.
It also supports Wi-Fi provisioning through [Improv BLE](https://www.improv-wifi.com/ble/).

## Features

- Zwift Click / Shift controller support
- OpenBikeControl BLE GATT service
- TCP server on port `36867`
- MyWhoosh App Information parsing
- Wi-Fi credentials stored in NVS
- Improv BLE Wi-Fi provisioning
- Wi-Fi network changes without flashing new firmware
- Simultaneous BLE central and peripheral operation
- ESP32-C3, ESP32-C6 and ESP32-S3 targets
- USB-HID keyboard to send command to MyWhoosh

## Source layout

- `main.c` initializes hardware and starts the application.
- `ble_app.c` manages the NimBLE host, advertising, and peripheral connections.
- `obc_ble.c` implements OpenBikeControl, device information, and Improv GATT services.
- `zwift_click.c` scans, connects to, and decodes both Zwift Click V2 controllers.
- `usb_hid.c` virual keyboard
- `network.c` handles Wi-Fi, TCP, mDNS, and Improv Wi-Fi provisioning.
- `button_input.c` handles the BOOT button and queues shift actions.
- `app_shared.h` contains shared configuration and module interfaces.


## Supported Hardware

Default PlatformIO environments:

| Environment | Board |  Rem  |
| --- | --- | --- |
| `esp32-c3-devkitm-1` | ESP32-C3-DevKitM-1 | must be tested |
| `esp32-c6-devkitc-1` | ESP32-C6-DevKitC-1 | must be tested |
| `esp32-s3-devkitc-1` | ESP32-S3-DevKitC-1 | works |

The default boot-button behavior is:

- Short press: Shift Down
- Press for more than 1 second: Shift Up
- Press for more than 2 seconds: three Shift Up events  

On Zwift Click V2:

- Right controller: Z = Shift Up/LETTER K 
- Right controller: A = Shift Down/LETTER I
- Right controller:  Y -> LEFT/LETTER  A
- Right controller: B -> RIGHT/LETTER D
- Right controller +  -> gestures 
------------------------------------------
- Left controller: `<` = Shift Up, 
- Left controller: `>` = Shift Down
- Left controller: `^` = turn left,
- Left Controller: `v` = turn right
- Left controller: `-` = change camera 


Wakeup both controllers before using them together.
The left Click V2 may also require unlocking through the Zwift app; this firmware
does not implement that authentication flow.

## OpenBikeControl BLE

Service:

```text
d273f680-d548-419d-b9d1-fa0472345229
```

Characteristics:

| Purpose | UUID |
| --- | --- |
| Button State | `d273f681-d548-419d-b9d1-fa0472345229` |
| Haptic | `d273f682-d548-419d-b9d1-fa0472345229` |
| App Information | `d273f683-d548-419d-b9d1-fa0472345229` |

Button State packet format:

```text
01 01 01  // Shift Up pressed
01 01 00  // Shift Up released
01 02 01  // Shift Down pressed
01 02 00  // Shift Down released
```

The ESP32 and the controlling device must be in the same Wi-Fi network.

## Wi-Fi Configuration

At startup the firmware loads Wi-Fi credentials in this order:

1. Credentials saved in NVS
2. Fallback credentials from `src/wifi_credentials.h`

The fallback file should contain placeholders or local credentials only:

```c
#pragma once

#define WIFI_SSID "YOUR_WIFI_SSID"
#define WIFI_PASS "YOUR_WIFI_PASSWORD"
```

Do not commit real Wi-Fi passwords or personal network credentials.

After a successful provisioning attempt through Improv, the new credentials are
saved to NVS and replace the previous credentials. After a failed attempt, the
previous Wi-Fi configuration is restored.

The ESP32 must be on 2.4 GHz Wi-Fi. It will not join a 5 GHz-only network.

## Improv BLE

The firmware exposes the Improv Wi-Fi service:

```text
00467768-6228-2272-4663-277478268000
```

Characteristics:

| Purpose | UUID |
| --- | --- |
| Current State | `...268001` |
| Error | `...268002` |
| RPC Command | `...268003` |
| RPC Result | `...268004` |
| Capabilities | `...268005` |

Current states:

| Value | State |
| --- | --- |
| `0x01` | Authorization Required |
| `0x02` | Authorized |
| `0x03` | Provisioning |
| `0x04` | Provisioned |

Before the first provisioning attempt, press the BOOT button briefly to
authorize Improv. Authorization remains valid for 60 seconds. It is revoked
after a provisioning attempt and when the timeout expires.

### Configure from a browser

Use Google Chrome or Microsoft Edge on Android or desktop:

1. Open [improv-wifi.com](https://www.improv-wifi.com/).
2. Select **Improv via BLE**.
3. Select **Connect device**.
4. Choose `ESP32 BikeControl`.
5. Enter the Wi-Fi SSID and password.

If the client reports an authorization error, press the BOOT button briefly
and retry within 60 seconds.

Web Bluetooth is not supported by iOS browsers. Use a compatible app or SDK on
iOS, or use nRF Connect on a supported phone.

`GATT Error: Not supported` can mean that the browser is not using a compatible
Web Bluetooth implementation or that the selected device is not this firmware.
Try Chrome or Edge, grant Bluetooth permission, enable location/Bluetooth access
where required, and verify that the device advertises the Improv service.

### Configure without Home Assistant

Improv works independently of Home Assistant. No Home Assistant installation,
cloud account or Improv integration is required.

You can use:

- The official web interface
- The JavaScript SDK: [improv-wifi/sdk-ble-js](https://github.com/improv-wifi/sdk-ble-js)
- The Android SDK: [improv-wifi/sdk-android](https://github.com/improv-wifi/sdk-android)
- The iOS SDK: [improv-wifi/sdk-iOS](https://github.com/improv-wifi/sdk-iOS)
- nRF Connect for manual provisioning

The Improv service remains available after provisioning. This is intentional:
the network can be changed later without flashing firmware again.

## Physical authorization

Improv requires a brief press of the BOOT button before Wi-Fi credentials can
be accepted. A short press also sends Shift Down as usual. The authorization
expires 60 seconds after the button press.

## Inspecting BLE

nRF Connect can display and connect to `ESP32 BikeControl`:

1. Scan for BLE devices.
2. Find the Improv service UUID.
3. Read Current State and Error characteristics.
4. Write an Improv RPC frame to RPC Command for manual testing.

The service advertises in alternate cycles with the OpenBikeControl service,
while a BLE connection is available.

## Erasing NVS

To keep the firmware but remove only saved Wi-Fi credentials, add an erase
operation to the application or erase the namespace `improv_wifi` using NVS
APIs:

```c
nvs_handle_t handle;
esp_err_t err = nvs_open("improv_wifi", NVS_READWRITE, &handle);

if (err == ESP_OK) {
    err = nvs_erase_all(handle);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
}
```

After restarting, the firmware will use `WIFI_SSID` and `WIFI_PASS` from
`src/wifi_credentials.h`.

To erase all NVS and flash data:

```powershell
pio run -t erase
pio run -t upload
```

## Build

Install PlatformIO, then build the selected environment:

```powershell
pio run -e esp32-s3-devkitc-1
```

Upload firmware:

```powershell
pio run -e esp32-s3-devkitc-1 -t upload
```

Erase flash:

```powershell
pio run -e esp32-s3-devkitc-1 -t erase
```

Monitor serial output:

```powershell
pio device monitor -b 115200
```

The project uses ESP-IDF with native NimBLE, not Arduino or NimBLE-Arduino.

## TCP

The ESP32 starts a TCP server on port `36867` after obtaining an IP address.
The controlling application must connect to the ESP32 IP address over the same
Wi-Fi network.

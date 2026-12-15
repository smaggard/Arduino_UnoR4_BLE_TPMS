# Uno R4 WiFi BLE tire monitor

Four BLE tire sensors and A0/A1 feed Holley extended CAN at 1 Mbit/s. The Uno runs its own WiFi access point and dashboard. No router, internet service or external update server is required.

## TPMS sensors

This monitor is designed to work with the [Dill 1604-V TPMS sensor](https://www.discounttire.com/buy-accessories/dill-tpms-sensor/p/167005) (Discount Tire item #167005). Use one sensor per wheel and [assign each sensor's Bluetooth address](#assign-tire-sensors) in the dashboard.

## First installation

1. Use Arduino IDE 2, UNO R4 Boards 1.6.0, ArduinoBLE 2.1.0 and **UNO R4 WiFi**. Use the bundled Arduino_FreeRTOS, Arduino_CAN, EEPROM, WDT, WiFiS3 and OTAUpdate. Use current ESP32-S3 connectivity firmware with filesystem and OTA support. An external CAN transceiver and correctly terminated bus are required.
2. Name the directory Arduino_UnoR4_BLE_TPMS and open Arduino_UnoR4_BLE_TPMS.ino. The defaults are **UnoR4-TPMS** and **R4-Tires-4821**. The same password authorizes address changes and firmware installation. These defaults are public. Before vehicle use, copy Secrets.example.h to Secrets.h and replace TPMS_PASSWORD with a unique 8-63 character password using printable ASCII without spaces or commas. Optionally change TPMS_SSID. Old station credentials and EDIT_PASSWORD are ignored. Keep Secrets.h and custom binaries private.
3. Check wheel addresses, thresholds and CAN IDs in Tires.h. Install this version once using USB. Join the access point, choose to stay connected without internet, and open [http://192.168.4.1/](http://192.168.4.1/). Viewing is available to anyone on the access point. HTTP has no TLS. Anyone with the shared password can replace the firmware. Keep the network private.
4. The dashboard polls every two seconds. GET /api returns pressure and Fahrenheit in tenths, voltages in millivolts and current wheel addresses. A single task owns WiFi and BLE. A higher-priority task handles CAN and analog input.

## Assign tire sensors

While parked, open **Bluetooth tire addresses** below the dashboard. Enter a different address for each position, enter the WiFi password and select **Save addresses**. Lowercase and hyphen separators are accepted. Save all four together when rotating tires. A successful change clears the affected readings and counters immediately. Verify the new readings against the physical wheels before driving.

The board alternates checksummed EEPROM records at offsets 0 and 256. Repeated identical saves skip writes. On startup the newest valid record wins, with Tires.h as the fallback if neither is valid. To restore the original mapping, enter the addresses from Tires.h and save. A full data flash erase can remove saved settings. Reload before editing if another device has updated the mapping.

## Data contract

Wheel order is left front, right front, left rear, right rear. The original four-byte big-endian float payloads and extended IDs are retained. A0 and A1 assume a 5 V reference and 10-bit ADC. Target intervals are 50 ms for analog and 500 ms for each tire, with tire frames staggered. CAN initialization is retried. Each failed write gets one retry and three consecutive dropped frames trigger delayed reinitialization. CAN initialized does not confirm receipt by the ECU.

Status 1 means fresh and above the alarm threshold. Status 0 means waiting, stale or low. Missing and stale pressure and temperature transmit zero. A valid low reading retains its measured values. At startup a fresh reading of 30 psi meets the default minimum. After a low alarm it takes 31 psi to clear. Timeout defaults to 60 seconds. Measure moving and stationary advertising intervals and tune expiryMs and clearMargin. Confirm the ECU treats status 0 as a fault and independently times out missing CAN messages, including during resets or maintenance.

The decoder assumes the original manufacturer bytes 20-23, big-endian pressure and hundredths of a degree C. Short packets are rejected without refreshing age. Unsigned temperature remains the default. Enable signedTemperature only after verifying negative-temperature captures. Length and address checks cannot establish sensor authenticity or validate a different payload format.

## Install firmware from the dashboard

Park first. Maintain stable power. BLE reception pauses during transfer and CAN stops during flashing. Configure independent ECU timeouts. Never depend on the monitor for safety during maintenance.

1. Build this version or a newer compatible version with **Sketch > Export Compiled Binary** for UNO R4 WiFi. Choose the sketch .ino.bin, not an ESP32 image, .ota, .hex or merged bootloader image. Build with the desired WiFi credentials since the new firmware replaces them. The supplied default build restores the public password.
2. Open **Firmware update**, choose the trusted .bin, enter the shared WiFi password and select **Upload and install**. Confirm the restart. No D7 jumper is required.
3. The board stages the raw binary on the connectivity module, reads it back, checks the stack pointer, reset vector, project marker and CRC32, then requests programming through the Uno R4 bridge. These checks detect corruption and common file mistakes, not publisher authenticity. Only install trusted builds.
4. The browser acknowledges verification before flashing. Do not interrupt power. After the board restarts, reconnect to the access point and reload the dashboard. Verify sensor assignments, live readings and CAN output. If the browser loses contact, check the board before retrying. Keep USB recovery available.

## Validation

Tires.h runs compile-time regression checks. The I/O stack is 400 words (1600 bytes), up from 100. The radio stack is 1100 words (4400 bytes), up from 1000. Both use the core's 8 KiB FreeRTOS heap along with scheduler resources. The stock core disables stack high-water reporting. Build size alone cannot verify runtime margin. The hardware watchdog requests 5 seconds in normal mode and is refreshed only with progress in both tasks. Check watchdog state on the dashboard.

Before deployment, bench-test USB-free startup, concurrent WiFi/BLE, access point reconnection, sensor dropout and recovery, a low-to-normal pressure transition, a disconnected CAN bus, and a controlled OTA cycle. Compare decoded frames against known sensor readings. Stress-test with repeated HTTP requests and check stack headroom on an instrumented build. No physical board or Holley ECU was used for the compile checks.
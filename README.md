# Uno R4 WiFi BLE tire monitor

Reads four BLE sensors and A0/A1, sends Holley extended CAN frames at 1 Mbit/s and serves a local dashboard. Bench-test before vehicle use. This is not a substitute for an independent pressure check.

## First installation

1. Use Arduino IDE 2 with Arduino UNO R4 Boards 1.6.0, ArduinoBLE 2.1.0 and the **UNO R4 WiFi** target. Use the core's bundled Arduino_FreeRTOS, Arduino_CAN, WDT, WiFiS3 and OTAUpdate. Use compatible, current ESP32-S3 connectivity firmware. An external CAN transceiver and correctly terminated bus are required.
2. Name the sketch directory Arduino_UnoR4_BLE_TPMS and open Arduino_UnoR4_BLE_TPMS.ino. For WiFi, copy Secrets.example.h to Secrets.h and enter the SSID and password for a trusted 2.4 GHz network. Leave UPDATE_URL empty if unused. Without Secrets.h the monitor runs offline. Keep credentials and compiled images private.
3. Check wheel addresses, CAN IDs and individual minimum pressures in Tires.h. Upload by USB. At 115200 baud the sketch prints the assigned IP on connection. It also appears in your router's client list. Open http://BOARD-IP/ on the same LAN. GET /api provides JSON with pressure and Fahrenheit in tenths and analog inputs in millivolts. HTTP is unencrypted and viewing is public to the LAN. Do not expose it to the internet.
4. The dashboard polls every two seconds. BLE scanning and WiFi share one radio task. The higher-priority I/O task owns CAN and analog input. No USB connection is needed to run.

## Assign tire sensors

Set `#define EDIT_PASSWORD "your-own-unique-password"` in your private Secrets.h before uploading. Choose 8-64 printable ASCII characters and do not reuse your WiFi password. Existing installations without this definition stay read-only. The edit password travels over plain HTTP, so use a trusted, isolated network only.

While parked, open **Bluetooth tire addresses** below the dashboard. Enter a different address for each position, enter the password and select **Save addresses**. Lowercase and hyphen separators are accepted. Save all four together when rotating tires. A successful change clears the affected readings and counters immediately. Verify the new readings against the physical wheels before driving.

The board alternates checksummed EEPROM records at offsets 0 and 256. Repeated identical saves skip writes. On startup the newest valid record wins, with Tires.h as the fallback if neither is valid. To restore the original mapping, enter the addresses from Tires.h and save. A full data flash erase can remove saved settings. Reload before editing if another device has updated the mapping.

## Data contract

Wheel order is left front, right front, left rear, right rear. The original four-byte big-endian float payloads and extended IDs are retained. A0 and A1 assume a 5 V reference and 10-bit ADC. Target intervals are 50 ms for analog and 500 ms for each tire, with tire frames staggered. CAN initialization is retried. Each failed write gets one retry and three consecutive dropped frames trigger delayed reinitialization. CAN initialized does not confirm receipt by the ECU.

Status 1 means fresh and above the alarm threshold. Status 0 means waiting, stale or low. Missing and stale pressure and temperature transmit zero. A valid low reading retains its measured values. At startup a fresh reading of 30 psi meets the default minimum. After a low alarm it takes 31 psi to clear. Timeout defaults to 60 seconds. Measure moving and stationary advertising intervals and tune expiryMs and clearMargin. Confirm the ECU treats status 0 as a fault and independently times out missing CAN messages, including during resets or maintenance.

The decoder assumes the original manufacturer bytes 20-23, big-endian pressure and hundredths of a degree C. Short packets are rejected without refreshing age. Unsigned temperature remains the default. Enable signedTemperature only after verifying negative-temperature captures. Length and address checks cannot establish sensor authenticity or validate a different payload format.

## HTTPS firmware updates

OTA is a physical maintenance operation. It updates the RA4M1 sketch, not the connectivity firmware. CAN and monitoring are unavailable in this mode. Park first and maintain stable power.

1. Before the initial USB upload, set UPDATE_URL to a direct HTTPS URL you control and UPDATE_CA to its trusted root CA PEM in Secrets.h. The running firmware determines the download source. Use a private server with restricted write access. The OTA format checks integrity, not publisher signatures.
2. Export the new compiled sketch binary with the same board and configuration. Use [ArduinoIoTCloud tools](https://github.com/arduino-libraries/ArduinoIoTCloud/tree/master/extras/tools) with the matching LZSS native library and Python crccheck. From the tools directory, substitute your exported .bin path and run

       python lzss.py --encode sketch.bin sketch.lzss
       python bin2ota.py UNOR4WIFI sketch.lzss tpms.ota

3. Host tpms.ota at the configured URL without redirects. Protect it as it contains network credentials. Never rename a raw .bin to .ota.
4. Connect D7 to GND while resetting. Release the jumper when the built-in LED lights. This starts the download, verification and installation. Reserve D7 for this purpose. Allow the board to reboot. If an error is printed at 115200 baud, reset without the jumper to leave maintenance mode. Keep USB recovery available and never interrupt flashing.

## Validation

Tires.h runs compile-time regression checks. The I/O stack is 400 words (1600 bytes), up from 100. The radio stack is 1100 words (4400 bytes), up from 1000. Both use the core's 8 KiB FreeRTOS heap along with scheduler resources. The stock core disables stack high-water reporting. Build size alone cannot verify runtime margin. The hardware watchdog requests 5 seconds in normal mode and is refreshed only with progress in both tasks. Check watchdog state on the dashboard.

Before deployment, bench-test USB-free startup, concurrent WiFi/BLE, a missing access point, sensor dropout and recovery, a low-to-normal pressure transition, a disconnected CAN bus, and a controlled OTA cycle. Compare decoded frames against known sensor readings. Stress-test with repeated HTTP requests and check stack headroom on an instrumented build. No physical board or Holley ECU was used for the compile checks.
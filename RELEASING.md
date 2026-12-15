# Firmware release strategy

## Version and branch policy

* Use semantic versions with a v prefix. Start bench builds at v0.1.0-beta.1. Increment the beta number for each test binary. Tag a release candidate only after the bench checks below pass. Use v1.0.0 for the first validated vehicle release.
* Publish betas from the reviewed development commit as GitHub pre-releases. Merge validated changes into main before tagging a stable release. Never move a published tag or replace an asset in place. Publish a new version for every fix.
* Increment the major version for incompatible CAN identifiers, payloads, status meanings or storage formats. Use minor versions for compatible features and patches for compatible corrections. Document migration and downgrade behavior for every EEPROM change.

## Publish with GitHub Actions

Follow [the version tag instructions](FIRMWARE_RELEASES.md). The workflow builds the tagged source and publishes the binary and checksum automatically. Use the following steps for local checks or manual recovery.

## Local build and verification

1. Start with a clean checkout named Arduino_UnoR4_BLE_TPMS. Confirm Secrets.h and local credentials are absent, including ignored files. Use public defaults. Keep the included ArduinoBLE fork and license.
2. Use Arduino CLI 1.6.0 and arduino:renesas_uno@1.6.0. From the parent directory run the following commands in PowerShell, substituting the version.

       $version = 'v0.1.0-beta.1'
       arduino-cli compile --fqbn arduino:renesas_uno:unor4wifi --output-dir build Arduino_UnoR4_BLE_TPMS
       if ($LASTEXITCODE) { throw 'Build failed' }
       $file = "TPMS-UnoR4-WiFi-$version.bin"
       Copy-Item build/Arduino_UnoR4_BLE_TPMS.ino.bin $file
       "$((Get-FileHash $file -Algorithm SHA256).Hash.ToLower())  $file" | Set-Content SHA256SUMS.txt -Encoding ascii

3. Check the sketch binary contains the board marker, fits flash and passes the dashboard upload simulation. Review memory use and warnings. Record the core, bridge version, changes, limitations and test results.
4. Push the version tag as described above. Inspect the published assets and release notes. Confirm the downloaded binary matches the published checksum.

## Hardware gates for stable releases

* Verify cold start and warm restart with bridge 0.6.1. Require an hour with the dashboard connected, no watchdog reset and no unplanned AP restart. Repeat with all four active sensors and log packet ages.
* Compare all wheels against independent measurements. Test malformed frames, low and zero pressure, threshold recovery, dropout, expiry and reassignment. Verify stored settings across a power cycle.
* Capture all 14 extended IDs at 1 Mbit/s. Confirm 100 ms nominal cadence per ID, byte order, units, status and ECU timeouts. Test CAN disconnect and recovery on a bench.
* Verify rejected credentials, corrupt upload rejection, BLE pause, abandoned transfer recovery, successful update and reconnect. Confirm EEPROM retention. Test rollback on a spare board with stable power.

## Rollback

Keep a known-good source archive and USB cable. Record assignments and settings before upgrading. While parked, reinstall a compatible prior binary from the dashboard or use Arduino IDE over USB with the prior source. For the first beta, retain your own pre-update backup. Check EEPROM compatibility first. Confirm scanning, WiFi and CAN before returning to service.

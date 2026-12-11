# espbrew-node — ESP32-S31 coreboard firmware

espbrew-node is a network-attached USB flasher: the ESP32-S31 coreboard runs
this firmware and programs any ESP32 target board ("espbrew-target") plugged
into its USB host port. It is driven over Ethernet by the `espbrew` client
through a small HTTP + WebSocket API, and exposes a web UI, live logs (node +
target console), a target-restart action, and self-update over the same API.

## What gets flashed

| Address   | Part                   | Contents                                          |
|-----------|------------------------|---------------------------------------------------|
| `0x02000` | `bootloader.bin`       | ESP32-S31 second-stage bootloader (S31 boots from 0x2000) |
| `0x08000` | `partition-table.bin`  | OTA-capable partition table (factory + ota_0/ota_1) |
| `0x10000` | `ota_data_initial.bin` | otadata: makes a fresh board boot the factory app |
| `0x20000` | `app.bin`              | The espbrew-node firmware                         |

## After flashing

1. The board reboots into the node firmware. The serial console (115200
   baud) prints the `=== espbrew-node ===` banner, then brings up Ethernet
   (DHCP) or Wi-Fi provisioning.
2. Note the IP from the boot log (or the SoftAP `PROV_xxxxxx` if the board
   has no Ethernet yet — it is an open AP; the ESP BLE Provisioning app asks
   for a proof-of-possession, which is `s31`). Open `http://<board-ip>/` for
   the web UI: node
   status, target status, `/logs` + `/targetlogs` live console links, and a
   **Restart target** button.
3. Drive it with the espbrew client:

   ```bash
   espbrew flash --cluster http://<board-ip>          # flash a board on the USB host port
   espbrew target reset --cluster http://<board-ip>   # restart the attached target
   espbrew flash --cluster http://<board-ip>/system   # self-update the node itself
   ```

## Troubleshooting

- **Board unreachable**: check the Ethernet cable / DHCP lease in the serial
  console. Without Ethernet the board enters SoftAP provisioning mode
  (`PROV_xxxxxx`, 192.168.4.1) — supply Wi-Fi credentials from that AP.
- **`no target connected (check USB cable)`**: a flash job failed because no
  board is enumerated on the node's USB host port. Plug in an ESP32 target
  (USB-Serial-JTAG, CP210x, or CH340/CH341 are auto-detected) and retry.
- **Bricked board**: flash `espbrew-node-merged.bin` (single file @ `0x0`)
  from the same page's image directory, or use `esptool.py` with the parts
  above.

## Source & builds

- Source: https://github.com/georgik/esp32-s31-ethernet-usb-flasher-c
- CI: `.github/workflows/deploy-s31-launchpad.yml` builds the firmware and
  refreshes the images behind this config on every firmware change.
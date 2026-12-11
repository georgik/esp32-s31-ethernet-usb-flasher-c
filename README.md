# espbrew-node

A standalone **ESP-IDF / C** network-attached USB flasher that programs any
**ESP32 target board** ("espbrew-target") over USB from an **ESP32-S31**
coreboard. Built on Espressif's official
[esp-serial-flasher](https://github.com/espressif/esp-serial-flasher) C library
(for the serial download protocol) and the
[`esp32_usb_cdc_acm`](https://components.espressif.com/components/espressif/usb_host_cdc_acm)
USB-ACM *host* driver (which enumerates the target's **USB-Serial-JTAG** or
USB-UART bridge as a CDC port).

The board runs as a small **cluster node**: it talks Ethernet and exposes
a tiny HTTP + WebSocket API so the [`espbrew`](https://github.com/ebriesmed/espbrew)
Go client can upload a firmware image and flash it to the attached target.

Naming used throughout: **espbrew-node** = the network-attached flasher (this
firmware); **espbrew-target** = any ESP32 board plugged into the node's USB
host port.

```
   ┌───────────┐   Gigabit Ethernet        ┌─────────────────┐
   │  espbrew  │ ------------------------- │  ESP32-S31      │  (this firmware)
   │   client  │    /api/v1/flash + WS     │  coreboard      │
   └───────────┘                           │  = espbrew-node │
                                           │                 │
                                           │  ┌──────┐       │
                                           │  │USB   │       │
                                           │  │host  │       │
                                           │  └──┬───┘       │
                                           │     │ USB       │
                                           │     │ (CDC-ACM) │
                                           │     ▼           │
                                           │  ┌──────┐       │
                                           │  │ESP32 │       │
                                           │  │target│       │  firmware target
                                           └──┴──────┴───────┘
```

## What it does

1. Brings up Ethernet (RGMII EMAC + generic PHY + DHCP) and an
   `esp_http_server`.
2. Serves observability endpoints (see below) and redirects its own `esp_log`
   into a ring buffer.
3. Installs the USB host stack and enumerates the attached target's USB
   interface as a CDC-ACM device. VID/PID are auto-detected at runtime
   (Espressif USB-Serial-JTAG, CP210x, CH340/CH341), so adding a new target
   board needs no firmware rebuild.
4. On a `POST /api/v1/flash` request it pulls the staged firmware, erases the
   target region, flashes it with `esp-serial-flasher`, verifies the MD5, and
   resets the target into the fresh firmware — reporting progress live to the
   client.
5. Reports `target_connected` in `GET /api/v1/devices` (USB enumeration
   pre-check), so a disconnected/unpowered target surfaces as a clear error
   instead of a cryptic flash failure.

## Hardware

| Item | Required |
|------|----------|
| **ESP32-S31 coreboard** (with 16 MB PSRAM) | yes — this runs the firmware |
| **ESP32 target board** (any ESP32 with USB) | yes — the board flashes it over USB |
| Gigabit Ethernet (cable to your cluster) | yes |
| USB cable node → target (USB-Serial-JTAG or UART bridge) | yes |

The S31 coreboard must be the ESP32-S31 variant with external PSRAM, since the
uploaded target image is staged in PSRAM before flashing.

## Project layout

```
.
├── CMakeLists.txt              # project entry point
├── sdkconfig.defaults          # target + USB host + PSRAM + HTTPD WS config
├── partitions.csv              # OTA-capable layout (factory + ota_0/ota_1)
├── main/
│   ├── CMakeLists.txt
│   ├── idf_component.yml       # USB host component dependencies
│   └── main.c                  # the flasher app (app_main, flash_worker, …)
├── components/
│   ├── esp-serial-flasher/     # vendored Espressif download-protocol library
│   ├── flasher_net/            # Ethernet + HTTP/WS cluster API + flash job queue
│   │   └── main/system_update.c  # /system self-update (ESP-IDF OTA)
│   ├── camera_server/          # espbrew camera API (Korvo-1 DVP cam; FEA_CAMERA-gated)
│   └── led_state/              # onboard WS2812 status-LED state machine (GPIO60)
├── pages/                      # GitHub Pages assets (landing page + Launchpad TOML)
├── .github/workflows/          # CI: build + publish firmware to GitHub Pages
└── managed_components/         # idf-component-manager packages (usb_host_*, led_strip)
```

## Vendored components

Two third-party components are vendored under `components/` with **local patches that are not
present upstream**. They are kept as upstream-plus-patch rather than replaced by their
`managed_components`.

### `components/usb_host_cdc_acm` — survive post-flash USB re-enumeration

A copy of Espressif's [`usb_host_cdc_acm`](https://components.espressif.com/components/espressif/usb_host_cdc_acm)
(same upstream `.component_hash` as the `managed_components` package). **One patch**, in
`cdc_acm_host.c :: cdc_acm_host_close()` (the teardown path): `ESP_ERROR_CHECK` →
`ESP_ERROR_CHECK_WITHOUT_ABORT`.

**Why:** the flasher calls `cdc_acm_host_close()` during `esp_loader_deinit()`. By then a
rebooting target (e.g. ESP32-S3-BOX-3) may have **silently re-enumerated** its USB (bus reset,
same address, no DEV_GONE/NEW_DEV event), so the held handle no longer matches the CDC client's
opened-dev map and `usb_host_interface_release()` / `cdc_acm_reset_transfer_endpoint()` return
`ESP_ERR_INVALID_STATE`. Upstream `ESP_ERROR_CHECK` **aborts/panics the whole node**;
`ESP_ERROR_CHECK_WITHOUT_ABORT` only logs the benign error and continues. The normal path is
unaffected (that call still succeeds).

**Upstream target:** the `usb_host_cdc_acm` component — make the close path tolerant of a stale
handle (log-and-continue instead of abort), guarded so the normal path is unchanged.

### `components/esp-serial-flasher` — host-side RTC watchdog handling for C3/S3

A full clone of [`espressif/esp-serial-flasher`](https://github.com/espressif/esp-serial-flasher)
(branch `master`).

1. **Host-side RTC watchdog disable** — `esp32c3_disable_watchdogs()` / `esp32s3_disable_watchdogs()`
   in `src/esp_loader.c`, hooked into both `esp_loader_connect()` and
   `esp_loader_connect_with_stub_provider()` right after `loader_detect_chip()`.
   **Why:** a previously flashed app can leave the RTC watchdog (RWDT) enabled; the ROM bootloader
   does not service it during a long erase/flash, so it fires mid-write and drops the USB link.
   esptool disables/autofeeds these watchdogs in `_post_connect()`; esp-serial-flasher does not.
   We replicated esptool host-side. This is the primary reason the component is vendored.
   **Upstream target:** `esp-serial-flasher` `src/esp_loader.c`.

2. **SDIO stub-plugin support** — `cmake/gen_stub_sources.py` generates a `<chip>_sdio` stub
   variant from the `esp-flasher-stub` JSON `plugins` block, so the SDIO protocol can declare and
   upload its own plugin segments. **Note:** not exercised by the node today (no SDIO in
   this project) — kept as a vendored enhancement, lower priority for upstreaming.

> The auto-generated `src/stubs/esp_stub_*.c` files are regenerated from `esp-flasher-stub` by
> `gen_stub_sources.py` — do not hand-edit; bump the stub release and regenerate.

## Build & flash

Requires an ESP-IDF v6.3 toolchain (the `esp32s31` target support lives on
esp-idf master / v6.3-dev).

```bash
idf.py set-target esp32s31
idf.py build flash monitor
```

### Board variants

One source tree builds both ESP32-S31 boards; the variant is selected by the
sdkconfig defaults file (kconfig policy is "use sdkconfig", so remove a stale
`sdkconfig` before switching):

```bash
# coreboard — Gigabit Ethernet transport
rm -f sdkconfig
idf.py -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.coreboard" build

# Korvo-1 — Wi-Fi/SoftAP provisioning + DVP camera
rm -f sdkconfig
idf.py -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.korvo" build
```

The advertised target identity (chip/board model used by espbrew device
selection) is also Kconfig-driven — see `components/flasher_net/Kconfig.projbuild`.

## Wi-Fi provisioning

On first boot (nothing stored in NVS) the board enters provisioning mode —
the status LED alternates red/blue — and advertises an **open** SoftAP named
`PROV_<last 3 MAC bytes>` (e.g. `PROV_000001`). Once provisioned, it joins
the stored AP instead and skips this mode.

To supply credentials, connect to that AP and use the
[ESP BLE Provisioning app](https://play.google.com/store/apps/details?id=com.espressif.provble)
(Android; it also supports SoftAP provisioning). When it asks for the
**proof-of-possession (PoP)**, enter:

```
s31
```

The PoP is required: provisioning runs with `SECURITY_1` (X25519 key exchange
+ AES-CTR), so the PoP stops neighbours from eavesdropping the password you
submit or injecting their own credentials. The PoP string is set in
`components/flasher_net/main/flasher_net.c` (`const char *pop = "s31";`).

> BLE provisioning is feature-gated (`CONFIG_FEA_BLE_PROVISIONING`); the
> default builds use the SoftAP scheme above. Credentials are persisted in
> NVS and survive reboots and firmware updates.

## Firmware downloads (ESP Launchpad / GitHub Pages)

CI (`.github/workflows/deploy-s31-launchpad.yml`) builds the coreboard
firmware on every push to `main` and publishes the images to GitHub Pages,
together with a Minimal Launchpad flash config for one-click browser
flashing (Web Serial, Chrome/Edge):

```
https://espressif.github.io/esp-launchpad/minimal-launchpad/?flashConfigURL=https://georgik.github.io/esp32-s31-ethernet-usb-flasher-c/espbrew-node-flash.toml
```

Flash layout (OTA-capable partition table): `0x2000` bootloader, `0x8000`
partition table, `0x10000` otadata, `0x20000` factory app. A single-file
merged recovery image (`espbrew-node-merged.bin`, flash @ `0x0`) and
`SHA256SUMS` are published alongside. The `pages/` directory in this repo
holds the landing page, the Launchpad TOML, and the flash readme.

## Driving it with espbrew

Client for flashing over HTTP: [espbrew-go](https://github.com/georgik/espbrew-go)

The board discovers itself on the LAN. Point espbrew at it and flash:

```bash
export ESPBREW_CLUSTER=<espbrew-node-address>
espbrew flash
```

The board answers `GET /api/v1/devices` with the attached target
(`status:"available"`, `path:"/dev/ttyACM0"`, `vid`, `pid`, `chip_type`,
`target_connected`), so espbrew can select it and upload + flash a firmware
image end-to-end.

### Restarting the target

```bash
espbrew target reset --cluster http://<node-ip>
```

This hardware-resets the attached target (DTR/RTS toggle through the same
CDC-ACM port the flasher owns). It returns `{"status":"ok"}` once the reset
has been issued, or an error if no target is connected or a flash job is in
progress. The web UI at `/` has the same action as a button.

### Self-update (`/system`)

The node can update **its own** firmware over the same API by prefixing the
cluster URL with `/system`:

```bash
espbrew flash --cluster http://<node-ip>/system
```

Requests under `/system/...` are routed to an ESP-IDF OTA updater instead of
the USB flash worker. The partition table is OTA-capable (factory + ota_0 +
ota_1 with otadata); rollback is enabled, so a bad image falls back
automatically. From the espbrew client this is indistinguishable from any
other flash — no special subcommand.

## Observability

Once the board is on the network, open a browser or `curl` its IP. The root
URL `/` serves a small web UI (node status, target status, log links, and a
**Restart target** button):

| URL | What it shows |
|-----|---------------|
| `/`     | web UI: node status, target status, log links, restart button |
| `/logs`     | the node's own `esp_log` progress (real-time) |
| `/c3logs` (alias `/targetlogs`) | the target's serial console, relayed over the USB CDC-ACM link |
| `GET /api/v1/devices`          | JSON list of attached devices |
| `POST /api/v1/flash/upload`    | stage firmware (multipart `firmware` field) → `{file_id,size}` |
| `POST /api/v1/flash`           | submit a flash job → `{job_id,status,device_path}` |
| `GET /api/v1/flash/{job_id}/progress` | WebSocket progress stream (`init` → `progress` → `complete`/`failed`) |
| `POST /api/v1/target/reset`    | hardware-reset the attached target |
| `/system/api/v1/...`           | self-update (OTA) variants of devices/upload/flash/progress |

Progress is streamed two ways at once: the `/progress` WebSocket (for espbrew)
**and** the UART/`/logs` text log, so you can watch a flash either from the
client or by watching the serial monitor.

## Flash behaviour notes

- **Erase progress.** The target flash region is erased in 64 KiB steps
  (`esp_loader_flash_erase_region`), and each step reports progress — so both the
  UART log and the espbrew progress stream show the erase advancing instead of a
  single long silent gap. This mirrors how `esptool` erases the image region
  sector-by-sector, and is faster than a full-chip erase.
- **MD5 / reboot.** `esp_loader_flash_finish()` may return `TIMEOUT` because the
  target reboots into its new firmware before the MD5 acknowledgement can come
  back. That is expected; a completed write loop is treated as success.
- **Explicit reset.** After a successful flash the target is explicitly reset
  with `esp_loader_reset_target()` so it boots the freshly-written firmware.
  Unlike a plain USB-CDC device, a target's USB-Serial-JTAG stays *enumerated*
  across the reboot, so there is no USB "disconnect" event to wait for.

## Status LED

The S31 coreboard has a single onboard **WS2812 RGB LED** (driven by GPIO60 via
an RMT channel and a BSS138 level shifter). It shows the flasher's state at a
low brightness (~5% of full — the onboard WS2812 is a very bright LED, so it was
halved twice from the original ~20%):

| State | Colour | Meaning |
|-------|--------|---------|
| Boot | pulsating blue | board powered, cluster-comms not up yet |
| Operational | solid green | DHCP acquired, board reachable on the cluster |
| Erase | cycling orange | erasing the target flash region |
| Flash | rotating rainbow | writing firmware to the target |
| Reboot | quick white flash | target has been reset into new firmware |
| Idle | solid green | flash done, waiting for the next job |
| Error | pulsating red | a flash job failed (target/link error) |
| Panic | solid red | panic / crash (set from the CPU panic hook) |

The LED is driven by its own low-priority task (`components/led_state`), so the
breathing / colour animations never have to be coordinated from the flash worker.
Brightness is kept very low (`LED_BRIGHT_MAX` ≈ 5% of full); the operational green
was additionally dimmed because the green LED chip is much brighter than red/blue.

## License

Apache-2.0. The vendored `esp-serial-flasher` component retains its own
Espressif license (see `components/esp-serial-flasher/LICENSE`).
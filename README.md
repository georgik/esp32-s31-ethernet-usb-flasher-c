# ESP32-S31 Ethernet USB Flasher

A standalone **ESP-IDF / C** flasher that programs an **ESP32-C3** over USB from an
**ESP32-S31** coreboard. It is a from-scratch re-implementation of an earlier
Rust S31→C3 flasher, built on Espressif's official
[esp-serial-flasher](https://github.com/espressif/esp-serial-flasher) C library
(for the serial download protocol) and the
[`esp32_usb_cdc_acm`](https://components.espressif.com/components/espressif/usb_host_cdc_acm)
USB-ACM *host* driver (which enumerates the C3's **USB-Serial-JTAG** as a CDC
port).

The board runs as a small **cluster node**: it talks  Ethernet and exposes
a tiny HTTP + WebSocket API so the [`espbrew`](https://github.com/ebriesmed/espbrew)
Go client can upload a C3 firmware image and flash it — the same way an S31
running the original Rust `spi-slave` firmware would.

```
   ┌───────────┐   Gigabit Ethernet        ┌─────────────────┐
   │  espbrew  │ ------------------------- │  ESP32-S31      │  (this firmware)
   │   client  │    /api/v1/flash + WS     │  coreboard      │
   └───────────┘                           │                 │
                                           │  ┌──────┐       │
                                           │  │USB   │       │
                                           │  │host  │       │
                                           │  └──┬───┘       │
                                           │     │ USB       │
                                           │     │ (CDC-ACM) │
                                           │     ▼           │
                                           │  ┌──────┐       │
                                           │  │ESP32 │       │
                                           │  │  C3  │       │  firmware target
                                           └──┴──────┴───────┘
```

## What it does

1. Brings up Ethernet (RGMII EMAC + generic PHY + DHCP) and an
   `esp_http_server`.
2. Serves observability endpoints (see below) and redirects its own `esp_log`
   into a ring buffer.
3. Installs the USB host stack and enumerates the attached C3's USB-Serial-JTAG
   as a CDC-ACM device.
4. On a `POST /api/v1/flash` request it pulls the staged firmware, erases the
   target region, flashes it with `esp-serial-flasher`, verifies the MD5, and
   resets the C3 into the fresh firmware — reporting progress live to the client.

## Hardware

| Item | Required |
|------|----------|
| **ESP32-S31 coreboard** (with 16 MB PSRAM) | yes — this runs the firmware |
| **ESP32-C3** target | yes — the board flashes it over USB |
| Gigabit Ethernet (cable to your cluster) | yes |
| USB cable S31 → C3 (USB-Serial-JTAG) | yes |

The S31 coreboard must be the ESP32-S31 variant with external PSRAM, since the
uploaded C3 image is staged in PSRAM before flashing.

## Project layout

```
.
├── CMakeLists.txt              # project entry point
├── sdkconfig.defaults          # target + USB host + PSRAM + HTTPD WS config
├── main/
│   ├── CMakeLists.txt
│   ├── idf_component.yml       # USB host component dependencies
│   └── main.c                  # the flasher app (app_main, flash_worker, …)
├── components/
│   ├── esp-serial-flasher/     # vendored Espressif download-protocol library
│   ├── flasher_net/            # Ethernet + HTTP/WS cluster API + flash job queue
│   ├── camera_server/          # espbrew camera API (Korvo-1 DVP cam; FEA_CAMERA-gated)
│   └── led_state/              # onboard WS2812 status-LED state machine (GPIO60)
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
`ESP_ERR_INVALID_STATE`. Upstream `ESP_ERROR_CHECK` **aborts/panics the whole S31**;
`ESP_ERROR_CHECK_WITHOUT_ABORT` only logs the benign error and continues. The normal C3 path is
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
   upload its own plugin segments. **Note:** not exercised by the S31 flasher today (no SDIO in
   this project) — kept as a vendored enhancement, lower priority for upstreaming.

> The auto-generated `src/stubs/esp_stub_*.c` files are regenerated from `esp-flasher-stub` by
> `gen_stub_sources.py` — do not hand-edit; bump the stub release and regenerate.

## Build & flash

Requires an ESP-IDF v6.2 toolchain and the `esp32s31` target support.

```bash
idf.py set-target esp32s31
idf.py build flash monitor
```

## Driving it with espbrew

Client for flashing over HTTP: [espbrew-go](https://github.com/georgik/espbrew-go)

The board discovers itself on the LAN. Point espbrew at it and flash:

```bash
export ESPBREW_CLUSTER=<espbrew-host>   # the S31's address on the cluster
espbrew flash
```

The board answers `GET /api/v1/devices` with the attached C3
(`status:"available"`, `path:"/dev/ttyACM0"`, `vid:"0x303a"`, `pid:"0x1001"`,
`chip_type:"esp32c3"`), so espbrew can select it and upload + flash a firmware
image end-to-end.

## Observability

Once the board is on the network, open a browser or `curl` its IP:

| URL | What it shows |
|-----|---------------|
| `/`     | index + Ethernet link status |
| `/logs`     | the S31's own `esp_log` progress (real-time) |
| `/c3logs`   | the C3's serial console, relayed over the USB CDC-ACM link |
| `GET /api/v1/devices`          | JSON list of attached devices |
| `POST /api/v1/flash/upload`    | stage firmware (multipart `firmware` field) → `{file_id,size}` |
| `POST /api/v1/flash`           | submit a flash job → `{job_id,status,device_path}` |
| `GET /api/v1/flash/{job_id}/progress` | WebSocket progress stream (`init` → `progress` → `complete`/`failed`) |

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
  C3 reboots into its new firmware before the MD5 acknowledgement can come back.
  That is expected; a completed write loop is treated as success.
- **Explicit reset.** After a successful flash the C3 is explicitly reset with
  `esp_loader_reset_target()` so it boots the freshly-written firmware. Unlike a
  plain USB-CDC device, the C3's USB-Serial-JTAG stays *enumerated* across the
  reboot, so there is no USB "disconnect" event to wait for.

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
| Flash | rotating rainbow | writing firmware to the C3 |
| Reboot | quick white flash | target (C3) has been reset into new firmware |
| Idle | solid green | flash done, waiting for the next job |
| Error | pulsing red | a flash job failed (target/link error) |
| Panic | solid red | panic / crash (set from the CPU panic hook) |

The LED is driven by its own low-priority task (`components/led_state`), so the
breathing / colour animations never have to be coordinated from the flash worker.
Brightness is kept very low (`LED_BRIGHT_MAX` ≈ 5% of full); the operational green
was additionally dimmed because the green LED chip is much brighter than red/blue.

## How this relates to the Rust flasher

This C port is a **reference implementation** of the S31→C3 flashing path that
previously lived in Rust (`spi-slave`'s `flasher.rs` / `usb_monitor.rs`). The
point of having both is diagnostic: if this C reference flashes the C3
successfully while the Rust port hangs, the bug is in the Rust USB transport; if
it hangs the same way, the bug is in the S31 USB host transport.

## License

Apache-2.0. The vendored `esp-serial-flasher` component retains its own
Espressif license (see `components/esp-serial-flasher/LICENSE`).

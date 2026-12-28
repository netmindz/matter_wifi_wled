# Matter WiFi WLED Bridge

ESP32 firmware that bridges [Matter](https://csa-iot.org/all-solutions/matter/) smart home protocol to [WLED](https://kno.wled.ge/) LED controllers over WiFi. Uses a **Matter Bridge architecture** so each WLED device appears as an independently named light in Apple Home, Google Home, and Amazon Alexa.

```
Apple Home / Google Home / Alexa
        |
    (Matter over WiFi)
        |
     ESP32 bridge (Aggregator)
        ├── Bridged Node 1 ──(HTTP JSON API)──> WLED device 1
        ├── Bridged Node 2 ──(HTTP JSON API)──> WLED device 2
        └── Bridged Node N ──(HTTP JSON API)──> WLED device N
        |
    Web config UI
```

## Features

- **Matter-compatible** — works with Apple Home, Google Home, and Alexa
- **Bridge architecture** — each WLED device gets its own name in smart home apps
- **Stable endpoint IDs** — MAC-based persistence keeps devices stable across reboots
- **Up to 14 WLED lights** — each exposed as an independent bridged endpoint
- **Full color control** — hue/saturation, CIE XY, and color temperature (mireds)
- **mDNS auto-discovery** — finds WLED devices on your network automatically
- **Web configuration UI** — captive portal for WiFi setup, device management, live updates via SSE
- **WiFi-only commissioning** — no Bluetooth/BLE required
- **OTA updates** — update firmware over the network via ArduinoOTA or web UI
- **Factory reset** — Matter-only reset preserves WiFi credentials

## Hardware

| Target | Board | Flash | Status |
|--------|-------|-------|--------|
| `esp32s3` (default) | ESP32-S3-DevKitC-1 | 8MB | Tested, recommended |
| `esp32s3_16mb` | ESP32-S3-DevKitC-1-N16R8 | 16MB | Tested |
| `esp32` | ESP32 DevKit | 8MB | Experimental |

All targets require **8MB flash** minimum (the firmware is ~2MB, and 8MB allows OTA with two 3MB app partitions). Classic ESP32 builds and links successfully but is considered experimental — IRAM is at ~82% utilisation. ESP32-C3/C6 may work but have not been tested.

## Quick Start

### Browser Install (Easiest)

Visit the [web installer](https://netmindz.github.io/matter_wifi_wled/) in Chrome or Edge to flash directly from your browser via USB.

### Build from Source

**Prerequisites:** [PlatformIO](https://platformio.org/) (CLI or IDE)

```bash
git clone https://github.com/netmindz/matter_wifi_wled.git
cd matter_wifi_wled
pio run -e esp32s3        # ESP32-S3 with 8MB flash (default)
# or: pio run -e esp32    # Classic ESP32 with 8MB flash
pio run -e esp32s3 -t upload
```

The first build takes several minutes as it downloads and compiles the ESP-IDF Matter SDK from source.

### Setup

1. Connect to the **MatterWLED-Setup** WiFi network
2. Configure your home WiFi in the captive portal
3. Open the device's IP in a browser to discover and add WLED devices
4. Pair with your smart home platform using the pairing code shown in the web UI

### Matter Pairing

The device uses WiFi-only on-network commissioning. After connecting to your WiFi network, it advertises via mDNS. Pair using:

- **Google Home** — Add device > Matter-enabled device > enter pairing code
- **Apple Home** — Add Accessory > scan QR code or enter manual code
- **Alexa** — Devices > Add Device > Other > Matter > enter pairing code

Default pairing code: `34970112332` (test credentials — change before production)

## Architecture

The firmware uses PlatformIO's **dual framework mode** (`arduino` + `espidf`). Arduino provides OTA and WiFi management. ESP-IDF provides the HTTP server (`esp_http_server` with SSE for live UI updates), compiles the Matter SDK (`esp_matter`) from source via the IDF Component Manager, and generates a proper sdkconfig with BLE disabled.

### Matter Bridge Topology

```
Endpoint 0  — Root Node (Basic Information)
Endpoint 1  — Aggregator (device type 0x000E, bridge container)
Endpoint 2  — Bridged Node + Extended Color Light (WLED device 1)
Endpoint 3  — Bridged Node + Extended Color Light (WLED device 2)
  ...
```

Each bridged node carries a `bridged_device_basic_information` cluster (0x0039) with per-endpoint `node_label`, `product_name`, and `unique_id` attributes. This is what allows controllers like Google Home to display each WLED device with its own name instead of a single "WLED Bridge".

### Endpoint ID Persistence

Controllers only know a light by its endpoint ID, so every light keeps its ID forever: after a restart, when the list is reordered, and when other lights are added or removed. The ID of a removed light is not given to another one, and a light that is added again gets its old ID back.

The bridge stores the IDs in the `mtwled_epmap` NVS namespace, by the device's MAC address. Lights that were added by hand have no MAC address and are stored by host and port, so they get a new ID when their address changes.

At most 14 lights are available in Matter: esp_matter is configured for 16 endpoints, and the root node and the aggregator use two of them.

Changes to the light list take effect at the next restart. Until then the bridge keeps working with the previous list, and the web page shows that a restart is needed.

### Source Files

| File | Purpose |
|------|---------|
| `src/main.cpp` | Entry point, setup/loop, ArduinoOTA |
| `src/matter_manager.cpp` | Matter stack: bridge topology, endpoints, attribute callbacks |
| `src/web_ui.cpp` | esp_http_server, REST API, SSE event stream, captive portal, WiFi management |
| `src/config_store.cpp` | NVS persistence for light configuration |
| `src/wled_discovery.cpp` | mDNS discovery of WLED devices on the network |
| `src/wled_output.cpp` | HTTP POST to WLED `/json/state` API |

### Build Scripts

| Script | Purpose |
|--------|---------|
| `setup_matter_component.py` | Pre-script: copies `idf_component.yml`, patches TypeTraits.h |
| `generate_embed_files.py` | Post-script: generates `.S` cert embed files, patches TypeTraits.h |
| `fix_nodelist.py` | Pre-script: fixes SCons `NodeList` flattening in dual-framework builds |

### Key Build Decisions

- **No BLE** — `CONFIG_BT_ENABLED` is not set. WiFi-only commissioning avoids the BT controller crash that occurs with precompiled Arduino framework libs.
- **Shared mDNS stack** — `CONFIG_USE_MINIMAL_MDNS` is disabled so CHIP uses the ESP-IDF mDNS service instead of its own "minimal mDNS". This allows both Matter commissioning advertising and WLED device discovery (`mdns_query_ptr`) to share a single mDNS stack.
- **C++20 downgrade** — The Matter SDK's `TypeTraits.h` has broken C++23 syntax. CMakeLists.txt downgrades from `gnu++2b` to `gnu++20`.
- **Native HTTP client** — Uses ESP-IDF's `esp_http_client` instead of Arduino's `HTTPClient` to avoid `ssl_client` linker errors in dual-framework mode.
- **esp_netif for WiFi state** — After Matter starts, Arduino's `WiFi.status()` reports disconnected (state 254) even when connected. All WiFi state queries use `esp_netif` directly.

## Matter Factory Reset

Reset Matter commissioning state without losing WiFi credentials:

**Via web UI:** Use the factory reset button in the web interface.

**Via REST API:**
```bash
curl -X POST http://<device-ip>/api/matter/reset
```

This erases Matter fabric data (`chip-config`, `chip-counters`, `chip-factory`, `CHIP_KVS`, `esp_matter_kvs`, `node`, `mtwled_epmap` NVS namespaces) and restarts the device. WiFi credentials and light configuration are preserved, but endpoint IDs will be reassigned on next boot.

## Partition Table (8MB Flash — Default)

| Partition | Offset | Size |
|-----------|--------|------|
| nvs | 0x9000 | 20KB |
| otadata | 0xE000 | 8KB |
| app0 (OTA 0) | 0x10000 | 3MB |
| app1 (OTA 1) | 0x310000 | 3MB |
| spiffs | 0x610000 | 256KB |
| coredump | 0x650000 | 64KB |

A 16MB variant is available in `partitions/matter_wled_16MB.csv` (used by the `esp32s3_16mb` environment) with the same app partitions plus a larger spiffs.

## Test Credentials

These are Matter test VID/PID values. They work for development and pairing with Google Home, Apple Home, and Alexa. Replace with allocated values before production.

| Parameter | Value |
|-----------|-------|
| Vendor ID | `0xFFF1` |
| Product ID | `0x8000` |
| Passcode | `20202021` |
| Discriminator | `3840` |

## Testing

Integration tests run against a live device over the network using pytest:

```bash
pip install pytest requests
BRIDGE_IP=<device-ip> pytest tests/ -v
```

Tests cover the REST API (status, config, light states), SSE event stream, WLED mDNS discovery, web UI, config persistence, and bridge-to-WLED forwarding. Run `pytest tests/ --run-destructive` to include tests that modify device state (factory reset, config wipe).

See [AGENTS.md](AGENTS.md#tests) for full test documentation.

## Based On

This project is based on the [Matter over WiFi usermod](https://github.com/netmindz/WLED-MM/tree/matter-over-wifi/usermods/matter_over_wifi/) for WLED-MM, extracted into a standalone bridge firmware. See [research.md](research.md) for detailed technical notes on the implementation.

## License

MIT

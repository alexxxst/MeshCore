# Power Saving

MeshCore saves power in two independent ways: the MCU sleeps while there is no
work, and the radio can be duty-cycled (RX sniff) in a future build. This page
describes what the current firmware actually does and how to measure it.

## ESP32

### CPU frequency

All ESP32 node builds inherit `ESP32_CPU_FREQ=80` from `[esp32_base]` in
`platformio.ini`. 80 MHz is the practical minimum for WiFi and BLE; lower
frequencies make the wireless stack unreliable. A variant can override it with
a later `-D`, for example the T-Deck keeps 160 MHz for its TFT UI:

```ini
build_flags =
  ${esp32_base.build_flags}
  -D ESP32_CPU_FREQ=160
```

### Light sleep (repeater)

`powersaving on` enables light sleep on ESP32 repeaters. The first sleep is
delayed by 120 seconds after boot, then the repeater calls
`esp_light_sleep_start()` whenever there is no pending work. While asleep:

- the SX1262 stays in continuous RX;
- a LoRa packet raises DIO1 and wakes the MCU;
- a 30 second timer wakes the MCU for scheduled jobs (adverts, time sync);
- on repeaters with a display, the user button wakes the MCU and inhibits sleep
  for 30 seconds so the screen can be read;
- on UART-bridge boards, three edges on UART0 wake the MCU and inhibit sleep for
  5 seconds. The first one or two received characters are lost by design.

Native USB CDC boards (for example Heltec V4) do not arm UART wake. They also
inhibit light sleep while a USB CDC host is attached, because light sleep stops
the USB Serial/JTAG peripheral. Unplug the data lines, use a charge-only cable
or run from the battery to let the node sleep.

Bridge builds do not support `powersaving`.

### BLE companions

All ESP32 BLE companions keep the BLE stack active. The difference is whether
the Arduino core can put the controller and CPU into modem sleep between
events.

The ESP32-S3 companions are built against a self-hosted power-management
Arduino core (Arduino 2.0.17 / ESP-IDF 4.4.7 with `CONFIG_PM_ENABLE` and
`CONFIG_BT_CTRL_MODEM_SLEEP`) and enable it at boot:

```cpp
esp_bt_sleep_enable();
esp_pm_configure({ .max_freq_mhz = 80, .min_freq_mhz = 10, .light_sleep_enable = ... });
```

The list is `Heltec_v3_companion_radio_ble`, `heltec_v4_companion_radio_ble`,
`Heltec_E213_companion_radio_ble`, `Heltec_E290_companion_ble`,
`Heltec_Wireless_Paper_companion_radio_ble`, `ThinkNode_M5_companion_radio_ble`,
`LilyGo_TBeam_1W_companion_radio_ble`, `MTL_1_companion_radio_ble` and
`MTL_1_SX1268_companion_radio_ble`.

`light_sleep_enable` is only true on boards with a HW USB CDC (currently the
V4): that is where the USB console can be kept alive with a PM lock and the
full light-sleep saving is available. USBCDC and UART boards keep BLE modem
sleep and DFS but stay out of light sleep, so their serial console is not
disturbed.

Measured on a V4.2 with WiFi off:

| State | USB host attached | Data-less power source |
|---|---:|---:|
| BLE advertising, no phone | ~23-25 mA | ~18-20 mA |
| BLE connected, idle | ~24 mA | ~18 mA |
| BLE transfer | ~33 mA | - |

With WiFi enabled the current rises as expected (~38-40 mA on V4.2 in the
production build, where light sleep is held off for the whole WiFi session).
The CPU is kept out of light sleep while USB CDC or WiFi is active
(`ESP_PM_NO_LIGHT_SLEEP` lock); BLE modem sleep and frequency scaling still run.

The LNA is on by default. On V4.3, `set radio.fem.rxgain off` saves about
13 mA at the cost of RX sensitivity; V4.2 (GC1109) does not expose that control.

The classic ESP32 T-Beam BLE companions are intentionally left on the stock
Arduino core and only get the BLE timing below. All BLE companions keep:

- advertising every 200 ms instead of the 20-40 ms Bluedroid default;
- a 30 ms connection interval while the app is syncing and a 100 ms interval
  with slave latency 2 after 5 seconds of link silence;
- supervision timeouts kept inside Apple's accessory rules.

The PM core is scoped to the companion environments above; repeater and
room-server targets keep the stock core. The environments download the
`pm-cores` release built by `.github/workflows/build-pm-cores.yml` with
`platform_packages`.

### Measured example

On a Heltec V4 repeater (ESP32-S3, 80 MHz, OLED off):

| State | Current |
|---|---:|
| Awake, USB CDC attached | ~35-40 mA |
| Light sleep, powered from a data-less source | ~7.5 mA |
| One LoRa repeat (TX/FEM peak) | up to ~0.8 A for the packet airtime |

The 7.5 mA floor is mostly the SX1262 in continuous RX plus the FEM/LNA and
board quiescent current. Use a supply that can deliver the TX peak; a small
power bank may shut down at the low sleep current.

### Clock drift

Light sleep keeps `millis()` and the system clock monotonic, but the RTC slow
clock is an RC oscillator, so the mesh clock drifts slowly (roughly seconds per
day, not backwards jumps). Repeater time sync corrects forward drift from
trusted adverts; a fast clock can only be pulled back by a direct zero-hop
advert. Boards with a DS3231/RV3028 use the external RTC automatically. See
[Repeater Time Sync](./time_sync.md).

## nRF52

- Companions sleep whenever there is no pending work: `sd_app_evt_wait()` (or
  `WFE` without the SoftDevice). LoRa DIO1, BLE events, USB and the FreeRTOS
  tick all wake the MCU.
- Repeaters use the same event-driven sleep, but only after `powersaving on`.
  The flag is deliberately opt-in.
- Most boards enable the internal DC/DC converter. Boards with
  `NRF52_POWER_MANAGEMENT` also protect the battery from over-discharge; see
  [nRF52 Power Management](./nrf52_power_management.md).
- The radio still listens continuously, so it dominates the idle current.
  Duty-cycled RX is the next large step, not an MCU change.

## Room server and sensor firmware

The shared `powersaving` preference exists for these roles, but their current
main loops do not call `board.sleep()`. Do not expect the flag to reduce their
current until that is wired up.

## Not implemented

- RX duty cycle / sniff (radio stays in continuous RX).
- BLE modem sleep for the classic ESP32 T-Beam companions (left stock by decision) and C3/C6 variants.
- Automatic backward correction of a fast RTC.

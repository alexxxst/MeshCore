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

ESP32 companions do not put the MCU to sleep in this tree: sleeping would stop
the BLE controller. Their idle consumption is reduced by BLE timing instead:

- advertising every 200 ms instead of the 20-40 ms Bluedroid default;
- a 30 ms connection interval while the app is syncing and a 100 ms interval
  with slave latency 2 after 5 seconds of link silence;
- supervision timeouts kept inside Apple's accessory rules.

Real ESP32 companion sleep needs an Arduino core with power management and BLE
modem sleep enabled.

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
- MCU sleep for BLE companions on ESP32.
- Automatic backward correction of a fast RTC.

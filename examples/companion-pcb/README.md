# Companion PCB Examples

These configurations target a custom ESP32-C3 companion PCB for the Daikin
EKHHE display/controller bus. The companion PCB is not publicly released yet, so
these files are mainly intended for boards supplied directly to early users.

The board uses an onboard RS485 transceiver and an optional two-channel CT clamp
analog frontend.

## Files

- `factory.yaml`: provisioning image for boards supplied pre-flashed. It starts
  a setup access point, supports captive portal upload, supports Improv over
  USB serial, and keeps RS485 transmit disabled.
- `minimal.yaml`: normal starting configuration for the companion PCB.
- [`status-led.yaml`](status-led.yaml): the minimal application with D2/LED1
  showing ESPHome status, including Wi-Fi connection warnings; D1/LED2 stays off.
- `ct-clamps.yaml`: companion PCB configuration with the two CT clamp inputs
  enabled.

## Pin Mapping

| Function | ESP32-C3 pin |
| --- | --- |
| RS485 RX | `GPIO5` |
| RS485 TX | `GPIO4` |
| RS485 driver enable | `GPIO2` |
| CT1 ADC | `GPIO0` |
| CT2 ADC | `GPIO1` |
| LED1 / D2 (V1.0.0 and V1.1.0, active high) | `GPIO6` |
| LED2 / D1 (V1.0.0 and V1.1.0, active high) | `GPIO7` |

`GPIO2` is an ESP32-C3 strapping pin. The examples set
`ignore_strapping_warning: true` where that pin is used.

The factory image is intentionally bus-passive. It should be replaced with
`minimal.yaml`, `status-led.yaml`, `ct-clamps.yaml`, or a user-specific
configuration before normal operation.

The setup access point in `factory.yaml` is intentionally open for local
provisioning; do not leave the factory image installed as the normal operating
firmware.

## Wi-Fi And Device Status LED

Use [`status-led.yaml`](status-led.yaml) for V1.0.0 or V1.1.0 boards. This
complete example includes the normal Daikin application configuration. Copy it
to your ESPHome configuration directory and supply `wifi_ssid` and `wifi_password` in your local `secrets.yaml`, as for
`minimal.yaml`.

It uses ESPHome's built-in
[`status_led`](https://esphome.io/components/status_led/) on **D2/LED1, GPIO6,
active high**, with no custom blinking automation:

| D2 behavior | Meaning |
| --- | --- |
| Slow blink | An ESPHome warning, including Wi-Fi connecting/disconnected, a missing native API client, or another component warning |
| Fast blink | An ESPHome component error, such as a setup failure |
| Off | No active ESPHome warning or error |

This is a general device-status indicator. Wi-Fi can be connected while D2
still blinks because Home Assistant/API has not connected. An unlit LED is not
proof of heat-pump communication or power: it may also mean the board is off.
D1/LED2 is held off after setup. V0.1.0 had different LED wiring issues and is
not covered by this example.

To add the indicator to an existing `minimal.yaml` or `ct-clamps.yaml` node,
copy this top-level block:

```yaml
status_led:
  pin:
    number: GPIO6
    inverted: false
```

Each pin needs one owner. Remove any existing GPIO6 output, light or switch
definition first. Use this complete example as a replacement application when
moving from factory provisioning firmware.

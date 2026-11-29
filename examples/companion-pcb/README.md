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
- `minimal.yaml`: normal starting configuration for the companion PCB, with
  D2/LED1 showing Wi-Fi and device status; D1/LED2 stays off.
- `ct-clamps.yaml`: the same status indication plus the two CT clamp inputs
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
`minimal.yaml`, `ct-clamps.yaml`, or a user-specific configuration before normal
operation.

The setup access point in `factory.yaml` is intentionally open for local
provisioning; do not leave the factory image installed as the normal operating
firmware.

## Wi-Fi And Device Status LED

For V1.0.0 and V1.1.0 boards, both `minimal.yaml` and `ct-clamps.yaml` use
ESPHome's built-in [`status_led`](https://esphome.io/components/status_led/) on
**D2/LED1, GPIO6, active high**. D1/LED2 is held off after setup.

| D2 behavior | Meaning |
| --- | --- |
| Slow blink | An ESPHome warning, including Wi-Fi connecting/disconnected, a missing native API client, or another component warning |
| Fast blink | An ESPHome component error, such as a setup failure |
| Off | No active ESPHome warning or error |

This indicates general ESPHome status. Wi-Fi can be connected while D2 still
blinks because Home Assistant/API has not connected. It does not confirm
heat-pump communication. V0.1.0 had different LED wiring issues; remove the
`status_led` and `led2_holdoff` blocks when adapting these examples for that
revision.

Each pin needs one owner: remove or replace these LED definitions before using
GPIO6 or GPIO7 for a different output, light or switch.

# SONOFF Zigbee/TRV controller

This component owns all MQTT, Tasmota and Zigbee details used to manage room
sensors and SONOFF TRVZB valves. The application and GUI interact only through
`include/sonoff_zigbee.h`.

The module manages four persistent zones (three climate zones plus the bathroom
TRV). Each zone stores the IEEE address of its room sensor, the IEEE address of
its TRV and the associated damper index in NVS. Zigbee short addresses are
discovered at runtime with Tasmota `ZbInfo` and are never used as persistent
identifiers.

MQTT transport:

- broker: local ESP32-P4 broker at `127.0.0.1:1883`
- telemetry subscriptions: `tele/+/SENSOR`, `tele/+/STATE`, `stat/+/RESULT`
- the P4 accepts only payloads containing Tasmota Zigbee objects, learns the
  matching hub base topic and persists it in NVS
- command publication: `cmnd/<learned-hub-topic>/ZbSend` and `ZbInfo`

# Embedded MQTT broker service

This ESP-IDF component embeds the broker logic from
[`nopnop2002/esp-idf-mqtt-broker`](https://github.com/nopnop2002/esp-idf-mqtt-broker)
and the shared Mongoose 7.9 networking component in `components/mongoose`.

The component listens on TCP port 1883 on all interfaces. Authentication and
TLS are intentionally disabled for this first integration step. Its lifecycle
is tied to the station IPv4 events, with automatic stop/restart and retry.

The broker license text is stored in `LICENSES/`; the Mongoose license is
stored alongside its shared component.


/*
 * Embedded MQTT broker derived from nopnop2002/esp-idf-mqtt-broker.
 * The event loop remains based on Mongoose 7.9, while lifecycle and packet
 * validation are adapted for use as a reusable ESP-IDF component.
 */

#include "mqtt_broker_core.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "lwip/sockets.h"
#include "lwip/tcp.h"
#include "mongoose.h"

#define MQTT_BROKER_URL "mqtt://0.0.0.0:1883"
#define MQTT_MAX_TOPICS_PER_REQUEST 64

static const char *TAG = "mqtt_broker_core";

typedef struct mqtt_subscription {
    struct mqtt_subscription *next;
    struct mg_connection *connection;
    struct mg_str topic_filter;
    uint8_t qos;
} mqtt_subscription_t;

typedef struct mqtt_will {
    struct mqtt_will *next;
    struct mg_connection *connection;
    struct mg_str topic;
    struct mg_str payload;
    uint8_t qos;
    bool retain;
} mqtt_will_t;

struct mqtt_broker_core {
    struct mg_mgr manager;
    struct mg_connection *listener;
    mqtt_subscription_t *subscriptions;
    mqtt_will_t *wills;
    bool restart_required;
    bool shutting_down;
};

typedef struct {
    const uint8_t *current;
    const uint8_t *end;
} mqtt_cursor_t;

static bool mqtt_cursor_for_packet(const struct mg_mqtt_message *message,
                                   mqtt_cursor_t *cursor)
{
    const uint8_t *start = (const uint8_t *)message->dgram.ptr;
    const uint8_t *end = start + message->dgram.len;
    const uint8_t *p = start + 1;

    if (message->dgram.len < 2) {
        return false;
    }
    for (int i = 0; i < 4; i++) {
        if (p >= end) {
            return false;
        }
        uint8_t byte = *p++;
        if ((byte & 0x80U) == 0) {
            cursor->current = p;
            cursor->end = end;
            return true;
        }
    }
    return false;
}

static bool mqtt_read_u8(mqtt_cursor_t *cursor, uint8_t *value)
{
    if (cursor->current >= cursor->end) {
        return false;
    }
    *value = *cursor->current++;
    return true;
}

static bool mqtt_read_u16(mqtt_cursor_t *cursor, uint16_t *value)
{
    if ((size_t)(cursor->end - cursor->current) < 2) {
        return false;
    }
    *value = (uint16_t)(((uint16_t)cursor->current[0] << 8) | cursor->current[1]);
    cursor->current += 2;
    return true;
}

static bool mqtt_read_varint(mqtt_cursor_t *cursor, uint32_t *value)
{
    uint32_t result = 0;
    uint32_t multiplier = 1;

    for (int i = 0; i < 4; i++) {
        uint8_t byte;
        if (!mqtt_read_u8(cursor, &byte)) {
            return false;
        }
        result += (uint32_t)(byte & 0x7fU) * multiplier;
        if ((byte & 0x80U) == 0) {
            *value = result;
            return true;
        }
        multiplier *= 128U;
    }
    return false;
}

static bool mqtt_skip_properties(mqtt_cursor_t *cursor)
{
    uint32_t length;
    if (!mqtt_read_varint(cursor, &length) || length > (uint32_t)(cursor->end - cursor->current)) {
        return false;
    }
    cursor->current += length;
    return true;
}

static bool mqtt_read_string(mqtt_cursor_t *cursor, struct mg_str *value)
{
    uint16_t length;
    if (!mqtt_read_u16(cursor, &length) || length > (size_t)(cursor->end - cursor->current)) {
        return false;
    }
    value->ptr = (const char *)cursor->current;
    value->len = length;
    cursor->current += length;
    return true;
}

static bool mqtt_string_equals(struct mg_str left, struct mg_str right)
{
    return left.len == right.len &&
           (left.len == 0 || memcmp(left.ptr, right.ptr, left.len) == 0);
}

static bool mqtt_topic_matches(struct mg_str topic, struct mg_str filter)
{
    size_t ti = 0;
    size_t fi = 0;

    /* MQTT wildcards do not implicitly match the reserved $ topic tree. */
    if (topic.len > 0 && topic.ptr[0] == '$' && filter.len > 0 &&
        (filter.ptr[0] == '#' || filter.ptr[0] == '+')) {
        return false;
    }

    while (true) {
        if (fi >= filter.len) {
            return ti >= topic.len;
        }

        size_t filter_end = fi;
        while (filter_end < filter.len && filter.ptr[filter_end] != '/') {
            filter_end++;
        }
        size_t topic_end = ti;
        while (topic_end < topic.len && topic.ptr[topic_end] != '/') {
            topic_end++;
        }

        size_t filter_level_length = filter_end - fi;
        size_t topic_level_length = topic_end - ti;
        if (filter_level_length == 1 && filter.ptr[fi] == '#' &&
            filter_end == filter.len) {
            return true;
        }
        if (!(filter_level_length == 1 && filter.ptr[fi] == '+') &&
            (filter_level_length != topic_level_length ||
             memcmp(filter.ptr + fi, topic.ptr + ti, filter_level_length) != 0)) {
            return false;
        }

        bool filter_has_more = filter_end < filter.len;
        bool topic_has_more = topic_end < topic.len;
        if (!filter_has_more) {
            return !topic_has_more;
        }
        if (!topic_has_more) {
            return filter_end + 2 == filter.len && filter.ptr[filter_end + 1] == '#';
        }

        fi = filter_end + 1;
        ti = topic_end + 1;
    }
}

static void mqtt_remove_subscriptions(mqtt_broker_core_t *broker,
                                      struct mg_connection *connection)
{
    mqtt_subscription_t **link = &broker->subscriptions;
    while (*link != NULL) {
        mqtt_subscription_t *subscription = *link;
        if (subscription->connection == connection) {
            *link = subscription->next;
            free((void *)subscription->topic_filter.ptr);
            free(subscription);
        } else {
            link = &subscription->next;
        }
    }
}

static void mqtt_remove_will(mqtt_broker_core_t *broker,
                             struct mg_connection *connection)
{
    mqtt_will_t **link = &broker->wills;
    while (*link != NULL) {
        mqtt_will_t *will = *link;
        if (will->connection == connection) {
            *link = will->next;
            free((void *)will->topic.ptr);
            free((void *)will->payload.ptr);
            free(will);
            return;
        }
        link = &will->next;
    }
}

static void mqtt_publish_will(mqtt_broker_core_t *broker,
                              struct mg_connection *connection)
{
    for (mqtt_will_t *will = broker->wills; will != NULL; will = will->next) {
        if (will->connection != connection) {
            continue;
        }
        for (mqtt_subscription_t *subscription = broker->subscriptions;
             subscription != NULL; subscription = subscription->next) {
            if (subscription->connection == connection ||
                !mqtt_topic_matches(will->topic, subscription->topic_filter)) {
                continue;
            }
            int qos = will->qos < subscription->qos ? will->qos : subscription->qos;
            mg_mqtt_pub(subscription->connection, will->topic, will->payload, qos,
                        will->retain);
        }
        break;
    }
}

static bool mqtt_store_will(mqtt_broker_core_t *broker,
                            struct mg_connection *connection,
                            struct mg_str topic, struct mg_str payload,
                            uint8_t qos, bool retain)
{
    mqtt_remove_will(broker, connection);

    mqtt_will_t *will = calloc(1, sizeof(*will));
    if (will == NULL) {
        return false;
    }
    will->topic = mg_strdup(topic);
    will->payload = mg_strdup(payload);
    if ((topic.len > 0 && will->topic.ptr == NULL) ||
        (payload.len > 0 && will->payload.ptr == NULL)) {
        free((void *)will->topic.ptr);
        free((void *)will->payload.ptr);
        free(will);
        return false;
    }

    will->connection = connection;
    will->qos = qos > 1 ? 1 : qos;
    will->retain = retain;
    will->next = broker->wills;
    broker->wills = will;
    return true;
}

static uint8_t mqtt_add_subscription(mqtt_broker_core_t *broker,
                                     struct mg_connection *connection,
                                     struct mg_str topic_filter, uint8_t requested_qos)
{
    uint8_t granted_qos = requested_qos > 1 ? 1 : requested_qos;

    for (mqtt_subscription_t *subscription = broker->subscriptions;
         subscription != NULL; subscription = subscription->next) {
        if (subscription->connection == connection &&
            mqtt_string_equals(subscription->topic_filter, topic_filter)) {
            subscription->qos = granted_qos;
            return granted_qos;
        }
    }

    mqtt_subscription_t *subscription = calloc(1, sizeof(*subscription));
    if (subscription == NULL) {
        return 0x80;
    }
    subscription->topic_filter = mg_strdup(topic_filter);
    if (topic_filter.len > 0 && subscription->topic_filter.ptr == NULL) {
        free(subscription);
        return 0x80;
    }

    subscription->connection = connection;
    subscription->qos = granted_qos;
    subscription->next = broker->subscriptions;
    broker->subscriptions = subscription;
    return granted_qos;
}

static void mqtt_remove_subscription(mqtt_broker_core_t *broker,
                                     struct mg_connection *connection,
                                     struct mg_str topic_filter)
{
    mqtt_subscription_t **link = &broker->subscriptions;
    while (*link != NULL) {
        mqtt_subscription_t *subscription = *link;
        if (subscription->connection == connection &&
            mqtt_string_equals(subscription->topic_filter, topic_filter)) {
            *link = subscription->next;
            free((void *)subscription->topic_filter.ptr);
            free(subscription);
            return;
        }
        link = &subscription->next;
    }
}

static void mqtt_send_connack(struct mg_connection *connection, uint8_t return_code)
{
    const uint8_t mqtt_v4_response[] = {0, return_code};
    const uint8_t mqtt_v5_response[] = {0, return_code, 0};
    const uint8_t *response = connection->is_mqtt5 ? mqtt_v5_response : mqtt_v4_response;
    size_t response_size = connection->is_mqtt5 ? sizeof(mqtt_v5_response) :
                                                  sizeof(mqtt_v4_response);
    mg_mqtt_send_header(connection, MQTT_CMD_CONNACK, 0, response_size);
    mg_send(connection, response, response_size);
}

static bool mqtt_handle_connect(mqtt_broker_core_t *broker,
                                struct mg_connection *connection,
                                const struct mg_mqtt_message *message)
{
    mqtt_cursor_t cursor;
    struct mg_str protocol;
    struct mg_str client_id;
    uint8_t protocol_level;
    uint8_t flags;
    uint16_t keepalive;

    if (!mqtt_cursor_for_packet(message, &cursor) ||
        !mqtt_read_string(&cursor, &protocol) ||
        !mqtt_read_u8(&cursor, &protocol_level) ||
        !mqtt_read_u8(&cursor, &flags) ||
        !mqtt_read_u16(&cursor, &keepalive)) {
        return false;
    }

    const struct mg_str mqtt_name = mg_str("MQTT");
    if (!mqtt_string_equals(protocol, mqtt_name) ||
        (protocol_level != 4 && protocol_level != 5) || (flags & 0x01U) != 0) {
        return false;
    }

    connection->is_mqtt5 = protocol_level == 5;
    if (connection->is_mqtt5 && !mqtt_skip_properties(&cursor)) {
        return false;
    }
    if (!mqtt_read_string(&cursor, &client_id)) {
        return false;
    }

    bool has_will = (flags & 0x04U) != 0;
    uint8_t will_qos = (uint8_t)((flags >> 3) & 0x03U);
    bool will_retain = (flags & 0x20U) != 0;
    if (!has_will && (will_qos != 0 || will_retain)) {
        return false;
    }

    if (has_will) {
        struct mg_str will_topic;
        struct mg_str will_payload;
        if ((connection->is_mqtt5 && !mqtt_skip_properties(&cursor)) ||
            !mqtt_read_string(&cursor, &will_topic) ||
            !mqtt_read_string(&cursor, &will_payload) || will_qos > 1 ||
            !mqtt_store_will(broker, connection, will_topic, will_payload,
                             will_qos, will_retain)) {
            return false;
        }
    } else {
        mqtt_remove_will(broker, connection);
    }

    struct mg_str ignored;
    if (((flags & 0x80U) != 0 && !mqtt_read_string(&cursor, &ignored)) ||
        ((flags & 0x40U) != 0 && !mqtt_read_string(&cursor, &ignored)) ||
        cursor.current != cursor.end) {
        mqtt_remove_will(broker, connection);
        return false;
    }

    int enabled = 1;
    int idle_seconds = keepalive > 0 ? (int)keepalive + 10 : 70;
    int interval_seconds = 10;
    int probe_count = 1;
    setsockopt((int)(intptr_t)connection->fd, SOL_SOCKET, SO_KEEPALIVE,
               &enabled, sizeof(enabled));
    setsockopt((int)(intptr_t)connection->fd, IPPROTO_TCP, TCP_KEEPIDLE,
               &idle_seconds, sizeof(idle_seconds));
    setsockopt((int)(intptr_t)connection->fd, IPPROTO_TCP, TCP_KEEPINTVL,
               &interval_seconds, sizeof(interval_seconds));
    setsockopt((int)(intptr_t)connection->fd, IPPROTO_TCP, TCP_KEEPCNT,
               &probe_count, sizeof(probe_count));

    mqtt_send_connack(connection, 0);
    ESP_LOGI(TAG, "Client MQTT connesso: %.*s (v%d)", (int)client_id.len,
             client_id.ptr, protocol_level == 5 ? 5 : 4);
    return true;
}

static bool mqtt_handle_subscribe(mqtt_broker_core_t *broker,
                                  struct mg_connection *connection,
                                  const struct mg_mqtt_message *message)
{
    mqtt_cursor_t cursor;
    uint16_t packet_id;
    uint8_t responses[MQTT_MAX_TOPICS_PER_REQUEST];
    size_t response_count = 0;

    if (!mqtt_cursor_for_packet(message, &cursor) ||
        !mqtt_read_u16(&cursor, &packet_id) ||
        (connection->is_mqtt5 && !mqtt_skip_properties(&cursor))) {
        return false;
    }

    while (cursor.current < cursor.end) {
        struct mg_str topic_filter;
        uint8_t options;
        if (response_count >= MQTT_MAX_TOPICS_PER_REQUEST ||
            !mqtt_read_string(&cursor, &topic_filter) || topic_filter.len == 0 ||
            !mqtt_read_u8(&cursor, &options)) {
            return false;
        }
        responses[response_count++] = mqtt_add_subscription(
            broker, connection, topic_filter, options & 0x03U);
    }
    if (response_count == 0) {
        return false;
    }

    uint32_t payload_size = 2 + (connection->is_mqtt5 ? 1 : 0) + response_count;
    uint16_t network_id = mg_htons(packet_id);
    uint8_t no_properties = 0;
    mg_mqtt_send_header(connection, MQTT_CMD_SUBACK, 0, payload_size);
    mg_send(connection, &network_id, sizeof(network_id));
    if (connection->is_mqtt5) {
        mg_send(connection, &no_properties, sizeof(no_properties));
    }
    mg_send(connection, responses, response_count);
    return true;
}

static bool mqtt_handle_unsubscribe(mqtt_broker_core_t *broker,
                                    struct mg_connection *connection,
                                    const struct mg_mqtt_message *message)
{
    mqtt_cursor_t cursor;
    uint16_t packet_id;
    size_t topic_count = 0;

    if (!mqtt_cursor_for_packet(message, &cursor) ||
        !mqtt_read_u16(&cursor, &packet_id) ||
        (connection->is_mqtt5 && !mqtt_skip_properties(&cursor))) {
        return false;
    }

    while (cursor.current < cursor.end) {
        struct mg_str topic_filter;
        if (!mqtt_read_string(&cursor, &topic_filter) || topic_filter.len == 0) {
            return false;
        }
        mqtt_remove_subscription(broker, connection, topic_filter);
        topic_count++;
    }
    if (topic_count == 0) {
        return false;
    }

    uint16_t network_id = mg_htons(packet_id);
    mg_mqtt_send_header(connection, MQTT_CMD_UNSUBACK, 0,
                        connection->is_mqtt5 ? 4 : 2);
    mg_send(connection, &network_id, sizeof(network_id));
    if (connection->is_mqtt5) {
        const uint8_t response[] = {0, 0}; /* No properties, success. */
        mg_send(connection, response, sizeof(response));
    }
    return true;
}

static bool mqtt_handle_publish(mqtt_broker_core_t *broker,
                                struct mg_connection *connection,
                                const struct mg_mqtt_message *message)
{
    mqtt_cursor_t cursor;
    struct mg_str topic;
    uint16_t packet_id;

    if (!mqtt_cursor_for_packet(message, &cursor) ||
        !mqtt_read_string(&cursor, &topic) || topic.len == 0 ||
        (message->qos > 0 && !mqtt_read_u16(&cursor, &packet_id)) ||
        (connection->is_mqtt5 && !mqtt_skip_properties(&cursor))) {
        return false;
    }
    struct mg_str payload = {
        .ptr = (const char *)cursor.current,
        .len = (size_t)(cursor.end - cursor.current),
    };

    for (mqtt_subscription_t *subscription = broker->subscriptions;
         subscription != NULL; subscription = subscription->next) {
        if (!mqtt_topic_matches(topic, subscription->topic_filter)) {
            continue;
        }
        int qos = message->qos < subscription->qos ? message->qos : subscription->qos;
        mg_mqtt_pub(subscription->connection, topic, payload, qos, false);
    }
    return true;
}

static void mqtt_broker_event_handler(struct mg_connection *connection, int event,
                                      void *event_data, void *handler_data)
{
    mqtt_broker_core_t *broker = (mqtt_broker_core_t *)handler_data;

    if (event == MG_EV_ACCEPT) {
        ESP_LOGI(TAG, "Connessione TCP accettata");
    } else if (event == MG_EV_ERROR) {
        ESP_LOGW(TAG, "Errore Mongoose: %s", (const char *)event_data);
    } else if (event == MG_EV_MQTT_CMD) {
        struct mg_mqtt_message *message = (struct mg_mqtt_message *)event_data;
        bool valid = true;

        switch (message->cmd) {
            case MQTT_CMD_CONNECT:
                valid = mqtt_handle_connect(broker, connection, message);
                break;
            case MQTT_CMD_SUBSCRIBE:
                valid = mqtt_handle_subscribe(broker, connection, message);
                break;
            case MQTT_CMD_UNSUBSCRIBE:
                valid = mqtt_handle_unsubscribe(broker, connection, message);
                break;
            case MQTT_CMD_PUBLISH:
                valid = mqtt_handle_publish(broker, connection, message);
                break;
            case MQTT_CMD_PINGREQ:
                mg_mqtt_pong(connection);
                break;
            case MQTT_CMD_DISCONNECT:
                mqtt_remove_will(broker, connection);
                connection->is_closing = 1;
                break;
            default:
                break;
        }

        if (!valid) {
            ESP_LOGW(TAG, "Pacchetto MQTT non valido (comando %u), chiudo il client",
                     message->cmd);
            connection->is_closing = 1;
        }
    } else if (event == MG_EV_CLOSE) {
        if (connection == broker->listener) {
            broker->listener = NULL;
            if (!broker->shutting_down) {
                broker->restart_required = true;
            }
            return;
        }

        if (!broker->shutting_down) {
            mqtt_publish_will(broker, connection);
        }
        mqtt_remove_subscriptions(broker, connection);
        mqtt_remove_will(broker, connection);
    }
}

mqtt_broker_core_t *mqtt_broker_core_start(void)
{
    mqtt_broker_core_t *broker = calloc(1, sizeof(*broker));
    if (broker == NULL) {
        return NULL;
    }

    mg_log_set(MG_LL_ERROR);
    mg_mgr_init(&broker->manager);
    broker->listener = mg_mqtt_listen(&broker->manager, MQTT_BROKER_URL,
                                      mqtt_broker_event_handler, broker);
    if (broker->listener == NULL) {
        mg_mgr_free(&broker->manager);
        free(broker);
        return NULL;
    }
    return broker;
}

void mqtt_broker_core_poll(mqtt_broker_core_t *broker, int timeout_ms)
{
    if (broker != NULL) {
        mg_mgr_poll(&broker->manager, timeout_ms);
    }
}

bool mqtt_broker_core_restart_required(const mqtt_broker_core_t *broker)
{
    return broker == NULL || broker->restart_required || broker->listener == NULL;
}

void mqtt_broker_core_stop(mqtt_broker_core_t *broker)
{
    if (broker == NULL) {
        return;
    }

    broker->shutting_down = true;
    mg_mgr_free(&broker->manager);

    while (broker->subscriptions != NULL) {
        mqtt_subscription_t *subscription = broker->subscriptions;
        broker->subscriptions = subscription->next;
        free((void *)subscription->topic_filter.ptr);
        free(subscription);
    }
    while (broker->wills != NULL) {
        mqtt_will_t *will = broker->wills;
        broker->wills = will->next;
        free((void *)will->topic.ptr);
        free((void *)will->payload.ptr);
        free(will);
    }
    free(broker);
}

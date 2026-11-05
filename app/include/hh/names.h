/* Derived identities: device name, namespace, MQTT root, client id and ROS key-expression bounds.
 */
#ifndef HH_NAMES_H
#define HH_NAMES_H

#include <stddef.h>
#include <stdint.h>

#include "hh/config.h"

#define HH_KEYEXPR_MAX   400 /* Pico-ROS KEYEXPR_SIZE */
#define HH_ROS_NAME_MAX  120 /* full topic name incl. namespace; Pico-ROS TOPIC_MAX_NAME is 124 */
#define HH_TYPE_HASH_HEX 64

typedef struct
{
    char device_name[HH_NAME_MAX];
    char ns[HH_NS_MAX];        /* "/hotel_e19347" or configured; always starts with '/' */
    char mqtt_root[HH_NS_MAX]; /* ns without the leading '/' */
    char client_id[HH_NAME_MAX * 2];
    char hostname[HH_NAME_MAX + 1];
    char node_name[HH_NAME_MAX];
} hh_names_t;

/* Resolve every "auto" from the configuration and the 6-byte MAC. Fails only on overflow. */
hh_err_t hh_names_resolve(const hh_config_t *cfg, const uint8_t mac[6], hh_names_t *out);

/* Full ROS topic name for a relative or absolute configured topic. Returns length or -1. */
int hh_names_ros_topic(const hh_names_t *n, const char *cfg_topic, char *out, size_t cap);

/* Full MQTT topic for a relative configured topic. Returns length or -1. */
int hh_names_mqtt_topic(const hh_names_t *n, const char *cfg_topic, char *out, size_t cap);

/* Worst-case rmw_zenoh liveliness token length for a topic, as Pico-ROS builds it. Used to reject
 * configurations whose key expressions would exceed HH_KEYEXPR_MAX. */
size_t hh_names_liveliness_len(const hh_names_t *n, const char *full_topic, size_t type_name_len,
                               uint8_t domain_id);

#endif

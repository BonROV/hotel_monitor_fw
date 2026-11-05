/* CDR encoders for the ROS 2 topics (picoserdes + Micro-CDR). Each writes the 4-byte little-endian
 * encapsulation header and returns the total length or -1 on overflow. The caller zero-fills `buf`
 * so alignment padding is deterministic. Single caller at a time (static string scratch). */
#ifndef HH_ROS_ENCODE_H
#define HH_ROS_ENCODE_H

#include <stddef.h>
#include <stdint.h>

#include "hh/bender.h"
#include "hh/config.h"
#include "hh/snapshot.h"
#include "hh/status.h"

typedef struct
{
    int32_t sec; /* 0/0 while the clock is not synchronised */
    uint32_t nanosec;
} hh_ros_stamp_t;

int hh_ros_encode_analog_array(const hh_snapshot_t *snap, hh_port_t port, const hh_config_t *cfg,
                               uint64_t now_ms, hh_ros_stamp_t stamp, uint8_t *buf, size_t cap);
int hh_ros_encode_digital_array(const hh_snapshot_t *snap, const hh_config_t *cfg,
                                hh_ros_stamp_t stamp, uint8_t *buf, size_t cap);
int hh_ros_encode_temperature(float celsius, hh_ros_stamp_t stamp, uint8_t *buf, size_t cap);
int hh_ros_encode_relative_humidity(float ratio, hh_ros_stamp_t stamp, uint8_t *buf, size_t cap);
int hh_ros_encode_fluid_pressure(float pascal, hh_ros_stamp_t stamp, uint8_t *buf, size_t cap);
int hh_ros_encode_raw_packet(const uint8_t *data, size_t len, hh_ros_stamp_t stamp, uint8_t *buf,
                             size_t cap);
int hh_ros_encode_color_rgba(uint8_t r, uint8_t g, uint8_t b, uint8_t w, uint8_t *buf, size_t cap);
int hh_ros_encode_nav_digital(bool port_on, bool stbd_on, hh_ros_stamp_t stamp, uint8_t *buf,
                              size_t cap);
/* Bender channels as ixys_driver publishes GFD: RawAnalogArray with scale 1.0 and kOhm in
 * proportional_value; stale or never-seen channels are omitted. */
int hh_ros_encode_bender_array(const hh_bender_state_t *b, uint64_t now_ms, hh_ros_stamp_t stamp,
                               uint8_t *buf, size_t cap);
/* RawDigitalArray, state true = the device reports status 0 (fault); stale channels omitted. */
int hh_ros_encode_bender_fault(const hh_bender_state_t *b, uint64_t now_ms, hh_ros_stamp_t stamp,
                               uint8_t *buf, size_t cap);
/* Identity carried by every DiagnosticStatus. `prefix` is the namespace without its leading '/'
 * (= MQTT root): it is the status name prefix and the hardware_id, so a board swap keeps the
 * diagnostics names; the MAC-derived device name and the firmware version are key-values. */
typedef struct
{
    const char *prefix;
    const char *device;
    const char *fw;
} hh_diag_ident_t;

/* diagnostic_msgs/DiagnosticArray: four statuses — leak, bender (when `bender` is not NULL), adc
 * (one status, per-port key-values) and system (liveness, heap, transports, env, serial drops). */
int hh_ros_encode_diagnostics(const hh_health_t *h, const hh_snapshot_t *snap,
                              const hh_bender_state_t *bender, const hh_config_t *cfg,
                              uint64_t now_ms, const hh_diag_ident_t *id, hh_ros_stamp_t stamp,
                              uint8_t *buf, size_t cap);

#endif

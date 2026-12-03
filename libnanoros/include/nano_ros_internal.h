#ifndef NANO_ROS_INTERNAL_H
#define NANO_ROS_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>
#include "protocol.h"

// How the optional time module (nano_ros_time.c) plugs into the core. The core only calls through
// these, so boards that never call nros_time_init don't pull the module in
typedef struct {
    uint64_t (*now_us)(void);
    bool (*request_due)(uint64_t now_us); // core asks this when the transmitter is free
    void (*on_request_sent)(uint64_t sent_us);
    void (*on_reply)(const nros_time_sync_payload_t *reply, uint64_t rx_us);
} nros_time_hooks_t;

void nros_internal_set_time_hooks(const nros_time_hooks_t *hooks);

#endif // NANO_ROS_INTERNAL_H

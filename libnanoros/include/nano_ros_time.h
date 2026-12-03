#ifndef NANO_ROS_TIME_H
#define NANO_ROS_TIME_H

#include <stdbool.h>
#include <stdint.h>

// Optional: maps the board's uptime onto the agent's realtime clock. After nros_time_init,
// nros_spin() sends TIME_SYNC requests in free transmit slots while connected and folds the replies
// in. Small corrections are slewed so stamps never jump, a big change is only taken once a few
// syncs agree on it. Link libnanoros_time to use it.

typedef uint64_t (*nros_micros_fn)(void);

typedef struct {
    nros_micros_fn now_us;       // board uptime in microseconds, e.g. time_us_64
    uint32_t unsynced_period_ms; // between requests until the first good sync, 0 picks 250
    uint32_t synced_period_ms;   // between requests after that, 0 picks 5000
    uint32_t reply_timeout_ms;   // give up on a reply after this and ask again, 0 picks 100
} nros_time_config_t;

void nros_time_init(const nros_time_config_t *cfg);

// True once any sync has succeeded, and it stays true across reconnects
bool nros_time_synced(void);

// Agent epoch in nanoseconds for a board uptime, only meaningful once nros_time_synced()
int64_t nros_time_epoch_nanos(uint64_t uptime_us);

#endif // NANO_ROS_TIME_H

#include "nano_ros_time.h"
#include "nano_ros_internal.h"
#include <stdio.h>

// Max rate stamps chase a new offset. Must beat the agent's own clock slew (Linux caps at 500 ppm)
#define NROS_TIME_MAX_SLEW_PPM 1000
// Offset changes bigger than this are treated as an agent clock step rather than slewed
#define NROS_TIME_STEP_THRESHOLD_NS 100000000ll
// A step needs this many syncs in a row agreeing within NROS_TIME_STEP_AGREE_NS
#define NROS_TIME_STEP_CONFIRM_COUNT 3
#define NROS_TIME_STEP_AGREE_NS 5000000ll
// Syncs slower than 2x the best recent round trip plus this margin are dropped
#define NROS_TIME_RTT_MARGIN_US 1000

#define NROS_TIME_DEFAULT_UNSYNCED_PERIOD_MS 250
#define NROS_TIME_DEFAULT_SYNCED_PERIOD_MS 5000
#define NROS_TIME_DEFAULT_REPLY_TIMEOUT_MS 100

static nros_time_config_t config;

// Epoch is uptime plus an offset that slews from slew_start_offset toward target_offset at a
// bounded rate, so periodic syncs never make stamps jump
static bool synced = false;
static uint64_t slew_start_us;
static int64_t slew_start_offset_ns;
static int64_t target_offset_ns;
static uint32_t best_rtt_us;
static int64_t step_candidate_ns;
static unsigned step_candidate_count = 0;

static bool request_outstanding = false;
static uint64_t request_sent_us;
static uint64_t last_request_us;
static bool requested_once = false;

static inline int64_t abs_ns(int64_t value) {
    return value < 0 ? -value : value;
}

// Offset from uptime to agent epoch at the given uptime, following the current slew
static int64_t offset_at(uint64_t uptime_us) {
    // samples from before the slew started just get its start offset
    if (uptime_us <= slew_start_us) {
        return slew_start_offset_ns;
    }

    int64_t max_change_ns = (int64_t) (uptime_us - slew_start_us) * NROS_TIME_MAX_SLEW_PPM / 1000;
    int64_t change_ns = target_offset_ns - slew_start_offset_ns;
    if (change_ns > max_change_ns)
        change_ns = max_change_ns;
    else if (change_ns < -max_change_ns)
        change_ns = -max_change_ns;

    return slew_start_offset_ns + change_ns;
}

// Starts a new slew toward offset_ns from wherever the current one has gotten to, or jumps to it
static void set_offset(uint64_t now_us, int64_t offset_ns, bool step) {
    slew_start_offset_ns = step ? offset_ns : offset_at(now_us);
    slew_start_us = now_us;
    target_offset_ns = offset_ns;
}

static bool request_due(uint64_t now_us) {
    if (request_outstanding) {
        if (now_us - request_sent_us < (uint64_t) config.reply_timeout_ms * 1000) {
            return false;
        }
        request_outstanding = false; // lost, try again
    }

    if (!requested_once) {
        return true;
    }

    uint32_t period_ms = synced ? config.synced_period_ms : config.unsynced_period_ms;
    return now_us - last_request_us >= (uint64_t) period_ms * 1000;
}

static void on_request_sent(uint64_t sent_us) {
    request_outstanding = true;
    requested_once = true;
    request_sent_us = sent_us;
    last_request_us = sent_us;
}

static void on_reply(const nros_time_sync_payload_t *reply, uint64_t rx_us) {
    // only the reply to the request in flight, a late one would be measured wrong
    if (!request_outstanding || reply->board_uptime_us != request_sent_us) {
        return;
    }
    request_outstanding = false;

    uint64_t sent_us = reply->board_uptime_us;
    uint32_t rtt_us = rx_us - sent_us;
    int64_t offset_ns = (int64_t) reply->agent_epoch_ns - (int64_t) ((sent_us + rx_us) / 2) * 1000;

    if (!synced) {
        set_offset(rx_us, offset_ns, true);
        best_rtt_us = rtt_us;
        synced = true;
        printf("time synced (rtt %lu us)\n", (unsigned long) rtt_us);
        return;
    }

    // track the best recent round trip, slowly forgetting it in case the bus gets busier
    if (rtt_us < best_rtt_us)
        best_rtt_us = rtt_us;
    else
        best_rtt_us += (rtt_us - best_rtt_us) / 16;

    // offset error can be up to half the round trip, so skip slow syncs
    if (rtt_us > 2 * best_rtt_us + NROS_TIME_RTT_MARGIN_US) {
        return;
    }

    int64_t change_ns = offset_ns - offset_at(rx_us);
    if (abs_ns(change_ns) > NROS_TIME_STEP_THRESHOLD_NS) {
        // either a bad sync or the agent clock stepped, only follow it if it holds
        if (step_candidate_count > 0 && abs_ns(offset_ns - step_candidate_ns) < NROS_TIME_STEP_AGREE_NS) {
            step_candidate_count++;
        }
        else {
            step_candidate_count = 1;
        }
        step_candidate_ns = offset_ns;

        if (step_candidate_count >= NROS_TIME_STEP_CONFIRM_COUNT) {
            printf("agent clock stepped by %ld ms, stepping stamps\n", (long) (change_ns / 1000000));
            set_offset(rx_us, offset_ns, true);
            step_candidate_count = 0;
        }
        return;
    }

    step_candidate_count = 0;
    set_offset(rx_us, offset_ns, false);
}

static nros_time_hooks_t hooks = {
    .request_due = request_due,
    .on_request_sent = on_request_sent,
    .on_reply = on_reply,
};

void nros_time_init(const nros_time_config_t *cfg) {
    config = *cfg;
    if (!config.unsynced_period_ms)
        config.unsynced_period_ms = NROS_TIME_DEFAULT_UNSYNCED_PERIOD_MS;
    if (!config.synced_period_ms)
        config.synced_period_ms = NROS_TIME_DEFAULT_SYNCED_PERIOD_MS;
    if (!config.reply_timeout_ms)
        config.reply_timeout_ms = NROS_TIME_DEFAULT_REPLY_TIMEOUT_MS;

    hooks.now_us = config.now_us;
    nros_internal_set_time_hooks(&hooks);
}

bool nros_time_synced(void) {
    return synced;
}

int64_t nros_time_epoch_nanos(uint64_t uptime_us) {
    return (int64_t) uptime_us * 1000 + offset_at(uptime_us);
}

/* SPDX-License-Identifier: MIT */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <drivers/input_processor.h>
#include <drivers/behavior.h>
#include <zmk/behavior.h>

#define GAP_MS 180
#define CROSS_COUNTS 24
#define Q8_ONE 256
/* Speed in counts/ms (Q8), with a gentle smoothstep gain curve. */
#define ACCEL_START_Q8 307  /* ~1.2 counts/ms */
#define ACCEL_FULL_Q8 1280  /* 5 counts/ms */
#define ACCEL_MAX_Q8 384    /* 1.5x relative to selected sensitivity */
#define ACCEL_FILTER_MS 35
#define ACCEL_SPEED_LIMIT_Q8 (8 * Q8_ONE)

/* Software presets; hardware CPI is unchanged. Reset on reboot or deep sleep. */
static atomic_t sensitivity = ATOMIC_INIT(Q8_ONE);

#if DT_HAS_COMPAT_STATUS_OKAY(charybdis_behavior_sensitivity)
#define DT_DRV_COMPAT charybdis_behavior_sensitivity
static int sensitivity_pressed(struct zmk_behavior_binding *binding,
                               struct zmk_behavior_binding_event event) {
    ARG_UNUSED(event);
    static const int gains[] = {192, 256, 384};
    if (binding->param1 >= ARRAY_SIZE(gains)) {
        return -EINVAL;
    }
    atomic_set(&sensitivity, gains[binding->param1]);
    return ZMK_BEHAVIOR_OPAQUE;
}
static int sensitivity_released(struct zmk_behavior_binding *binding,
                                struct zmk_behavior_binding_event event) {
    ARG_UNUSED(binding);
    ARG_UNUSED(event);
    return ZMK_BEHAVIOR_OPAQUE;
}
static const struct behavior_driver_api sensitivity_api = {
    .locality = BEHAVIOR_LOCALITY_CENTRAL,
    .binding_pressed = sensitivity_pressed,
    .binding_released = sensitivity_released,
};
#define SENS_INST(n) BEHAVIOR_DT_INST_DEFINE(n, NULL, NULL, NULL, NULL, POST_KERNEL, \
    CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &sensitivity_api);
DT_INST_FOREACH_STATUS_OKAY(SENS_INST)
#undef DT_DRV_COMPAT
#endif

#if DT_HAS_COMPAT_STATUS_OKAY(charybdis_input_processor_motion)
#define DT_DRV_COMPAT charybdis_input_processor_motion

enum motion_mode { ADAPTIVE, AXIS_LOCK };
struct motion_config { enum motion_mode mode; };
struct motion_data {
    int32_t x, y;
    int32_t rem_x, rem_y;
    int32_t gain;
    int32_t filtered_speed_q8;
    int32_t cross;
    int64_t last_frame;
    int64_t frame_start;
    uint8_t axis; /* 0 undecided, 1 X, 2 Y */
    bool pending;
};

static int32_t abs_count(int32_t v) { return v < 0 ? -v : v; }

static int motion_handle(const struct device *dev, struct input_event *evt,
                         uint32_t p1, uint32_t p2,
                         struct zmk_input_processor_state *state) {
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(state);
    if (evt->type != INPUT_EV_REL ||
        (evt->code != INPUT_REL_X && evt->code != INPUT_REL_Y)) {
        return ZMK_INPUT_PROC_CONTINUE;
    }
    struct motion_data *d = dev->data;
    const struct motion_config *cfg = dev->config;
    int64_t now = k_uptime_get();
    bool x_axis = evt->code == INPUT_REL_X;
    int32_t raw = CLAMP(evt->value, -16000, 16000);

    /* badjeff reports X first (sync=false if Y follows), Y last (sync=true);
     * an isolated X or Y is already synchronized. Never drop a sync event. */
    if (!d->pending || now - d->frame_start > GAP_MS ||
        (x_axis && d->pending)) {
        d->x = d->y = 0;
        d->frame_start = now;
        if (!d->last_frame || now - d->last_frame > GAP_MS) {
            d->axis = 0;
            d->cross = 0;
            d->filtered_speed_q8 = 0;
            d->rem_x = d->rem_y = 0;
        }
        if (cfg->mode == ADAPTIVE) {
            /* Smoothstep: zero slope at both ends, 1.0..1.5x gain. */
            int32_t t = CLAMP((d->filtered_speed_q8 - ACCEL_START_Q8) * Q8_ONE /
                                  (ACCEL_FULL_Q8 - ACCEL_START_Q8),
                              0, Q8_ONE);
            int32_t curve = t * t * (3 * Q8_ONE - 2 * t) / (Q8_ONE * Q8_ONE);
            int32_t adaptive = Q8_ONE + (ACCEL_MAX_Q8 - Q8_ONE) * curve / Q8_ONE;
            d->gain = adaptive * atomic_get(&sensitivity) / Q8_ONE;
        }
    }
    if (x_axis) { d->x = raw; } else { d->y = raw; }
    d->pending = !evt->sync;

    if (cfg->mode == AXIS_LOCK) {
        /* Buffer the vector until sync; forward zero for the first event so
         * the upstream listener retains its normal report boundary. */
        if (!evt->sync) {
            evt->value = 0;
            return ZMK_INPUT_PROC_CONTINUE;
        }
        int32_t ax = abs_count(d->x), ay = abs_count(d->y);
        uint8_t dominant = ax > ay ? 1 : 2;
        if (!d->axis && (ax || ay)) { d->axis = dominant; }
        if (d->axis) {
            int32_t primary = d->axis == 1 ? ax : ay;
            int32_t secondary = d->axis == 1 ? ay : ax;
            if (secondary > 2 * primary && secondary > 0) {
                d->cross = MIN(d->cross + secondary, CROSS_COUNTS);
                if (d->cross >= CROSS_COUNTS) {
                    d->axis = d->axis == 1 ? 2 : 1;
                    d->cross = 0;
                }
            } else {
                d->cross = 0;
            }
        }
        evt->code = d->axis == 1 ? INPUT_REL_X : INPUT_REL_Y;
        evt->value = d->axis == 1 ? d->x : d->y;
    } else {
        /* Same gain for both axes in a frame; filtered previous speed avoids
         * changing direction by applying a different gain to X and Y. */
        int32_t *rem = x_axis ? &d->rem_x : &d->rem_y;
        int32_t numerator = raw * d->gain + *rem;
        int32_t out = numerator / Q8_ONE;
        *rem = numerator % Q8_ONE;
        evt->value = CLAMP(out, -32767, 32767);
        if (evt->sync) {
            int32_t ax = abs_count(d->x), ay = abs_count(d->y);
            int32_t magnitude = MAX(ax, ay) + MIN(ax, ay) / 2;
            int64_t dt = now - d->last_frame;
            if (!d->last_frame || dt > GAP_MS) {
                d->filtered_speed_q8 = 0;
            } else {
                /* Time-based low-pass filter (about 35 ms time constant).
                 * Bound a single noisy sample so it cannot dominate the gain. */
                int32_t elapsed = (int32_t)MAX(dt, 1);
                int32_t measured = MIN(magnitude * Q8_ONE / elapsed,
                                       ACCEL_SPEED_LIMIT_Q8);
                d->filtered_speed_q8 +=
                    (measured - d->filtered_speed_q8) * elapsed /
                    (ACCEL_FILTER_MS + elapsed);
            }
        }
    }
    if (evt->sync) {
        d->last_frame = now;
        d->x = d->y = 0;
    }
    return ZMK_INPUT_PROC_CONTINUE;
}

static const struct zmk_input_processor_driver_api motion_api = {
    .handle_event = motion_handle,
};
#define MOTION_INST(n) \
    static struct motion_data motion_data_##n; \
    static const struct motion_config motion_cfg_##n = { \
        .mode = DT_ENUM_IDX(DT_DRV_INST(n), mode), \
    }; \
    DEVICE_DT_INST_DEFINE(n, NULL, NULL, &motion_data_##n, &motion_cfg_##n, \
        POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &motion_api);
DT_INST_FOREACH_STATUS_OKAY(MOTION_INST)
#undef DT_DRV_COMPAT
#endif

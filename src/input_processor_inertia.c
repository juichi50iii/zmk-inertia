/*
 * Copyright (c) 2026 Yuki Isogawa
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT zmk_input_processor_inertia

#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <dt-bindings/zmk/modifiers.h>
#include <drivers/input_processor.h>
#include <zmk/endpoints.h>
#include <zmk/hid.h>

LOG_MODULE_REGISTER(zmk_inertia, CONFIG_ZMK_LOG_LEVEL);

/*
 * Default settings
 */
#define DEFAULT_TRIGGER_MS 35
#define DEFAULT_DECAY_FACTOR_INT 85
#define DEFAULT_REPORT_INTERVAL_MS 65
#define DEFAULT_THRESHOLD_START 2
#define DEFAULT_THRESHOLD_STOP 0

/*
 * Q8 fixed-point constants
 *
 * 1.0 = 256
 * 0.5 = 128
 */
#define Q8_SHIFT 8
#define Q8_ONE (1 << Q8_SHIFT)
#define Q8_HALF (1 << (Q8_SHIFT - 1))

#define ABS16(value) ((value) < 0 ? -(value) : (value))

struct inertia_config {
    uint16_t trigger_ms;
    uint16_t decay_factor_int;
    uint16_t report_interval_ms;
    uint16_t threshold_start;
    uint16_t threshold_stop;
    bool cancel_on_ctrl;
};

struct inertia_state {
    int16_t velocity_x;
    int16_t velocity_y;

    int16_t filtered_x;
    int16_t filtered_y;

    int16_t remainder_x_q8;
    int16_t remainder_y_q8;

    bool active;
    bool inertial;
};

struct inertia_data {
    const struct device *dev;

    struct inertia_state state;
    struct k_work_delayable work;
    struct k_mutex lock;
};

/*
 * Returns true while either Ctrl modifier is active.
 */
static bool ctrl_is_active(void) {
    const struct zmk_hid_keyboard_report *report =
        zmk_hid_get_keyboard_report();

    return (report->body.modifiers & (MOD_LCTL | MOD_RCTL)) != 0;
}

/*
 * Reset all inertia state.
 *
 * The caller must hold data->lock.
 */
static void clear_inertia_state(struct inertia_data *data) {
    data->state.velocity_x = 0;
    data->state.velocity_y = 0;

    data->state.filtered_x = 0;
    data->state.filtered_y = 0;

    data->state.remainder_x_q8 = 0;
    data->state.remainder_y_q8 = 0;

    data->state.active = false;
    data->state.inertial = false;
}

/*
 * Apply the configured decay using Q8 fixed-point arithmetic.
 *
 * decay_factor_int is expressed as a percentage:
 *
 * 85 = 85%
 * 90 = 90%
 */
static void calculate_decayed_value(int16_t input_x,
                                    int16_t input_y,
                                    uint16_t decay_factor_int,
                                    int16_t *output_x,
                                    int16_t *output_y,
                                    int16_t *remainder_x_q8,
                                    int16_t *remainder_y_q8) {
    int16_t decay_factor_q8 =
        (int16_t)(((int32_t)decay_factor_int * Q8_ONE) / 100);

    int32_t ideal_x_q8 =
        ((int32_t)input_x << Q8_SHIFT) + *remainder_x_q8;

    int32_t ideal_y_q8 =
        ((int32_t)input_y << Q8_SHIFT) + *remainder_y_q8;

    int32_t decayed_x_q8 =
        (ideal_x_q8 * decay_factor_q8) >> Q8_SHIFT;

    int32_t decayed_y_q8 =
        (ideal_y_q8 * decay_factor_q8) >> Q8_SHIFT;

    int16_t decayed_x =
        (int16_t)((decayed_x_q8 + Q8_HALF) >> Q8_SHIFT);

    int16_t decayed_y =
        (int16_t)((decayed_y_q8 + Q8_HALF) >> Q8_SHIFT);

    *remainder_x_q8 =
        (int16_t)(decayed_x_q8 -
                  ((int32_t)decayed_x << Q8_SHIFT));

    *remainder_y_q8 =
        (int16_t)(decayed_y_q8 -
                  ((int32_t)decayed_y << Q8_SHIFT));

    *output_x = decayed_x;
    *output_y = decayed_y;
}

/*
 * Send one synthesized scroll report.
 *
 * ZMK 0.3 uses the plural form:
 *
 *     zmk_endpoints_send_mouse_report()
 */
static void send_scroll_report(int16_t horizontal, int16_t vertical) {
    zmk_hid_mouse_scroll_set(horizontal, vertical);
    zmk_endpoints_send_mouse_report();

    /*
     * Clear the HID state immediately after sending so the generated
     * inertia does not leak into later mouse-button or pointing reports.
     */
    zmk_hid_mouse_scroll_set(0, 0);
}

/*
 * Called repeatedly while inertial scrolling is active.
 */
static void inertia_work_callback(struct k_work *work) {
    struct k_work_delayable *delayable_work =
        k_work_delayable_from_work(work);

    struct inertia_data *data =
        CONTAINER_OF(delayable_work, struct inertia_data, work);

    const struct inertia_config *config = data->dev->config;

    int16_t next_x;
    int16_t next_y;

    k_mutex_lock(&data->lock, K_FOREVER);

    if (!data->state.active) {
        k_mutex_unlock(&data->lock);
        return;
    }

    if (config->cancel_on_ctrl && ctrl_is_active()) {
        clear_inertia_state(data);
        k_mutex_unlock(&data->lock);

        send_scroll_report(0, 0);

        LOG_DBG("Inertia cancelled because Ctrl is active");
        return;
    }

    calculate_decayed_value(
        data->state.filtered_x,
        data->state.filtered_y,
        config->decay_factor_int,
        &next_x,
        &next_y,
        &data->state.remainder_x_q8,
        &data->state.remainder_y_q8
    );

    /*
     * Stop once both axes have decayed to the configured threshold.
     */
    if (ABS16(next_x) <= config->threshold_stop &&
        ABS16(next_y) <= config->threshold_stop) {
        clear_inertia_state(data);
        k_mutex_unlock(&data->lock);

        send_scroll_report(0, 0);

        LOG_DBG("Inertia stopped naturally");
        return;
    }

    data->state.velocity_x = next_x;
    data->state.velocity_y = next_y;

    data->state.filtered_x = next_x;
    data->state.filtered_y = next_y;

    data->state.inertial = true;

    k_work_reschedule(
        &data->work,
        K_MSEC(config->report_interval_ms)
    );

    k_mutex_unlock(&data->lock);

    send_scroll_report(next_x, next_y);
}

/*
 * Input processor handler.
 *
 * This processor only observes:
 *
 *     INPUT_REL_WHEEL
 *     INPUT_REL_HWHEEL
 *
 * All original events continue through the normal ZMK pipeline.
 */
static int inertia_handle_event(
    const struct device *dev,
    struct input_event *event,
    uint32_t param1,
    uint32_t param2,
    struct zmk_input_processor_state *processor_state
) {
    struct inertia_data *data = dev->data;
    const struct inertia_config *config = dev->config;

    int16_t value;

    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(processor_state);

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (event->code != INPUT_REL_WHEEL &&
        event->code != INPUT_REL_HWHEEL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    value = (int16_t)event->value;

    k_mutex_lock(&data->lock, K_FOREVER);

    /*
     * Ctrl-modified scrolling is commonly used for zooming.
     * When enabled, do not generate inertia for those events.
     */
    if (config->cancel_on_ctrl && ctrl_is_active()) {
        k_work_cancel_delayable(&data->work);
        clear_inertia_state(data);

        k_mutex_unlock(&data->lock);

        LOG_DBG("Ctrl-modified scroll ignored");

        return ZMK_INPUT_PROC_CONTINUE;
    }

    /*
     * A new physical scroll input takes priority over any currently
     * synthesized inertia.
     */
    if (data->state.active && data->state.inertial) {
        k_work_cancel_delayable(&data->work);
        clear_inertia_state(data);

        LOG_DBG("Existing inertia cancelled by manual input");
    }

    /*
     * Update horizontal or vertical velocity.
     *
     * The other axis remains intact because wheel and horizontal-wheel
     * events may arrive separately as part of the same input report.
     */
    if (event->code == INPUT_REL_HWHEEL) {
        data->state.velocity_x = value;

        data->state.filtered_x =
            (int16_t)((value + data->state.filtered_x) / 2);
    }

    if (event->code == INPUT_REL_WHEEL) {
        data->state.velocity_y = value;

        data->state.filtered_y =
            (int16_t)((value + data->state.filtered_y) / 2);
    }

    /*
     * Arm inertia only when movement is large enough.
     */
    if (ABS16(data->state.velocity_x) >= config->threshold_start ||
        ABS16(data->state.velocity_y) >= config->threshold_start) {
        data->state.active = true;
        data->state.inertial = false;

        k_work_reschedule(
            &data->work,
            K_MSEC(config->trigger_ms)
        );

        LOG_DBG(
            "Inertia armed: horizontal=%d vertical=%d",
            data->state.velocity_x,
            data->state.velocity_y
        );
    }

    k_mutex_unlock(&data->lock);

    return ZMK_INPUT_PROC_CONTINUE;
}

static int inertia_init(const struct device *dev) {
    struct inertia_data *data = dev->data;

    data->dev = dev;

    clear_inertia_state(data);

    k_mutex_init(&data->lock);
    k_work_init_delayable(&data->work, inertia_work_callback);

    LOG_INF("ZMK inertia input processor initialized");

    return 0;
}

static const struct zmk_input_processor_driver_api inertia_driver_api = {
    .handle_event = inertia_handle_event,
};

#define INERTIA_DEVICE(inst)                                                   \
    static struct inertia_data inertia_data_##inst = {};                      \
                                                                               \
    static const struct inertia_config inertia_config_##inst = {              \
        .trigger_ms =                                                         \
            DT_INST_PROP_OR(inst, trigger_ms, DEFAULT_TRIGGER_MS),            \
                                                                               \
        .decay_factor_int =                                                   \
            DT_INST_PROP_OR(                                                  \
                inst,                                                         \
                decay_factor_int,                                             \
                DEFAULT_DECAY_FACTOR_INT                                      \
            ),                                                               \
                                                                               \
        .report_interval_ms =                                                 \
            DT_INST_PROP_OR(                                                  \
                inst,                                                         \
                report_interval_ms,                                           \
                DEFAULT_REPORT_INTERVAL_MS                                    \
            ),                                                               \
                                                                               \
        .threshold_start =                                                    \
            DT_INST_PROP_OR(                                                  \
                inst,                                                         \
                threshold_start,                                              \
                DEFAULT_THRESHOLD_START                                       \
            ),                                                               \
                                                                               \
        .threshold_stop =                                                     \
            DT_INST_PROP_OR(                                                  \
                inst,                                                         \
                threshold_stop,                                               \
                DEFAULT_THRESHOLD_STOP                                        \
            ),                                                               \
                                                                               \
        .cancel_on_ctrl =                                                     \
            DT_INST_PROP_OR(inst, cancel_on_ctrl, false),                     \
    };                                                                        \
                                                                               \
    DEVICE_DT_INST_DEFINE(                                                    \
        inst,                                                                 \
        inertia_init,                                                         \
        NULL,                                                                 \
        &inertia_data_##inst,                                                 \
        &inertia_config_##inst,                                               \
        POST_KERNEL,                                                          \
        CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,                                  \
        &inertia_driver_api                                                   \
    );

DT_INST_FOREACH_STATUS_OKAY(INERTIA_DEVICE)
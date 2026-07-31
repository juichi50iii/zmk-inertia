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

/* Delay after the last physical event before inertia begins. */
#define DEFAULT_TRIGGER_MS 30

/* Percentage retained on every inertia frame. */
#define DEFAULT_DECAY_FACTOR_INT 82

/* About 60 Hz. */
#define DEFAULT_REPORT_INTERVAL_MS 16

/* Minimum physical output required to arm inertia. */
#define DEFAULT_THRESHOLD_START 1

/* Stop when the remaining Q8 velocity falls below this value. */
#define DEFAULT_THRESHOLD_STOP 1

/*
 * Velocity smoothing.
 *
 * Higher values retain more of the previous measured velocity:
 *
 *   0  = no smoothing
 *   70 = moderately smooth
 *   90 = very smooth but slower to react
 */
#define DEFAULT_VELOCITY_SMOOTHING_INT 70

/*
 * Acceleration curve, measured in scroll events per second.
 *
 * At acceleration_start, gain is 1.0x.
 * At acceleration_end, gain reaches maximum_gain_int.
 */
#define DEFAULT_ACCELERATION_START 18
#define DEFAULT_ACCELERATION_END 110

/*
 * Gain is expressed as a percentage:
 *
 *   100 = 1.0x
 *   200 = 2.0x
 *   300 = 3.0x
 */
#define DEFAULT_MAXIMUM_GAIN_INT 300

/*
 * Reset the filtered velocity after this much inactivity.
 */
#define DEFAULT_VELOCITY_RESET_MS 180

/*
 * Q8 fixed-point constants
 *
 * 1.0 = 256
 * 0.5 = 128
 */
#define Q8_SHIFT 8
#define Q8_ONE (1 << Q8_SHIFT)
#define Q8_HALF (1 << (Q8_SHIFT - 1))

#define ABS32(value) ((value) < 0 ? -(value) : (value))

struct inertia_config {
    uint16_t trigger_ms;
    uint16_t decay_factor_int;
    uint16_t report_interval_ms;

    uint16_t threshold_start;
    uint16_t threshold_stop;

    uint16_t velocity_smoothing_int;

    uint16_t acceleration_start;
    uint16_t acceleration_end;
    uint16_t maximum_gain_int;

    uint16_t velocity_reset_ms;

    bool cancel_on_ctrl;
};

struct inertia_axis_state {
    /*
     * Filtered physical input speed in events-per-second, Q8.
     */
    int32_t filtered_speed_q8;

    /*
     * Most recent accelerated output velocity, Q8.
     *
     * This becomes the initial velocity used by inertia.
     */
    int32_t output_velocity_q8;

    /*
     * Fractional output carried between physical input events.
     */
    int32_t physical_remainder_q8;

    /*
     * Fractional output carried between inertia frames.
     */
    int32_t inertia_remainder_q8;

    uint32_t last_input_ms;

    int8_t last_direction;
};

struct inertia_state {
    struct inertia_axis_state x;
    struct inertia_axis_state y;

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
 * Returns:
 *
 *  -1 for negative
 *   0 for zero
 *  +1 for positive
 */
static int8_t sign_of(int32_t value) {
    if (value > 0) {
        return 1;
    }

    if (value < 0) {
        return -1;
    }

    return 0;
}

/*
 * Returns true while either Ctrl modifier is active.
 */
static bool ctrl_is_active(void) {
    const struct zmk_hid_keyboard_report *report =
        zmk_hid_get_keyboard_report();

    return (report->body.modifiers & (MOD_LCTL | MOD_RCTL)) != 0;
}

/*
 * Clear only the generated inertia state.
 *
 * Physical velocity history is retained so that a short interruption does
 * not make acceleration suddenly jump back to its minimum.
 *
 * The caller must hold data->lock.
 */
static void clear_generated_inertia(struct inertia_data *data) {
    data->state.x.output_velocity_q8 = 0;
    data->state.y.output_velocity_q8 = 0;

    data->state.x.inertia_remainder_q8 = 0;
    data->state.y.inertia_remainder_q8 = 0;

    data->state.active = false;
    data->state.inertial = false;
}

/*
 * Reset one physical axis completely.
 */
static void reset_axis(struct inertia_axis_state *axis) {
    axis->filtered_speed_q8 = 0;
    axis->output_velocity_q8 = 0;

    axis->physical_remainder_q8 = 0;
    axis->inertia_remainder_q8 = 0;

    axis->last_input_ms = 0;
    axis->last_direction = 0;
}

/*
 * Reset all state.
 *
 * The caller must hold data->lock.
 */
static void clear_all_state(struct inertia_data *data) {
    reset_axis(&data->state.x);
    reset_axis(&data->state.y);

    data->state.active = false;
    data->state.inertial = false;
}

/*
 * Convert one Q8 value to an integer while retaining its fractional part.
 *
 * Truncation is performed toward zero so positive and negative scrolling
 * behave symmetrically.
 */
static int16_t extract_q8_output(
    int32_t value_q8,
    int32_t *remainder_q8
) {
    int32_t accumulated_q8 = value_q8 + *remainder_q8;
    int32_t output;

    if (accumulated_q8 >= 0) {
        output = accumulated_q8 >> Q8_SHIFT;
    } else {
        output = -((-accumulated_q8) >> Q8_SHIFT);
    }

    *remainder_q8 =
        accumulated_q8 - (output << Q8_SHIFT);

    return (int16_t)CLAMP(output, INT16_MIN, INT16_MAX);
}

/*
 * Low-pass filter a measured speed.
 *
 * velocity_smoothing_int specifies how much of the old value remains:
 *
 *   0  -> use the new speed immediately
 *   70 -> retain 70% old, mix 30% new
 *   90 -> retain 90% old, mix 10% new
 */
static int32_t smooth_speed_q8(
    int32_t previous_q8,
    int32_t measured_q8,
    uint16_t velocity_smoothing_int
) {
    int32_t retained =
        CLAMP((int32_t)velocity_smoothing_int, 0, 100);

    int32_t incoming = 100 - retained;

    return (
        previous_q8 * retained +
        measured_q8 * incoming
    ) / 100;
}

/*
 * Calculate a continuously changing acceleration gain.
 *
 * Gain remains 1.0x below acceleration_start and increases linearly until
 * maximum_gain_int is reached at acceleration_end.
 */
static int32_t calculate_gain_q8(
    int32_t speed_q8,
    const struct inertia_config *config
) {
    int32_t speed =
        speed_q8 >> Q8_SHIFT;

    int32_t minimum_gain_q8 = Q8_ONE;

    int32_t maximum_gain_q8 =
        ((int32_t)config->maximum_gain_int * Q8_ONE) / 100;

    if (maximum_gain_q8 < Q8_ONE) {
        maximum_gain_q8 = Q8_ONE;
    }

    if (speed <= config->acceleration_start) {
        return minimum_gain_q8;
    }

    if (
        config->acceleration_end <= config->acceleration_start ||
        speed >= config->acceleration_end
    ) {
        return maximum_gain_q8;
    }

    int32_t curve_position =
        speed - config->acceleration_start;

    int32_t curve_length =
        config->acceleration_end -
        config->acceleration_start;

    int32_t gain_range_q8 =
        maximum_gain_q8 - minimum_gain_q8;

    return minimum_gain_q8 +
           (gain_range_q8 * curve_position) /
               curve_length;
}

/*
 * Measure physical input speed from event timing.
 *
 * Relative scroll events are commonly only +1 or -1. Therefore their
 * magnitude alone does not represent how quickly the ball is being moved.
 *
 * The interval between events is used instead:
 *
 *     events per second = abs(value) * 1000 / elapsed_ms
 */
static int32_t measure_speed_q8(
    int16_t value,
    uint32_t elapsed_ms
) {
    if (elapsed_ms == 0) {
        elapsed_ms = 1;
    }

    int32_t magnitude = ABS32((int32_t)value);

    int64_t speed_q8 =
        ((int64_t)magnitude * 1000 * Q8_ONE) /
        elapsed_ms;

    /*
     * Protect against an extreme value caused by two events sharing the same
     * millisecond timestamp.
     */
    int64_t maximum_speed_q8 =
        (int64_t)1000 * Q8_ONE;

    if (speed_q8 > maximum_speed_q8) {
        speed_q8 = maximum_speed_q8;
    }

    return (int32_t)speed_q8;
}

/*
 * Process one physical scroll axis.
 *
 * Returns the accelerated integer value that should continue through the
 * normal ZMK input pipeline.
 */
static int16_t process_physical_axis(
    struct inertia_axis_state *axis,
    int16_t input,
    uint32_t now_ms,
    const struct inertia_config *config
) {
    int8_t direction = sign_of(input);

    /*
     * A direction reversal should feel immediate rather than being dragged
     * through the previous direction's filtered speed.
     */
    if (
        axis->last_direction != 0 &&
        direction != 0 &&
        direction != axis->last_direction
    ) {
        axis->filtered_speed_q8 = 0;
        axis->physical_remainder_q8 = 0;
        axis->inertia_remainder_q8 = 0;
    }

    uint32_t elapsed_ms;

    if (axis->last_input_ms == 0) {
        /*
         * Treat the first event as a slow, precise movement.
         */
        elapsed_ms =
            MAX((uint32_t)config->velocity_reset_ms, 1U);
    } else {
        elapsed_ms =
            now_ms - axis->last_input_ms;
    }

    /*
     * After a pause, discard the previous smoothed speed.
     */
    if (elapsed_ms >= config->velocity_reset_ms) {
        axis->filtered_speed_q8 = 0;
        axis->physical_remainder_q8 = 0;
        axis->inertia_remainder_q8 = 0;
    }

    int32_t measured_speed_q8 =
        measure_speed_q8(input, elapsed_ms);

    axis->filtered_speed_q8 =
        smooth_speed_q8(
            axis->filtered_speed_q8,
            measured_speed_q8,
            config->velocity_smoothing_int
        );

    int32_t gain_q8 =
        calculate_gain_q8(
            axis->filtered_speed_q8,
            config
        );

    int32_t accelerated_output_q8 =
        (int32_t)input * gain_q8;

    axis->output_velocity_q8 =
        accelerated_output_q8;

    axis->last_input_ms = now_ms;
    axis->last_direction = direction;

    return extract_q8_output(
        accelerated_output_q8,
        &axis->physical_remainder_q8
    );
}

/*
 * Apply inertia decay to one Q8 velocity.
 */
static int32_t decay_velocity_q8(
    int32_t velocity_q8,
    uint16_t decay_factor_int
) {
    int32_t factor =
        CLAMP((int32_t)decay_factor_int, 0, 100);

    return (velocity_q8 * factor) / 100;
}

/*
 * Send one synthesized scroll report.
 *
 * ZMK 0.3 uses:
 *
 *     zmk_endpoints_send_mouse_report()
 */
static void send_scroll_report(
    int16_t horizontal,
    int16_t vertical
) {
    if (horizontal == 0 && vertical == 0) {
        return;
    }

    zmk_hid_mouse_scroll_set(horizontal, vertical);
    zmk_endpoints_send_mouse_report();

    /*
     * Clear the HID state immediately after sending so generated inertia
     * does not leak into later mouse-button or pointing reports.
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
        CONTAINER_OF(
            delayable_work,
            struct inertia_data,
            work
        );

    const struct inertia_config *config =
        data->dev->config;

    int16_t output_x;
    int16_t output_y;

    k_mutex_lock(&data->lock, K_FOREVER);

    if (!data->state.active) {
        k_mutex_unlock(&data->lock);
        return;
    }

    if (
        config->cancel_on_ctrl &&
        ctrl_is_active()
    ) {
        clear_all_state(data);
        k_mutex_unlock(&data->lock);

        LOG_DBG(
            "Dynamics cancelled because Ctrl is active"
        );

        return;
    }

    data->state.x.output_velocity_q8 =
        decay_velocity_q8(
            data->state.x.output_velocity_q8,
            config->decay_factor_int
        );

    data->state.y.output_velocity_q8 =
        decay_velocity_q8(
            data->state.y.output_velocity_q8,
            config->decay_factor_int
        );

    int32_t stop_threshold_q8 =
        (int32_t)config->threshold_stop *
        Q8_ONE;

    bool x_stopped =
        ABS32(data->state.x.output_velocity_q8) <=
        stop_threshold_q8;

    bool y_stopped =
        ABS32(data->state.y.output_velocity_q8) <=
        stop_threshold_q8;

    if (x_stopped) {
        data->state.x.output_velocity_q8 = 0;
        data->state.x.inertia_remainder_q8 = 0;
    }

    if (y_stopped) {
        data->state.y.output_velocity_q8 = 0;
        data->state.y.inertia_remainder_q8 = 0;
    }

    if (x_stopped && y_stopped) {
        clear_generated_inertia(data);
        k_mutex_unlock(&data->lock);

        LOG_DBG("Dynamics stopped naturally");
        return;
    }

    output_x =
        extract_q8_output(
            data->state.x.output_velocity_q8,
            &data->state.x.inertia_remainder_q8
        );

    output_y =
        extract_q8_output(
            data->state.y.output_velocity_q8,
            &data->state.y.inertia_remainder_q8
        );

    data->state.inertial = true;

    k_work_reschedule(
        &data->work,
        K_MSEC(config->report_interval_ms)
    );

    k_mutex_unlock(&data->lock);

    send_scroll_report(output_x, output_y);
}

/*
 * Input processor handler.
 *
 * This processor modifies:
 *
 *     INPUT_REL_WHEEL
 *     INPUT_REL_HWHEEL
 *
 * Physical input is accelerated before continuing through the normal ZMK
 * pipeline. A short inertia tail is generated after physical input stops.
 */
static int inertia_handle_event(
    const struct device *dev,
    struct input_event *event,
    uint32_t param1,
    uint32_t param2,
    struct zmk_input_processor_state *processor_state
) {
    struct inertia_data *data = dev->data;

    const struct inertia_config *config =
        dev->config;

    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(processor_state);

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (
        event->code != INPUT_REL_WHEEL &&
        event->code != INPUT_REL_HWHEEL
    ) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int16_t input =
        (int16_t)event->value;

    if (input == 0) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    k_mutex_lock(&data->lock, K_FOREVER);

    /*
     * Ctrl-modified scrolling is commonly used for zooming.
     *
     * When enabled, preserve the original unaccelerated event and do not
     * generate inertia.
     */
    if (
        config->cancel_on_ctrl &&
        ctrl_is_active()
    ) {
        k_work_cancel_delayable(&data->work);
        clear_all_state(data);

        k_mutex_unlock(&data->lock);

        LOG_DBG(
            "Ctrl-modified scroll passed through unchanged"
        );

        return ZMK_INPUT_PROC_CONTINUE;
    }

    /*
     * Physical input always takes priority over generated inertia.
     *
     * Keep the velocity filter, but cancel the scheduled inertia frame.
     */
    if (data->state.active) {
        k_work_cancel_delayable(&data->work);

        data->state.active = false;
        data->state.inertial = false;

        data->state.x.inertia_remainder_q8 = 0;
        data->state.y.inertia_remainder_q8 = 0;
    }

    uint32_t now_ms =
        k_uptime_get_32();

    int16_t output;

    if (event->code == INPUT_REL_HWHEEL) {
        output =
            process_physical_axis(
                &data->state.x,
                input,
                now_ms,
                config
            );
    } else {
        output =
            process_physical_axis(
                &data->state.y,
                input,
                now_ms,
                config
            );
    }

    /*
     * Replace the original physical value with the smoothly accelerated
     * result. It will continue through the remaining processor pipeline.
     */
    event->value = output;

    bool x_large_enough =
        ABS32(
            data->state.x.output_velocity_q8
        ) >=
        ((int32_t)config->threshold_start *
         Q8_ONE);

    bool y_large_enough =
        ABS32(
            data->state.y.output_velocity_q8
        ) >=
        ((int32_t)config->threshold_start *
         Q8_ONE);

    if (x_large_enough || y_large_enough) {
        data->state.active = true;
        data->state.inertial = false;

        k_work_reschedule(
            &data->work,
            K_MSEC(config->trigger_ms)
        );
    }

    LOG_DBG(
        "Dynamics: input=%d output=%d",
        input,
        output
    );

    k_mutex_unlock(&data->lock);

    return ZMK_INPUT_PROC_CONTINUE;
}

static int inertia_init(const struct device *dev) {
    struct inertia_data *data = dev->data;

    data->dev = dev;

    clear_all_state(data);

    k_mutex_init(&data->lock);

    k_work_init_delayable(
        &data->work,
        inertia_work_callback
    );

    LOG_INF(
        "ZMK scroll dynamics input processor initialized"
    );

    return 0;
}

static const struct zmk_input_processor_driver_api
    inertia_driver_api = {
        .handle_event = inertia_handle_event,
    };

#define INERTIA_DEVICE(inst)                                               \
    static struct inertia_data inertia_data_##inst = {};                  \
                                                                           \
    static const struct inertia_config inertia_config_##inst = {          \
        .trigger_ms =                                                     \
            DT_INST_PROP_OR(                                              \
                inst,                                                     \
                trigger_ms,                                               \
                DEFAULT_TRIGGER_MS                                        \
            ),                                                            \
                                                                           \
        .decay_factor_int =                                               \
            DT_INST_PROP_OR(                                              \
                inst,                                                     \
                decay_factor_int,                                         \
                DEFAULT_DECAY_FACTOR_INT                                  \
            ),                                                            \
                                                                           \
        .report_interval_ms =                                             \
            DT_INST_PROP_OR(                                              \
                inst,                                                     \
                report_interval_ms,                                       \
                DEFAULT_REPORT_INTERVAL_MS                                \
            ),                                                            \
                                                                           \
        .threshold_start =                                                \
            DT_INST_PROP_OR(                                              \
                inst,                                                     \
                threshold_start,                                          \
                DEFAULT_THRESHOLD_START                                   \
            ),                                                            \
                                                                           \
        .threshold_stop =                                                 \
            DT_INST_PROP_OR(                                              \
                inst,                                                     \
                threshold_stop,                                           \
                DEFAULT_THRESHOLD_STOP                                    \
            ),                                                            \
                                                                           \
        .velocity_smoothing_int =                                         \
            DT_INST_PROP_OR(                                              \
                inst,                                                     \
                velocity_smoothing_int,                                   \
                DEFAULT_VELOCITY_SMOOTHING_INT                            \
            ),                                                            \
                                                                           \
        .acceleration_start =                                             \
            DT_INST_PROP_OR(                                              \
                inst,                                                     \
                acceleration_start,                                       \
                DEFAULT_ACCELERATION_START                                \
            ),                                                            \
                                                                           \
        .acceleration_end =                                               \
            DT_INST_PROP_OR(                                              \
                inst,                                                     \
                acceleration_end,                                         \
                DEFAULT_ACCELERATION_END                                  \
            ),                                                            \
                                                                           \
        .maximum_gain_int =                                               \
            DT_INST_PROP_OR(                                              \
                inst,                                                     \
                maximum_gain_int,                                         \
                DEFAULT_MAXIMUM_GAIN_INT                                  \
            ),                                                            \
                                                                           \
        .velocity_reset_ms =                                              \
            DT_INST_PROP_OR(                                              \
                inst,                                                     \
                velocity_reset_ms,                                        \
                DEFAULT_VELOCITY_RESET_MS                                 \
            ),                                                            \
                                                                           \
        .cancel_on_ctrl =                                                 \
            DT_INST_PROP_OR(                                              \
                inst,                                                     \
                cancel_on_ctrl,                                           \
                false                                                     \
            ),                                                            \
    };                                                                    \
                                                                           \
    DEVICE_DT_INST_DEFINE(                                                \
        inst,                                                             \
        inertia_init,                                                     \
        NULL,                                                             \
        &inertia_data_##inst,                                             \
        &inertia_config_##inst,                                           \
        POST_KERNEL,                                                      \
        CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,                              \
        &inertia_driver_api                                               \
    );

DT_INST_FOREACH_STATUS_OKAY(INERTIA_DEVICE)
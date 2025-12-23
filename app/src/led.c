/*
 * Copyright (c) 2025
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <cannectivity/usb/class/gs_usb.h>
#include <string.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(cannectivity_led, CONFIG_CANNECTIVITY_LOG_LEVEL);

#define LED_TICK_MS 50U
#define LED_TICKS_IDENTIFY 20U

enum led_activity {
    LED_ACTIVITY_RX = 0U,
    LED_ACTIVITY_TX,
    LED_ACTIVITY_COUNT,
};

#define LED_MAX_CHANNELS CONFIG_CANNECTIVITY_MAX_CHANNELS

#define CANNECTIVITY_DT_NODE_ID DT_NODELABEL(cannectivity)
#define CANNECTIVITY_DT_HAS_CHANNEL DT_HAS_COMPAT_STATUS_OKAY(cannectivity_channel)

volatile uint8_t cannectivity_led_activity[LED_MAX_CHANNELS][LED_ACTIVITY_COUNT];

#define GPIO_DT_SPEC_GET_PHANDLE_OR_NULL(node_id, prop)               \
    COND_CODE_1(DT_NODE_HAS_PROP(node_id, prop),                      \
                (GPIO_DT_SPEC_GET(DT_PHANDLE(node_id, prop), gpios)), \
                ({.port = NULL}))

#define GPIO_DT_SPEC_GET_PHANDLE_IDX0_OR_NULL(node_id, prop)                    \
    COND_CODE_1(DT_NODE_HAS_PROP(node_id, prop),                                \
                (GPIO_DT_SPEC_GET(DT_PHANDLE_BY_IDX(node_id, prop, 0), gpios)), \
                ({.port = NULL}))

#define GPIO_DT_SPEC_GET_PHANDLE_IDX1_OR_NULL(node_id, prop)                    \
    COND_CODE_1(DT_PROP_HAS_IDX(node_id, prop, 1),                              \
                (GPIO_DT_SPEC_GET(DT_PHANDLE_BY_IDX(node_id, prop, 1), gpios)), \
                ({.port = NULL}))

struct led_ctx {
    struct gpio_dt_spec state_led;
    struct gpio_dt_spec error_led;
    struct gpio_dt_spec activity_led[LED_ACTIVITY_COUNT];
    uint16_t ch;
    bool started;
    bool error;
    bool blink_state;
#if defined(CONFIG_USBD_GS_USB_IDENTIFICATION)
    int identify_ticks;
    bool identifying;
#endif
};

#define CHANNEL_LED_GPIO_SPEC_GET(node_id)                                 \
    {                                                                      \
        .state_led = GPIO_DT_SPEC_GET_PHANDLE_OR_NULL(node_id, state_led), \
        .error_led = GPIO_DT_SPEC_GET_PHANDLE_OR_NULL(node_id, error_led), \
        .activity_led[LED_ACTIVITY_RX] =                                   \
            GPIO_DT_SPEC_GET_PHANDLE_IDX0_OR_NULL(node_id, activity_leds), \
        .activity_led[LED_ACTIVITY_TX] =                                   \
            GPIO_DT_SPEC_GET_PHANDLE_IDX1_OR_NULL(node_id, activity_leds), \
    }

#define CHANNEL_LED0_GPIO_SPEC_GET()                          \
    {                                                         \
        .state_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios), \
    }

static struct led_ctx led_ctx[] = {
#if CANNECTIVITY_DT_HAS_CHANNEL
    DT_FOREACH_CHILD_STATUS_OKAY_SEP(CANNECTIVITY_DT_NODE_ID, CHANNEL_LED_GPIO_SPEC_GET, (, ))
#elif DT_NODE_EXISTS(DT_ALIAS(led0))
    CHANNEL_LED0_GPIO_SPEC_GET()
#endif
};

BUILD_ASSERT(ARRAY_SIZE(led_ctx) <= LED_MAX_CHANNELS,
             "CONFIG_CANNECTIVITY_MAX_CHANNELS must cover all cannectivity channels");

#define LED_CTX_HAS_STATE_LED(ctx) ((ctx)->state_led.port != NULL)
#define LED_CTX_HAS_ERROR_LED(ctx) ((ctx)->error_led.port != NULL)
#define LED_CTX_HAS_ACTIVITY_LED(ctx) ((ctx)->activity_led[LED_ACTIVITY_RX].port != NULL)
#define LED_CTX_HAS_DUAL_ACTIVITY_LEDS(ctx) ((ctx)->activity_led[LED_ACTIVITY_TX].port != NULL)

static K_TIMER_DEFINE(led_timer, NULL, NULL);

static inline void led_set(const struct gpio_dt_spec *led, bool on) {
    if (led != NULL && led->port != NULL) {
        gpio_pin_set_dt(led, on ? 1 : 0);
    }
}

static void led_indicate_activity(struct led_ctx *ctx, enum led_activity type, bool on) {
    const struct gpio_dt_spec *led = NULL;
    bool value = on;

    switch (type) {
        case LED_ACTIVITY_RX:
            if (LED_CTX_HAS_ACTIVITY_LED(ctx)) {
                led = &ctx->activity_led[LED_ACTIVITY_RX];
            }
            break;

        case LED_ACTIVITY_TX:
            if (LED_CTX_HAS_DUAL_ACTIVITY_LEDS(ctx)) {
                led = &ctx->activity_led[LED_ACTIVITY_TX];
            } else if (LED_CTX_HAS_ACTIVITY_LED(ctx)) {
                led = &ctx->activity_led[LED_ACTIVITY_RX];
            }
            break;

        default:
            return;
    }

    if (led == NULL && ctx->started && LED_CTX_HAS_STATE_LED(ctx)) {
        led = &ctx->state_led;
        value = !value;
    }

    led_set(led, value);
}

static void led_timer_handler(struct k_timer *timer) {
    ARG_UNUSED(timer);

    for (int ch = 0; ch < (int)ARRAY_SIZE(led_ctx); ch++) {
        struct led_ctx *ctx = &led_ctx[ch];

#if defined(CONFIG_USBD_GS_USB_IDENTIFICATION)
        if (ctx->identifying) {
            ctx->identify_ticks--;

            if (ctx->identify_ticks == LED_TICKS_IDENTIFY / 2U) {
                led_set(&ctx->state_led, false);
                led_set(&ctx->error_led, false);
                led_indicate_activity(ctx, LED_ACTIVITY_RX, false);
                led_indicate_activity(ctx, LED_ACTIVITY_TX, false);
            } else if (ctx->identify_ticks <= 0) {
                led_set(&ctx->state_led, true);
                led_set(&ctx->error_led, true);
                led_indicate_activity(ctx, LED_ACTIVITY_RX, true);
                led_indicate_activity(ctx, LED_ACTIVITY_TX, true);
                ctx->identify_ticks = LED_TICKS_IDENTIFY;
            }
            continue;
        }
#endif

        uint8_t rx_activity = cannectivity_led_activity[ch][LED_ACTIVITY_RX];
        uint8_t tx_activity = cannectivity_led_activity[ch][LED_ACTIVITY_TX];
        cannectivity_led_activity[ch][LED_ACTIVITY_RX] = 0;
        cannectivity_led_activity[ch][LED_ACTIVITY_TX] = 0;

        if (!ctx->started) {
            led_set(&ctx->state_led, false);
            led_set(&ctx->error_led, false);
            led_indicate_activity(ctx, LED_ACTIVITY_RX, false);
            led_indicate_activity(ctx, LED_ACTIVITY_TX, false);
            continue;
        }

        if (rx_activity || tx_activity) {
            ctx->blink_state = !ctx->blink_state;

            if (rx_activity) {
                led_indicate_activity(ctx, LED_ACTIVITY_RX, ctx->blink_state);
            } else {
                led_indicate_activity(ctx, LED_ACTIVITY_RX, false);
            }

            if (tx_activity) {
                led_indicate_activity(ctx, LED_ACTIVITY_TX, ctx->blink_state);
            } else if (LED_CTX_HAS_DUAL_ACTIVITY_LEDS(ctx)) {
                led_indicate_activity(ctx, LED_ACTIVITY_TX, false);
            }
        } else {
            led_set(&ctx->state_led, true);
            led_indicate_activity(ctx, LED_ACTIVITY_RX, false);
            if (LED_CTX_HAS_DUAL_ACTIVITY_LEDS(ctx)) {
                led_indicate_activity(ctx, LED_ACTIVITY_TX, false);
            }
        }

        if (LED_CTX_HAS_ERROR_LED(ctx)) {
            led_set(&ctx->error_led, ctx->error);
        }
    }
}

int cannectivity_led_event(const struct device *dev, uint16_t ch,
                           enum gs_usb_event event, void *user_data) {
    ARG_UNUSED(dev);
    ARG_UNUSED(user_data);

    if (ch >= ARRAY_SIZE(led_ctx)) {
        return -EINVAL;
    }

    struct led_ctx *ctx = &led_ctx[ch];

    switch (event) {
        case GS_USB_EVENT_CHANNEL_STARTED:
            ctx->started = true;
            ctx->error = false;
            LOG_DBG("channel %u started", ch);
            break;

        case GS_USB_EVENT_CHANNEL_STOPPED:
            ctx->started = false;
            // ctx->error = false;  /* Clear error state when channel stops */
            LOG_DBG("channel %u stopped", ch);
            break;

        case GS_USB_EVENT_CHANNEL_ERROR_ON:
            ctx->error = true;
            break;

        case GS_USB_EVENT_CHANNEL_ERROR_OFF:
            ctx->error = false;
            break;

#if defined(CONFIG_USBD_GS_USB_IDENTIFICATION)
        case GS_USB_EVENT_CHANNEL_IDENTIFY_ON:
            ctx->identifying = true;
            ctx->identify_ticks = LED_TICKS_IDENTIFY;
            led_set(&ctx->state_led, true);
            led_set(&ctx->error_led, true);
            led_indicate_activity(ctx, LED_ACTIVITY_RX, true);
            led_indicate_activity(ctx, LED_ACTIVITY_TX, true);
            LOG_DBG("identify channel %u on", ch);
            break;

        case GS_USB_EVENT_CHANNEL_IDENTIFY_OFF:
            ctx->identifying = false;
            LOG_DBG("identify channel %u off", ch);
            break;
#endif

        default:
            break;
    }

    return 0;
}

static int led_gpio_init(const struct gpio_dt_spec *led, const char *name, int ch) {
    if (led == NULL || led->port == NULL) {
        return 0;
    }

    if (!gpio_is_ready_dt(led)) {
        LOG_ERR("%s LED for channel %u not ready", name, ch);
        return -ENODEV;
    }

    int ret = gpio_pin_configure_dt(led, GPIO_OUTPUT_INACTIVE);
    if (ret < 0) {
        LOG_ERR("failed to configure %s LED for channel %u (err %d)", name, ch, ret);
        return ret;
    }

    return 0;
}

int cannectivity_led_init(void) {
    int ret;

    memset((void *)cannectivity_led_activity, 0, sizeof(cannectivity_led_activity));

    LOG_INF("LED init: %u channel(s)", (unsigned int)ARRAY_SIZE(led_ctx));

    for (int ch = 0; ch < (int)ARRAY_SIZE(led_ctx); ch++) {
        struct led_ctx *ctx = &led_ctx[ch];
        ctx->ch = ch;

        ret = led_gpio_init(&ctx->state_led, "state", ch);
        if (ret < 0) {
            return ret;
        }

        ret = led_gpio_init(&ctx->error_led, "error", ch);
        if (ret < 0) {
            return ret;
        }

        ret = led_gpio_init(&ctx->activity_led[LED_ACTIVITY_RX], "activity[0]", ch);
        if (ret < 0) {
            return ret;
        }

        ret = led_gpio_init(&ctx->activity_led[LED_ACTIVITY_TX], "activity[1]", ch);
        if (ret < 0) {
            return ret;
        }

        if (LED_CTX_HAS_STATE_LED(ctx)) {
            LOG_INF("Ch%u: state=%s error=%s activity=%s",
                    ch,
                    LED_CTX_HAS_STATE_LED(ctx) ? "yes" : "no",
                    LED_CTX_HAS_ERROR_LED(ctx) ? "yes" : "no",
                    LED_CTX_HAS_DUAL_ACTIVITY_LEDS(ctx) ? "rx+tx" : (LED_CTX_HAS_ACTIVITY_LED(ctx) ? "rx" : "fallback"));
        }
    }

    k_timer_init(&led_timer, led_timer_handler, NULL);
    k_timer_start(&led_timer, K_MSEC(LED_TICK_MS), K_MSEC(LED_TICK_MS));

    return 0;
}

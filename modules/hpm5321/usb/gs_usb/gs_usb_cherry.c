/*
 * Copyright (c) 2025
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <cannectivity/usb/class/gs_usb.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

#include "cannectivity.h"
#include "usbd_core.h"

#define LED_ACTIVITY_RX 0
#define LED_ACTIVITY_TX 1
extern volatile uint8_t cannectivity_led_activity[][2];

LOG_MODULE_REGISTER(gs_usb_cherry, CONFIG_CANNECTIVITY_LOG_LEVEL);

/* USB endpoint addresses */
#define GS_USB_IN_EP 0x81
#define GS_USB_OUT_EP 0x02

/* Max frame size (FD + TS) */
#define GS_USB_MAX_FRAME_SIZE (sizeof(struct gs_usb_host_frame_hdr) + 64 + 4)
#define GS_USB_BUFFER_POOL_SIZE 64
#define GS_USB_BUFFER_SIZE 128
#define GS_USB_USB_MAX_PACKET_SIZE 512U

struct gs_usb_channel {
    const struct device *dev;
    uint32_t features;
    uint32_t mode;
    uint16_t ch;
    bool started;
    bool busoff;
    struct k_sem rx_overflows;
};

struct gs_usb_queued_frame {
    void *fifo_reserved;
    uint8_t data[GS_USB_BUFFER_SIZE];
    uint16_t len;
};

struct gs_usb_tx_frame {
    void *fifo_reserved;
    uint8_t data[GS_USB_MAX_FRAME_SIZE];
    uint16_t len;
    uint8_t busid;
};

struct gs_usb_echo_context {
    void *fifo_reserved;
    struct gs_usb_channel *channel;
    uint32_t echo_id;
    uint32_t can_id;
    uint8_t can_dlc;
    uint8_t flags;
    uint16_t channel_num;
    uint32_t magic;
};

USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t gs_usb_rx_buffer[GS_USB_MAX_FRAME_SIZE];
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t gs_usb_tx_buffer[GS_USB_USB_MAX_PACKET_SIZE];

static struct gs_usb_queued_frame gs_usb_buffer_pool[GS_USB_BUFFER_POOL_SIZE];

static struct gs_usb_tx_frame gs_usb_tx_pool[GS_USB_BUFFER_POOL_SIZE];

#define GS_USB_STATE_CLASS_ENABLED 0U

static struct
{
    struct gs_usb_channel channels[CONFIG_CANNECTIVITY_MAX_CHANNELS];
    size_t nchannels;
    struct gs_usb_ops ops;
    void *user_data;
    const struct device *dev;
    uint8_t busid;

    atomic_t out_pending;
    uint8_t out_pending_busid;
    uint32_t out_pending_nbytes;

    struct k_fifo rx_fifo;
    struct k_fifo rx_free_fifo;
    struct k_thread rx_thread;
    K_THREAD_STACK_MEMBER(rx_stack, 1024);

    struct k_fifo tx_fifo;
    struct k_fifo tx_free_fifo;
    struct k_thread tx_thread;
    K_THREAD_STACK_MEMBER(tx_stack, 1024);

    struct k_fifo tx_done_fifo;
    struct k_thread tx_done_thread;
    K_THREAD_STACK_MEMBER(tx_done_stack, 1024);

    struct k_sem tx_sem;

    atomic_t state;
} gs_usb_state;

static int gs_usb_reset_channel(uint16_t ch);
static void can_tx_callback(const struct device *dev, int error, void *user_data);
static void can_rx_callback(const struct device *dev, struct can_frame *frame, void *user_data);
static void can_state_change_callback(const struct device *dev, enum can_state state,
                                      struct can_bus_err_cnt err_cnt, void *user_data);
static void gs_usb_rx_thread(void *p1, void *p2, void *p3);
static void gs_usb_tx_thread(void *p1, void *p2, void *p3);
static void gs_usb_tx_done_thread(void *p1, void *p2, void *p3);


static inline struct gs_usb_queued_frame *allocate_buffer(void) {
    return (struct gs_usb_queued_frame *)k_fifo_get(&gs_usb_state.rx_free_fifo, K_NO_WAIT);
}

static inline void free_buffer(struct gs_usb_queued_frame *buf) {
    if (buf != NULL) {
        k_fifo_put(&gs_usb_state.rx_free_fifo, buf);
    }
}

static inline struct gs_usb_tx_frame *allocate_tx_frame(void) {
    return (struct gs_usb_tx_frame *)k_fifo_get(&gs_usb_state.tx_free_fifo, K_NO_WAIT);
}

static inline void free_tx_frame(struct gs_usb_tx_frame *frame) {
    if (frame != NULL) {
        k_fifo_put(&gs_usb_state.tx_free_fifo, frame);
    }
}

static void gs_usb_bittiming_to_can_timing(const struct gs_usb_device_bittiming *dbt,
                                           const struct can_timing *min,
                                           const struct can_timing *max,
                                           struct can_timing *result) {
    memset(result, 0U, sizeof(*result));

    result->sjw = dbt->sjw;
    result->prop_seg = dbt->prop_seg;
    result->phase_seg1 = dbt->phase_seg1;
    result->phase_seg2 = dbt->phase_seg2;
    result->prescaler = dbt->brp;

    /* Pass 1: Adjust prop_seg */
    if (result->prop_seg < min->prop_seg) {
        result->phase_seg1 -= (min->prop_seg - result->prop_seg);
        result->prop_seg = min->prop_seg;
    } else if (result->prop_seg > max->prop_seg) {
        result->phase_seg1 += result->prop_seg - max->prop_seg;
        result->prop_seg = max->prop_seg;
    }

    /* Pass 2: Adjust phase_seg1 */
    if (result->phase_seg1 < min->phase_seg1) {
        result->prop_seg -= (min->phase_seg1 - result->phase_seg1);
        result->phase_seg1 = min->phase_seg1;
    } else if (result->phase_seg1 > max->phase_seg1) {
        result->prop_seg += result->phase_seg1 - max->phase_seg1;
        result->phase_seg1 = max->phase_seg1;
    }

    LOG_DBG("Timing adjustment: prop_seg=%u, phase_seg1=%u, phase_seg2=%u, sjw=%u, brp=%u",
            result->prop_seg, result->phase_seg1, result->phase_seg2,
            result->sjw, result->prescaler);
}

static int handle_host_format(struct usb_setup_packet *setup, uint8_t **data, uint32_t *len) {
    struct gs_usb_host_config *hc = (struct gs_usb_host_config *)*data;

    if (*len != sizeof(*hc)) {
        LOG_ERR("Invalid host format request length: %u", *len);
        return -1;
    }

    uint32_t byte_order = sys_le32_to_cpu(hc->byte_order);
    if (byte_order != GS_USB_HOST_FORMAT_LITTLE_ENDIAN) {
        LOG_ERR("Unsupported byte order: 0x%08x", byte_order);
        return -1;
    }

    LOG_DBG("Host format validated (little endian)");
    return 0;
}

static int handle_device_config(struct usb_setup_packet *setup, uint8_t **data, uint32_t *len) {
    struct gs_usb_device_config *dc = (struct gs_usb_device_config *)gs_usb_tx_buffer;

    memset(dc, 0, sizeof(*dc));
    dc->nchannels = gs_usb_state.nchannels - 1;
    dc->sw_version = sys_cpu_to_le32(GS_USB_SW_VERSION);
    dc->hw_version = sys_cpu_to_le32(GS_USB_HW_VERSION);

    *data = (uint8_t *)dc;
    *len = sizeof(*dc);

    LOG_DBG("Device config: %u channel(s)", gs_usb_state.nchannels);
    return 0;
}

static int handle_bt_const(struct usb_setup_packet *setup, uint8_t **data, uint32_t *len) {
    uint16_t ch = setup->wValue;
    struct gs_usb_device_bt_const *bt_const = (struct gs_usb_device_bt_const *)gs_usb_tx_buffer;

    if (ch >= gs_usb_state.nchannels) {
        LOG_ERR("BT_CONST: Invalid channel %u", ch);
        return -1;
    }

    struct gs_usb_channel *channel = &gs_usb_state.channels[ch];
    const struct can_timing *min = can_get_timing_min(channel->dev);
    const struct can_timing *max = can_get_timing_max(channel->dev);
    uint32_t rate;

    if (can_get_core_clock(channel->dev, &rate) != 0) {
        LOG_ERR("Failed to get CAN core clock");
        return -1;
    }

    bt_const->feature = sys_cpu_to_le32(channel->features);
    bt_const->fclk_can = sys_cpu_to_le32(rate);
    bt_const->tseg1_min = sys_cpu_to_le32(min->prop_seg + min->phase_seg1);
    bt_const->tseg1_max = sys_cpu_to_le32(max->prop_seg + max->phase_seg1);
    bt_const->tseg2_min = sys_cpu_to_le32(min->phase_seg2);
    bt_const->tseg2_max = sys_cpu_to_le32(max->phase_seg2);
    bt_const->sjw_max = sys_cpu_to_le32(max->sjw);
    bt_const->brp_min = sys_cpu_to_le32(min->prescaler);
    bt_const->brp_max = sys_cpu_to_le32(max->prescaler);
    bt_const->brp_inc = 1;

    *data = (uint8_t *)bt_const;
    *len = sizeof(*bt_const);

    LOG_DBG("BT_CONST for channel %u: fclk=%u Hz", ch, rate);
    return 0;
}

static int handle_bt_const_ext(struct usb_setup_packet *setup, uint8_t **data, uint32_t *len) {
#ifdef CONFIG_CAN_FD_MODE
    uint16_t ch = setup->wValue;
    struct gs_usb_device_bt_const_ext *bt_const_ext =
        (struct gs_usb_device_bt_const_ext *)gs_usb_tx_buffer;

    if (ch >= gs_usb_state.nchannels) {
        LOG_ERR("BT_CONST_EXT: Invalid channel %u", ch);
        return -1;
    }

    struct gs_usb_channel *channel = &gs_usb_state.channels[ch];
    const struct can_timing *min = can_get_timing_min(channel->dev);
    const struct can_timing *max = can_get_timing_max(channel->dev);
    const struct can_timing *dmin = can_get_timing_data_min(channel->dev);
    const struct can_timing *dmax = can_get_timing_data_max(channel->dev);
    uint32_t rate;

    if (!dmin || !dmax) {
        LOG_ERR("CAN-FD timing not supported");
        return -1;
    }

    if (can_get_core_clock(channel->dev, &rate) != 0) {
        LOG_ERR("Failed to get CAN core clock");
        return -1;
    }

    /* Arbitration phase timing */
    bt_const_ext->feature = sys_cpu_to_le32(channel->features);
    bt_const_ext->fclk_can = sys_cpu_to_le32(rate);
    bt_const_ext->tseg1_min = sys_cpu_to_le32(min->prop_seg + min->phase_seg1);
    bt_const_ext->tseg1_max = sys_cpu_to_le32(max->prop_seg + max->phase_seg1);
    bt_const_ext->tseg2_min = sys_cpu_to_le32(min->phase_seg2);
    bt_const_ext->tseg2_max = sys_cpu_to_le32(max->phase_seg2);
    bt_const_ext->sjw_max = sys_cpu_to_le32(max->sjw);
    bt_const_ext->brp_min = sys_cpu_to_le32(min->prescaler);
    bt_const_ext->brp_max = sys_cpu_to_le32(max->prescaler);
    bt_const_ext->brp_inc = 1;

    /* Data phase timing */
    bt_const_ext->dtseg1_min = sys_cpu_to_le32(dmin->prop_seg + dmin->phase_seg1);
    bt_const_ext->dtseg1_max = sys_cpu_to_le32(dmax->prop_seg + dmax->phase_seg1);
    bt_const_ext->dtseg2_min = sys_cpu_to_le32(dmin->phase_seg2);
    bt_const_ext->dtseg2_max = sys_cpu_to_le32(dmax->phase_seg2);
    bt_const_ext->dsjw_max = sys_cpu_to_le32(dmax->sjw);
    bt_const_ext->dbrp_min = sys_cpu_to_le32(dmin->prescaler);
    bt_const_ext->dbrp_max = sys_cpu_to_le32(dmax->prescaler);
    bt_const_ext->dbrp_inc = 1;

    *data = (uint8_t *)bt_const_ext;
    *len = sizeof(*bt_const_ext);

    LOG_DBG("BT_CONST_EXT for channel %u", ch);
    return 0;
#else
    return -1;
#endif
}

static int handle_bittiming(struct usb_setup_packet *setup, uint8_t **data, uint32_t *len) {
    uint16_t ch = setup->wValue;
    struct gs_usb_device_bittiming *dbt = (struct gs_usb_device_bittiming *)*data;

    if (ch >= gs_usb_state.nchannels) {
        LOG_ERR("BITTIMING: Invalid channel %u", ch);
        return -1;
    }

    if (*len != sizeof(*dbt)) {
        LOG_ERR("Invalid bittiming length: %u", *len);
        return -1;
    }

    struct gs_usb_channel *channel = &gs_usb_state.channels[ch];

    if (channel->started) {
        LOG_WRN("cannot change timing for already started channel %u", ch);
        return -1;
    }

    struct gs_usb_device_bittiming dbt_parsed;
    dbt_parsed.prop_seg = sys_le32_to_cpu(dbt->prop_seg);
    dbt_parsed.phase_seg1 = sys_le32_to_cpu(dbt->phase_seg1);
    dbt_parsed.phase_seg2 = sys_le32_to_cpu(dbt->phase_seg2);
    dbt_parsed.sjw = sys_le32_to_cpu(dbt->sjw);
    dbt_parsed.brp = sys_le32_to_cpu(dbt->brp);

    LOG_DBG("Requested timing: prop_seg=%u, phase_seg1=%u, phase_seg2=%u, sjw=%u, brp=%u",
            dbt_parsed.prop_seg, dbt_parsed.phase_seg1, dbt_parsed.phase_seg2,
            dbt_parsed.sjw, dbt_parsed.brp);

    const struct can_timing *min = can_get_timing_min(channel->dev);
    const struct can_timing *max = can_get_timing_max(channel->dev);
    struct can_timing timing;

    gs_usb_bittiming_to_can_timing(&dbt_parsed, min, max, &timing);

    int err = can_set_timing(channel->dev, &timing);
    if (err != 0) {
        LOG_ERR("Failed to set timing for channel %u: %d", ch, err);
        LOG_ERR("Final values: prop_seg=%u, phase_seg1=%u, phase_seg2=%u, sjw=%u, brp=%u",
                timing.prop_seg, timing.phase_seg1, timing.phase_seg2,
                timing.sjw, timing.prescaler);
        return -1;
    }

    LOG_INF("Channel %u timing set: brp=%u, tseg1=%u, tseg2=%u, sjw=%u",
            ch, timing.prescaler, timing.prop_seg + timing.phase_seg1,
            timing.phase_seg2, timing.sjw);

    return 0;
}

static int handle_data_bittiming(struct usb_setup_packet *setup, uint8_t **data, uint32_t *len) {
#ifdef CONFIG_CAN_FD_MODE
    uint16_t ch = setup->wValue;
    struct gs_usb_device_bittiming *dbt = (struct gs_usb_device_bittiming *)*data;

    if (ch >= gs_usb_state.nchannels) {
        LOG_ERR("DATA_BITTIMING: Invalid channel %u", ch);
        return -1;
    }

    if (*len != sizeof(*dbt)) {
        LOG_ERR("Invalid data bittiming length: %u", *len);
        return -1;
    }

    struct gs_usb_channel *channel = &gs_usb_state.channels[ch];

    if (channel->started) {
        LOG_WRN("cannot change data phase timing for already started channel %u", ch);
        return -1;
    }

    struct gs_usb_device_bittiming dbt_parsed;
    dbt_parsed.prop_seg = sys_le32_to_cpu(dbt->prop_seg);
    dbt_parsed.phase_seg1 = sys_le32_to_cpu(dbt->phase_seg1);
    dbt_parsed.phase_seg2 = sys_le32_to_cpu(dbt->phase_seg2);
    dbt_parsed.sjw = sys_le32_to_cpu(dbt->sjw);
    dbt_parsed.brp = sys_le32_to_cpu(dbt->brp);

    LOG_INF("CAN-FD data timing from host: prop_seg=%u, phase_seg1=%u, phase_seg2=%u, sjw=%u, brp=%u",
            dbt_parsed.prop_seg, dbt_parsed.phase_seg1, dbt_parsed.phase_seg2,
            dbt_parsed.sjw, dbt_parsed.brp);

    const struct can_timing *dmin = can_get_timing_data_min(channel->dev);
    const struct can_timing *dmax = can_get_timing_data_max(channel->dev);

    if (!dmin || !dmax) {
        LOG_ERR("CAN-FD not supported");
        return -1;
    }

    struct can_timing timing_data;
    gs_usb_bittiming_to_can_timing(&dbt_parsed, dmin, dmax, &timing_data);

    int err = can_set_timing_data(channel->dev, &timing_data);
    if (err != 0) {
        LOG_ERR("Failed to set data timing for channel %u: %d", ch, err);
        return -1;
    }

    LOG_INF("Channel %u data timing set: brp=%u, tseg1=%u, tseg2=%u, sjw=%u (FD mode active)",
            ch, timing_data.prescaler, timing_data.prop_seg + timing_data.phase_seg1,
            timing_data.phase_seg2, timing_data.sjw);

    return 0;
#else
    return -1;
#endif
}

static int handle_mode(struct usb_setup_packet *setup, uint8_t **data, uint32_t *len) {
    uint16_t ch = setup->wValue;
    struct gs_usb_device_mode *dm = (struct gs_usb_device_mode *)*data;

    if (ch >= gs_usb_state.nchannels) {
        LOG_ERR("MODE: Invalid channel %u", ch);
        return -1;
    }

    if (*len != sizeof(*dm)) {
        LOG_ERR("Invalid mode length: %u", *len);
        return -1;
    }

    struct gs_usb_channel *channel = &gs_usb_state.channels[ch];
    uint32_t mode_cmd = sys_le32_to_cpu(dm->mode);
    uint32_t flags = sys_le32_to_cpu(dm->flags);

    if (mode_cmd == GS_USB_CHANNEL_MODE_RESET) {
        int err = gs_usb_reset_channel(ch);

        if (err != 0) {
            LOG_ERR("Failed to reset channel %u: %d", ch, err);
            return -1;
        }

        LOG_INF("Channel %u reset", ch);
        return 0;
    } else if (mode_cmd == GS_USB_CHANNEL_MODE_START) {
        if ((flags & ~channel->features) != 0) {
            LOG_ERR("Unsupported flags 0x%08x for channel %u", flags, ch);
            return -1;
        }

        if (channel->started) {
            LOG_WRN("channel %u already started", ch);
            return -1;
        }

        can_mode_t can_mode = CAN_MODE_NORMAL;

        if (flags & GS_USB_CAN_MODE_LISTEN_ONLY) {
            can_mode |= CAN_MODE_LISTENONLY;
        }
        if (flags & GS_USB_CAN_MODE_LOOP_BACK) {
            can_mode |= CAN_MODE_LOOPBACK;
        }
        if (flags & GS_USB_CAN_MODE_TRIPLE_SAMPLE) {
            can_mode |= CAN_MODE_3_SAMPLES;
        }
        if (flags & GS_USB_CAN_MODE_ONE_SHOT) {
            can_mode |= CAN_MODE_ONE_SHOT;
        }
#ifdef CONFIG_CAN_FD_MODE
        if (flags & GS_USB_CAN_MODE_FD) {
            can_mode |= CAN_MODE_FD;
        }
#endif

        int err = can_set_mode(channel->dev, can_mode);
        if (err != 0) {
            LOG_ERR("Failed to set mode for channel %u: %d", ch, err);
            return -1;
        }

        err = can_start(channel->dev);
        if (err != 0 && err != -EALREADY) {
            LOG_ERR("Failed to start channel %u: %d", ch, err);
            return -1;
        }

        if (err == -EALREADY) {
            LOG_WRN("Channel %u was already started (continuing)", ch);
        }

        channel->mode = flags;
        channel->started = true;
        channel->busoff = false;

        LOG_INF("Channel %u started with mode 0x%08x (CAN mode=%d)", ch, flags, can_mode);

        if (gs_usb_state.ops.event) {
            gs_usb_state.ops.event(gs_usb_state.dev, ch, GS_USB_EVENT_CHANNEL_STARTED,
                                   gs_usb_state.user_data);
        }

        return 0;
    }

    LOG_ERR("Unknown mode command: %u", mode_cmd);
    return -1;
}

static int handle_get_state(struct usb_setup_packet *setup, uint8_t **data, uint32_t *len) {
    uint16_t ch = setup->wValue;
    struct gs_usb_device_state *ds = (struct gs_usb_device_state *)gs_usb_tx_buffer;

    if (ch >= gs_usb_state.nchannels) {
        LOG_ERR("GET_STATE: Invalid channel %u", ch);
        return -1;
    }

    struct gs_usb_channel *channel = &gs_usb_state.channels[ch];
    struct can_bus_err_cnt err_cnt;
    enum can_state state;

    int err = can_get_state(channel->dev, &state, &err_cnt);
    if (err != 0) {
        LOG_ERR("Failed to get state for channel %u: %d", ch, err);
        return -1;
    }

    ds->rxerr = sys_cpu_to_le32(err_cnt.rx_err_cnt);
    ds->txerr = sys_cpu_to_le32(err_cnt.tx_err_cnt);

    switch (state) {
        case CAN_STATE_ERROR_ACTIVE:
            ds->state = sys_cpu_to_le32(GS_USB_CHANNEL_STATE_ERROR_ACTIVE);
            break;
        case CAN_STATE_ERROR_WARNING:
            ds->state = sys_cpu_to_le32(GS_USB_CHANNEL_STATE_ERROR_WARNING);
            break;
        case CAN_STATE_ERROR_PASSIVE:
            ds->state = sys_cpu_to_le32(GS_USB_CHANNEL_STATE_ERROR_PASSIVE);
            break;
        case CAN_STATE_BUS_OFF:
            ds->state = sys_cpu_to_le32(GS_USB_CHANNEL_STATE_BUS_OFF);
            break;
        case CAN_STATE_STOPPED:
            ds->state = sys_cpu_to_le32(GS_USB_CHANNEL_STATE_STOPPED);
            break;
        default:
            LOG_ERR("Unknown state %d for channel %u", state, ch);
            return -1;
    }

    *data = (uint8_t *)ds;
    *len = sizeof(*ds);

    return 0;
}

static int handle_timestamp(struct usb_setup_packet *setup, uint8_t **data, uint32_t *len) {
#ifdef CONFIG_USBD_GS_USB_TIMESTAMP
    if (!gs_usb_state.ops.timestamp) {
        return -1;
    }

    uint32_t timestamp;
    int err = gs_usb_state.ops.timestamp(gs_usb_state.dev, &timestamp, gs_usb_state.user_data);
    if (err != 0) {
        LOG_ERR("Failed to get timestamp: %d", err);
        return -1;
    }

    uint32_t *ts = (uint32_t *)gs_usb_tx_buffer;
    *ts = sys_cpu_to_le32(timestamp);
    *data = gs_usb_tx_buffer;
    *len = sizeof(uint32_t);

    LOG_DBG("Timestamp: 0x%08x", timestamp);
    return 0;
#else
    return -1;
#endif
}

static int handle_get_termination(struct usb_setup_packet *setup, uint8_t **data, uint32_t *len) {
#ifdef CONFIG_USB_DEVICE_GS_USB_TERMINATION
    uint16_t ch = setup->wValue;

    if (ch >= gs_usb_state.nchannels) {
        LOG_ERR("GET_TERMINATION: Invalid channel %u", ch);
        return -1;
    }

    if (!gs_usb_state.ops.get_termination) {
        LOG_DBG("Termination not supported");
        return -1;
    }

    bool terminated;
    int err = gs_usb_state.ops.get_termination(gs_usb_state.dev, ch, &terminated, gs_usb_state.user_data);
    if (err != 0) {
        LOG_ERR("Failed to get termination for channel %u: %d", ch, err);
        return -1;
    }

    struct gs_usb_device_termination_state *ts =
        (struct gs_usb_device_termination_state *)gs_usb_tx_buffer;
    ts->state = sys_cpu_to_le32(terminated ? GS_USB_CHANNEL_TERMINATION_STATE_ON : GS_USB_CHANNEL_TERMINATION_STATE_OFF);

    *data = gs_usb_tx_buffer;
    *len = sizeof(*ts);

    LOG_DBG("Channel %u termination: %s", ch, terminated ? "on" : "off");
    return 0;
#else
    return -1;
#endif
}

static int handle_set_termination(struct usb_setup_packet *setup, uint8_t **data, uint32_t *len) {
#ifdef CONFIG_USB_DEVICE_GS_USB_TERMINATION
    uint16_t ch = setup->wValue;

    if (ch >= gs_usb_state.nchannels) {
        LOG_ERR("SET_TERMINATION: Invalid channel %u", ch);
        return -1;
    }

    if (*len != sizeof(struct gs_usb_device_termination_state)) {
        LOG_ERR("Invalid termination request length: %u", *len);
        return -1;
    }

    if (!gs_usb_state.ops.set_termination) {
        LOG_DBG("Termination not supported");
        return -1;
    }

    struct gs_usb_device_termination_state *ts =
        (struct gs_usb_device_termination_state *)*data;
    uint32_t state = sys_le32_to_cpu(ts->state);

    bool terminate;
    switch (state) {
        case GS_USB_CHANNEL_TERMINATION_STATE_OFF:
            terminate = false;
            break;
        case GS_USB_CHANNEL_TERMINATION_STATE_ON:
            terminate = true;
            break;
        default:
            LOG_ERR("Invalid termination state: %u", state);
            return -1;
    }

    int err = gs_usb_state.ops.set_termination(gs_usb_state.dev, ch, terminate, gs_usb_state.user_data);
    if (err != 0) {
        LOG_ERR("Failed to set termination for channel %u: %d", ch, err);
        return -1;
    }

    LOG_INF("Channel %u termination: %s", ch, terminate ? "on" : "off");
    return 0;
#else
    return -1;
#endif
}

static int handle_identify(struct usb_setup_packet *setup, uint8_t **data, uint32_t *len) {
#ifdef CONFIG_USB_DEVICE_GS_USB_IDENTIFICATION
    uint16_t ch = setup->wValue;

    if (ch >= gs_usb_state.nchannels) {
        LOG_ERR("IDENTIFY: Invalid channel %u", ch);
        return -1;
    }

    if (*len != sizeof(struct gs_usb_identify_mode)) {
        LOG_ERR("Invalid identify request length: %u", *len);
        return -1;
    }

    if (!gs_usb_state.ops.event) {
        LOG_DBG("Identify not supported");
        return -1;
    }

    struct gs_usb_identify_mode *im = (struct gs_usb_identify_mode *)*data;
    uint32_t mode = sys_le32_to_cpu(im->mode);

    enum gs_usb_event event;
    switch (mode) {
        case GS_USB_CHANNEL_IDENTIFY_MODE_OFF:
            event = GS_USB_EVENT_CHANNEL_IDENTIFY_OFF;
            break;
        case GS_USB_CHANNEL_IDENTIFY_MODE_ON:
            event = GS_USB_EVENT_CHANNEL_IDENTIFY_ON;
            break;
        default:
            LOG_ERR("Invalid identify mode: %u", mode);
            return -1;
    }

    int err = gs_usb_state.ops.event(gs_usb_state.dev, ch, event, gs_usb_state.user_data);
    if (err != 0) {
        LOG_ERR("Identify event failed for channel %u: %d", ch, err);
        return -1;
    }

    LOG_DBG("Channel %u identify: %s", ch, mode ? "on" : "off");
    return 0;
#else
    return -1;
#endif
}

static int gs_usb_vendor_request_handler(uint8_t busid, struct usb_setup_packet *setup, uint8_t **data, uint32_t *len) {
    ARG_UNUSED(busid);

    if ((setup->bmRequestType & USB_REQUEST_TYPE_MASK) != USB_REQUEST_VENDOR) {
        return -1;
    }

    if ((setup->bmRequestType & USB_REQUEST_DIR_MASK) == USB_REQUEST_DIR_OUT) {
        /* Host to Device */
        switch (setup->bRequest) {
            case GS_USB_REQUEST_HOST_FORMAT:
                return handle_host_format(setup, data, len);
            case GS_USB_REQUEST_BITTIMING:
                return handle_bittiming(setup, data, len);
            case GS_USB_REQUEST_MODE:
                return handle_mode(setup, data, len);
            case GS_USB_REQUEST_DATA_BITTIMING:
                return handle_data_bittiming(setup, data, len);
            case GS_USB_REQUEST_IDENTIFY:
                return handle_identify(setup, data, len);
            case GS_USB_REQUEST_SET_TERMINATION:
                return handle_set_termination(setup, data, len);
            case GS_USB_REQUEST_SET_USER_ID:
                return -1;
            default:
                LOG_WRN("Unknown vendor request (OUT): 0x%02x", setup->bRequest);
                return -1;
        }
    } else {
        /* Device to Host */
        switch (setup->bRequest) {
            case GS_USB_REQUEST_BT_CONST:
                return handle_bt_const(setup, data, len);
            case GS_USB_REQUEST_DEVICE_CONFIG:
                return handle_device_config(setup, data, len);
            case GS_USB_REQUEST_BT_CONST_EXT:
                return handle_bt_const_ext(setup, data, len);
            case GS_USB_REQUEST_GET_STATE:
                return handle_get_state(setup, data, len);
            case GS_USB_REQUEST_TIMESTAMP:
                return handle_timestamp(setup, data, len);
            case GS_USB_REQUEST_GET_TERMINATION:
                return handle_get_termination(setup, data, len);
            case GS_USB_REQUEST_GET_USER_ID:
            case GS_USB_REQUEST_BERR:
                return -1;
            default:
                LOG_WRN("Unknown vendor request (IN): 0x%02x", setup->bRequest);
                return -1;
        }
    }
}

static void gs_usb_resume_bulk_out_if_pending(void) {
    if (atomic_get(&gs_usb_state.out_pending) == 0) {
        return;
    }

    atomic_set(&gs_usb_state.out_pending, 0);

    uint8_t busid = gs_usb_state.out_pending_busid;
    uint32_t nbytes = gs_usb_state.out_pending_nbytes;

    if (nbytes < sizeof(struct gs_usb_host_frame_hdr) || nbytes > GS_USB_MAX_FRAME_SIZE) {
        LOG_ERR("Pending OUT frame has invalid size: %u", nbytes);
        goto restart_read;
    }

    struct gs_usb_tx_frame *tx_frame = allocate_tx_frame();
    if (tx_frame == NULL) {
        atomic_set(&gs_usb_state.out_pending, 1);
        return;
    }

    memcpy(tx_frame->data, gs_usb_rx_buffer, nbytes);
    tx_frame->len = nbytes;
    tx_frame->busid = busid;

    k_fifo_put(&gs_usb_state.tx_fifo, tx_frame);

restart_read:
    usbd_ep_start_read(busid, GS_USB_OUT_EP, gs_usb_rx_buffer, GS_USB_MAX_FRAME_SIZE);
}

static void gs_usb_bulk_out(uint8_t busid, uint8_t ep, uint32_t nbytes) {
    ARG_UNUSED(ep);

    if (nbytes < sizeof(struct gs_usb_host_frame_hdr)) {
        LOG_ERR("Invalid frame size: %u", nbytes);
        goto restart;
    }

    if (nbytes > GS_USB_MAX_FRAME_SIZE) {
        LOG_ERR("Frame too large: %u", nbytes);
        goto restart;
    }

    struct gs_usb_tx_frame *tx_frame = allocate_tx_frame();
    if (tx_frame == NULL) {
        gs_usb_state.out_pending_busid = busid;
        gs_usb_state.out_pending_nbytes = nbytes;
        atomic_set(&gs_usb_state.out_pending, 1);

        LOG_WRN("TX buffer pool exhausted, pausing OUT read (pending %u bytes)", nbytes);
        return;
    }

    memcpy(tx_frame->data, gs_usb_rx_buffer, nbytes);
    tx_frame->len = nbytes;
    tx_frame->busid = busid;

    k_fifo_put(&gs_usb_state.tx_fifo, tx_frame);

    usbd_ep_start_read(busid, GS_USB_OUT_EP, gs_usb_rx_buffer, GS_USB_MAX_FRAME_SIZE);
    return;

restart:
    usbd_ep_start_read(busid, GS_USB_OUT_EP, gs_usb_rx_buffer, GS_USB_MAX_FRAME_SIZE);
}

static void gs_usb_bulk_in(uint8_t busid, uint8_t ep, uint32_t nbytes) {
    k_sem_give(&gs_usb_state.tx_sem);
}

static void can_tx_callback(const struct device *dev, int error, void *user_data) {
    struct gs_usb_echo_context *echo_ctx = (struct gs_usb_echo_context *)user_data;

    if (echo_ctx == NULL) {
        return;
    }

    /* LED TX activity */
    cannectivity_led_activity[echo_ctx->channel_num][LED_ACTIVITY_TX] = 1;

    k_fifo_put(&gs_usb_state.tx_done_fifo, echo_ctx);
}

static void can_rx_callback(const struct device *dev, struct can_frame *frame, void *user_data) {
    struct gs_usb_channel *channel = (struct gs_usb_channel *)user_data;

    /* LED RX activity */
    cannectivity_led_activity[channel->ch][LED_ACTIVITY_RX] = 1;

    struct gs_usb_queued_frame *qframe = allocate_buffer();
    if (qframe == NULL) {
        LOG_WRN("Buffer pool exhausted, dropping RX frame on channel %u", channel->ch);
        k_sem_give(&channel->rx_overflows);
        return;
    }

    struct gs_usb_host_frame_hdr *hdr = (struct gs_usb_host_frame_hdr *)qframe->data;

    hdr->echo_id = sys_cpu_to_le32(GS_USB_HOST_FRAME_ECHO_ID_RX_FRAME);
    hdr->can_dlc = frame->dlc;
    hdr->channel = channel->ch;
    hdr->flags = 0;
    hdr->reserved = 0;

    uint32_t can_id = frame->id;
    if (frame->flags & CAN_FRAME_IDE) {
        can_id |= GS_USB_CAN_ID_FLAG_IDE;
    }
    if (frame->flags & CAN_FRAME_RTR) {
        can_id |= GS_USB_CAN_ID_FLAG_RTR;
    }
    hdr->can_id = sys_cpu_to_le32(can_id);

#ifdef CONFIG_CAN_FD_MODE
    if (frame->flags & CAN_FRAME_FDF) {
        hdr->flags |= GS_USB_CAN_FLAG_FD;
        if (frame->flags & CAN_FRAME_BRS) {
            hdr->flags |= GS_USB_CAN_FLAG_BRS;
        }
        if (frame->flags & CAN_FRAME_ESI) {
            hdr->flags |= GS_USB_CAN_FLAG_ESI;
        }
    }
#endif

    uint8_t *frame_data = qframe->data + sizeof(struct gs_usb_host_frame_hdr);
    size_t copy_len = can_dlc_to_bytes(frame->dlc);
    size_t pad_len;

#ifdef CONFIG_CAN_FD_MODE
    if (frame->flags & CAN_FRAME_FDF) {
        pad_len = 64;
        copy_len = MIN(copy_len, 64);
    } else
#endif
    {
        pad_len = 8;
        copy_len = MIN(copy_len, 8);
    }

    memcpy(frame_data, frame->data, copy_len);
    if (pad_len > copy_len) {
        memset(frame_data + copy_len, 0, pad_len - copy_len);
    }

    qframe->len = sizeof(struct gs_usb_host_frame_hdr) + pad_len;

#ifdef CONFIG_USBD_GS_USB_TIMESTAMP
    if (gs_usb_state.ops.timestamp && (channel->mode & GS_USB_CAN_MODE_HW_TIMESTAMP)) {
        uint32_t timestamp;
        int err = gs_usb_state.ops.timestamp(gs_usb_state.dev, &timestamp, gs_usb_state.user_data);
        if (err == 0) {
            uint32_t *ts_ptr = (uint32_t *)(qframe->data + qframe->len);
            *ts_ptr = sys_cpu_to_le32(timestamp);
            qframe->len += 4;
        } else {
            LOG_ERR("Failed to get RX timestamp: %d", err);
        }
    }
#endif

    k_fifo_put(&gs_usb_state.rx_fifo, qframe);
}

static void gs_usb_tx_thread(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    LOG_INF("TX thread started");

    while (true) {
        struct gs_usb_tx_frame *tx_frame = k_fifo_get(&gs_usb_state.tx_fifo, K_FOREVER);

        if (tx_frame == NULL) {
            continue;
        }

        struct gs_usb_host_frame_hdr *hdr = (struct gs_usb_host_frame_hdr *)tx_frame->data;
        uint16_t ch = hdr->channel;

        if (ch >= gs_usb_state.nchannels) {
            LOG_ERR("Invalid channel in TX frame: %u", ch);
            goto tx_done;
        }

        struct gs_usb_channel *channel = &gs_usb_state.channels[ch];

        if (!channel->started) {
            LOG_WRN("TX frame received for stopped channel %u", ch);
            goto tx_done;
        }

        struct can_frame frame = {0};
        uint32_t can_id = sys_le32_to_cpu(hdr->can_id);

        if (can_id & GS_USB_CAN_ID_FLAG_IDE) {
            frame.flags |= CAN_FRAME_IDE;
            frame.id = can_id & CAN_EXT_ID_MASK;
        } else {
            frame.id = can_id & CAN_STD_ID_MASK;
        }

        if (can_id & GS_USB_CAN_ID_FLAG_RTR) {
            frame.flags |= CAN_FRAME_RTR;
        }

#ifdef CONFIG_CAN_FD_MODE
        if (hdr->flags & GS_USB_CAN_FLAG_FD) {
            frame.flags |= CAN_FRAME_FDF;
        }
        if (hdr->flags & GS_USB_CAN_FLAG_BRS) {
            frame.flags |= CAN_FRAME_BRS;
        }
#endif

        frame.dlc = hdr->can_dlc;

        if (!(can_id & GS_USB_CAN_ID_FLAG_RTR) && hdr->can_dlc > 0) {
            uint8_t *frame_data = tx_frame->data + sizeof(struct gs_usb_host_frame_hdr);
            size_t data_len = can_dlc_to_bytes(frame.dlc);
            memcpy(frame.data, frame_data, MIN(data_len, sizeof(frame.data)));
        }

        struct gs_usb_echo_context *echo_ctx = k_malloc(sizeof(struct gs_usb_echo_context));
        if (echo_ctx == NULL) {
            LOG_ERR("Cannot allocate echo context, dropping TX for channel %u", ch);
            goto tx_done;
        }

        echo_ctx->channel = channel;
        echo_ctx->echo_id = sys_le32_to_cpu(hdr->echo_id);
        echo_ctx->can_id = sys_le32_to_cpu(hdr->can_id);
        echo_ctx->can_dlc = hdr->can_dlc;
        echo_ctx->flags = hdr->flags;
        echo_ctx->channel_num = ch;
        echo_ctx->magic = 0xEC0ECAFE;

        if (!channel->started) {
            LOG_WRN("TX thread: channel %u stopped before can_send, freeing echo_ctx=%p",
                    ch, echo_ctx);
            k_free(echo_ctx);
            goto tx_done;
        }

        int err = can_send(channel->dev, &frame, K_FOREVER, can_tx_callback, echo_ctx);
        if (err != 0) {
            LOG_ERR("can_send failed ch=%u err=%d, freeing echo_ctx=%p", ch, err, echo_ctx);
            k_free(echo_ctx);
            goto tx_done;
        }

    tx_done:
        free_tx_frame(tx_frame);
        gs_usb_resume_bulk_out_if_pending();
    }
}

static void gs_usb_rx_thread(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    LOG_INF("RX thread started");

    while (true) {
        /* Single frame per transfer */
        struct gs_usb_queued_frame *frame = k_fifo_get(&gs_usb_state.rx_fifo, K_FOREVER);

        if (frame == NULL) {
            continue;
        }

        struct gs_usb_host_frame_hdr *hdr = (struct gs_usb_host_frame_hdr *)frame->data;
        uint16_t ch = hdr->channel;

        if (ch < gs_usb_state.nchannels) {
            struct gs_usb_channel *channel = &gs_usb_state.channels[ch];
            if (k_sem_take(&channel->rx_overflows, K_NO_WAIT) == 0) {
                hdr->flags |= GS_USB_CAN_FLAG_OVERFLOW;
            }
        }

        int ret = usbd_ep_start_write(gs_usb_state.busid, GS_USB_IN_EP,
                                      frame->data, frame->len);
        if (ret != 0) {
            LOG_ERR("USB write failed: %d", ret);
            free_buffer(frame);
            continue;
        }

        k_sem_take(&gs_usb_state.tx_sem, K_FOREVER);
        free_buffer(frame);
    }
}

static void gs_usb_tx_done_thread(void *p1, void *p2, void *p3) {
    ARG_UNUSED(p1);
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    while (true) {
        struct gs_usb_echo_context *echo_ctx =
            k_fifo_get(&gs_usb_state.tx_done_fifo, K_FOREVER);
        if (echo_ctx == NULL) {
            continue;
        }

        struct gs_usb_channel *channel = echo_ctx->channel;
        if (channel == NULL || !channel->started) {
            LOG_WRN("TX-DONE: channel invalid/stopped, skipping echo ctx=%p", echo_ctx);
            k_free(echo_ctx);
            continue;
        }

        struct gs_usb_queued_frame *echo_frame = allocate_buffer();
        if (echo_frame == NULL) {
            static uint32_t pool_exhaustion_count = 0;
            if (++pool_exhaustion_count % 1000 == 0) {
                LOG_WRN("TX-DONE: buffer pool exhausted %u times (skip echo ch=%u)",
                        pool_exhaustion_count, channel->ch);
            }
            k_free(echo_ctx);
            continue;
        }

        struct gs_usb_host_frame_hdr *echo_hdr = (struct gs_usb_host_frame_hdr *)echo_frame->data;
        echo_hdr->echo_id = sys_cpu_to_le32(echo_ctx->echo_id);
        echo_hdr->can_id = sys_cpu_to_le32(echo_ctx->can_id);
        echo_hdr->can_dlc = echo_ctx->can_dlc;
        echo_hdr->channel = echo_ctx->channel_num;
        echo_hdr->flags = echo_ctx->flags;
        echo_hdr->reserved = 0;

        size_t echo_len = sizeof(struct gs_usb_host_frame_hdr);
        if (echo_ctx->flags & GS_USB_CAN_FLAG_FD) {
            echo_len += 64;
        } else {
            echo_len += 8;
        }
        memset(echo_frame->data + sizeof(struct gs_usb_host_frame_hdr), 0,
               echo_len - sizeof(struct gs_usb_host_frame_hdr));
        echo_frame->len = echo_len;

#ifdef CONFIG_USBD_GS_USB_TIMESTAMP
        if (gs_usb_state.ops.timestamp && (channel->mode & GS_USB_CAN_MODE_HW_TIMESTAMP)) {
            uint32_t timestamp;
            int err = gs_usb_state.ops.timestamp(gs_usb_state.dev, &timestamp, gs_usb_state.user_data);
            if (err == 0) {
                uint32_t *ts_ptr = (uint32_t *)(echo_frame->data + echo_frame->len);
                *ts_ptr = sys_cpu_to_le32(timestamp);
                echo_frame->len += 4;
            }
        }
#endif

        k_fifo_put(&gs_usb_state.rx_fifo, echo_frame);
        k_free(echo_ctx);
    }
}

static void can_state_change_callback(const struct device *dev, enum can_state state,
                                      struct can_bus_err_cnt err_cnt, void *user_data) {
    struct gs_usb_channel *channel = (struct gs_usb_channel *)user_data;

    LOG_INF("Channel %u state change: %d (TX err: %u, RX err: %u)",
            channel->ch, state, err_cnt.tx_err_cnt, err_cnt.rx_err_cnt);

    bool was_busoff = channel->busoff;

    struct gs_usb_queued_frame *qframe = allocate_buffer();
    if (qframe == NULL) {
        k_sem_give(&channel->rx_overflows);
        LOG_WRN("Cannot send error frame for channel %u, buffer pool exhausted", channel->ch);
        return;
    }

    struct gs_usb_host_frame_hdr *hdr = (struct gs_usb_host_frame_hdr *)qframe->data;
    uint8_t *payload = qframe->data + sizeof(struct gs_usb_host_frame_hdr);

    hdr->echo_id = sys_cpu_to_le32(GS_USB_HOST_FRAME_ECHO_ID_RX_FRAME);
    hdr->can_dlc = can_bytes_to_dlc(8);
    hdr->channel = channel->ch;
    hdr->flags = 0;
    hdr->reserved = 0;

    uint32_t can_id = GS_USB_CAN_ID_FLAG_ERR | GS_USB_CAN_ID_FLAG_ERR_CNT;

    memset(payload, 0, 8);

    switch (state) {
        case CAN_STATE_ERROR_ACTIVE:
            can_id |= GS_USB_CAN_ID_FLAG_ERR_CRTL;
            if (was_busoff) {
                can_id |= GS_USB_CAN_ID_FLAG_ERR_RESTARTED;
            }
            payload[1] = GS_USB_CAN_ERR_CRTL_ACTIVE;
            break;
        case CAN_STATE_ERROR_WARNING:
            can_id |= GS_USB_CAN_ID_FLAG_ERR_CRTL;
            payload[1] = GS_USB_CAN_ERR_CRTL_TX_WARNING | GS_USB_CAN_ERR_CRTL_RX_WARNING;
            break;
        case CAN_STATE_ERROR_PASSIVE:
            can_id |= GS_USB_CAN_ID_FLAG_ERR_CRTL;
            payload[1] = GS_USB_CAN_ERR_CRTL_TX_PASSIVE | GS_USB_CAN_ERR_CRTL_RX_PASSIVE;
            break;
        case CAN_STATE_BUS_OFF:
            can_id |= GS_USB_CAN_ID_FLAG_ERR_BUSOFF;
            break;
        case CAN_STATE_STOPPED:
            free_buffer(qframe);
            return;
    }

    payload[6] = err_cnt.tx_err_cnt;
    payload[7] = err_cnt.rx_err_cnt;

    hdr->can_id = sys_cpu_to_le32(can_id);

    qframe->len = sizeof(struct gs_usb_host_frame_hdr) + 8;

#ifdef CONFIG_USBD_GS_USB_TIMESTAMP
    if (gs_usb_state.ops.timestamp && (channel->mode & GS_USB_CAN_MODE_HW_TIMESTAMP)) {
        uint32_t timestamp;
        int err = gs_usb_state.ops.timestamp(gs_usb_state.dev, &timestamp, gs_usb_state.user_data);
        if (err == 0) {
            uint32_t *ts_ptr = (uint32_t *)(qframe->data + qframe->len);
            *ts_ptr = sys_cpu_to_le32(timestamp);
            qframe->len += 4;
        }
    }
#endif

    k_fifo_put(&gs_usb_state.rx_fifo, qframe);

    channel->busoff = (state == CAN_STATE_BUS_OFF);

    if (gs_usb_state.ops.event) {
        enum gs_usb_event event;

        if (state == CAN_STATE_ERROR_PASSIVE || state == CAN_STATE_BUS_OFF) {
            event = GS_USB_EVENT_CHANNEL_ERROR_ON;
        } else {
            event = GS_USB_EVENT_CHANNEL_ERROR_OFF;
        }

        int err = gs_usb_state.ops.event(gs_usb_state.dev, channel->ch, event,
                                         gs_usb_state.user_data);
        if (err != 0) {
            LOG_ERR("State callback for channel %u failed: %d", channel->ch, err);
        }
    }
}

static int gs_usb_reset_channel(uint16_t ch) {
    if (ch >= gs_usb_state.nchannels) {
        return -EINVAL;
    }

    struct gs_usb_channel *channel = &gs_usb_state.channels[ch];

    LOG_INF("Reset: channel %u shutdown starting (was_started=%d)", ch, channel->started);

    channel->started = false;
    channel->mode = GS_USB_CAN_MODE_NORMAL;
    channel->busoff = false;
    k_sem_reset(&channel->rx_overflows);

    LOG_INF("Reset: channel %u marked stopped, calling can_stop()", ch);

    int err = can_stop(channel->dev);
    if (err != 0 && err != -EALREADY) {
        LOG_ERR("Reset: failed to stop channel %u: %d", ch, err);
        return err;
    }

    LOG_INF("Reset: channel %u can_stop() complete (err=%d)", ch, err);

    /* Drain RX FIFO */
    struct gs_usb_queued_frame *qframe;
    int drained_rx = 0;
    while ((qframe = k_fifo_get(&gs_usb_state.rx_fifo, K_NO_WAIT)) != NULL) {
        free_buffer(qframe);
        drained_rx++;
    }

    /* Drain TX done FIFO */
    struct gs_usb_echo_context *echo_ctx;
    int drained_tx = 0;
    while ((echo_ctx = k_fifo_get(&gs_usb_state.tx_done_fifo, K_NO_WAIT)) != NULL) {
        k_free(echo_ctx);
        drained_tx++;
    }

    if (drained_rx > 0 || drained_tx > 0) {
        LOG_INF("Reset: drained %d rx_fifo buffers, %d tx_done echo contexts", drained_rx, drained_tx);
    }

    if (gs_usb_state.ops.event) {
        gs_usb_state.ops.event(gs_usb_state.dev, ch, GS_USB_EVENT_CHANNEL_STOPPED,
                               gs_usb_state.user_data);
    }

    return 0;
}

static uint32_t gs_usb_get_features(const struct device *can_dev) {
    uint32_t features = GS_USB_CAN_FEATURE_GET_STATE;
    can_mode_t caps;

    if (can_get_capabilities(can_dev, &caps) != 0) {
        return features;
    }

    if (caps & CAN_MODE_LOOPBACK) {
        features |= GS_USB_CAN_FEATURE_LOOP_BACK;
    }
    if (caps & CAN_MODE_LISTENONLY) {
        features |= GS_USB_CAN_FEATURE_LISTEN_ONLY;
    }
    if (caps & CAN_MODE_3_SAMPLES) {
        features |= GS_USB_CAN_FEATURE_TRIPLE_SAMPLE;
    }
    if (caps & CAN_MODE_ONE_SHOT) {
        features |= GS_USB_CAN_FEATURE_ONE_SHOT;
    }
#ifdef CONFIG_CAN_FD_MODE
    if (caps & CAN_MODE_FD) {
        features |= GS_USB_CAN_FEATURE_FD | GS_USB_CAN_FEATURE_BT_CONST_EXT;
    }
#endif

#ifdef CONFIG_USBD_GS_USB_TIMESTAMP
    if (gs_usb_state.ops.timestamp) {
        features |= GS_USB_CAN_FEATURE_HW_TIMESTAMP;
    }
#endif
    if (gs_usb_state.ops.event) {
        features |= GS_USB_CAN_FEATURE_IDENTIFY;
    }
#ifdef CONFIG_USB_DEVICE_GS_USB_TERMINATION
    if (gs_usb_state.ops.set_termination && gs_usb_state.ops.get_termination) {
        features |= GS_USB_CAN_FEATURE_TERMINATION;
    }
#endif

    return features;
}

struct usbd_endpoint gs_usb_out_ep = {
    .ep_addr = GS_USB_OUT_EP,
    .ep_cb = gs_usb_bulk_out};

struct usbd_endpoint gs_usb_in_ep = {
    .ep_addr = GS_USB_IN_EP,
    .ep_cb = gs_usb_bulk_in};

static struct usbd_interface gs_usb_intf;

static void gs_usb_notify_handler(uint8_t busid, uint8_t event, void *arg) {
    switch (event) {
        case USBD_EVENT_CONFIGURED:
            atomic_set_bit(&gs_usb_state.state, GS_USB_STATE_CLASS_ENABLED);
            atomic_set(&gs_usb_state.out_pending, 0);
            usbd_ep_start_read(busid, GS_USB_OUT_EP, gs_usb_rx_buffer, GS_USB_MAX_FRAME_SIZE);
            LOG_DBG("USB configured, class enabled");
            break;

        case USBD_EVENT_RESET:
            atomic_clear_bit(&gs_usb_state.state, GS_USB_STATE_CLASS_ENABLED);
            atomic_set(&gs_usb_state.out_pending, 0);

            for (uint16_t ch = 0; ch < gs_usb_state.nchannels; ch++) {
                (void)gs_usb_reset_channel(ch);
            }

            k_sem_reset(&gs_usb_state.tx_sem);

            LOG_INF("USB reset, class disabled, all channels stopped");
            break;

        case USBD_EVENT_RESUME:
            if (atomic_test_bit(&gs_usb_state.state, GS_USB_STATE_CLASS_ENABLED) &&
                (atomic_get(&gs_usb_state.out_pending) == 0)) {
                usbd_ep_start_read(busid, GS_USB_OUT_EP, gs_usb_rx_buffer, GS_USB_MAX_FRAME_SIZE);
            }
            break;

        default:
            break;
    }
}

int gs_usb_register(const struct device *dev, const struct device **channels,
                    size_t nchannels, const struct gs_usb_ops *ops, void *user_data) {
    if (nchannels < 1 || nchannels > CONFIG_CANNECTIVITY_MAX_CHANNELS) {
        LOG_ERR("Invalid number of channels: %u", nchannels);
        return -EINVAL;
    }

    gs_usb_state.nchannels = nchannels;
    gs_usb_state.dev = dev;
    gs_usb_state.user_data = user_data;

    if (ops) {
        gs_usb_state.ops = *ops;
    }

    for (size_t i = 0; i < nchannels; i++) {
        if (!device_is_ready(channels[i])) {
            LOG_ERR("CAN device %u not ready", i);
            return -ENODEV;
        }

        struct gs_usb_channel *ch = &gs_usb_state.channels[i];
        ch->dev = channels[i];
        ch->ch = i;
        ch->started = false;
        ch->busoff = false;
        ch->mode = GS_USB_CAN_MODE_NORMAL;
        ch->features = gs_usb_get_features(channels[i]);

        k_sem_init(&ch->rx_overflows, 0, K_SEM_MAX_LIMIT);

        struct can_filter filter = {
            .id = 0,
            .mask = 0,
            .flags = 0,
        };

        int filter_id = can_add_rx_filter(channels[i], can_rx_callback, ch, &filter);
        if (filter_id < 0) {
            LOG_ERR("Failed to add RX filter for channel %u: %d", i, filter_id);
            return filter_id;
        }

        filter.flags = CAN_FILTER_IDE;
        filter_id = can_add_rx_filter(channels[i], can_rx_callback, ch, &filter);
        if (filter_id < 0) {
            LOG_ERR("Failed to add extended RX filter for channel %u: %d", i, filter_id);
            return filter_id;
        }

        can_set_state_change_callback(channels[i], can_state_change_callback, ch);

        LOG_INF("Channel %u registered with features 0x%08x", i, ch->features);
    }

    return 0;
}

void gs_usb_cherry_init(uint8_t busid) {
    gs_usb_state.busid = busid;

    k_fifo_init(&gs_usb_state.rx_fifo);
    k_fifo_init(&gs_usb_state.tx_fifo);
    k_fifo_init(&gs_usb_state.rx_free_fifo);
    k_fifo_init(&gs_usb_state.tx_free_fifo);

    for (size_t i = 0; i < GS_USB_BUFFER_POOL_SIZE; i++) {
        k_fifo_put(&gs_usb_state.rx_free_fifo, &gs_usb_buffer_pool[i]);
        k_fifo_put(&gs_usb_state.tx_free_fifo, &gs_usb_tx_pool[i]);
    }

    k_sem_init(&gs_usb_state.tx_sem, 0, 1);

    k_thread_create(&gs_usb_state.tx_thread,
                    gs_usb_state.tx_stack,
                    K_THREAD_STACK_SIZEOF(gs_usb_state.tx_stack),
                    gs_usb_tx_thread, NULL, NULL, NULL,
                    0,
                    0, K_NO_WAIT);
    k_thread_name_set(&gs_usb_state.tx_thread, "gs_usb_tx");

    k_fifo_init(&gs_usb_state.tx_done_fifo);
    k_thread_create(&gs_usb_state.tx_done_thread,
                    gs_usb_state.tx_done_stack,
                    K_THREAD_STACK_SIZEOF(gs_usb_state.tx_done_stack),
                    gs_usb_tx_done_thread, NULL, NULL, NULL,
                    0,
                    0, K_NO_WAIT);
    k_thread_name_set(&gs_usb_state.tx_done_thread, "gs_usb_tx_done");

    k_thread_create(&gs_usb_state.rx_thread,
                    gs_usb_state.rx_stack,
                    K_THREAD_STACK_SIZEOF(gs_usb_state.rx_stack),
                    gs_usb_rx_thread, NULL, NULL, NULL,
                    0,
                    0, K_NO_WAIT);
    k_thread_name_set(&gs_usb_state.rx_thread, "gs_usb_rx");

    LOG_INF("gs_usb CherryUSB layer initialized (%u channel%s, buffer pool: %u frames)",
            CONFIG_CANNECTIVITY_MAX_CHANNELS,
            CONFIG_CANNECTIVITY_MAX_CHANNELS > 1 ? "s" : "",
            GS_USB_BUFFER_POOL_SIZE);
    LOG_INF("gs_usb pools: rx_free=%u tx_free=%u (free-list mode)",
            GS_USB_BUFFER_POOL_SIZE, GS_USB_BUFFER_POOL_SIZE);

    gs_usb_intf.vendor_handler = gs_usb_vendor_request_handler;
    gs_usb_intf.notify_handler = gs_usb_notify_handler;
    gs_usb_intf.intf_num = 0;

    usbd_add_interface(busid, &gs_usb_intf);

    usbd_add_endpoint(busid, &gs_usb_out_ep);
    usbd_add_endpoint(busid, &gs_usb_in_ep);

    LOG_INF("gs_usb interface registered, waiting for USB configuration");
}

/*
 * Copyright (c) 2022-2024 HPMicro
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date         Author          Notes
 * 2024-04-18   HPMicro         Adapt Zephyr 3.4.0
 */

#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/can/transceiver.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "hpm_clock_drv.h"
#include "hpm_common.h"
#include "hpm_mcan_drv.h"

#define HPM_CAN_EXT_FILTER_NUM_MAX (64U)
#define HPM_CAN_STD_FILTER_NUM_MAX (128U)
#define HPM_MCAN_BITRATE_MAX (1000000UL)    /* 1Mbps */
#define HPM_MCAN_FD_BITRATE_MAX (8000000UL) /* 8Mbps */

#define HPM_MCAN_NUM_TX_BUF_ELEMENTS (32U)
#define HPM_MCAN_NUM_RX_BUF_ELEMENTS (16U)

/* Default baudrate: 1Mbps @80MHz CAN clock */
#define DEFAULT_HPM_MCAN_CONFIG {         \
    .use_lowlevel_timing_setting = true,  \
    .can_timing = {1, 59, 20, 10, false}, \
    .canfd_timing = {1, 11, 4, 2, true},  \
    .mode = mcan_mode_normal,             \
    .enable_canfd = 0,                    \
}

struct hpm_mcan_config {
    /* zephyr can config*/
    const struct can_driver_config common;
    /* hpmicro config*/
    MCAN_Type *base;
    clock_name_t clock_name;
    clock_source_t clock_src;
    uint32_t clock_div;
    void (*irq_config_func)(const struct device *dev);
    const struct pinctrl_dev_config *pincfg;
#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
    const mcan_msg_buf_attr_t *msg_buf_attr;
#endif
};

struct hpm_mcan_data {
    struct can_driver_data common;
    /* MCAN configuration */
    mcan_config_t config;
    uint32_t ext_filter_count;
    uint16_t ext_filters_index[HPM_CAN_EXT_FILTER_NUM_MAX];
    mcan_filter_elem_t ext_filters[HPM_CAN_EXT_FILTER_NUM_MAX];
    uint32_t std_filter_count;
    uint16_t std_filters_index[HPM_CAN_STD_FILTER_NUM_MAX];
    mcan_filter_elem_t std_filters[HPM_CAN_STD_FILTER_NUM_MAX];

    uint32_t filter_rtr;
    uint32_t filter_rtr_mask;

    /* RTOS misc. */
    struct k_mutex inst_mutex;
    struct k_mutex tx_mutex;
    struct k_sem tx_sem;

    /* TX callback */
    can_tx_callback_t tx_fin_cb[HPM_MCAN_NUM_TX_BUF_ELEMENTS];
    void *tx_fin_cb_arg[HPM_MCAN_NUM_TX_BUF_ELEMENTS];
    uint8_t tx_marker_counter; /* Rolling message marker counter (0-31) */

    /* RX callback */
    can_rx_callback_t rx_cb_ext[HPM_CAN_EXT_FILTER_NUM_MAX];
    void *rx_cb_arg_ext[HPM_CAN_EXT_FILTER_NUM_MAX];

    can_rx_callback_t rx_cb_std[HPM_CAN_STD_FILTER_NUM_MAX];
    void *rx_cb_arg_std[HPM_CAN_STD_FILTER_NUM_MAX];

    /* State change callback */
    can_state_change_callback_t state_change_cb;
    void *state_change_cb_data;
    bool started;

    /* TX buffer management */
    atomic_t tx_attempt_counter;
    uint8_t num_tx_buffers;

    /* Per-instance RX/TX working buffers and ISR flags */
    mcan_rx_message_t rx_work_buf;
    volatile mcan_tx_event_fifo_elem_t tx_evt_work_buf;
    volatile bool isr_has_error;
    volatile bool isr_tx_event_occurred;
    volatile bool isr_timeout_event_occurred;

    struct
    {
        enum can_state last_state;
        uint32_t spam_count;
        bool first_error_logged;
    } diag;
};

#define DT_DRV_COMPAT hpmicro_hpm_mcan
LOG_MODULE_REGISTER(hpmicro_hpm_mcan, CONFIG_CAN_LOG_LEVEL);

static int hpm_mcan_get_state(const struct device *dev,
                              enum can_state *state,
                              struct can_bus_err_cnt *err_cnt);
static void hpm_mcan_tc_event_handler(const struct device *dev, uint32_t index);
static void hpm_mcan_state_change_handler(const struct device *dev);

static void hpm_mcan_program_filter_hw(const struct device *dev,
                                       uint32_t filter_idx,
                                       bool is_extended) {
    struct hpm_mcan_data *data = dev->data;
    const struct hpm_mcan_config *cfg = dev->config;
    MCAN_Type *can = cfg->base;
    const mcan_filter_elem_t *elem = is_extended ? &data->ext_filters[filter_idx]
                                                 : &data->std_filters[filter_idx];
    unsigned int key = irq_lock();
    bool need_exit_init = ((can->CCCR & MCAN_CCCR_INIT_MASK) == 0U);

    if (need_exit_init) {
        mcan_enter_init_mode(can);
        while ((can->CCCR & MCAN_CCCR_INIT_MASK) == 0U) {
        }
        can->CCCR |= MCAN_CCCR_CCE_MASK;
    }

    mcan_set_filter_element(can, elem, filter_idx);

    if (need_exit_init) {
        mcan_enter_normal_mode(can);
        while ((can->CCCR & MCAN_CCCR_INIT_MASK) != 0U) {
        }
    }

    irq_unlock(key);
}

/*
 * CAST CAN doesn't support reporting CAN filter index, this function mannually look up the filter index
 */
static uint32_t hpm_mcan_get_first_filter_index(const mcan_rx_message_t *buf,
                                                const struct hpm_mcan_data *data) {
    uint32_t filter_index = -EINVAL;
    /* Note: With dynamic filters (B2), we should check against valid count, but max count is safer if sparse */
    uint32_t ext_filter_count = HPM_CAN_EXT_FILTER_NUM_MAX;
    uint32_t std_filter_count = HPM_CAN_STD_FILTER_NUM_MAX;

    if (buf->use_ext_id) {
        for (uint32_t i = 0; i < ext_filter_count; i++) {
            /* Skip disabled filters */
            if (data->ext_filters[i].filter_config == MCAN_FILTER_ELEM_CFG_DISABLED) {
                continue;
            }
            const mcan_filter_elem_t *filter = &data->ext_filters[i];
            if ((buf->ext_id | filter->filter_mask) == (filter->filter_id | filter->filter_mask)) {
                filter_index = i;
                break;
            }
        }
    } else {
        for (uint32_t i = 0; i < std_filter_count; i++) {
            /* Skip disabled filters */
            if (data->std_filters[i].filter_config == MCAN_FILTER_ELEM_CFG_DISABLED) {
                continue;
            }
            const mcan_filter_elem_t *filter = &data->std_filters[i];
            if ((buf->std_id | filter->filter_mask) == (filter->filter_id | filter->filter_mask)) {
                filter_index = i;
                break;
            }
        }
    }
    return filter_index;
}

/* Get MCAN message from RX BUF */
static void hpm_mcan_get_message_from_rxbuf(const struct device *dev, uint32_t buf_index) {
    const struct hpm_mcan_config *cfg = dev->config;
    MCAN_Type *can = cfg->base;
    struct hpm_mcan_data *data = dev->data;
    can_rx_callback_t cb;
    struct can_frame frame;
    void *cb_arg;
    memset(&data->rx_work_buf, 0, sizeof(data->rx_work_buf));
    mcan_read_rxbuf(can, buf_index, (mcan_rx_message_t *)&data->rx_work_buf);

    uint32_t filter_index = hpm_mcan_get_first_filter_index(&data->rx_work_buf, data);
    memset(&frame, 0, sizeof(frame));
    if (data->rx_work_buf.use_ext_id) {
        frame.id = data->rx_work_buf.ext_id;
    } else {
        frame.id = data->rx_work_buf.std_id;
    }
    frame.flags = 0;
    if (data->rx_work_buf.canfd_frame) {
        frame.flags |= CAN_FRAME_FDF;
    }
    if (data->rx_work_buf.rtr) {
        frame.flags |= CAN_FRAME_RTR;
    }
    if (data->rx_work_buf.use_ext_id) {
        frame.flags |= CAN_FRAME_IDE;
    }
    if (data->rx_work_buf.bitrate_switch) {
        frame.flags |= CAN_FRAME_BRS;
    }
    frame.dlc = data->rx_work_buf.dlc;

    size_t data_len = can_dlc_to_bytes(frame.dlc);
    for (uint32_t i = 0; i < data_len; i++) {
        frame.data[i] = data->rx_work_buf.data_8[i];
    }

    /* Handle RX filter callback */
    if (filter_index != -EINVAL) {
        /* If RTR bit does not match filter RTR mask and bit, drop current frame */
        bool rtr_filter_mask = (data->filter_rtr_mask & BIT(filter_index)) != 0;
        bool rtr_filter = (data->filter_rtr & BIT(filter_index)) != 0;
        bool rtr_in_frame = (frame.flags & CAN_FRAME_RTR);
        if ((rtr_filter_mask != rtr_in_frame) || (rtr_filter != rtr_in_frame)) {
            return;
        }

        if (data->rx_work_buf.use_ext_id) {
            cb = data->rx_cb_ext[filter_index];
            cb_arg = data->rx_cb_arg_ext[filter_index];
        } else {
            cb = data->rx_cb_std[filter_index];
            cb_arg = data->rx_cb_arg_std[filter_index];
        }

        if (cb != NULL) {
            cb(dev, &frame, cb_arg);
        }
    }
}

/* Get MCAN message from RX FIFO */
static void hpm_mcan_get_message_from_rxfifo(const struct device *dev, uint32_t fifo_index) {
    const struct hpm_mcan_config *cfg = dev->config;
    MCAN_Type *can = cfg->base;
    struct hpm_mcan_data *data = dev->data;
    can_rx_callback_t cb;
    struct can_frame frame;
    void *cb_arg;
    memset(&data->rx_work_buf, 0, sizeof(data->rx_work_buf));
    mcan_read_rxfifo(can, fifo_index, (mcan_rx_message_t *)&data->rx_work_buf);

    uint32_t filter_index = hpm_mcan_get_first_filter_index(&data->rx_work_buf, data);
    memset(&frame, 0, sizeof(frame));
    if (data->rx_work_buf.use_ext_id) {
        frame.id = data->rx_work_buf.ext_id;
    } else {
        frame.id = data->rx_work_buf.std_id;
    }
    frame.flags = 0;
    if (data->rx_work_buf.canfd_frame) {
        frame.flags |= CAN_FRAME_FDF;
    }
    if (data->rx_work_buf.rtr) {
        frame.flags |= CAN_FRAME_RTR;
    }
    if (data->rx_work_buf.use_ext_id) {
        frame.flags |= CAN_FRAME_IDE;
    }
    if (data->rx_work_buf.bitrate_switch) {
        frame.flags |= CAN_FRAME_BRS;
    }
    frame.dlc = data->rx_work_buf.dlc;

    size_t data_len = can_dlc_to_bytes(frame.dlc);
    for (uint32_t i = 0; i < data_len; i++) {
        frame.data[i] = data->rx_work_buf.data_8[i];
    }

    /* Handle RX filter callback */
    if (filter_index != -EINVAL) {
        /* If RTR bit does not match filter RTR mask and bit, drop current frame */
        bool rtr_filter_mask = (data->filter_rtr_mask & BIT(filter_index)) != 0;
        bool rtr_filter = (data->filter_rtr & BIT(filter_index)) != 0;
        bool rtr_in_frame = (frame.flags & CAN_FRAME_RTR);
        if ((rtr_filter_mask != rtr_in_frame) || (rtr_filter != rtr_in_frame)) {
            return;
        }

        if (data->rx_work_buf.use_ext_id) {
            cb = data->rx_cb_ext[filter_index];
            cb_arg = data->rx_cb_arg_ext[filter_index];
        } else {
            cb = data->rx_cb_std[filter_index];
            cb_arg = data->rx_cb_arg_std[filter_index];
        }

        if (cb != NULL) {
            cb(dev, &frame, cb_arg);
        }
    }
}

static void hpm_mcan_isr(const struct device *dev) {
    const struct hpm_mcan_config *cfg = dev->config;
    struct hpm_mcan_data *data = dev->data;
    MCAN_Type *can = cfg->base;
    uint32_t flags = mcan_get_interrupt_flags(can);

    /* New message is available in RXFIFO0 */
    if ((flags & MCAN_INT_RXFIFO0_NEW_MSG) != 0U) {
        while (MCAN_RXF0S_F0FL_GET(can->RXF0S) != 0U) {
            hpm_mcan_get_message_from_rxfifo(dev, 0);
        }
        if ((flags & MCAN_INT_RXFIFO0_MSG_LOST) != 0U) {
            LOG_WRN("RXFIFO0 message lost (RF0L)");
        }
        if ((flags & MCAN_INT_RXFIFO0_FULL) != 0U) {
            LOG_WRN("RXFIFO0 full (RF0F)");
        }
    }

    /* New message is available in RXFIFO1 */
    if ((flags & MCAN_INT_RXFIFO1_NEW_MSG) != 0U) {
        while (MCAN_RXF1S_F1FL_GET(can->RXF1S) != 0U) {
            hpm_mcan_get_message_from_rxfifo(dev, 1);
        }
        if ((flags & MCAN_INT_RXFIFO1_MSG_LOST) != 0U) {
            LOG_WRN("RXFIFO1 message lost (RF1L)");
        }
        if ((flags & MCAN_INT_RXFIFO1_FULL) != 0U) {
            LOG_WRN("RXFIFO1 full (RF1F)");
        }
    }

    /* New message is available in RXBUF */
    if ((flags & MCAN_INT_MSG_STORE_TO_RXBUF) != 0U) {
        /* NOTE: Below code is for demonstration purpose, the performance is not optimized
         *       Users should optimize the performance according to real use case.
         */
        for (uint32_t buf_index = 0; buf_index < MCAN_RXBUF_SIZE_CAN_DEFAULT; buf_index++) {
            if (mcan_is_rxbuf_data_available(can, buf_index)) {
                hpm_mcan_get_message_from_rxbuf(dev, buf_index);
                mcan_clear_rxbuf_data_available_flag(can, buf_index);
            }
        }
    }
    /* Drain TX Event FIFO and dispatch callbacks using message_marker (0-31) */
    if ((flags & (MCAN_INT_TX_EVT_FIFO_NEW_ENTRY | MCAN_EVENT_TRANSMIT)) != 0) {
        mcan_tx_event_fifo_elem_t tx_evt;
        while (mcan_read_tx_evt_fifo(can, &tx_evt) == status_success) {
            uint8_t marker = tx_evt.message_marker & 0x1F;
            hpm_mcan_tc_event_handler(dev, marker);
        }
        /* Clear TXBTO by */
        (void)can->TXBTO;
    }

    /* Error happened */
    if ((flags & MCAN_EVENT_ERROR) != 0) {
        if (data->started) {
            hpm_mcan_state_change_handler(dev);
        } else {
            can->IE = 0;
        }
    }

    /* Timeout interrupt */
    if ((flags & MCAN_INT_TIMEOUT_OCCURRED) != 0) {
        data->isr_timeout_event_occurred = true;
    }

    mcan_clear_interrupt_flags(can, flags);
}

static int hpm_mcan_init(const struct device *dev) {
    int ret = 0;

    const struct hpm_mcan_config *cfg = dev->config;
    struct hpm_mcan_data *data = dev->data;
    mcan_config_t *config = &data->config;
    MCAN_Type *can = cfg->base;
    hpm_stat_t status;

    k_mutex_init(&data->inst_mutex);
    k_mutex_init(&data->tx_mutex);

    data->filter_rtr = 0;
    data->filter_rtr_mask = 0;

    data->tx_marker_counter = 0;
    atomic_set(&data->tx_attempt_counter, 0);
    data->diag.last_state = CAN_STATE_ERROR_ACTIVE;
    data->diag.spam_count = 0;
    data->diag.first_error_logged = false;

    /* Configure dt provided device signals when available */
    ret = pinctrl_apply_state(cfg->pincfg, PINCTRL_STATE_DEFAULT);
    if (ret < 0) {
        LOG_ERR("CAN pinctrl setup failed (%d)", ret);
        return ret;
    }

#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
    status = mcan_set_msg_buf_attr(can, cfg->msg_buf_attr);
    if (status != status_success) {
        printf("Error was detected during setting message buffer attribute\n");
    }
#endif

    mcan_get_default_config(can, config);

    clock_set_source_divider(cfg->clock_name, cfg->clock_src, cfg->clock_div);

    /* Set Interrupt Enable Mask */
    uint32_t interrupt_mask = MCAN_EVENT_RECEIVE | MCAN_EVENT_TRANSMIT | MCAN_EVENT_ERROR |
                              MCAN_INT_TX_EVT_FIFO_NEW_ENTRY;
    config->interrupt_mask = interrupt_mask;
    config->txbuf_trans_interrupt_mask = ~0UL;

    /* Set CAN filter list */
    config->all_filters_config.ext_id_filter_list.mcan_filter_elem_count = HPM_CAN_EXT_FILTER_NUM_MAX;
    config->all_filters_config.ext_id_filter_list.filter_elem_list = data->ext_filters;
    config->all_filters_config.std_id_filter_list.mcan_filter_elem_count = HPM_CAN_STD_FILTER_NUM_MAX;
    config->all_filters_config.std_id_filter_list.filter_elem_list = data->std_filters;

    for (int i = 0; i < HPM_CAN_STD_FILTER_NUM_MAX; i++) {
        data->std_filters[i].filter_type = MCAN_FILTER_TYPE_CLASSIC_FILTER;
        data->std_filters[i].filter_config = MCAN_FILTER_ELEM_CFG_DISABLED;
        data->std_filters[i].can_id_type = MCAN_CAN_ID_TYPE_STANDARD;
        data->std_filters[i].sync_message = 0;
        data->std_filters[i].filter_id = 0;
        data->std_filters[i].filter_mask = 0;
    }
    for (int i = 0; i < HPM_CAN_EXT_FILTER_NUM_MAX; i++) {
        data->ext_filters[i].filter_type = MCAN_FILTER_TYPE_CLASSIC_FILTER;
        data->ext_filters[i].filter_config = MCAN_FILTER_ELEM_CFG_DISABLED;
        data->ext_filters[i].can_id_type = MCAN_CAN_ID_TYPE_EXTENDED;
        data->ext_filters[i].sync_message = 0;
        data->ext_filters[i].filter_id = 0;
        data->ext_filters[i].filter_mask = 0;
    }

    mcan_get_default_ram_config(can, &config->ram_config, true);

    config->ram_config.enable_std_filter = true;
    config->ram_config.std_filter_elem_count = HPM_CAN_STD_FILTER_NUM_MAX;
    config->ram_config.enable_ext_filter = true;
    config->ram_config.ext_filter_elem_count = HPM_CAN_EXT_FILTER_NUM_MAX;

    config->ram_config.rxfifos[0].elem_count = 16;
    config->ram_config.rxfifos[1].elem_count = 16;
    config->ram_config.txbuf_dedicated_txbuf_elem_count = 0;
    config->ram_config.txbuf_fifo_or_queue_elem_count = 16;
    config->ram_config.txfifo_or_txqueue_mode = MCAN_TXBUF_OPERATION_MODE_FIFO;
    config->ram_config.tx_evt_fifo_elem_count =
        config->ram_config.txbuf_dedicated_txbuf_elem_count +
        config->ram_config.txbuf_fifo_or_queue_elem_count;

    data->num_tx_buffers = config->ram_config.txbuf_fifo_or_queue_elem_count;

    k_sem_init(&data->tx_sem, data->num_tx_buffers, data->num_tx_buffers);

    cfg->irq_config_func(dev);

    return ret;
}

static int hpm_mcan_set_mode(const struct device *dev, can_mode_t mode) {
    struct hpm_mcan_data *data = dev->data;
    mcan_config_t *config = &data->config;
    struct can_driver_data *common = &data->common;

    if (data->started) {
        return -EBUSY;
    }

#if !defined(CONFIG_CAN_FD_MODE)
    if ((mode & CAN_MODE_FD) != 0) {
        LOG_ERR("unsupported mode: 0x%08x", mode);
        return -ENOTSUP;
    }
#endif /* CONFIG_CAN_FD_MODE */

    if ((mode & CAN_MODE_LOOPBACK) != 0) {
        config->mode = mcan_mode_loopback_internal;
    } else if ((mode & CAN_MODE_LISTENONLY) != 0) {
        config->mode = mcan_mode_listen_only;
    } else {
        config->mode = mcan_mode_normal;
    }

#ifdef CONFIG_CAN_FD_MODE
    if ((mode & CAN_MODE_FD) != 0) {
        config->enable_canfd = 1;
    } else {
        config->enable_canfd = 0;
    }
#endif /* CONFIG_CAN_FD_MODE */

    common->mode = mode;

    return 0;
}

/**
 * @brief Set bit timing for MCAN 2.0B/ MCAN-FD norminal
 */
static int hpm_mcan_set_timing(const struct device *dev, const struct can_timing *timing) {
    int ret = 0;

    const struct hpm_mcan_config *cfg = dev->config;
    struct hpm_mcan_data *data = dev->data;
    uint32_t bitrate = 0;

    if (data->started) {
        return -EBUSY;
    }

    uint32_t tseg1 = timing->prop_seg + timing->phase_seg1;
    if (tseg1 < 2U) {
        LOG_ERR("TSEG1 (prop_seg + phase_seg1) = %u below min 2", tseg1);
        return -EINVAL;
    }
    if (tseg1 > 256U) {
        LOG_ERR("TSEG1 (prop_seg + phase_seg1) = %u exceeds max 256", tseg1);
        return -EINVAL;
    }
    if ((timing->phase_seg2 < 2U) || (timing->phase_seg2 > 128U)) {
        LOG_ERR("phase_seg2=%u outside [2,128]", timing->phase_seg2);
        return -EINVAL;
    }
    if ((timing->sjw < 1U) || (timing->sjw > 128U)) {
        LOG_ERR("sjw=%u outside [1,128]", timing->sjw);
        return -EINVAL;
    }
    if ((timing->prescaler < 1U) || (timing->prescaler > 512U)) {
        LOG_ERR("prescaler=%u outside [1,512]", timing->prescaler);
        return -EINVAL;
    }

    mcan_config_t *config = &data->config;

    uint32_t mcan_clk_freq = clock_get_frequency(cfg->clock_name);

    bitrate = mcan_clk_freq / (timing->prescaler * (1 + timing->prop_seg + timing->phase_seg1 + timing->phase_seg2));

    config->use_lowlevel_timing_setting = true;
    config->enable_canfd = 0;
    config->enable_tdc = 0;

    config->can_timing.prescaler = timing->prescaler;
    config->can_timing.num_seg1 = timing->prop_seg + timing->phase_seg1;
    config->can_timing.num_seg2 = timing->phase_seg2;
    config->can_timing.num_sjw = timing->sjw;
    config->can_timing.enable_tdc = false;

    LOG_INF("Nominal timing brp=%u tseg1=%u (prop=%u+ph1=%u) tseg2=%u sjw=%u => %u bps",
            timing->prescaler, tseg1, timing->prop_seg, timing->phase_seg1,
            timing->phase_seg2, timing->sjw, bitrate);

    return ret;
}

static void convert_can_frame_to_mcan_frame(const struct can_frame *frame,
                                            mcan_tx_frame_t *tx_buf) {
    if (frame->flags & CAN_FRAME_IDE) {
        tx_buf->ext_id = frame->id;
        tx_buf->use_ext_id = 1;
    } else {
        tx_buf->std_id = frame->id;
    }
    tx_buf->dlc = frame->dlc;
    tx_buf->bitrate_switch = (uint16_t)((frame->flags & CAN_FRAME_BRS) != 0);
    tx_buf->rtr = (uint16_t)((frame->flags & CAN_FRAME_RTR) != 0);
    tx_buf->canfd_frame = (uint16_t)((frame->flags & CAN_FRAME_FDF) != 0);

    size_t msg_len = can_dlc_to_bytes(tx_buf->dlc);

    for (size_t i = 0; i < msg_len; i++) {
        tx_buf->data_8[i] = frame->data[i];
    }
}

static int hpm_mcan_send(const struct device *dev,
                         const struct can_frame *frame,
                         k_timeout_t timeout,
                         can_tx_callback_t callback,
                         void *user_data) {
    const struct hpm_mcan_config *cfg = dev->config;
    struct hpm_mcan_data *data = dev->data;
    MCAN_Type *can = cfg->base;
    enum can_state state;
    hpm_stat_t status;
    uint32_t current_attempt = (uint32_t)atomic_inc(&data->tx_attempt_counter) + 1U;

#ifdef CONFIG_CAN_FD_MODE
    if (((data->config.enable_canfd) != 0)) {
        if ((frame->flags & CAN_FRAME_ESI) != 0) {
            if ((frame->flags & CAN_FRAME_BRS) == 0) {
                LOG_ERR("unsupported CAN frame flags, CAN_FRAME_ESI Only valid in combination with CAN_FRAME_FDF");
                return -ENOTSUP;
            }
        }
        if ((frame->flags & (CAN_FRAME_RTR)) != 0) {
            LOG_ERR("unsupported CAN-FD frame flags 0x%02x", frame->flags);
            return -ENOTSUP;
        }
        if (frame->dlc > CANFD_MAX_DLC) {
            LOG_ERR("DLC of %d exceeds maximum (%d)", frame->dlc, CAN_MAX_DLC);
            return -EINVAL;
        }
    } else {
        if ((frame->flags & (CAN_FRAME_FDF | CAN_FRAME_BRS | CAN_FRAME_ESI)) != 0) {
            LOG_ERR("unsupported CAN frame flags 0x%02x", frame->flags);
            return -ENOTSUP;
        }
        if (frame->dlc > CAN_MAX_DLC) {
            LOG_ERR("DLC of %d exceeds maximum (%d)", frame->dlc, CAN_MAX_DLC);
            return -EINVAL;
        }
    }
#else
    if ((frame->flags & (CAN_FRAME_FDF | CAN_FRAME_BRS | CAN_FRAME_ESI)) != 0) {
        LOG_ERR("unsupported CAN frame flags 0x%02x", frame->flags);
        return -ENOTSUP;
    }

    if (frame->dlc > CAN_MAX_DLC) {
        LOG_ERR("DLC of %d exceeds maximum (%d)", frame->dlc, CAN_MAX_DLC);
        return -EINVAL;
    }
#endif

    if (!data->started) {
        return -ENETDOWN;
    }

    (void)hpm_mcan_get_state(dev, &state, NULL);
    if (state == CAN_STATE_BUS_OFF) {
        LOG_ERR("[TX#%u] Bus-off detected!", current_attempt);
        return -ENETUNREACH;
    }

    int ret = k_sem_take(&data->tx_sem, timeout);
    if (ret != 0) {
        return -EAGAIN;
    }

    if (!data->started) {
        k_sem_give(&data->tx_sem);
        return -ENETDOWN;
    }

    mcan_tx_frame_t tx_buf;
    memset(&tx_buf, 0, sizeof(tx_buf));
    convert_can_frame_to_mcan_frame(frame, &tx_buf);

    uint8_t marker = (data->tx_marker_counter++) & 0x1F;

    tx_buf.event_fifo_control = 1;
    tx_buf.message_marker_l = marker;
    tx_buf.message_marker_h = 0;

    data->tx_fin_cb[marker] = callback;
    data->tx_fin_cb_arg[marker] = user_data;

    k_mutex_lock(&data->tx_mutex, timeout);

    uint32_t fifo_idx = 0;
    status = mcan_transmit_via_txfifo_nonblocking(can, &tx_buf, &fifo_idx);

    k_mutex_unlock(&data->tx_mutex);

    if (status != 0) {
        LOG_ERR("[TX#%u] TX FIFO push failed (status=%d marker=%u)", current_attempt, status, marker);
        data->tx_fin_cb[marker] = NULL;
        data->tx_fin_cb_arg[marker] = NULL;
        k_sem_give(&data->tx_sem);
        return -EIO;
    }

    if (callback == NULL) {
        LOG_WRN("[TX#%u] Sync TX not fully supported, frame queued", current_attempt);
    }

    return 0;
}

static int hpm_mcan_add_rx_filter_ext(const struct device *dev,
                                      can_rx_callback_t callback,
                                      void *user_data,
                                      const struct can_filter *filter) {
    struct hpm_mcan_data *data = dev->data;
    int filter_id = -ENOSPC;

    if (callback == NULL) {
        return -EINVAL;
    }

    k_mutex_lock(&data->inst_mutex, K_FOREVER);

    for (int i = 0; i < HPM_CAN_EXT_FILTER_NUM_MAX; i++) {
        if (data->ext_filters[i].filter_config == MCAN_FILTER_ELEM_CFG_DISABLED) {
            filter_id = i;
            break;
        }
    }

    if (filter_id < 0) {
        k_mutex_unlock(&data->inst_mutex);
        return -ENOSPC;
    }

    mcan_filter_elem_t *filter_ext = &data->ext_filters[filter_id];

    filter_ext->filter_type = MCAN_FILTER_TYPE_CLASSIC_FILTER;
    filter_ext->filter_config = MCAN_FILTER_ELEM_CFG_STORE_IN_RX_FIFO0_IF_MATCH;
    filter_ext->can_id_type = MCAN_CAN_ID_TYPE_EXTENDED;
    filter_ext->filter_id = filter->id;
    filter_ext->filter_mask = ~filter->mask;

    if ((filter->flags & CAN_FRAME_RTR) != 0) {
        data->filter_rtr |= (1U << filter_id);
        data->filter_rtr_mask |= (1U << filter_id);
    } else {
        data->filter_rtr &= ~(1U << filter_id);
        data->filter_rtr_mask &= ~(1U << filter_id);
    }

    data->rx_cb_ext[filter_id] = callback;
    data->rx_cb_arg_ext[filter_id] = user_data;

    if (data->started) {
        hpm_mcan_program_filter_hw(dev, filter_id, true);
    }

    k_mutex_unlock(&data->inst_mutex);

    return filter_id + HPM_CAN_STD_FILTER_NUM_MAX;
}

static int hpm_mcan_add_rx_filter_std(const struct device *dev,
                                      can_rx_callback_t callback,
                                      void *user_data,
                                      const struct can_filter *filter) {
    struct hpm_mcan_data *data = dev->data;
    int filter_id = -ENOSPC;

    if (callback == NULL) {
        return -EINVAL;
    }

    k_mutex_lock(&data->inst_mutex, K_FOREVER);

    for (int i = 0; i < HPM_CAN_STD_FILTER_NUM_MAX; i++) {
        if (data->std_filters[i].filter_config == MCAN_FILTER_ELEM_CFG_DISABLED) {
            filter_id = i;
            break;
        }
    }

    if (filter_id < 0) {
        k_mutex_unlock(&data->inst_mutex);
        return -ENOSPC;
    }

    mcan_filter_elem_t *filter_std = &data->std_filters[filter_id];

    filter_std->filter_type = MCAN_FILTER_TYPE_CLASSIC_FILTER;
    filter_std->filter_config = MCAN_FILTER_ELEM_CFG_STORE_IN_RX_FIFO0_IF_MATCH;
    filter_std->can_id_type = MCAN_CAN_ID_TYPE_STANDARD;
    filter_std->filter_id = filter->id;
    filter_std->filter_mask = ~filter->mask;

    if ((filter->flags & CAN_FRAME_RTR) != 0) {
        data->filter_rtr |= (1U << filter_id);
        data->filter_rtr_mask |= (1U << filter_id);
    } else {
        data->filter_rtr &= ~(1U << filter_id);
        data->filter_rtr_mask &= ~(1U << filter_id);
    }

    data->rx_cb_std[filter_id] = callback;
    data->rx_cb_arg_std[filter_id] = user_data;

    if (data->started) {
        hpm_mcan_program_filter_hw(dev, filter_id, false);
    }

    k_mutex_unlock(&data->inst_mutex);

    return filter_id;
}

/*
 *  NOTE:
 *  MCAN_CTRL doesn't support change the MCAN filter at runtime
 *  Software need to re-initialize the MCAN controller if the changes to filter needs to be made.
 */
static int hpm_mcan_add_rx_filter(const struct device *dev,
                                  can_rx_callback_t callback,
                                  void *user_data,
                                  const struct can_filter *filter) {
    int filter_id;

    if ((filter->flags & ~(CAN_FILTER_IDE)) != 0U) {
        LOG_ERR("unsupported CAN filter flags 0x%02x", filter->flags);
        return -ENOTSUP;
    }

    if ((filter->flags & CAN_FILTER_IDE) != 0U) {
        filter_id = hpm_mcan_add_rx_filter_ext(dev, callback, user_data, filter);
    } else {
        filter_id = hpm_mcan_add_rx_filter_std(dev, callback, user_data, filter);
    }

    return filter_id;
}

/*
 *  NOTE:
 *  MCAN_CTRL doesn't support change the MCAN filter at runtime
 *  Software need to re-initialize the MCAN controller if the changes to filter needs to be made.
 */
static void hpm_mcan_remove_rx_filter(const struct device *dev, int filter_id) {
    struct hpm_mcan_data *data = dev->data;

    k_mutex_lock(&data->inst_mutex, K_FOREVER);

    if (filter_id < HPM_CAN_STD_FILTER_NUM_MAX) {
        /* Standard Filter */
        if (data->std_filters[filter_id].filter_config != MCAN_FILTER_ELEM_CFG_DISABLED) {
            data->std_filters[filter_id].filter_config = MCAN_FILTER_ELEM_CFG_DISABLED;
            if (data->started) {
                hpm_mcan_program_filter_hw(dev, filter_id, false);
            }
            data->rx_cb_std[filter_id] = NULL;
        }
    } else {
        /* Extended Filter */
        int ext_idx = filter_id - HPM_CAN_STD_FILTER_NUM_MAX;
        if (ext_idx >= 0 && ext_idx < HPM_CAN_EXT_FILTER_NUM_MAX) {
            if (data->ext_filters[ext_idx].filter_config != MCAN_FILTER_ELEM_CFG_DISABLED) {
                data->ext_filters[ext_idx].filter_config = MCAN_FILTER_ELEM_CFG_DISABLED;
                if (data->started) {
                    hpm_mcan_program_filter_hw(dev, ext_idx, true);
                }
                data->rx_cb_ext[ext_idx] = NULL;
            }
        }
    }

    k_mutex_unlock(&data->inst_mutex);
}

static int hpm_mcan_get_state(const struct device *dev,
                              enum can_state *state,
                              struct can_bus_err_cnt *err_cnt) {
    int ret = 0;
    mcan_protocol_status_t protocol_status;
    const struct hpm_mcan_config *cfg = dev->config;
    MCAN_Type *can = cfg->base;
    const struct hpm_mcan_data *data = dev->data;
    mcan_error_count_t error_count;
    memset(&error_count, 0, sizeof(mcan_error_count_t));

    if (!data->started) {
        *state = CAN_STATE_STOPPED;
    } else {
        if (state != NULL) {
            mcan_parse_protocol_status(can->PSR, &protocol_status);
            if (protocol_status.in_bus_off_state) {
                *state = CAN_STATE_BUS_OFF;
            } else if (protocol_status.in_error_passive_state) {
                *state = CAN_STATE_ERROR_PASSIVE;
            } else if (protocol_status.in_warning_state) {
                *state = CAN_STATE_ERROR_WARNING;
            } else {
                *state = CAN_STATE_ERROR_ACTIVE;
            }
        }
    }

    if (err_cnt != NULL) {
        mcan_get_error_counter(can, &error_count);
        err_cnt->tx_err_cnt = error_count.transmit_error_count;
        err_cnt->rx_err_cnt = error_count.receive_error_count;
    }

    return ret;
}

#if defined(CONFIG_CAN_MANUAL_RECOVERY_MODE)
static int hpm_mcan_recover(const struct device *dev, k_timeout_t timeout) {
    const struct hpm_mcan_config *cfg = dev->config;
    MCAN_Type *can = cfg->base;
    struct hpm_mcan_data *data = dev->data;

    if (!data->started) {
        return -ENETDOWN;
    }

    if (!mcan_is_in_busoff_state(can)) {
        return 0;
    }

    mcan_enter_normal_mode(can);

    int64_t deadline = k_uptime_ticks() + k_ms_to_ticks_ceil32(k_timeout_to_ms_ceil32(timeout));
    while (mcan_is_in_busoff_state(can)) {
        if (k_uptime_ticks() > deadline) {
            return -EAGAIN;
        }
        k_sleep(K_MSEC(1));
    }

    return 0;
}
#endif

/*  */
static void hpm_mcan_state_change_handler(const struct device *dev) {
    struct hpm_mcan_data *data = dev->data;
    const can_state_change_callback_t cb = data->state_change_cb;
    void *cb_data = data->state_change_cb_data;
    struct can_bus_err_cnt err_cnt;
    enum can_state state;

    (void)hpm_mcan_get_state(dev, &state, &err_cnt);

    if (state == data->diag.last_state) {
        return;
    }
    data->diag.last_state = state;

    if (!data->diag.first_error_logged && (err_cnt.tx_err_cnt > 0 || err_cnt.rx_err_cnt > 0)) {
        data->diag.first_error_logged = true;
        LOG_ERR("First Error: State: %d | TXerr=%u RXerr=%u", state, err_cnt.tx_err_cnt, err_cnt.rx_err_cnt);
    }

    if (cb != NULL) {
        cb(dev, state, err_cnt, cb_data);
    }
}

static void hpm_mcan_set_state_change_callback(const struct device *dev,
                                               can_state_change_callback_t callback,
                                               void *user_data) {
    struct hpm_mcan_data *data = dev->data;

    data->state_change_cb = callback;
    data->state_change_cb_data = user_data;
}

static void hpm_mcan_tc_event_handler(const struct device *dev, uint32_t marker) {
    struct hpm_mcan_data *data = dev->data;
    can_tx_callback_t tx_cb;
    void *cb_arg;

    k_sem_give(&data->tx_sem);
    tx_cb = data->tx_fin_cb[marker];
    cb_arg = data->tx_fin_cb_arg[marker];

    hpm_mcan_state_change_handler(dev);

    if (tx_cb != NULL) {
        data->tx_fin_cb[marker] = NULL;
        data->tx_fin_cb_arg[marker] = NULL;
        tx_cb(dev, 0, cb_arg);
    }
}

static int hpm_mcan_get_core_clock(const struct device *dev, uint32_t *rate) {
    const struct hpm_mcan_config *cfg = dev->config;
    if (rate != NULL) {
        *rate = clock_get_frequency(cfg->clock_name);
    }
    return 0;
}

static int hpm_mcan_get_max_filters(const struct device *dev, bool ide) {
    ARG_UNUSED(dev);
    if (ide) {
        return HPM_CAN_EXT_FILTER_NUM_MAX;
    } else {
        return HPM_CAN_STD_FILTER_NUM_MAX;
    }
}

#if CONFIG_CAN_FD_MODE
static int hpm_mcan_set_timing_data(const struct device *dev, const struct can_timing *timing) {
    int ret = 0;

    const struct hpm_mcan_config *cfg = dev->config;
    struct hpm_mcan_data *data = dev->data;
    mcan_config_t *config = &data->config;
    uint32_t bitrate = 0;

    if (data->started) {
        return -EBUSY;
    }

    uint32_t dtseg1 = timing->prop_seg + timing->phase_seg1;
    if (dtseg1 < 1U) {
        LOG_ERR("DTSEG1 (prop_seg + phase_seg1) = %u below min 1", dtseg1);
        return -EINVAL;
    }
    if (dtseg1 > 32U) {
        LOG_ERR("DTSEG1 (prop_seg + phase_seg1) = %u exceeds max 32", dtseg1);
        return -EINVAL;
    }
    if ((timing->phase_seg2 < 2U) || (timing->phase_seg2 > 16U)) {
        LOG_ERR("data phase_seg2=%u outside [2,16]", timing->phase_seg2);
        return -EINVAL;
    }
    if ((timing->sjw < 1U) || (timing->sjw > 16U)) {
        LOG_ERR("data sjw=%u outside [1,16]", timing->sjw);
        return -EINVAL;
    }
    if ((timing->prescaler < 1U) || (timing->prescaler > 32U)) {
        LOG_ERR("data prescaler=%u outside [1,32]", timing->prescaler);
        return -EINVAL;
    }

    uint32_t mcan_clk_freq = clock_get_frequency(cfg->clock_name);

    bitrate = mcan_clk_freq / (timing->prescaler * (1 + timing->prop_seg + timing->phase_seg1 + timing->phase_seg2));

    config->use_lowlevel_timing_setting = true;
    config->enable_canfd = 1;
    config->enable_tdc = 1;
    config->tdc_config.ssp_offset = 0;
    config->tdc_config.filter_window_length = 0;

    config->canfd_timing.prescaler = timing->prescaler;
    config->canfd_timing.num_seg1 = timing->prop_seg + timing->phase_seg1;
    config->canfd_timing.num_seg2 = timing->phase_seg2;
    config->canfd_timing.num_sjw = timing->sjw;
    config->canfd_timing.enable_tdc = true;

    LOG_INF("Data timing brp=%u dtseg1=%u (prop=%u+ph1=%u) dtseg2=%u sjw=%u => %u bps",
            timing->prescaler, dtseg1, timing->prop_seg, timing->phase_seg1,
            timing->phase_seg2, timing->sjw, bitrate);

    return ret;
}
#endif

static int hpm_mcan_start(const struct device *dev) {
    const struct hpm_mcan_config *config = dev->config;
    struct hpm_mcan_data *data = dev->data;
    mcan_config_t *can_config = &data->config;
    MCAN_Type *can = config->base;
    hpm_stat_t status;

    if (data->started) {
        return -EALREADY;
    }

    uint32_t can_clk_freq = clock_get_frequency(config->clock_name);
    status = mcan_init(can, can_config, can_clk_freq);

    if (status != status_success) {
        LOG_ERR("mcan_init failed with status=%d in can_start", status);
        return -EIO;
    }

    uint32_t txbc_reg = can->TXBC;
    uint32_t tfqs_hw = (txbc_reg >> 24) & 0x3F;

    if (tfqs_hw != data->num_tx_buffers) {
        data->num_tx_buffers = (tfqs_hw > 0) ? tfqs_hw : 1;

        k_sem_reset(&data->tx_sem);
        k_sem_init(&data->tx_sem, data->num_tx_buffers, data->num_tx_buffers);
    }

    (void)can->ECR;
    (void)can->PSR;

    if ((can->CCCR & MCAN_CCCR_INIT_MASK) != 0) {
        LOG_ERR("Controller stuck in INIT mode after mcan_init!");
        return -EIO;
    }

    data->started = true;

    return 0;
}

static int hpm_mcan_stop(const struct device *dev) {
    const struct hpm_mcan_config *config = dev->config;
    struct hpm_mcan_data *data = dev->data;
    MCAN_Type *can = config->base;

    if (!data->started) {
        return -EALREADY;
    }

    uint32_t irq_key = irq_lock();

    can->IE = 0;
    can->TXBTIE = 0;
    can->IR = 0xFFFFFFFF;

    irq_unlock(irq_key);

    k_busy_wait(100);

    data->started = false;

    uint32_t drain_retries = 1000;
    while (drain_retries-- > 0) {
        uint32_t txfqs = can->TXFQS;
        uint32_t tffl = txfqs & 0x3F;
        if (tffl == data->num_tx_buffers) {
            break;
        }
        k_busy_wait(1);
    }

    while (k_sem_count_get(&data->tx_sem) < data->num_tx_buffers) {
        k_sem_give(&data->tx_sem);
    }

    uint32_t cccr = can->CCCR;
    if ((cccr & MCAN_CCCR_INIT_MASK) != 0) {
        can->TXBCR = 0xFFFFFFFF;
        k_busy_wait(100);
    }

    mcan_deinit(can);

    data->started = false;

    return 0;
}

static int hpm_mcan_get_capabilities(const struct device *dev, can_mode_t *cap) {
    struct hpm_mcan_data *data = dev->data;
    mcan_config_t *can_config = &data->config;

    *cap = can_config->mode;

#if CONFIG_CAN_FD_MODE
    *cap |= CAN_MODE_FD;
#endif

    return 0;
}

static const struct can_driver_api hpm_mcan_driver_api = {
    .get_capabilities = hpm_mcan_get_capabilities,
    .set_mode = hpm_mcan_set_mode,
    .set_timing = hpm_mcan_set_timing,
    .send = hpm_mcan_send,
    .start = hpm_mcan_start,
    .stop = hpm_mcan_stop,
    .add_rx_filter = hpm_mcan_add_rx_filter,
    .remove_rx_filter = hpm_mcan_remove_rx_filter,
    .get_state = hpm_mcan_get_state,
    .set_state_change_callback = hpm_mcan_set_state_change_callback,
#ifdef CONFIG_CAN_MANUAL_RECOVERY_MODE
    .recover = hpm_mcan_recover,
#endif
    .get_core_clock = hpm_mcan_get_core_clock,
    .get_max_filters = hpm_mcan_get_max_filters,

    .timing_min = {
        .sjw = 1,
        .prop_seg = 0,
        .phase_seg1 = 2,
        .phase_seg2 = 2,
        .prescaler = 1,
    },
    .timing_max = {
        .sjw = 128,
        .prop_seg = 255,
        .phase_seg1 = 255,
        .phase_seg2 = 128,
        .prescaler = 512,
    },

#if CONFIG_CAN_FD_MODE
    .set_timing_data = hpm_mcan_set_timing_data,

    .timing_data_min = {
        .sjw = 1,
        .prop_seg = 0,
        .phase_seg1 = 1,
        .phase_seg2 = 2,
        .prescaler = 1,
    },
    .timing_data_max = {
        .sjw = 16,
        .prop_seg = 16,
        .phase_seg1 = 16,
        .phase_seg2 = 16,
        .prescaler = 32,
    }
#endif
};

#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
#define DEFINE_MCAN_MSG_BUF(n)                                                                               \
    ATTR_PLACE_AT("AHB_SRAM")                                                                                \
    static uint32_t board_app_mcan_msg_buf_##n[2048];                                                        \
    static const mcan_msg_buf_attr_t s_can_info_##n[] = {                                                    \
        {.ram_base = (uint32_t)&board_app_mcan_msg_buf_##n, .ram_size = sizeof(board_app_mcan_msg_buf_##n)}, \
    };

DT_INST_FOREACH_STATUS_OKAY(DEFINE_MCAN_MSG_BUF)

#define MCAN_CFG_MSG_ATTR(n) .msg_buf_attr = s_can_info_##n,
#else
#define MCAN_CFG_MSG_ATTR(n)
#endif

#define HPM_MCAN_INIT(n)                                                \
                                                                        \
    PINCTRL_DT_INST_DEFINE(n);                                          \
    static void hpm_mcan_irq_config_func##n(const struct device *dev);  \
                                                                        \
    static const struct hpm_mcan_config hpm_mcan_cfg_##n = {            \
        .common = CAN_DT_DRIVER_CONFIG_INST_GET(inst, 0, 1000000),      \
        .base = (MCAN_Type *)DT_INST_REG_ADDR(n),                       \
        .clock_name = (clock_name_t)DT_INST_PROP(n, clk_name),          \
        .clock_src = (clock_source_t)DT_INST_PROP(n, clk_source),       \
        .clock_div = DT_INST_PROP(n, clk_divider),                      \
        .irq_config_func = hpm_mcan_irq_config_func##n,                 \
        .pincfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                    \
        MCAN_CFG_MSG_ATTR(n)};                                          \
                                                                        \
    static struct hpm_mcan_data hpm_mcan_data_##n = {                   \
        .config = DEFAULT_HPM_MCAN_CONFIG,                              \
    };                                                                  \
                                                                        \
    CAN_DEVICE_DT_INST_DEFINE(n, hpm_mcan_init,                         \
                              NULL, &hpm_mcan_data_##n,                 \
                              &hpm_mcan_cfg_##n,                        \
                              POST_KERNEL, CONFIG_CAN_INIT_PRIORITY,    \
                              &hpm_mcan_driver_api);                    \
    static void hpm_mcan_irq_config_func##n(const struct device *dev) { \
        IRQ_CONNECT(DT_INST_IRQN(n),                                    \
                    DT_INST_IRQ(n, priority), hpm_mcan_isr,             \
                    DEVICE_DT_INST_GET(n), 0);                          \
                                                                        \
        irq_enable(DT_INST_IRQN(n));                                    \
    }

DT_INST_FOREACH_STATUS_OKAY(HPM_MCAN_INIT)

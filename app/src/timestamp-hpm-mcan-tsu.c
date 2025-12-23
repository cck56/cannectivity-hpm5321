/*
 * Copyright (c) 2025
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <hpm_clock_drv.h>
#include <hpm_mcan_drv.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(timestamp_tsu, CONFIG_CANNECTIVITY_LOG_LEVEL);

#define TSU_TARGET_FREQ_HZ 1000000U

#define MCAN_NODE DT_CHOSEN(zephyr_canbus)

#if !DT_NODE_EXISTS(MCAN_NODE)
#error "No zephyr,canbus chosen node defined"
#endif

#define MCAN_BASE ((MCAN_Type *)DT_REG_ADDR(MCAN_NODE))

#define TSU_TS_LOW_REG (MCAN_BASE->TS_SEL[0])
#define TSU_TS_HIGH_REG (MCAN_BASE->TS_SEL[1])

static uint16_t tsu_prescaler;
static volatile bool tsu_initialized;

int cannectivity_timestamp_get(const struct device *dev, uint32_t *timestamp, void *user_data) {
    ARG_UNUSED(dev);
    ARG_UNUSED(user_data);

    if (!tsu_initialized) {
        *timestamp = 0;
        return -ENODEV;
    }

    *timestamp = TSU_TS_LOW_REG;

    return 0;
}

int cannectivity_timestamp_init(void) {
    MCAN_Type *mcan = MCAN_BASE;
    uint32_t ahb_freq;

    ahb_freq = clock_get_frequency(clock_ahb);
    if (ahb_freq == 0) {
        LOG_ERR("Failed to get AHB clock frequency");
        return -EIO;
    }

    tsu_prescaler = (uint16_t)((ahb_freq / TSU_TARGET_FREQ_HZ) - 1);

    LOG_INF("TSU init: AHB=%u Hz, prescaler=%u, TSU=%u Hz",
            ahb_freq, tsu_prescaler, ahb_freq / (tsu_prescaler + 1));


    mcan->TSCFG = MCAN_TSCFG_TBPRE_SET(tsu_prescaler) |
                  MCAN_TSCFG_EN64_MASK | MCAN_TSCFG_TSUE_MASK;

    if (!mcan_is_tsu_used(mcan)) {
        LOG_DBG("Enabling TSU in CCCR");
        mcan_enable_tsu(mcan);
    }

    tsu_initialized = true;

    LOG_INF("TSU timestamp enabled (64-bit, 1 µs resolution)");
    return 0;
}

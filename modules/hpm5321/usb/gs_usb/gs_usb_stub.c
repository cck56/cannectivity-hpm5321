/*
 * Copyright (c) 2025
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/init.h>

#define DT_DRV_COMPAT gs_usb

static int gs_usb_stub_init(const struct device *dev) {
    ARG_UNUSED(dev);
    return 0;
}

#define GS_USB_STUB_DEVICE(inst)                                    \
    DEVICE_DT_INST_DEFINE(inst, gs_usb_stub_init, NULL, NULL, NULL, \
                          POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE, NULL);

DT_INST_FOREACH_STATUS_OKAY(GS_USB_STUB_DEVICE)

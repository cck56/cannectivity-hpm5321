/*
 * Copyright (c) 2025
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/init.h>
#include <zephyr/logging/log.h>
#include <hpm_soc.h>
#include "hpm_usb_drv.h"

LOG_MODULE_REGISTER(board_hpm5321_canfd, LOG_LEVEL_INF);

static int board_usb_use_internal_vbus(void)
{
	usb_phy_using_internal_vbus(HPM_USB0);

	LOG_INF("USB PHY: Internal VBUS enabled (QFN48)");

	return 0;
}

SYS_INIT(board_usb_use_internal_vbus, POST_KERNEL, 99);

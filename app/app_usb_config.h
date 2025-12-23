/*
 * Copyright (c) 2025
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef APP_USB_CONFIG_H_
#define APP_USB_CONFIG_H_

#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include "usb_config.h"

/* Enable CherryUSB debug logging */
#undef CONFIG_USB_DBG_LEVEL
#if defined(CONFIG_CANNECTIVITY_CHERRYUSB_DEBUG) && CONFIG_CANNECTIVITY_CHERRYUSB_DEBUG
#define CONFIG_USB_DBG_LEVEL USB_DBG_LOG
#else
#define CONFIG_USB_DBG_LEVEL USB_DBG_INFO
#endif

/* Enable setup packet logging */
#if defined(CONFIG_CANNECTIVITY_CHERRYUSB_SETUP_LOG) && CONFIG_CANNECTIVITY_CHERRYUSB_SETUP_LOG
#define CONFIG_USBDEV_SETUP_LOG_PRINT
#endif

/* Route CherryUSB logs through printk to avoid implicit declarations */
#ifdef CONFIG_USB_PRINTF
#undef CONFIG_USB_PRINTF
#endif
#define CONFIG_USB_PRINTF(...) printk(__VA_ARGS__)

/* Override VID/PID with CANnectivity values */
#undef USBD_VID
#define USBD_VID 0x1209

#undef USBD_PID
#define USBD_PID 0xca01

/* Set max power */
#undef USBD_MAX_POWER
#define USBD_MAX_POWER CONFIG_CANNECTIVITY_USB_MAX_POWER

#endif /* APP_USB_CONFIG_H_ */

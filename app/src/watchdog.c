/*
 * Copyright (c) 2025
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(watchdog, CONFIG_CANNECTIVITY_LOG_LEVEL);

#define WDT_FEED_INTERVAL_MS    500
#define WDT_TIMEOUT_MS          2000

#define WDT_STACK_SIZE          512
#define WDT_PRIORITY            K_PRIO_COOP(1)

static const struct device *wdt_dev;
static int wdt_channel_id = -1;

K_THREAD_STACK_DEFINE(wdt_stack, WDT_STACK_SIZE);
static struct k_thread wdt_thread;

static void watchdog_task(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	LOG_INF("Watchdog task started, feed interval=%d ms", WDT_FEED_INTERVAL_MS);

	while (1) {
		int ret = wdt_feed(wdt_dev, wdt_channel_id);
		if (ret != 0) {
			LOG_ERR("Failed to feed watchdog: %d", ret);
		}
		k_sleep(K_MSEC(WDT_FEED_INTERVAL_MS));
	}
}

int watchdog_init(void)
{
	int ret;
	struct wdt_timeout_cfg wdt_cfg = {
		.window.min = 0,
		.window.max = WDT_TIMEOUT_MS,
		.callback = NULL,
		.flags = WDT_FLAG_RESET_SOC,
	};

#if DT_NODE_HAS_STATUS(DT_ALIAS(watchdog0), okay)
	wdt_dev = DEVICE_DT_GET(DT_ALIAS(watchdog0));
#elif DT_NODE_HAS_STATUS(DT_NODELABEL(ewdg0), okay)
	wdt_dev = DEVICE_DT_GET(DT_NODELABEL(ewdg0));
#else
	wdt_dev = NULL;
#endif

	if (wdt_dev == NULL) {
		LOG_WRN("Watchdog device not found in devicetree");
		return -ENODEV;
	}

	if (!device_is_ready(wdt_dev)) {
		LOG_WRN("Watchdog device not ready");
		return -ENODEV;
	}

	wdt_channel_id = wdt_install_timeout(wdt_dev, &wdt_cfg);
	if (wdt_channel_id < 0) {
		LOG_ERR("Failed to install watchdog timeout: %d", wdt_channel_id);
		return wdt_channel_id;
	}

	ret = wdt_setup(wdt_dev, WDT_OPT_PAUSE_HALTED_BY_DBG);
	if (ret != 0) {
		LOG_ERR("Failed to setup watchdog: %d", ret);
		return ret;
	}

	k_thread_create(&wdt_thread, wdt_stack,
			K_THREAD_STACK_SIZEOF(wdt_stack),
			watchdog_task, NULL, NULL, NULL,
			WDT_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&wdt_thread, "watchdog");

	LOG_INF("Watchdog initialized: timeout=%d ms, feed=%d ms",
		WDT_TIMEOUT_MS, WDT_FEED_INTERVAL_MS);

	return 0;
}

SYS_INIT(watchdog_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

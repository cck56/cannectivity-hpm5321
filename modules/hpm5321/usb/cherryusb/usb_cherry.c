/*
 * Copyright (c) 2025
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

#include "usbd_core.h"
#include "cannectivity.h"
#include "zephyr/app_version.h"

LOG_MODULE_REGISTER(usb_cherry, CONFIG_CANNECTIVITY_LOG_LEVEL);

/* USB endpoint addresses */
#define GS_USB_IN_EP 0x81
#define GS_USB_OUT_EP 0x02

/* USB descriptor sizes */
#define USB_DEVICE_DESC_SIZE 18
#define USB_CONFIG_DESC_SIZE 9
#define USB_INTERFACE_DESC_SIZE 9
#define USB_ENDPOINT_DESC_SIZE 7

/* Configuration descriptor total length */
#define USB_GS_USB_CONFIG_DESC_SIZE (USB_CONFIG_DESC_SIZE +    \
									 USB_INTERFACE_DESC_SIZE + \
									 USB_ENDPOINT_DESC_SIZE * 2)

/* BOS descriptor sizes */
#define USB_BOS_DESC_SIZE 5
#define USB_BOS_CAP_USB20_EXT_SIZE 7
#define USB_BOS_CAP_PLATFORM_SIZE 28 /* Platform + MS OS 2.0 */

#define USB_BOS_TOTAL_SIZE (USB_BOS_DESC_SIZE +          \
							USB_BOS_CAP_USB20_EXT_SIZE + \
							USB_BOS_CAP_PLATFORM_SIZE)

/* MS OS 2.0 Descriptor Set sizes
 * For single-interface devices, configuration and function subset headers are omitted
 */
#define MSOSV2_SET_HEADER_SIZE 10
#define MSOSV2_COMPAT_ID_SIZE 20
#define MSOSV2_REG_PROPERTY_SIZE 130
#define MSOSV2_VENDOR_REVISION_SIZE 6

#define MSOSV2_TOTAL_SIZE (MSOSV2_SET_HEADER_SIZE +   \
						   MSOSV2_COMPAT_ID_SIZE +    \
						   MSOSV2_REG_PROPERTY_SIZE + \
						   MSOSV2_VENDOR_REVISION_SIZE)

/* USB Version and Device Version */
#define USB_BCD_VERSION 0x0201 /* USB 2.0.1 */
#define DEVICE_BCD_VERSION ((APP_VERSION_MAJOR << 8) | APP_VERSION_MINOR)

/* Device Descriptor */
static const uint8_t device_descriptor[] = {
	USB_DEVICE_DESC_SIZE,					   /* bLength */
	0x01,									   /* bDescriptorType */
	USB_BCD_VERSION & 0xFF,					   /* bcdUSB (low) */
	(USB_BCD_VERSION >> 8) & 0xFF,			   /* bcdUSB (high) */
	0x00,									   /* bDeviceClass */
	0x00,									   /* bDeviceSubClass */
	0x00,									   /* bDeviceProtocol */
	0x40,									   /* bMaxPacketSize0 */
	CONFIG_CANNECTIVITY_USB_VID & 0xFF,		   /* idVendor (low) */
	(CONFIG_CANNECTIVITY_USB_VID >> 8) & 0xFF, /* idVendor (high) */
	CONFIG_CANNECTIVITY_USB_PID & 0xFF,		   /* idProduct (low) */
	(CONFIG_CANNECTIVITY_USB_PID >> 8) & 0xFF, /* idProduct (high) */
	DEVICE_BCD_VERSION & 0xFF,				   /* bcdDevice (low) */
	(DEVICE_BCD_VERSION >> 8) & 0xFF,		   /* bcdDevice (high) */
	0x01,									   /* iManufacturer */
	0x02,									   /* iProduct */
	0x03,									   /* iSerialNumber */
	0x01									   /* bNumConfigurations */
};

/* Configuration Descriptor (Full-Speed) */
static const uint8_t config_descriptor_fs[] = {
	USB_CONFIG_DESC_SIZE,					   /* bLength */
	0x02,									   /* bDescriptorType */
	USB_GS_USB_CONFIG_DESC_SIZE & 0xFF,		   /* wTotalLength (low) */
	(USB_GS_USB_CONFIG_DESC_SIZE >> 8) & 0xFF, /* wTotalLength (high) */
	0x01,									   /* bNumInterfaces */
	0x01,									   /* bConfigurationValue */
	0x00,									   /* iConfiguration */
#if CONFIG_CANNECTIVITY_USB_SELF_POWERED
	0x40 | 0x80, /* bmAttributes */
#else
	0x80, /* bmAttributes */
#endif
	CONFIG_CANNECTIVITY_USB_MAX_POWER, /* bMaxPower */

	USB_INTERFACE_DESC_SIZE, /* bLength */
	0x04,					 /* bDescriptorType */
	0x00,					 /* bInterfaceNumber */
	0x00,					 /* bAlternateSetting */
	0x02,					 /* bNumEndpoints */
	0xFF,					 /* bInterfaceClass */
	0x00,					 /* bInterfaceSubClass */
	0x00,					 /* bInterfaceProtocol */
	0x00,					 /* iInterface */

	USB_ENDPOINT_DESC_SIZE, /* bLength */
	0x05,					/* bDescriptorType */
	GS_USB_IN_EP,			/* bEndpointAddress */
	0x02,					/* bmAttributes */
	0x40, 0x00,				/* wMaxPacketSize */
	0x00,					/* bInterval */

	USB_ENDPOINT_DESC_SIZE, /* bLength */
	0x05,					/* bDescriptorType */
	GS_USB_OUT_EP,			/* bEndpointAddress */
	0x02,					/* bmAttributes */
	0x40, 0x00,				/* wMaxPacketSize */
	0x00					/* bInterval */
};

/* Configuration Descriptor (High-Speed) */
static const uint8_t config_descriptor_hs[] = {
	USB_CONFIG_DESC_SIZE,					   /* bLength */
	0x02,									   /* bDescriptorType */
	USB_GS_USB_CONFIG_DESC_SIZE & 0xFF,		   /* wTotalLength (low) */
	(USB_GS_USB_CONFIG_DESC_SIZE >> 8) & 0xFF, /* wTotalLength (high) */
	0x01,									   /* bNumInterfaces */
	0x01,									   /* bConfigurationValue */
	0x00,									   /* iConfiguration */
#if CONFIG_CANNECTIVITY_USB_SELF_POWERED
	0x40 | 0x80, /* bmAttributes */
#else
	0x80, /* bmAttributes */
#endif
	CONFIG_CANNECTIVITY_USB_MAX_POWER, /* bMaxPower */

	USB_INTERFACE_DESC_SIZE, /* bLength */
	0x04,					 /* bDescriptorType */
	0x00,					 /* bInterfaceNumber */
	0x00,					 /* bAlternateSetting */
	0x02,					 /* bNumEndpoints */
	0xFF,					 /* bInterfaceClass */
	0x00,					 /* bInterfaceSubClass */
	0x00,					 /* bInterfaceProtocol */
	0x00,					 /* iInterface */

	USB_ENDPOINT_DESC_SIZE, /* bLength */
	0x05,					/* bDescriptorType */
	GS_USB_IN_EP,			/* bEndpointAddress */
	0x02,					/* bmAttributes */
	0x00, 0x02,				/* wMaxPacketSize */
	0x00,					/* bInterval */

	USB_ENDPOINT_DESC_SIZE, /* bLength */
	0x05,					/* bDescriptorType */
	GS_USB_OUT_EP,			/* bEndpointAddress */
	0x02,					/* bmAttributes */
	0x00, 0x02,				/* wMaxPacketSize */
	0x00					/* bInterval */
};

/* Device Qualifier Descriptor */
static const uint8_t device_quality_descriptor[] = {
	0x0A,						   /* bLength */
	0x06,						   /* bDescriptorType */
	USB_BCD_VERSION & 0xFF,		   /* bcdUSB (low) */
	(USB_BCD_VERSION >> 8) & 0xFF, /* bcdUSB (high) */
	0x00,						   /* bDeviceClass */
	0x00,						   /* bDeviceSubClass */
	0x00,						   /* bDeviceProtocol */
	0x40,						   /* bMaxPacketSize0 */
	0x01,						   /* bNumConfigurations */
	0x00						   /* bReserved */
};

/* Other Speed Configuration Descriptor (HS device at FS) */
static const uint8_t other_speed_config_descriptor_hs[] = {
	USB_CONFIG_DESC_SIZE,					   /* bLength */
	0x07,									   /* bDescriptorType */
	USB_GS_USB_CONFIG_DESC_SIZE & 0xFF,		   /* wTotalLength (low) */
	(USB_GS_USB_CONFIG_DESC_SIZE >> 8) & 0xFF, /* wTotalLength (high) */
	0x01,									   /* bNumInterfaces */
	0x01,									   /* bConfigurationValue */
	0x00,									   /* iConfiguration */
#if CONFIG_CANNECTIVITY_USB_SELF_POWERED
	0x40 | 0x80, /* bmAttributes */
#else
	0x80, /* bmAttributes */
#endif
	CONFIG_CANNECTIVITY_USB_MAX_POWER, /* bMaxPower */

	USB_INTERFACE_DESC_SIZE, /* bLength */
	0x04,					 /* bDescriptorType */
	0x00,					 /* bInterfaceNumber */
	0x00,					 /* bAlternateSetting */
	0x02,					 /* bNumEndpoints */
	0xFF,					 /* bInterfaceClass */
	0x00,					 /* bInterfaceSubClass */
	0x00,					 /* bInterfaceProtocol */
	0x00,					 /* iInterface */

	USB_ENDPOINT_DESC_SIZE, /* bLength */
	0x05,					/* bDescriptorType */
	GS_USB_IN_EP,			/* bEndpointAddress */
	0x02,					/* bmAttributes */
	0x40, 0x00,				/* wMaxPacketSize */
	0x00,					/* bInterval */

	USB_ENDPOINT_DESC_SIZE, /* bLength */
	0x05,					/* bDescriptorType */
	GS_USB_OUT_EP,			/* bEndpointAddress */
	0x02,					/* bmAttributes */
	0x40, 0x00,				/* wMaxPacketSize */
	0x00					/* bInterval */
};

/* Other Speed Configuration Descriptor (FS device at HS) */
static const uint8_t other_speed_config_descriptor_fs[] = {
	USB_CONFIG_DESC_SIZE,					   /* bLength */
	0x07,									   /* bDescriptorType */
	USB_GS_USB_CONFIG_DESC_SIZE & 0xFF,		   /* wTotalLength (low) */
	(USB_GS_USB_CONFIG_DESC_SIZE >> 8) & 0xFF, /* wTotalLength (high) */
	0x01,									   /* bNumInterfaces */
	0x01,									   /* bConfigurationValue */
	0x00,									   /* iConfiguration */
#if CONFIG_CANNECTIVITY_USB_SELF_POWERED
	0x40 | 0x80, /* bmAttributes */
#else
	0x80, /* bmAttributes */
#endif
	CONFIG_CANNECTIVITY_USB_MAX_POWER, /* bMaxPower */

	USB_INTERFACE_DESC_SIZE, /* bLength */
	0x04,					 /* bDescriptorType */
	0x00,					 /* bInterfaceNumber */
	0x00,					 /* bAlternateSetting */
	0x02,					 /* bNumEndpoints */
	0xFF,					 /* bInterfaceClass */
	0x00,					 /* bInterfaceSubClass */
	0x00,					 /* bInterfaceProtocol */
	0x00,					 /* iInterface */

	USB_ENDPOINT_DESC_SIZE, /* bLength */
	0x05,					/* bDescriptorType */
	GS_USB_IN_EP,			/* bEndpointAddress */
	0x02,					/* bmAttributes */
	0x00, 0x02,				/* wMaxPacketSize */
	0x00,					/* bInterval */

	USB_ENDPOINT_DESC_SIZE, /* bLength */
	0x05,					/* bDescriptorType */
	GS_USB_OUT_EP,			/* bEndpointAddress */
	0x02,					/* bmAttributes */
	0x00, 0x02,				/* wMaxPacketSize */
	0x00					/* bInterval */
};

/* BOS Descriptor */
static const uint8_t bos_descriptor[] = {
	USB_BOS_DESC_SIZE,				  /* bLength */
	0x0F,							  /* bDescriptorType */
	USB_BOS_TOTAL_SIZE & 0xFF,		  /* wTotalLength (low) */
	(USB_BOS_TOTAL_SIZE >> 8) & 0xFF, /* wTotalLength (high) */
	0x02,							  /* bNumDeviceCaps */

	/* USB 2.0 Extension Capability */
	USB_BOS_CAP_USB20_EXT_SIZE, /* bLength */
	0x10,						/* bDescriptorType */
	0x02,						/* bDevCapabilityType */
	0x00, 0x00, 0x00, 0x00,		/* bmAttributes */

	/* MS OS 2.0 Platform Capability */
	USB_BOS_CAP_PLATFORM_SIZE, /* bLength */
	0x10,					   /* bDescriptorType */
	0x05,					   /* bDevCapabilityType */
	0x00,					   /* bReserved */
	0xDF, 0x60, 0xDD, 0xD8,	   /* PlatformCapabilityUUID */
	0x89, 0x45,
	0xC7, 0x4C,
	0x9C, 0xD2,
	0x65, 0x9D, 0x9E, 0x64, 0x8A, 0x9F,
	0x00, 0x00, 0x03, 0x06,			 /* dwWindowsVersion */
	MSOSV2_TOTAL_SIZE & 0xFF,		 /* wMSOSDescriptorSetTotalLength (low) */
	(MSOSV2_TOTAL_SIZE >> 8) & 0xFF, /* wMSOSDescriptorSetTotalLength (high) */
	0xAA,							 /* bMS_VendorCode */
	0x00							 /* bAltEnumCode */
};

/* MS OS 2.0 Descriptor Set */
static const uint8_t ms_os_20_descriptor_set[] = {
	/* Set Header */
	0x0A, 0x00,						 /* wLength */
	0x00, 0x00,						 /* wDescriptorType */
	0x00, 0x00, 0x03, 0x06,			 /* dwWindowsVersion */
	MSOSV2_TOTAL_SIZE & 0xFF,		 /* wTotalLength (low) */
	(MSOSV2_TOTAL_SIZE >> 8) & 0xFF, /* wTotalLength (high) */

	/* Compatible ID Descriptor */
	0x14, 0x00,										/* wLength */
	0x03, 0x00,										/* wDescriptorType */
	'W', 'I', 'N', 'U', 'S', 'B', 0x00, 0x00,		/* CompatibleID */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* SubCompatibleID */

	/* Registry Property Descriptor */
	0x82, 0x00,									/* wLength */
	0x04, 0x00,									/* wDescriptorType */
	0x07, 0x00,									/* wPropertyDataType */
	0x2A, 0x00,									/* wPropertyNameLength */
	'D', 0x00, 'e', 0x00, 'v', 0x00, 'i', 0x00, /* PropertyName: */
	'c', 0x00, 'e', 0x00, 'I', 0x00, 'n', 0x00, /* "DeviceInterfaceGUIDs" */
	't', 0x00, 'e', 0x00, 'r', 0x00, 'f', 0x00,
	'a', 0x00, 'c', 0x00, 'e', 0x00, 'G', 0x00,
	'U', 0x00, 'I', 0x00, 'D', 0x00, 's', 0x00,
	0x00, 0x00,
	0x4E, 0x00,									/* wPropertyDataLength */
	'{', 0x00, 'B', 0x00, '2', 0x00, '4', 0x00, /* PropertyData: */
	'D', 0x00, '8', 0x00, '3', 0x00, '7', 0x00, /* {B24D8379-235F-4853- */
	'9', 0x00, '-', 0x00, '2', 0x00, '3', 0x00, /* 95E7-7772516FA2D5} */
	'5', 0x00, 'F', 0x00, '-', 0x00, '4', 0x00,
	'8', 0x00, '5', 0x00, '3', 0x00, '-', 0x00,
	'9', 0x00, '5', 0x00, 'E', 0x00, '7', 0x00,
	'-', 0x00, '7', 0x00, '7', 0x00, '7', 0x00,
	'2', 0x00, '5', 0x00, '1', 0x00, '6', 0x00,
	'F', 0x00, 'A', 0x00, '2', 0x00, 'D', 0x00,
	'5', 0x00, '}', 0x00, 0x00, 0x00,

	/* Vendor Revision Descriptor */
	0x06, 0x00, /* wLength */
	0x08, 0x00, /* wDescriptorType */
	0x01, 0x00	/* VendorRevision */
};

/* String Descriptors */
static const char *string_descriptors[] = {
	(const char[]){0x09, 0x04},
	CONFIG_CANNECTIVITY_USB_MANUFACTURER,
	CONFIG_CANNECTIVITY_USB_PRODUCT,
	"CANnectivity-HPM5321",
};

/* Descriptor callback functions */
static const uint8_t *device_descriptor_callback(uint8_t speed)
{
	ARG_UNUSED(speed);
	return device_descriptor;
}

static const uint8_t *config_descriptor_callback(uint8_t speed)
{
	if (speed == USB_SPEED_HIGH)
	{
		return config_descriptor_hs;
	}
	else if (speed == USB_SPEED_FULL)
	{
		return config_descriptor_fs;
	}
	return NULL;
}

static const uint8_t *device_quality_descriptor_callback(uint8_t speed)
{
	ARG_UNUSED(speed);
	return device_quality_descriptor;
}

static const uint8_t *other_speed_descriptor_callback(uint8_t speed)
{
	if (speed == USB_SPEED_HIGH)
	{
		return other_speed_config_descriptor_hs;
	}
	else if (speed == USB_SPEED_FULL)
	{
		return other_speed_config_descriptor_fs;
	}
	return NULL;
}

static const char *string_descriptor_callback(uint8_t speed, uint8_t index)
{
	ARG_UNUSED(speed);

	if (index >= ARRAY_SIZE(string_descriptors))
	{
		return NULL;
	}
	return string_descriptors[index];
}

/* MS OS 2.0 Descriptor structure */
struct usb_msosv2_descriptor msosv2_desc = {
	.vendor_code = 0xAA,
	.compat_id = ms_os_20_descriptor_set,
	.compat_id_len = MSOSV2_TOTAL_SIZE,
};

/* BOS Descriptor structure */
struct usb_bos_descriptor bos_desc = {
	.string = bos_descriptor,
	.string_len = USB_BOS_TOTAL_SIZE,
};

/* USB descriptor structure */
const struct usb_descriptor cannectivity_usb_descriptor = {
	.device_descriptor_callback = device_descriptor_callback,
	.config_descriptor_callback = config_descriptor_callback,
	.device_quality_descriptor_callback = device_quality_descriptor_callback,
	.other_speed_descriptor_callback = other_speed_descriptor_callback,
	.string_descriptor_callback = string_descriptor_callback,
	.msosv2_descriptor = &msosv2_desc,
	.bos_descriptor = &bos_desc,
};

/* Forward declaration of gs_usb initialization */
extern void gs_usb_cherry_init(uint8_t busid);

/* USB event handler */
static void usb_event_handler(uint8_t busid, uint8_t event)
{
	switch (event)
	{
	case USBD_EVENT_RESET:
		LOG_DBG("USB Reset");
		break;
	case USBD_EVENT_CONNECTED:
		LOG_INF("USB Connected");
		break;
	case USBD_EVENT_DISCONNECTED:
		LOG_INF("USB Disconnected");
		break;
	case USBD_EVENT_RESUME:
		LOG_DBG("USB Resume");
		break;
	case USBD_EVENT_SUSPEND:
		LOG_DBG("USB Suspend");
		break;
	case USBD_EVENT_CONFIGURED:
		LOG_INF("USB Configured");
		/* Device is now configured and ready to communicate */
		break;
	case USBD_EVENT_SET_REMOTE_WAKEUP:
		LOG_DBG("USB Set Remote Wakeup");
		break;
	case USBD_EVENT_CLR_REMOTE_WAKEUP:
		LOG_DBG("USB Clear Remote Wakeup");
		break;
	default:
		LOG_WRN("Unknown USB event: %d", event);
		break;
	}
}

int cannectivity_usb_init(void)
{
	uint32_t usb_base;
	uint8_t busid = 0;

	/* Get USB base address from devicetree */
	usb_base = DT_REG_ADDR(DT_NODELABEL(cherryusb_usb0));

	LOG_INF("Initializing CherryUSB at base 0x%08x", usb_base);

	/* Register descriptors */
	usbd_desc_register(busid, &cannectivity_usb_descriptor);

	/* Initialize gs_usb class */
	gs_usb_cherry_init(busid);

	/* Initialize USB device */
	usbd_initialize(busid, usb_base, usb_event_handler);

	LOG_INF("CherryUSB initialization complete");

	return 0;
}

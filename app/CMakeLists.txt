# Copyright (c) 2025
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

get_filename_component(HPM_WORKSPACE_ROOT
    "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE
)
set(HPM_LOCAL_MODULE ${HPM_WORKSPACE_ROOT}/modules/hpm5321)
set(HPM_CANNECTIVITY_UPSTREAM ${HPM_WORKSPACE_ROOT}/modules/cannectivity)
set(HPM_BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(HPM_CHERRYUSB_ROOT ${HPM_WORKSPACE_ROOT}/modules/lib/CherryUSB)
set(HPM_CHERRYUSB_PORT_DIR ${HPM_CHERRYUSB_ROOT}/port/hpmicro)

list(PREPEND ZEPHYR_EXTRA_MODULES
    ${HPM_LOCAL_MODULE}
    ${HPM_CANNECTIVITY_UPSTREAM}
)
message(STATUS "Using extra modules: ${ZEPHYR_EXTRA_MODULES}")

list(APPEND BOARD_ROOT ${HPM_BOARD_ROOT})
set(BOARD_ROOT "${BOARD_ROOT}" CACHE STRING "" FORCE)

set(BOARD_OVERLAY_FILE "${HPM_BOARD_ROOT}/boards/${BOARD}/${BOARD}.overlay")
if(EXISTS ${BOARD_OVERLAY_FILE})
    set(DTC_OVERLAY_FILE
        "${HPM_CANNECTIVITY_UPSTREAM}/app/app.overlay;${BOARD_OVERLAY_FILE}"
        CACHE STRING "" FORCE)
    message(STATUS "Using overlays: app.overlay + ${BOARD}.overlay")
else()
    set(DTC_OVERLAY_FILE
        ${HPM_CANNECTIVITY_UPSTREAM}/app/app.overlay
        CACHE STRING "" FORCE)
    message(STATUS "Using overlay: app.overlay only")
endif()

list(APPEND DTS_ROOT
    ${HPM_CANNECTIVITY_UPSTREAM}/app
)
message(STATUS "Using DTS roots: ${DTS_ROOT}")
set(DTS_ROOT "${DTS_ROOT}" CACHE STRING "" FORCE)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(hpm_cannectivity)

target_sources(app PRIVATE
    ${HPM_CANNECTIVITY_UPSTREAM}/app/src/main.c
)

if(EXISTS "${BOARD_DIR}/${BOARD}_nocache.ld")
    zephyr_linker_sources(SECTIONS
        ${BOARD_DIR}/${BOARD}_nocache.ld
    )
endif()

set(APP_USB_CONFIG ${CMAKE_CURRENT_SOURCE_DIR}/app_usb_config.h)
zephyr_compile_options($<$<COMPILE_LANGUAGE:C>:-include${APP_USB_CONFIG}>)

zephyr_include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${HPM_CHERRYUSB_PORT_DIR}
    ${HPM_CANNECTIVITY_UPSTREAM}/app/src
)

target_sources_ifdef(CONFIG_CANNECTIVITY_LED app PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/led.c
)

target_sources_ifdef(CONFIG_CANNECTIVITY_TIMESTAMP_COUNTER app PRIVATE
    ${HPM_CANNECTIVITY_UPSTREAM}/app/src/timestamp-counter.c
)

target_sources_ifdef(CONFIG_CANNECTIVITY_HPM_MCAN_TSU app PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/timestamp-hpm-mcan-tsu.c
)

target_sources_ifdef(CONFIG_CANNECTIVITY_TIMESTAMP_UPTIME app PRIVATE
    ${HPM_CANNECTIVITY_UPSTREAM}/app/src/timestamp-uptime.c
)

target_sources_ifdef(CONFIG_CANNECTIVITY_TERMINATION_GPIO app PRIVATE
    ${HPM_CANNECTIVITY_UPSTREAM}/app/src/termination.c
)

target_sources_ifdef(CONFIG_CANNECTIVITY_DFU_SUPPORT app PRIVATE
    ${HPM_CANNECTIVITY_UPSTREAM}/app/src/dfu.c
)

target_sources_ifdef(CONFIG_WATCHDOG app PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/watchdog.c
)

if(CONFIG_CODE_DATA_RELOCATION)
    zephyr_code_relocate(FILES ${ZEPHYR_BASE}/drivers/can/can_common.c LOCATION ITCM_TEXT)
    zephyr_code_relocate(FILES ${ZEPHYR_BASE}/kernel/sem.c LOCATION ITCM_TEXT)
    zephyr_code_relocate(FILES ${ZEPHYR_BASE}/kernel/queue.c LOCATION ITCM_TEXT)
    if(CONFIG_CANNECTIVITY_HPM_MCAN_TSU)
        zephyr_code_relocate(FILES ${CMAKE_CURRENT_SOURCE_DIR}/src/timestamp-hpm-mcan-tsu.c LOCATION ITCM_TEXT)
    endif()
    if(CONFIG_CHERRYUSB_DEVICE)
        zephyr_code_relocate(FILES ${HPM_CHERRYUSB_ROOT}/core/usbd_core.c LOCATION ITCM_TEXT)
    endif()
    if(CONFIG_CHERRYUSB_DEVICE_HPM)
        zephyr_code_relocate(FILES ${HPM_CHERRYUSB_PORT_DIR}/usb_dc_hpm.c LOCATION ITCM_TEXT)
        zephyr_code_relocate(FILES ${HPM_CHERRYUSB_PORT_DIR}/usb_glue_hpm.c LOCATION ITCM_TEXT)
    endif()
endif()

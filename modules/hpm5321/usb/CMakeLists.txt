zephyr_library()

get_filename_component(HPM_CANNECTIVITY_ROOT
    "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE
)
set(CHERRYUSB_PORT_DIR "${HPM_CANNECTIVITY_ROOT}/modules/lib/CherryUSB/port/hpmicro")

zephyr_include_directories(
    ${CHERRYUSB_PORT_DIR}
    ${HPM_CANNECTIVITY_ROOT}/cannectivity/app/src
)

zephyr_library_sources(
    gs_usb/gs_usb_cherry.c
    gs_usb/gs_usb_stub.c
    cherryusb/usb_cherry.c
)

if(CONFIG_CODE_DATA_RELOCATION)
    zephyr_code_relocate(FILES gs_usb/gs_usb_cherry.c LOCATION ITCM_TEXT)
endif()


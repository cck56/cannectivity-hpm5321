zephyr_library()

zephyr_library_sources(
    can/mcan_hpmicro.c
)

if(CONFIG_CODE_DATA_RELOCATION)
    zephyr_code_relocate(FILES can/mcan_hpmicro.c LOCATION ITCM_TEXT)
endif()


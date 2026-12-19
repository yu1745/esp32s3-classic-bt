idf_component_register(SRCS app_main.c capture.c link.c PRIV_REQUIRES esp_timer bt_br esp_phy esp_hw_support heap)
target_linker_script(${COMPONENT_LIB} INTERFACE banks.ld)

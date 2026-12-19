if(IDF_TARGET STREQUAL "esp32c3")
    idf_component_register(SRCS "src/bt_host.c" "src/bt_bb.c" "src/bt_gfsk.c" "src/bt_rx.c"
                           INCLUDE_DIRS "include")
    return()
endif()
# bt_br: Bluetooth Basic Rate baseband/modem/LMP/host components (plain C, host-testable).
idf_component_register(SRCS "src/bt_host.c" "src/bt_bb.c" "src/bt_gfsk.c" "src/bt_rx.c" "src/bt_tx.c" "src/bt_rx_pie.S"
                       INCLUDE_DIRS "include"
                       REQUIRES sdr_os
                       PRIV_REQUIRES esp_timer esp_sdr)
set_source_files_properties(src/bt_bb.c src/bt_gfsk.c src/bt_rx.c src/bt_tx.c PROPERTIES COMPILE_OPTIONS "-O2")

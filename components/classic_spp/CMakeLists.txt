# One component from the radio driver, OS layer, baseband and SPP server.
if(NOT CMAKE_BUILD_EARLY_EXPANSION AND NOT IDF_TARGET STREQUAL "esp32s3")
    message(FATAL_ERROR "classic_spp supports the ESP32-S3. See c3/ for the ESP32-C3 experiment.")
endif()

set(bt bt_br/src)
set(sdr esp_sdr/src)
idf_component_register(
    SRCS src/classic_spp.c src/spp_link.c src/spp_packet.c src/spp_lmp.c
         ${bt}/bt_host.c ${bt}/bt_bb.c ${bt}/bt_gfsk.c ${bt}/bt_rx.c ${bt}/bt_tx.c ${bt}/bt_rx_pie.S
         ${sdr}/esp_sdr.c ${sdr}/esp_sdr_rx.c ${sdr}/esp_sdr_tx.c
         sdr_os/sdr_os.c
    INCLUDE_DIRS include
    PRIV_INCLUDE_DIRS src bt_br/include esp_sdr/include esp_sdr/src
                      sdr_os/include third_party/esp-sdr
    REQUIRES esp_event freertos
    PRIV_REQUIRES esp_phy esp_hw_support esp_timer esp_rom esp_system heap log soc xtensa)

# Slot deadlines leave no room for size optimized or unoptimized code.
set_source_files_properties(src/classic_spp.c src/spp_link.c src/spp_packet.c src/spp_lmp.c
                            ${bt}/bt_host.c ${bt}/bt_bb.c ${bt}/bt_gfsk.c ${bt}/bt_rx.c ${bt}/bt_tx.c
                            ${sdr}/esp_sdr.c ${sdr}/esp_sdr_rx.c ${sdr}/esp_sdr_tx.c sdr_os/sdr_os.c
                            PROPERTIES COMPILE_OPTIONS "-O2")

# Keep the static image below the radio's fixed 128 or 192 KiB of SRAM.
if(CONFIG_CLASSIC_SPP_MULTI_SLOT)
    set(guard radio_guard_multi.ld)
else()
    set(guard radio_guard.ld)
endif()
target_link_options(${COMPONENT_LIB} INTERFACE "-T${CMAKE_CURRENT_LIST_DIR}/esp_sdr/${guard}")

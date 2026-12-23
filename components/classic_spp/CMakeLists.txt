# One component from the radio driver, OS layer, baseband and SPP.
if(NOT CMAKE_BUILD_EARLY_EXPANSION AND NOT IDF_TARGET MATCHES "^esp32(s3|c3)$")
    message(FATAL_ERROR "classic_spp supports the ESP32-S3 and the ESP32-C3.")
endif()

set(srcs src/classic_spp.c src/spp_link.c src/spp_packet.c src/spp_lmp.c
         bt_br/src/bt_host.c bt_br/src/bt_bb.c bt_br/src/bt_gfsk.c bt_br/src/bt_rx.c)
if(IDF_TARGET STREQUAL "esp32c3")
    list(APPEND srcs src/radio_c3.c)
    set(guard src/radio_guard_c3.ld)
    set(target_requires esp_hal_systimer)
else()
    list(APPEND srcs src/radio_s3.c bt_br/src/bt_tx.c sdr_os/sdr_os.c
                     esp_sdr/src/esp_sdr.c esp_sdr/src/esp_sdr_rx.c esp_sdr/src/esp_sdr_tx.c)
    set(assembly bt_br/src/bt_rx_pie.S)
    set(s3 esp_sdr/include esp_sdr/src sdr_os/include third_party/esp-sdr)
    set(target_requires xtensa)
    # Keep the static image below the radio's fixed 128 or 192 KiB of SRAM.
    if(CONFIG_CLASSIC_SPP_MULTI_SLOT)
        set(guard esp_sdr/radio_guard_multi.ld)
    else()
        set(guard esp_sdr/radio_guard.ld)
    endif()
endif()

idf_component_register(
    SRCS ${srcs} ${assembly}
    INCLUDE_DIRS include
    PRIV_INCLUDE_DIRS src bt_br/include ${s3}
    LDFRAGMENTS linker.lf
    REQUIRES esp_event freertos
    PRIV_REQUIRES esp_phy esp_hw_support esp_timer esp_rom esp_system heap log soc ${target_requires})

# Slot deadlines leave no room for size optimized or unoptimized code.
set_source_files_properties(${srcs} PROPERTIES COMPILE_OPTIONS "-O2")
target_link_options(${COMPONENT_LIB} INTERFACE "-T${CMAKE_CURRENT_LIST_DIR}/${guard}")

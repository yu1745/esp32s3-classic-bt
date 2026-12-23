# The diagnostics reach into the library, which applications should not do.
set(lib ../../../components/classic_spp)
idf_component_register(SRCS "app_main.c" "lab_shell.c" "thrash.S" "${lib}/sdr_os/sdr_console.c"
                       INCLUDE_DIRS "."
                       PRIV_INCLUDE_DIRS "${lib}/bt_br/include" "${lib}/esp_sdr/include" "${lib}/sdr_os/include"
                       REQUIRES classic_spp esp_timer esp_driver_usb_serial_jtag esp_hal_usb)
set_source_files_properties(app_main.c PROPERTIES COMPILE_OPTIONS "-O2")

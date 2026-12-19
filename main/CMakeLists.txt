idf_component_register(SRCS "app_main.c" "lab_shell.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_sdr sdr_os esp_timer bt_br)
set_source_files_properties(app_main.c PROPERTIES COMPILE_OPTIONS "-O2")

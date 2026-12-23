# Baseband and host layer alone, for the ESP32-C3 experiment in c3/.
# On the ESP32-S3 the parent component compiles these files itself.
idf_component_register(SRCS "src/bt_host.c" "src/bt_bb.c" "src/bt_gfsk.c" "src/bt_rx.c"
                       INCLUDE_DIRS "include")

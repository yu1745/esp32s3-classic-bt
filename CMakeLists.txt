# spp_slave: software Bluetooth Classic SPP slave on the S3 radio.
cmake_minimum_required(VERSION 3.22)
set(ENV{IDF_COMPONENT_MANAGER} 0)
set(IDF_TARGET "esp32s3")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(spp_slave)

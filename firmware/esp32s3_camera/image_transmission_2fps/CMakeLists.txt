# Dogistics: reconstruction of Hiwonder's "image_transmission_web" (ESP32-S3 vision module, factory image_transmit.bin)
# from espressif/esp-who e356eee (v0.9.4-191) + the 2 fps patch (../patches). ESP_WHO_PATH = that esp-who checkout.
cmake_minimum_required(VERSION 3.5)

set(EXTRA_COMPONENT_DIRS $ENV{ESP_WHO_PATH}/components)
set(PROJECT_VER "dogistics-2fps-1")
add_compile_options(-fdiagnostics-color=always)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# frame interval [ms]: 500 = fixed 2 fps (default), 0 = no limit (factory behaviour). build.sh sets DG_FRAME_INTERVAL_MS.
if(DEFINED ENV{DG_FRAME_INTERVAL_MS})
    idf_build_set_property(COMPILE_OPTIONS "-DWHO_CAMERA_FRAME_INTERVAL_MS=$ENV{DG_FRAME_INTERVAL_MS}" APPEND)
endif()
project(image_transmission_web)

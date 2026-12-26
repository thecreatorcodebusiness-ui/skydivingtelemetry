cmake_minimum_required(VERSION 3.22.1)
project(telemetry_jni C)

add_library(skydiving_telemetry SHARED IMPORTED)
set_target_properties(skydiving_telemetry PROPERTIES
    IMPORTED_LOCATION "${CMAKE_CURRENT_SOURCE_DIR}/../jniLibs/${ANDROID_ABI}/libskydiving_telemetry.so"
)

add_library(telemetry_jni SHARED
    telemetry_jni.c
)

target_link_libraries(telemetry_jni
    skydiving_telemetry
    log
)

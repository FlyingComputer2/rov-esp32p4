# stats_service: samples winject-l3, the C6 radio, the SDIO proxy and the
# system every 2 s into csv-logger streams. Shared by rov-esp32p4 and
# gnd-esp32p4 (keep the copies identical). csv_logger and bfc are the
# project's FetchContent declarations; not populated during IDF's early
# requirement scan.
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    include(FetchContent)
    foreach(dep bfc csv_logger)
        FetchContent_GetProperties(${dep})
        if(NOT ${dep}_POPULATED)
            FetchContent_Populate(${dep})
        endif()
    endforeach()
endif()

idf_component_register(
    SRCS stats_service.cpp
    INCLUDE_DIRS include
    REQUIRES winject_l3 winject_proxy sys_applet pthread
    PRIV_REQUIRES nvs_flash esp_timer esp_hw_support log
)
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    target_include_directories(${COMPONENT_LIB} PUBLIC ${csv_logger_SOURCE_DIR}/include ${bfc_SOURCE_DIR}/src ${BFC_CONFIG_DIR})
endif()
target_compile_options(${COMPONENT_LIB} PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-std=gnu++17 -fexceptions>)

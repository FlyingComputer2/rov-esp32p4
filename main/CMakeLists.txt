if(IDF_VERSION_MAJOR GREATER_EQUAL 6)
    set(ROVER_WDT_DEP esp_hal_wdt)
endif()

idf_component_register(SRCS "main.cpp" "sd_card.cpp"
                       PRIV_REQUIRES winject_l3 app_bwtest krono winject_proxy vstreamer rover_sample applets sys_applet udpfs stats_service esp_driver_gpio esp_driver_i2c esp_eth esp_netif lwip esp_event esp_timer vfs
                                     nvs_flash spiffs fatfs sdmmc esp_driver_sdmmc esp_hw_support pthread ${ROVER_WDT_DEP})
# bfc (the d-plane queues) throws on fatal errors; with IDF's C++ exceptions
# off a throw aborts.
target_compile_options(${COMPONENT_LIB} PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-fexceptions>)

# P4 boot-hang workaround (see __wrap_esp_restart_noos in main.cpp): every software restart
# becomes an RTC watchdog system reset.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_restart_noos")

# /winject/winject.conf: the SPIFFS image is built from config/ and flashed
# with the app (idf.py flash).
spiffs_create_partition_image(storage ${CMAKE_CURRENT_LIST_DIR}/../config FLASH_IN_PROJECT)

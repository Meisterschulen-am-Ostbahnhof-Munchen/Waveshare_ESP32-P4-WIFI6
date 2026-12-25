idf_component_register(SRCS "main.c" "ota_partition.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_wifi esp_netif esp_event nvs_flash esp_partition esp_hosted esp_http_server esp_driver_jpeg esp_timer mdns
                                bootloader_support esp_app_format)

# `idf.py flash` also writes the ESP32-C6 firmware into the slave_fw partition.
# esptool refuses a C6 image on a P4 unless --force is given, so it gets its own
# flash target (same port and reset handling as the normal flash).
set(C6_FIRMWARE "${CMAKE_CURRENT_LIST_DIR}/../c6_firmware/esp_hosted_c6_slave_2.11.7.bin")
partition_table_get_partition_info(c6_fw_offset "--partition-name slave_fw" "offset")
idf_component_get_property(c6_main_args esptool_py FLASH_ARGS)
esptool_py_flash_target(c6-fw-flash "${c6_main_args}" "--force")
esptool_py_flash_target_image(c6-fw-flash slave_fw "${c6_fw_offset}" "${C6_FIRMWARE}")
add_dependencies(flash c6-fw-flash)

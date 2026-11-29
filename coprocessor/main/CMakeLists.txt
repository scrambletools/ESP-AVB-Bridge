idf_component_register(SRCS "app_main.c"
                       PRIV_REQUIRES esp_driver_uart esp_event esp_wifi nvs_flash)

# With TX statistics on, count host frames refused by a full TX buffer pool.
if(CONFIG_ESP_WIFI_ENABLE_WIFI_TX_STATS)
  target_link_libraries(${COMPONENT_LIB} INTERFACE
                        "-Wl,--wrap=esp_wifi_internal_tx")
endif()

# The coprocessor's local ESP-Hosted fix (patches/README.md) lives in the
# git-ignored managed component, which a fresh checkout downloads unpatched:
# refuse to build without it.
idf_component_get_property(hosted_dir espressif__esp_hosted COMPONENT_DIR)
file(READ "${hosted_dir}/coprocessor/eh_cp_transport/src/eh_cp_transport_sdio.c" text)
string(FIND "${text}" "sdio_data_dropped" at)
if(at EQUAL -1)
  message(FATAL_ERROR "ESP-Hosted is missing patches/esp-hosted-bounded-data-rx.patch; "
          "apply it first: patch -d coprocessor/managed_components/espressif__esp_hosted "
          "-p1 < patches/esp-hosted-bounded-data-rx.patch")
endif()

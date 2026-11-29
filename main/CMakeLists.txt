set(srcs "avb_bridge_main.c")

if(CONFIG_AVB_BRIDGE_PERF_TEST_MODE)
    list(APPEND srcs "avb_bridge_perf_test.c")
endif()

# The board's flash needs its own chip driver for auto-suspend.
if(CONFIG_SPI_FLASH_OVERRIDE_CHIP_DRIVER_LIST)
    list(APPEND srcs "flash_chips.c")
endif()

# The project builds only these and what they require (see the
# top-level CMakeLists.txt), so list everything main includes; the perf
# test uses NVS.
idf_component_register(SRCS ${srcs}
                       PRIV_REQUIRES esp_avb esp_ptp esp_hosted_avb esp_eth
                                     ftm_time_responder
                                     esp_netif esp_event esp_timer esp_wifi
                                     esp_driver_gpio esp_driver_uart esp_rom heap
                                     log nvs_flash spi_flash
                                     espressif__ip101 espressif__esp_hosted)

# The host's three local ESP-Hosted fixes (patches/README.md) live in the
# git-ignored managed component, which a fresh checkout downloads unpatched:
# refuse to build without them.
idf_component_get_property(hosted_dir espressif__esp_hosted COMPONENT_DIR)
foreach(check
    "port/os/idf/src/eh_host_port_task.c|hosted_thread_placement|esp-hosted-thread-placement-queue-space"
    "host/mcu/eh_host_mcu_transport/src/eh_host_bus_sdio.c|data_frame ? ESP_ERR_NO_MEM|esp-hosted-bounded-data-tx"
    "host/features/eh_host_feat_peer_data/src/eh_host_peer_data.c|peer data messages lost|esp-hosted-peer-data-event-loss")
  string(REPLACE "|" ";" parts "${check}")
  list(GET parts 0 file)
  list(GET parts 1 marker)
  list(GET parts 2 patch)
  file(READ "${hosted_dir}/${file}" text)
  string(FIND "${text}" "${marker}" at)
  if(at EQUAL -1)
    message(FATAL_ERROR "ESP-Hosted is missing patches/${patch}.patch; apply the "
            "patches in patches/README.md first, e.g. patch -d "
            "managed_components/espressif__esp_hosted -p1 < patches/${patch}.patch")
  endif()
endforeach()

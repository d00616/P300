idf_component_register(SRCS updater_main.c
                       INCLUDE_DIRS .
                       PRIV_REQUIRES p300lib esp_wifi esp_netif esp_event nvs_flash esp_http_client esp-tls mbedtls
                                     app_update esp_driver_uart esp_driver_gpio esp_timer esp_partition)

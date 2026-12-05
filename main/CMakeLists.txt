idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_wifi esp_netif nvs_flash esp_http_client mbedtls esp_timer esp_driver_i2s esp_driver_gpio esp_adc)

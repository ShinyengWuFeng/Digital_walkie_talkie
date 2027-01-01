idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    PRIV_REQUIRES esp_driver_gpio esp_driver_spi esp_driver_i2s
                                  esp_wifi nvs_flash esp_netif esp_event
                                  esp_https_ota app_update esp_timer)

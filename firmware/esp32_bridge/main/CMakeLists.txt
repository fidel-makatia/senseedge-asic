idf_component_register(SRCS "bridge.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_driver_uart esp_driver_gpio esp_driver_usb_serial_jtag
                                     esp_wifi esp_netif esp_event nvs_flash esp_http_server
                                     app_update lwip esp_timer)

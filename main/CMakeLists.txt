idf_component_register(SRCS "nmea_parser.c" "ESP32_MAEH.cpp"
                    REQUIRES i2c_bus esp-tls esp_driver_tsens esp_wifi lwip esp_timer esp_idf_lib_helpers esp_driver_uart esp_http_client esp_http_server app_update esp_driver_gpio nvs_flash esp_psram spiffs
                    INCLUDE_DIRS "."
                    EMBED_TXTFILES server_root_cert.pem
                    )
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Wno-missing-field-initializers -Wno-write-strings)


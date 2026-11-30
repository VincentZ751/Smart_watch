idf_component_register(SRCS "ble_time_sync.c"
                       INCLUDE_DIRS "include"
                       REQUIRES bt nvs_flash esp_timer)
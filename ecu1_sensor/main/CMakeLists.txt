idf_component_register(SRCS "main.c"
                            "vl53l0x_driver.c"
                            "vehicle_sensor.c"
                            "can_driver.c"
                       INCLUDE_DIRS "."
                       REQUIRES common driver
                       PRIV_REQUIRES esp_timer)

idf_component_register(SRCS "main.c"
                            "aeb_logic.c"
                            "aeb_controller.c"
                            "can_driver.c"
                       INCLUDE_DIRS "."
                       REQUIRES common driver
                       PRIV_REQUIRES esp_timer)

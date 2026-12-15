idf_component_register(SRCS "main.c"
                            "l293d_driver.c"
                            "motor_driver.c"
                            "brake_model.c"
                            "brake_controller.c"
                            "can_driver.c"
                       INCLUDE_DIRS "."
                       REQUIRES common driver
                       PRIV_REQUIRES esp_timer)

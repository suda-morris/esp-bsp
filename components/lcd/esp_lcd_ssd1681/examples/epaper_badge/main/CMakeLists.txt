idf_component_register(SRCS "epaper_example_main.c" "lvgl_port.c" "demo_ui.c"
                       PRIV_REQUIRES esp_driver_gpio esp_driver_spi esp_timer esp_driver_tsens
                       INCLUDE_DIRS ".")

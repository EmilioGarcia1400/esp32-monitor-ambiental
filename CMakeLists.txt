idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES bmp280 i2cdev driver fatfs sdmmc esp_timer)

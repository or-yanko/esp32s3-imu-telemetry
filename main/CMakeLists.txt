idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES protocol ring_buffer mpu6050 esp_timer)
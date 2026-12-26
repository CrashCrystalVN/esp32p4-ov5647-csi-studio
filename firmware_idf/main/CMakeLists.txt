idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_driver_jpeg
        esp_driver_i2c
        esp_driver_usb_serial_jtag
        esp_driver_gpio
        json
        esp_psram
        esp_timer
        vfs
        esp_video
        esp_tinyusb
)

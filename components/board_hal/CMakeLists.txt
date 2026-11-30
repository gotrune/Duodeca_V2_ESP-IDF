set(BOARD_HAL_SRCS "src/i2c_bus.cpp")

if(CONFIG_DSPROAMP_HW_TFT_TOUCH)
    list(APPEND BOARD_HAL_SRCS "src/gpio_ctrl_tft.cpp")
elseif(CONFIG_DSPROAMP_HW_LCD_2X16)
    list(APPEND BOARD_HAL_SRCS "src/gpio_ctrl_lcd2x16.cpp")
endif()

idf_component_register(
    SRCS
        ${BOARD_HAL_SRCS}
    INCLUDE_DIRS
        "include"
    REQUIRES
        driver
        freertos
        esp_timer
)

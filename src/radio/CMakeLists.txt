idf_component_register(
    SRCS
        "radio_link.cpp"
        "nrf_driver.cpp"
    INCLUDE_DIRS "include"
    REQUIRES protocol config driver esp_timer
)

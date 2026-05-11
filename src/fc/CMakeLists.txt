idf_component_register(
    SRCS
        "fc_link.cpp"
        "mavlink_adapter.cpp"
    INCLUDE_DIRS "include"
    REQUIRES protocol config state driver esp_timer
)

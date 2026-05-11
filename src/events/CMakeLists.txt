idf_component_register(
    SRCS "event_manager.cpp"
    INCLUDE_DIRS "include"
    REQUIRES protocol config state esp_timer
)

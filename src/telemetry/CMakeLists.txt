idf_component_register(
    SRCS "telemetry_manager.cpp"
    INCLUDE_DIRS "include"
    REQUIRES protocol config state
)

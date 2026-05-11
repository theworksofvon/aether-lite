idf_component_register(
    SRCS "command_router.cpp"
    INCLUDE_DIRS "include"
    REQUIRES protocol config state fc events
)

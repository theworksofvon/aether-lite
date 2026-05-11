idf_component_register(
    SRCS "app.cpp"
    INCLUDE_DIRS "include"
    REQUIRES config state fc protocol freertos
)

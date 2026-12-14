# Thin application: the bridge itself lives in the netbridge_esp32c3 component.
idf_component_register(
    SRCS "main.cpp"
    INCLUDE_DIRS "."
    REQUIRES netbridge_esp32c3 nvs_flash
)

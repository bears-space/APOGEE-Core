idf_component_register(
    SRCS "flight_logic.c" "main.c"
    INCLUDE_DIRS "."
    REQUIRES vigilant_engine wuerth_sensors_sdk_esp32
)

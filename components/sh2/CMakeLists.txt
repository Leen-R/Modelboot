idf_component_register(
    SRCS
        "sh2.c"
        "shtp.c"
        "sh2_SensorValue.c"
        "sh2_util.c"
        "euler.c"
    INCLUDE_DIRS "."
    REQUIRES driver esp_timer sh2
)
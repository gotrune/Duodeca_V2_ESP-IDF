idf_component_register(
    SRCS
        "src/adau1701.cpp"
        "src/biquad_calculator.cpp"
        "src/ddmp_records.cpp"
        "src/adau1701_firmware_data.cpp"
        # Map d'usine DDMP v2 générée par tools/gen_builtin_map.py (config par défaut Duodeca)
        "src/builtin_map_data.cpp"
    INCLUDE_DIRS
        "include"
    REQUIRES
        duodeca_types
        board_hal
        driver
        freertos
)

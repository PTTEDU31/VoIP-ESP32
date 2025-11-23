idf_component_register(SRCS "main.cpp"
    INCLUDE_DIRS "."
    REQUIRES driver esp_netif esp_wifi mbedtls nvs_flash sip_client
)


target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu++17)

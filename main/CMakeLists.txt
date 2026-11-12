idf_component_register(
    SRCS
        "main.c"
        "can_rx.c"
        "can_tx.c"
        "espnow_link.c"
        "ui.c"
        "sd_datalogger.c"
        "ota_update.c"
        "ota_source.c"
        "ota_relay.c"
        "link_pair.c"
        "../components/waveshare_rgb_lcd_port.c"
    INCLUDE_DIRS
        "."
        "../components"
    REQUIRES driver esp_timer fatfs vfs sdmmc esp_wifi nvs_flash
             esp_netif esp_event esp_http_server esp_http_client app_update
             esp_app_format json mbedtls
    EMBED_FILES
        "gauge_bg.bin"
        "ota_page.html")

idf_build_get_property(build_components BUILD_COMPONENTS)
if("lvgl" IN_LIST build_components)
    idf_component_get_property(lvgl_lib lvgl COMPONENT_LIB)
elseif("lvgl__lvgl" IN_LIST build_components)
    idf_component_get_property(lvgl_lib lvgl__lvgl COMPONENT_LIB)
endif()

if(lvgl_lib)
    target_compile_options(${lvgl_lib} PRIVATE -Wno-format)
endif()

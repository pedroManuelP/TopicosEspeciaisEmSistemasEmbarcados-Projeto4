idf_component_register(
    SRCS "main.c"
         "task_rfid.c"
         "task_cadastrar.c"
         "task_remover.c"
         "task_consultar.c"
         "task_botoes.c"
         "task_porta.c"
         "task_leds.c"
    INCLUDE_DIRS "."
    REQUIRES
        freertos
        esp_driver_spi
        esp_driver_gpio
        esp_driver_i2c
        nvs_flash
        esp_wifi
        esp_event
        esp_netif
        esp_http_server
)

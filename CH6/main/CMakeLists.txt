idf_component_register(
    SRCS
         "main.c"
         "wifi_manager.c"
         "webserver.c"
         "mqtt_manager.c"
         "automation.c"
         "autoblock.c"              # функциональные блоки для автоматизации
         "rs485_manager.c"          # RS485 Modbus RTU / XYE (GPIO17/18)
         "log_capture.c"            # перехват ESP_LOG для веб-вкладки Log
         "modules.c"                # флаг модулей RS485 и MQTT-иконок
         "gpio_outputs.c"           # 6 реле платы ESP32-S3-Relay-6CH
         "snapshot_manager.c"       # вкладка «Сохранить» — образы NVS
         "mdns_manager.c"           # mDNS (вкладка "mDNS", поиск устройств)
         "net_sync.c"               # сетевые объекты (обмен между устройствами)
         "ap_portal.c"              # аварийный AP-портал по кнопке BOOT (GPIO0)
         "time_manager.c"           # время NTP (настройки, сохранения, автоматизация)
    INCLUDE_DIRS "."
   REQUIRES
    esp_netif
    esp_event
    esp_wifi
    esp_http_server
    esp_http_client            # HTTP-клиент опроса соседей (сетевые объекты)
    mqtt
    esp_driver_gpio
    esp_driver_uart
    esp_driver_ledc            # ШИМ реле через LEDC (driver/ledc.h)
    esp_driver_tsens           # температура чипа ESP32-S3 (вкладка Log)
    driver
    spi_flash
    espressif__cjson
    espressif__mdns            # mDNS (managed component, namespace espressif)
    nvs_flash
    lwip
)

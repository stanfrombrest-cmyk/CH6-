// ============================================
// main.c — прошивка контроллера на плате Waveshare ESP32-S3-Relay-6CH
//
// Пересобрано с проекта KinCony DM4 под плату Waveshare
// ESP32-S3-Relay-6CH (https://docs.waveshare.com/ESP32-S3-Relay-6CH):
//   - 6 реле (GPIO1/2/41/42/45/46) — вкладка «Выходы»;
//   - изолированный RS485 (GPIO17 TX / GPIO18 RX);
//   - кнопка BOOT (DL, GPIO0) — удержание 5 с поднимает AP-портал (Fix37,
//     раньше было 10 с); Fix37: если радио Wi-Fi не запустилось, AP поднимается
//     автоматически (сторож сети в status_update_task).
// Удалены модули, которых нет на плате: 1-Wire DS18B20, аналоговые
// входы ADS1115, выходы 0-10В MCP4728, кнопки/входы PCF8574,
// OLED-экран, Ethernet W5500, RTC DS3231.
// Сохранена вся логика: Wi-Fi, mDNS, автоматизации (правила +
// функциональные блоки), RS485 (Modbus RTU / XYE), MQTT + Home
// Assistant, сетевые объекты, образы NVS, журнал, время NTP.
// ============================================

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_wifi_default.h"
#include "esp_mac.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "wifi_manager.h"
#include "webserver.h"
#include "mqtt_manager.h"
#include "automation.h"
#include "rs485_manager.h"
#include "modules.h"            // флаг модуля RS485
#include "gpio_outputs.h"       // 6 реле платы ESP32-S3-Relay-6CH
#include "log_capture.h"        // перехват ESP_LOG для веб-вкладки Log
#include "mdns_manager.h"       // mDNS (вкладка "mDNS", обнаружение устройств)
#include "net_sync.h"           // сетевые объекты (обмен между устройствами)
#include "ap_portal.h"          // аварийный AP-портал по кнопке BOOT (GPIO0)
#include "time_manager.h"       // время (NTP), метки сохранений, триггер «Время»

static const char *TAG = "RELAY6_MAIN";

static dm4_status_t g_dm4_status = {
    .gpio_out        = {false, false, false, false, false, false},
    .gpio_present    = {true, true, true, true, true, true},
    .wifi_connected  = false,
    .ip_address      = "0.0.0.0",
};

/* Fix37: счётчик тактов сторожа сети (1 такт = 500 мс задачи статуса).
   Если радио Wi-Fi не поднялось — AP-портал стартует автоматически. */
static int s_net_watchdog_ticks = 0;

/* Fix37: сторож сети. На CH6 нет Ethernet — единственная сеть это Wi-Fi,
   и она обязана быть доступна всегда (AP-ALWAYS с Fix28). Если радио
   по какой-то причине не запустилось (сбой esp_wifi_init/start и т.п.),
   через 10 с после старта AP-портал 'Relay6_Setup' поднимается
   автоматически, без кнопки DL — устройство никогда не остаётся без сети. */
static void network_watchdog_update(void)
{
    if (!wifi_radio_started() && !wifi_portal_active()) {
        s_net_watchdog_ticks++;
        if (s_net_watchdog_ticks >= 20) {   /* 20 * 500 мс = 10 с */
            ESP_LOGW(TAG, "Wi-Fi не запустился за 10 с -> автозапуск AP-портала '%s' (http://192.168.4.1)",
                     AP_SSID);
            wifi_force_ap_start();
            s_net_watchdog_ticks = 0;
        }
    } else {
        s_net_watchdog_ticks = 0;
    }
}

static void update_status_from_hardware(void)
{
    g_dm4_status.wifi_connected = wifi_is_connected();
    if (g_dm4_status.wifi_connected) {
        strncpy(g_dm4_status.ip_address, wifi_get_ip(), sizeof(g_dm4_status.ip_address) - 1);
        g_dm4_status.ip_address[sizeof(g_dm4_status.ip_address) - 1] = '\0';
    } else {
        strcpy(g_dm4_status.ip_address, "0.0.0.0");
    }
}

static void status_update_task(void *pv)
{
    uint32_t mqtt_counter = 0;
    while (1) {
        update_status_from_hardware();

        /* Fix37: сторож сети — если радио Wi-Fi не поднялось, автоматически
           стартуем AP-портал (без кнопки DL). */
        network_watchdog_update();

        /* Fix34: бейдж «Готов» в шапке — инициализация завершена + есть IP.
           Липкий признак: сетевые обрывы после загрузки его не снимают. */
        webserver_boot_tick(g_dm4_status.wifi_connected);

        // Обработка автоматизаций (правила + функциональные блоки)
        automation_process();

        mqtt_counter++;
        if (mqtt_counter >= 4) {
            mqtt_counter = 0;
            mqtt_manager_publish_status(&g_dm4_status);
        }

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void app_main(void)
{
    log_capture_init();   // перехватчик лога ставим САМЫМ ПЕРВЫМ — чтобы поймать лог старта

    ESP_LOGI(TAG, "==========================================");
    ESP_LOGI(TAG, "Waveshare ESP32-S3-Relay-6CH - ESP-IDF");
    ESP_LOGI(TAG, "==========================================");

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    webserver_boot_stage("NVS и системные службы");   // Fix34: этапы загрузки для бейджа

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();

    // Монитор кнопки BOOT (DL, GPIO0) — удержание >= 5 с поднимает
    // AP-портал (Relay6_Setup, http://192.168.4.1), если к устройству
    // по сети подключиться не получается (Fix37: было 10 с). Запускаем
    // до сети — портал доступен всегда.
    ap_portal_init();

    // Источник времени — NTP (SNTP). SNTP сам повторяет запросы до
    // появления сети; метки времени сохранений и триггер «Время суток»
    // в автоматизации получают актуальные часы, как только NTP ответит.
    time_manager_init();

    // Сеть. Wi-Fi стартует ТОЛЬКО если включён чекбокс "Включить Wi-Fi"
    // на странице "Настройки" (NVS wifi/enabled).
    wifi_manager_start();
    webserver_boot_stage("Запуск Wi-Fi");   // Fix34

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    char mac_str[18];
    snprintf(mac_str, sizeof(mac_str), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    mqtt_manager_init(mac_str);

    // Менеджеры: реле ДОЛЖНЫ загрузить своё состояние из NVS ДО автосброса
    // правил. Fix41: раньше automation_init() шла первой и для правил без
    // «восстанавливать состояние» писала g=0 в NVS ещё до чтения состояния —
    // сохранённое «как до перезагрузки» уничтожалось каждую загрузку, и реле
    // всегда стартовало выключенным.
    automation_set_status_ptr(&g_dm4_status);

    // 6 реле: состояния восстанавливаются из NVS (ШИМ убран — простой
    // выключатель Вкл/Выкл на каждом выходе)
    gpio_outputs_init(&g_dm4_status);

    automation_init();

    // RS485 запускается только если включён чекбокс "RS485"
    // на странице "Настройки" (NVS modules/rs485).
    if (modules_rs485_enabled()) {
        ESP_LOGI(TAG, "RS485 module enabled -> init");
        rs485_set_status_ptr(&g_dm4_status);
        rs485_init();
    } else {
        ESP_LOGI(TAG, "RS485 module disabled (enable on Settings page + reboot)");
    }

    // Веб-сервер (включен)
    webserver_start();
    webserver_update_status(&g_dm4_status);

    // mDNS запускаем ПОСЛЕ веб-сервера — находим по имени уже
    // открытый порт 80 (http://имя.local). Конфиг из NVS; если служба
    // выключена на вкладке "mDNS", здесь ничего не стартует.
    mdns_manager_init();

    // Сетевые объекты — публикация своих NET-объектов и приём объектов
    // соседних устройств (mDNS + /api/net/objects). После
    // mdns_manager_init: нужны hostname и сервис _kincony._tcp.
    net_sync_init();
    webserver_boot_stage("Веб-сервер, mDNS, NET запущены");   // Fix34

    // MQTT: клиент создаётся ТОЛЬКО после того, как устройство
    // получит IP по Wi-Fi — до этого mqtt_manager_start просто
    // ждёт событие IP_EVENT_STA_GOT_IP; ошибок соединения в логе нет
    mqtt_manager_start(&g_dm4_status);

    // Задача обновления статуса — приоритет 6
    /* Fix32: стек 4096 -> 8192. Задача раз в 2 с вызывает
       mqtt_manager_publish_status() — при (ре)подключении публикуется и
       discovery, с cJSON и форматированием лога; 4096 не хватало
       («A stack overflow in task status_update» в логе Fix32). */
    /* Fix34: задача привязана к ЯДРУ 1. Ядро 0 занято веб-сервером (core_id 0)
       и Wi-Fi: раньше статуск-задача (снимок MQTT, автоматизация) без пининга
       могла исполняться на ядре 0 и периодически оттеснять httpd — сразу после
       перезагрузки это добавляло задержки отклику интерфейса. */
    xTaskCreatePinnedToCore(status_update_task, "status_update", 8192, NULL, 6, NULL, 1);

    /* Fix34: вся инициализация завершена. Бейдж в шапке станет зелёным
       («Готов»), как только появится IP — webserver_boot_tick() в задаче
       статуса раз в 500 мс проверяет Wi-Fi. */
    webserver_boot_init_done();

    ESP_LOGI(TAG, "==========================================");
    ESP_LOGI(TAG, "ESP32-S3-Relay-6CH ready!");
    ESP_LOGI(TAG, "==========================================");
}

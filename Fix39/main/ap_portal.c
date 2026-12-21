/* ==============================================================
   ap_portal.c — аварийный Wi-Fi AP-портал по кнопке BOOT.

   Кнопка BOOT (DL) на плате Waveshare ESP32-S3-Relay-6CH — GPIO0
   (нажата = уровень 0). Задача-монитор опрашивает кнопку каждые
   50 мс; непрерывное удержание >= AP_PORTAL_HOLD_MS (Fix37: 5 с,
   раньше было 10 с) запускает точку доступа Relay6_Setup с
   веб-интерфейсом (http://192.168.4.1).

   Особенности:
   - работает даже если чекбокс «Включить Wi-Fi» снят
     (wifi_force_ap_start игнорирует этот флаг);
   - Fix37: ap_portal_active() теперь отражает реальное состояние
     портала (wifi_portal_active()) — раньше возвращала всегда
     false, и подсказка в логе после поднятия AP не печаталась;
   - после сохранения Wi-Fi-кредов через портал устройство
     перезагружается (webserver.c: setup_post_handler).
   ============================================================== */

#include "ap_portal.h"
#include "wifi_manager.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "AP_PORTAL";

static volatile bool s_task_running = false;

/* Fix37: раньше здесь была собственная статическая переменная, которую
   никто не выставлял в true, — ap_portal_active() всегда возвращала false.
   Теперь состояние портала берётся из wifi_manager (wifi_portal_active()),
   куда wifi_force_ap_start() записывает факт поднятия AP. */
bool ap_portal_active(void)
{
    return wifi_portal_active();
}

static void ap_portal_task(void *arg)
{
    s_task_running = true;

    gpio_config_t io = {
        .pin_bit_mask = 1ULL << GPIO_NUM_0,     // DL (BOOT) — нажата = 0
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    ESP_LOGI(TAG, "Monitor BOOT (GPIO0) started: удержание %d с -> AP-портал '%s'",
             AP_PORTAL_HOLD_MS / 1000, AP_SSID);

    int held_ms = 0;

    while (1) {
        bool pressed = (gpio_get_level(GPIO_NUM_0) == 0);
        if (pressed && !wifi_portal_active()) {
            held_ms += 50;
            if (held_ms >= AP_PORTAL_HOLD_MS) {
                ESP_LOGW(TAG, "BOOT (DL) удержана %d мс -> запуск AP-портала", held_ms);
                wifi_force_ap_start();
                if (wifi_portal_active()) {
                    ESP_LOGW(TAG, "AP-портал активен: SSID '%s', пароль '%s', веб http://192.168.4.1",
                             AP_SSID, AP_PASSWORD);
                    /* Даём пользователю время подключиться к точке доступа */
                    vTaskDelay(pdMS_TO_TICKS(3000));
                }
                held_ms = 0;
            }
        } else {
            held_ms = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void ap_portal_init(void)
{
    if (s_task_running) return;
    if (xTaskCreate(ap_portal_task, "ap_portal", 8192, NULL, 2, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create ap_portal task");
    }
}

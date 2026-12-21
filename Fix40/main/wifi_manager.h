#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include <stdbool.h>
#include <stddef.h>
#include <esp_err.h>   // Fix28: esp_err_t для результата сохранения

#define AP_SSID        "Relay6_Setup"
#define AP_PASSWORD    "12345678"
#define AP_MAX_CONN    4
#define WIFI_MAX_RETRY 5

// Wi-Fi включается ТОЛЬКО чекбоксом "Включить Wi-Fi" на странице
// "Настройки" (NVS "wifi"/"enabled"). Пока флаг выключен, радиомодуль
// не инициализируется и не запускается вовсе.
bool wifi_is_enabled(void);
void wifi_set_enabled(bool en);   // сохраняет в NVS и стартует/останавливает

// Главная функция запуска Wi-Fi (неблокирующая).
// Сама проверяет флаг "Включить Wi-Fi" и ничего не делает, если он снят.
void wifi_manager_start(void);

// Управление режимом
void wifi_start_ap(void);
void wifi_start_sta(const char *ssid, const char *pass);

/* Fix28: применить креды (NVS + живая конфигурация).
   Возвращает true, когда NVS-запись реально удалась —
   HTTP-обработчик /setup отдаёт это в ответе формы. */
bool wifi_apply_credentials(const char *ssid, const char *pass);

// Сохранение и загрузка
bool wifi_load_credentials(char *ssid, size_t ssid_len,
                           char *pass, size_t pass_len);

/* Fix28: результат NVS-записи (ESP_OK = сохранено). Ошибки валидации
   (пустой SSID, длинный SSID/пароль) и ошибки NVS возвращаются явно. */
esp_err_t wifi_save_credentials(const char *ssid, const char *pass);

// Остановка Wi-Fi (для переключения на Ethernet)
void wifi_manager_stop(void);

// Статус
bool wifi_is_connected(void);
const char *wifi_get_ip(void);

/* Fix37: радио Wi-Fi реально запущено (esp_wifi_start отработал).
   Используется сторожем сети в main.c: если радио так и не поднялось,
   AP-портал стартует автоматически. */
bool wifi_radio_started(void);

/* Fix16: аварийный AP-портал (запускается кнопкой DL >= 5 c с Fix37 —
   ap_portal.c). Игнорирует чекбокс «Включить Wi-Fi»: инициализирует
   радиомодуль при необходимости, поднимает AP Relay6_Setup (+ STA к
   сохранённой сети, если креды есть). Пока портал активен,
   wifi_manager_stop его не гасит. */
void wifi_force_ap_start(void);
bool wifi_portal_active(void);

#endif

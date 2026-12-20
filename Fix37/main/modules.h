// ============================================
// modules.h — флаги подключаемых модулей и MQTT-автодискавери
//
// Хранится в NVS:
//   namespace "modules":  rs485                  (0/1, по умолчанию 0)
//   namespace "mqttmap":  gpiomq0..gpiomq5       (0/1, флаг MQTT реле,
//                          по умолчанию 0)
//                         netgpi0..netgpi5       (NET-флаги реле)
//                         rsgpi0..rsgpi5         (значок RS485 реле)
//   namespace "chnames":  gpn0..gpn5             (имена реле)
//                         gpc0..gpc5             (комментарии реле)
//
// Флаг rs485 задаётся на странице "Настройки" и применяется
// ТОЛЬКО после перезагрузки (main.c читает его при старте и запускает
// подсистему RS485 + вкладку в интерфейсе).
//
// Флаги gpiomq*/netgpi*/rsgpi* — включение публикации конкретного реле
// в Home Assistant / локальную сеть / карту Modbus-регистров (иконки
// на вкладке «Выходы»); применяются сразу, без перезагрузки.
// Все флаги по умолчанию ВЫКЛЮЧЕНЫ — публикация включается только
// нажатием значка.
// ============================================

#ifndef MODULES_H
#define MODULES_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CH_NAME_MAX_LEN 24   // макс. длина имени выхода (реле)
#define MODULES_COMMENT_MAX_LEN 64  // макс. длина комментария (блокнотик)

// 6 реле платы Waveshare ESP32-S3-Relay-6CH
#define GPIO_OUT_COUNT 6

// --- Модули (нужна перезагрузка) ---
bool modules_rs485_enabled(void);
void modules_set_rs485(bool en);

// --- MQTT-автодискавери (применяется сразу) ---
bool modules_gpio_mqtt_enabled(int idx);       // idx 0..5 (реле 1..6)
void modules_gpio_mqtt_set(int idx, bool en);

// Имена выходов (передаются в Home Assistant при дискавери)
void modules_gpio_name_get(int idx, char *out, size_t out_len); // idx 0..5
void modules_gpio_name_set(int idx, const char *name);

// Комментарий выхода (значок-блокнотик рядом с MQTT).
//   namespace "chnames": gpc0..gpc5
void modules_gpio_comment_get(int idx, char *out, size_t out_len); // idx 0..5
void modules_gpio_comment_set(int idx, const char *comment);

// NET-иконки — публикация объекта в локальную сеть (виден другим
// устройствам через mDNS + /api/net/objects). Ключи "netgpi0..5".
bool modules_gpio_net_enabled(int idx); // idx 0..5
void modules_gpio_net_set(int idx, bool en);

// Значок RS485 — показать регистр объекта в «Карте slave-регистров».
// Ключи в namespace "mqttmap": rsgpi0..5.
// Флаг НЕ создаёт новый регистр в прошивке-slave: регистры 64..69
// (реле 1..6) доступны всегда; флаг = «показать строку в карте веб-UI».
bool modules_gpio_rs_enabled(int idx);   // idx 0..5
void modules_gpio_rs_set(int idx, bool en);

#ifdef __cplusplus
}
#endif
#endif // MODULES_H

#ifndef WEBSERVER_H
#define WEBSERVER_H

// Версия прошивки: показывается на Настройках/Log и публикуется
// в mDNS TXT-записях сервисов _http._tcp и _kincony._tcp.
//
// Пересборка под плату Waveshare ESP32-S3-Relay-6CH:
//   - 6 релейных выходов (GPIO1/2/41/42/45/46) на вкладке «Выходы»;
//   - RS485 на GPIO17 (TX) / GPIO18 (RX);
//   - удалены модули, которых нет на плате: 1-Wire, аналоговые входы
//     (ADS1115) и выходы 0-10В (MCP4728), кнопки/входа PCF8574,
//     OLED-экран, Ethernet W5500;
//   - сохранены: Wi-Fi, mDNS, автоматизации, функциональные блоки,
//     RS485 (Modbus/XYE), MQTT, сетевые объекты, сохранения NVS,
//     журнал, время (NTP), аварийный AP-портал.
// Fix28: версия поднята, чтобы по Настройки->Log (поле «Версия») было
// видно, что устройство работает именно с этой сборкой.
// Fix29: управление реле/выходами по «net» между устройствами (CH6 <-> DM4).
#define DM4_FW_VERSION "ESP32-S3 Relay 6CH 1.1 Fix29"

#include <stdbool.h>

// Статус устройства (общий для web/MQTT/автоматизации).
// Состояния и настройки 6 реле обновляет gpio_outputs (модуль «Выходы»):
//   gpio_out[i]     — реле включено/выключено;
//   gpio_present[i] — канал на месте (false = удалён с вкладки «Выходы»);
//   gpio_mode[i]    — 0 = сухой контакт (реле), 1 = ШИМ (LEDC, для SSR);
//   gpio_freq/bits  — частота/разрешение ШИМ;
//   gpio_duty[i]    — яркость ШИМ при включении, % (0..100).
typedef struct {
    bool    gpio_out[6];
    bool    gpio_present[6];
    uint8_t  gpio_mode[6];      // gpio_out_mode_t: 0 = реле, 1 = ШИМ
    uint32_t gpio_freq[6];      // частота ШИМ, Гц (до 100000 — u16 не хватает)
    uint8_t  gpio_bits[6];      // разрешение ШИМ, бит (1..14)
    uint8_t  gpio_duty[6];      // яркость ШИМ при включении, % (0..100)
    bool  wifi_connected;
    char  ip_address[16];
} dm4_status_t;

void webserver_start(void);
void webserver_update_status(dm4_status_t *status);
bool webserver_is_running(void);

#endif

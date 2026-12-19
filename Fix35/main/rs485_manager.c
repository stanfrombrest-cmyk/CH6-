#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include "rs485_manager.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_rom_gpio.h"      // Fix5: внутренняя петля UART для эхо-теста
#include "hal/uart_periph.h"   // Fix5: UART_PERIPH_SIGNAL / SOC_UART_PERIPH_SIGNAL_RX
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "webserver.h"
#include "automation.h"
#include "gpio_outputs.h"   // реле 1..6 как slave-регистры 64..69
#include "mqtt_manager.h"   // Fix8: публикация состояний Modbus-объектов после опроса

#define TAG "RS485"

#define RS485_UART_PORT        UART_NUM_1
#define RS485_BUF_SIZE         512
#define RS485_MAX_RESPONSE     256

#define NVS_NAMESPACE          "rs485"
#define NVS_KEY_MODE           "mode"
#define NVS_KEY_BAUD           "baud"
#define NVS_KEY_ADDR           "addr"
#define NVS_KEY_TIMEOUT        "timeout"
#define NVS_KEY_PROTO          "proto"     // Fix3: протокол шины (0=Modbus, 1=XYE)

// Базовые регистры (Modbus slave) — Fix3: карта НЕ расширяется (по ТЗ)
enum {

    REG_WIFI_STATUS    = 0x0030,

    // Fix7: GPIO-выходы 13/14/21 (реле) — чтение и запись FC06
    // Реле 1..6 платы ESP32-S3-Relay-6CH (0/1; ШИМ — яркость x10 %) RW
    REG_GPIO0          = 0x0040,
    REG_GPIO1          = 0x0041,
    REG_GPIO2          = 0x0042,
    REG_GPIO3          = 0x0043,
    REG_GPIO4          = 0x0044,
    REG_GPIO5          = 0x0045,

    // Fix7: IP-адрес как 4 октета (регистры 0x0100..0x0103, только чтение).
    // Прежние тестовые регистры 256..263 удалены по решению владельца.
    REG_IP_0           = 0x0100,
    REG_IP_1           = 0x0101,
    REG_IP_2           = 0x0102,
    REG_IP_3           = 0x0103,

    REG_RULE_COUNT     = 0x00F0,

    // Блок автоматизации: 0x1000 + rule_idx * 0x10
    REG_AUTOMATION_BASE = 0x1000,
};

static rs485_config_t s_config = {
    .mode = RS485_MODE_SLAVE,
    .baud_rate = RS485_DEFAULT_BAUD,
    .slave_address = RS485_DEFAULT_ADDR,
    .timeout_ms = RS485_DEFAULT_TIMEOUT,
    .proto = RS485_PROTO_MODBUS,     // Fix3
};

static dm4_status_t *s_status = NULL;
static TaskHandle_t s_slave_task_handle = NULL;
static TaskHandle_t s_xye_task_handle = NULL;    // Fix3
static bool s_initialized = false;

static uint32_t s_frame_count = 0;
static uint32_t s_error_count = 0;

// Fix4: диагностика шины
static uint32_t s_rx_total = 0;             // всего байт, услышанных UART
static uint32_t s_tx_total = 0;             // всего байт отправлено UART
static bool     s_last_master_echo = false; // было ли эхо при последнем master-обмене
static uint8_t  s_slave_last_tx[8];         // последний ответ слейва (для отбрасывания эха)
static size_t   s_slave_last_tx_len = 0;
static bool     s_uart_inited_once = false;

// Fix23: гейт варнинга «Master timeout» — не чаще раза в 30 с
static int64_t  s_mb_to_last_log_ms = -30000;  // мгс последнего варнинга таймаута
static uint32_t s_mb_to_count = 0;             // таймаутов с последнего варнинга
static volatile bool s_bus_test = false;   // Fix5: эхо-тест владеет UART (задачи-потребители ждут)

// =============================================
// Fix8: Modbus-объекты + постоянный опрос
// =============================================
static rs485_entity_t s_entities[RS485_ENTITY_MAX];
static bool s_entities_loaded = false;
// Fix8/14: постоянный опрос. С Fix14 «Master Modbus» держит СПИСОК заданий
// (несколько slave) вместо одной таблицы; running/autostart — общие.
static rs485_poll_cfg_t s_poll_cfg = {
    .interval_ms = 1000, .running = false, .autostart = false,
};
typedef struct {
    rs485_diag_cfg_t cfg;
    uint16_t values[RS485_DIAG_MAX_CNT];   // последние значения задания
} diag_full_t;
static diag_full_t s_diag[RS485_DIAG_MAX];
static TaskHandle_t s_poll_task_handle = NULL;
static SemaphoreHandle_t s_mb_lock = NULL; // сериализация master-транзакций UART

// Fix14: «Карта slave-регистров DM4» — записи, созданные значком RS485
static rs485_map_item_t s_map[RS485_MAP_MAX];

// Fix3: предварительные объявления XYE-частей (используются до определения)
static void rs485_xye_task(void *arg);
static void rs485_stop_tasks(void);
void xye_runtime_ensure(void);
void xye_runtime_reset(void);

// =============================================
// CRC16 Modbus
// =============================================
static uint16_t crc16_modbus(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

// =============================================
// NVS
// =============================================
static void save_config_to_nvs(void)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
        ESP_LOGW(TAG, "NVS open failed");
        return;
    }

    nvs_set_u8(handle, NVS_KEY_MODE, (uint8_t)s_config.mode);
    nvs_set_u32(handle, NVS_KEY_BAUD, s_config.baud_rate);
    nvs_set_u8(handle, NVS_KEY_ADDR, s_config.slave_address);
    nvs_set_u16(handle, NVS_KEY_TIMEOUT, s_config.timeout_ms);
    nvs_set_u8(handle, NVS_KEY_PROTO, (uint8_t)s_config.proto);   // Fix3

    nvs_commit(handle);
    nvs_close(handle);

    ESP_LOGI(TAG, "NVS saved: mode=%d baud=%u addr=%u timeout=%u proto=%d",
             s_config.mode, s_config.baud_rate, s_config.slave_address, s_config.timeout_ms,
             (int)s_config.proto);
}

static void load_config_from_nvs(void)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        save_config_to_nvs();
        return;
    }

    uint8_t val_u8 = 0;
    uint32_t val_u32 = 0;
    uint16_t val_u16 = 0;

    if (nvs_get_u8(handle, NVS_KEY_MODE, &val_u8) == ESP_OK) {
        s_config.mode = (rs485_mode_t)val_u8;
    }
    if (nvs_get_u32(handle, NVS_KEY_BAUD, &val_u32) == ESP_OK) {
        s_config.baud_rate = val_u32;
    }
    if (nvs_get_u8(handle, NVS_KEY_ADDR, &val_u8) == ESP_OK) {
        s_config.slave_address = val_u8;
    }
    if (nvs_get_u16(handle, NVS_KEY_TIMEOUT, &val_u16) == ESP_OK) {
        s_config.timeout_ms = val_u16;
    }
    if (nvs_get_u8(handle, NVS_KEY_PROTO, &val_u8) == ESP_OK && val_u8 <= 1) {
        s_config.proto = (rs485_proto_t)val_u8;                    // Fix3
    }

    nvs_close(handle);
    ESP_LOGI(TAG, "NVS loaded: mode=%d baud=%u addr=%u timeout=%u proto=%d",
             s_config.mode, s_config.baud_rate, s_config.slave_address, s_config.timeout_ms,
             (int)s_config.proto);
}

// =============================================
// UART init
// =============================================
static uint32_t rs485_effective_baud(void)
{
    return (s_config.proto == RS485_PROTO_XYE) ? 4800u : s_config.baud_rate;
}

static void rs485_uart_init(void)
{
    // 1. Если драйвер уже был установлен (при смене настроек), удаляем его
    if (s_uart_inited_once) {
        uart_driver_delete(RS485_UART_PORT);
    }

    // 2. Принудительно сбрасываем конфигурацию пинов.
    // Это отвязывает их от USB/JTAG и убирает ошибку "GPIO is not usable".
    gpio_reset_pin(RS485_TX_GPIO);
    gpio_reset_pin(RS485_RX_GPIO);

    uart_config_t uart_cfg = {
        .baud_rate = (int)rs485_effective_baud(),
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    // 3. Устанавливаем драйвер, конфиг и пины
    ESP_ERROR_CHECK(uart_driver_install(RS485_UART_PORT, RS485_BUF_SIZE * 2, RS485_BUF_SIZE * 2, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(RS485_UART_PORT, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(RS485_UART_PORT, RS485_TX_GPIO, RS485_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    uart_flush_input(RS485_UART_PORT);
    ESP_LOGI(TAG, "UART init: TX=GPIO%d RX=GPIO%d, %u baud 8N1 (%s)",
             RS485_TX_GPIO, RS485_RX_GPIO, rs485_effective_baud(),
             s_config.proto == RS485_PROTO_XYE ? "XYE/Midea" : "Modbus");
    
    s_uart_inited_once = true;

    if (s_config.proto == RS485_PROTO_XYE) {
        ESP_LOGI(TAG, "UART init: 4800 baud, 8N1 (XYE/Midea)");
    } else {
        ESP_LOGI(TAG, "UART init: %u baud, 8N1 (Modbus)", s_config.baud_rate);
    }
}

// =============================================
// Вспомогательные функции для автоматизации
// =============================================
static int automation_rule_index_from_reg(uint16_t reg, uint16_t *offset)
{
    if (reg < REG_AUTOMATION_BASE) return -1;
    uint16_t rel = reg - REG_AUTOMATION_BASE;
    uint8_t idx = rel / 0x10;
    uint16_t off = rel % 0x10;
    if (idx >= MAX_AUTOMATION_RULES) return -1;
    if (off > 12) return -1; // только до off_delay, остальное reserved
    *offset = off;
    return idx;
}

// =============================================
// Fix7: служебные slave-регистры — IP-адрес (4 октета) и GPIO-выходы
// =============================================
static uint16_t rs485_ip_octet(int n)
{
    // n: 0..3 — октет IP-адреса (1..4). Без сети — 0.
    if (!s_status) return 0;
    const char *ip = s_status->ip_address;   // "192.168.1.100" или "0.0.0.0"
    unsigned b[4] = {0, 0, 0, 0};
    if (sscanf(ip, "%u.%u.%u.%u", &b[0], &b[1], &b[2], &b[3]) != 4) return 0;
    return (uint16_t)(b[n] & 0xFF);
}

static uint16_t rs485_gpio_reg_value(int idx)
{
    // Fix25: в ШИМ-режиме регистр отдаёт яркость x10 % (0..1000),
    // в режиме «сухой контакт» — 0/1, как раньше
    if (gpio_outputs_mode(idx) == GPIO_OUT_MODE_PWM) {
        return (uint16_t)(gpio_outputs_get(idx) ? gpio_outputs_duty(idx) * 10 : 0);
    }
    return gpio_outputs_get(idx) ? 1 : 0;
}

// =============================================
// Slave: чтение регистра
// =============================================
static void slave_read_holding_reg(uint16_t reg, uint16_t *value)
{
    // Базовые регистры
    if (!s_status) {
        *value = 0;
        return;
    }

    // Fix7: IP-адрес (регистры 256..259, по октету на регистр)
    if (reg >= REG_IP_0 && reg <= REG_IP_3) {
        *value = rs485_ip_octet((int)(reg - REG_IP_0));
        return;
    }

    // Реле 1..6 — регистры 64..69
    if (reg >= REG_GPIO0 && reg <= REG_GPIO5) {
        *value = rs485_gpio_reg_value((int)(reg - REG_GPIO0));
        return;
    }

    switch (reg) {
        case REG_WIFI_STATUS: *value = s_status->wifi_connected ? 1 : 0; return;

        case REG_RULE_COUNT:
            *value = automation_get_rule_count();
            return;
    }

    // Блок автоматизации
    uint16_t offset = 0;
    int idx = automation_rule_index_from_reg(reg, &offset);
    if (idx >= 0) {
        automation_rule_t rule;
        if (!automation_get_rule(idx, &rule)) {
            *value = 0xFFFF; // правило не существует
            return;
        }

        switch (offset) {
            /* Fix13: поля правила живут в ветке 0 (правило = несколько веток ЕСЛИ-ТО) */
            case 0:  *value = rule.id;                                              return;
            case 1:  *value = rule.enabled ? 1 : 0;                                 return;
            case 2:  *value = rule.resume_state ? 1 : 0;                            return;
            case 3:  *value = rule.branches[0].sensor_type;                         return;
            case 4:  *value = rule.branches[0].input_channel;                       return;
            case 5:  *value = rule.branches[0].condition_type;                      return;
            case 6:  *value = (uint16_t)(rule.branches[0].min_value * 100);         return;
            case 7:  *value = (uint16_t)(rule.branches[0].max_value * 100);         return;
            case 8:  *value = (uint16_t)(rule.branches[0].hysteresis * 100);        return;
            case 9:  *value = rule.branches[0].output_channel;                      return;
            case 10: *value = rule.branches[0].action;                              return;
            case 11: *value = rule.branches[0].brightness;                          return;
            case 12: *value = rule.off_delay;                                       return;
            default: *value = 0;                                                    return;
        }
    }

    *value = 0;
}

// =============================================
// Slave: запись регистра
// =============================================
static void slave_write_holding_reg(uint16_t reg, uint16_t value)
{
    // Реле 1..6 — регистры 64..69, управление из Modbus (FC06).
    // В ШИМ-режиме значение >= 2 задаёт яркость x10 % (500 = 50 %),
    // 0 — выключить, 1 — включить с сохранённой яркостью
    if (reg >= REG_GPIO0 && reg <= REG_GPIO5) {
        int gidx = (int)(reg - REG_GPIO0);
        if (gpio_outputs_mode(gidx) == GPIO_OUT_MODE_PWM && value >= 2) {
            gpio_outputs_set_duty(gidx, (int)(value / 10));
        } else {
            gpio_outputs_set(gidx, value != 0);
        }
        ESP_LOGI(TAG, "GPIO reg 64+%d <- %u", gidx, value);
        return;
    }

    // Fix7: IP-регистры — только чтение
    if (reg >= REG_IP_0 && reg <= REG_IP_3) {
        ESP_LOGW(TAG, "IP register 0x%04X is read-only", reg);
        return;
    }

    // Блок автоматизации
    uint16_t offset = 0;
    int idx = automation_rule_index_from_reg(reg, &offset);
    if (idx >= 0) {
        automation_rule_t rule;
        if (!automation_get_rule(idx, &rule)) {
            ESP_LOGW(TAG, "Automation rule %d does not exist", idx);
            return;
        }

        switch (offset) {
            /* Fix13: запись — в ветку 0 правила */
            case 1:  rule.enabled = (value != 0); break;
            case 2:  rule.resume_state = (value != 0); break;
            case 3:  rule.branches[0].sensor_type = (uint8_t)value; break;
            case 4:  rule.branches[0].input_channel = (uint8_t)value; break;
            case 5:  rule.branches[0].condition_type = (uint8_t)value; break;
            case 6:  rule.branches[0].min_value = value / 100.0f; break;
            case 7:  rule.branches[0].max_value = value / 100.0f; break;
            case 8:  rule.branches[0].hysteresis = value / 100.0f; break;
            case 9:  rule.branches[0].output_channel = (uint8_t)value; break;
            case 10: rule.branches[0].action = (uint8_t)value; break;
            case 11: rule.branches[0].brightness = (uint8_t)value; break;
            case 12: rule.off_delay = value; break;
            default:
                ESP_LOGW(TAG, "Unsupported automation write reg offset %u", offset);
                return;
        }

        automation_update_rule(idx, &rule);
        ESP_LOGI(TAG, "Automation rule %d updated (offset %u, val %u)", idx, offset, value);
        return;
    }

    ESP_LOGW(TAG, "Unsupported write reg 0x%04X", reg);
}

// Fix4: учёт и запоминание отправленного ответа (для отбрасывания эха)
static void slave_after_send(const uint8_t *data, size_t len)
{
    s_tx_total += (uint32_t)len;
    if (len <= sizeof(s_slave_last_tx)) {
        memcpy(s_slave_last_tx, data, len);
        s_slave_last_tx_len = len;
    }
}

// =============================================
// Slave: Frame processing
// =============================================
static void slave_send_exception(uint8_t addr, uint8_t func, uint8_t code)
{
    uint8_t resp[5];
    resp[0] = addr;
    resp[1] = func | 0x80;
    resp[2] = code;

    uint16_t crc = crc16_modbus(resp, 3);
    resp[3] = crc & 0xFF;
    resp[4] = (crc >> 8) & 0xFF;

    uart_write_bytes(RS485_UART_PORT, (const char*)resp, 5);
    slave_after_send(resp, 5);
}

static void slave_handle_read_holding(uint8_t *frame, size_t len)
{
    uint16_t start_reg = (frame[2] << 8) | frame[3];
    uint16_t count = (frame[4] << 8) | frame[5];

    if (count == 0 || count > 125) {
        slave_send_exception(frame[0], frame[1], 0x03);
        return;
    }

    uint8_t response[3 + 2 * 125];
    response[0] = frame[0];
    response[1] = frame[1];
    response[2] = count * 2;

    for (uint16_t i = 0; i < count; i++) {
        uint16_t val = 0;
        slave_read_holding_reg(start_reg + i, &val);
        response[3 + i * 2] = (val >> 8) & 0xFF;
        response[4 + i * 2] = val & 0xFF;
    }

    size_t resp_len = 3 + count * 2;
    uint16_t crc = crc16_modbus(response, resp_len);
    response[resp_len] = crc & 0xFF;
    response[resp_len + 1] = (crc >> 8) & 0xFF;

    uart_write_bytes(RS485_UART_PORT, (const char*)response, resp_len + 2);
    slave_after_send(response, resp_len + 2);
}

static void slave_handle_write_single(uint8_t *frame, size_t len)
{
    uint16_t reg = (frame[2] << 8) | frame[3];
    uint16_t value = (frame[4] << 8) | frame[5];

    slave_write_holding_reg(reg, value);

    uint16_t crc = crc16_modbus(frame, 6);
    uint8_t resp[8];
    memcpy(resp, frame, 6);
    resp[6] = crc & 0xFF;
    resp[7] = (crc >> 8) & 0xFF;

    uart_write_bytes(RS485_UART_PORT, (const char*)resp, 8);
    slave_after_send(resp, 8);
}

static void slave_handle_write_multiple(uint8_t *frame, size_t len)
{
    uint16_t start_reg = (frame[2] << 8) | frame[3];
    uint16_t count = (frame[4] << 8) | frame[5];
    uint8_t byte_count = frame[6];

    if (byte_count != count * 2) {
        slave_send_exception(frame[0], frame[1], 0x03);
        return;
    }

    for (uint16_t i = 0; i < count; i++) {
        uint16_t value = (frame[7 + i * 2] << 8) | frame[8 + i * 2];
        slave_write_holding_reg(start_reg + i, value);
    }

    uint8_t resp[8];
    resp[0] = frame[0];
    resp[1] = frame[1];
    resp[2] = frame[2];
    resp[3] = frame[3];
    resp[4] = frame[4];
    resp[5] = frame[5];

    uint16_t crc = crc16_modbus(resp, 6);
    resp[6] = crc & 0xFF;
    resp[7] = (crc >> 8) & 0xFF;

    uart_write_bytes(RS485_UART_PORT, (const char*)resp, 8);
    slave_after_send(resp, 8);
}

static size_t slave_process_frame(uint8_t *frame, size_t len)
{
    if (len < 4) return 0;

    // Fix4/5: если трансивер возвращает эхо нашего ответа (зависит от чипа),
    // вырезаем его, чтобы он не приклеился к следующему запросу.
    if (s_slave_last_tx_len > 0 && len >= s_slave_last_tx_len &&
        memcmp(frame, s_slave_last_tx, s_slave_last_tx_len) == 0) {
        return s_slave_last_tx_len;
    }

    // Fix5: широковещательный адрес 0 — записи FC06/FC10 выполняем БЕЗ ответа
    // (по стандарту Modbus на broadcast не отвечают), чтение игнорируем.
    if (frame[0] == 0) {
        if (len < 8) return 0;
        uint16_t bc_crc_calc = crc16_modbus(frame, 6);
        uint16_t bc_crc_recv = frame[6] | (frame[7] << 8);
        if (bc_crc_calc != bc_crc_recv) return 8;
        if (frame[1] == 0x06) {
            slave_write_holding_reg((frame[2] << 8) | frame[3], (frame[4] << 8) | frame[5]);
            s_frame_count++;
            return 8;
        }
        if (frame[1] == 0x10 && len >= 9) {
            uint8_t bc = frame[6];
            size_t need = 9u + (size_t)bc;   /* Fix5: 7 байт заголовка + данные + 2 CRC (было 9+bc+2 — CRC никогда не сходился) */
            if ((size_t)len < need) return 0;   // ждём хвост кадра
            for (uint16_t i = 0; i < bc / 2u; i++) {
                slave_write_holding_reg(((frame[2] << 8) | frame[3]) + i,
                                        (frame[7 + i * 2] << 8) | frame[8 + i * 2]);
            }
            s_frame_count++;
            return need;
        }
        return 8;   // FC03 и прочее по broadcast — игнорируем
    }

    if (frame[0] != s_config.slave_address) {
        return len;
    }

    uint8_t func = frame[1];
    size_t expected_len = 0;

    switch (func) {
        case 0x03: expected_len = 8; break;
        case 0x06: expected_len = 8; break;
        case 0x10:
            if (len < 9) return 0;
            expected_len = 9 + frame[6];   /* Fix5: 7 байт заголовка + данные + 2 CRC (было 9+bc+2 — ошибка на 2 байта) */
            break;
        default:
            slave_send_exception(frame[0], func, 0x01);
            return len;
    }

    if (len < expected_len) {
        return 0;
    }

    uint16_t crc_calc = crc16_modbus(frame, expected_len - 2);
    uint16_t crc_recv = frame[expected_len - 2] | (frame[expected_len - 1] << 8);

    if (crc_calc != crc_recv) {
        ESP_LOGW(TAG, "CRC error");
        s_error_count++;
        return expected_len;
    }

    switch (func) {
        case 0x03: slave_handle_read_holding(frame, expected_len); break;
        case 0x06: slave_handle_write_single(frame, expected_len); break;
        case 0x10: slave_handle_write_multiple(frame, expected_len); break;
    }

    s_frame_count++;
    return expected_len;
}

// =============================================
// Slave task
// =============================================
static void rs485_slave_task(void *arg)
{
    uint8_t rx_buf[64];
    uint8_t frame_buf[512];
    size_t frame_len = 0;

    ESP_LOGI(TAG, "Slave task started (addr=%u, baud=%u)", s_config.slave_address, s_config.baud_rate);

    while (1) {
        // Fix5: во время эхо-теста задачи-потребители UART уступают шину
        if (s_bus_test) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }

        int len = uart_read_bytes(RS485_UART_PORT, rx_buf, sizeof(rx_buf), pdMS_TO_TICKS(10));

        if (len > 0) {
            s_rx_total += (uint32_t)len;
            if (frame_len + len <= sizeof(frame_buf)) {
                memcpy(frame_buf + frame_len, rx_buf, len);
                frame_len += len;
            } else {
                ESP_LOGW(TAG, "Frame buffer overflow");
                frame_len = 0;
                s_error_count++;
            }
        } else {
            if (frame_len > 0) {
                size_t processed = slave_process_frame(frame_buf, frame_len);

                if (processed > 0) {
                    if (processed < frame_len) {
                        memmove(frame_buf, frame_buf + processed, frame_len - processed);
                        frame_len -= processed;
                    } else {
                        frame_len = 0;
                    }
                } else {
                    if (frame_len > 64) {
                        frame_len = 0;
                    }
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

// =============================================
// Публичный API
// =============================================
// Fix10: forward-объявления функций NVS, определённых ниже по файлу.
// GCC 14 (ESP-IDF 6) считает неявные объявления функций ошибкой компиляции.
static void entities_load_from_nvs(void);
static void load_poll_cfg_from_nvs(void);
static void map_load_from_nvs(void);
static void xye_autostart_default_task(void);   // Fix35: авто-задание опроса XYE

void rs485_init(void)
{
    if (s_initialized) return;

    load_config_from_nvs();
    xye_runtime_ensure();            // Fix3: мьютекс + очередь команд XYE
    rs485_uart_init();

    s_mb_lock = xSemaphoreCreateMutex();          // Fix8: сериализация master-транзакций
    entities_load_from_nvs();                     // Fix8: Modbus-объекты из NVS
    load_poll_cfg_from_nvs();                     // Fix8/14: задания «Master Modbus» + autostart
    map_load_from_nvs();                          // Fix14: «Карта slave-регистров DM4»

    s_initialized = true;

    if (s_config.proto == RS485_PROTO_XYE) {
        // Fix3: единая задача XYE — приём, эмулятор, мастер, однократные команды
        xTaskCreate(rs485_xye_task, "rs485_xye", 6144, NULL, 4, &s_xye_task_handle);
        xye_autostart_default_task();   // Fix35: мастер сразу в сети после перезагрузки
    } else if (s_config.mode == RS485_MODE_SLAVE) {
        xTaskCreate(rs485_slave_task, "rs485_slave", 4096, NULL, 4, &s_slave_task_handle);
    }

    // Fix8: автостарт постоянного опроса (датчики всегда онлайн после перезагрузки).
    /* Fix16: автозапуск больше НЕ зависит от флага mbp_as в NVS — он терялся
       (СТОП перед ребутом, зелёная «Сохранить» до первой «Чтения», NVS,
       переполненный старыми сохранениями). Правило теперь такое:
       ЕСТЬ СОХРАНЁННЫЕ задания «Master Modbus» или Modbus-объекты ->
       после перезагрузки опрос стартует сам, кнопка «Чтение» не нужна.
       «СТОП» останавливает чтение до перезагрузки. */
    if (s_config.proto == RS485_PROTO_MODBUS && s_config.mode == RS485_MODE_MASTER &&
        (rs485_diag_count() > 0 || rs485_entity_count() > 0)) {
        ESP_LOGI(TAG, "Fix16: автозапуск опроса после перезагрузки (заданий=%d, объектов=%d)",
                 rs485_diag_count(), rs485_entity_count());
        rs485_poll_start();
    } else {
        ESP_LOGI(TAG, "Fix16: автозапуск опроса не требуется/невозможен "
                 "(proto=%s mode=%s заданий=%d объектов=%d)",
                 s_config.proto == RS485_PROTO_MODBUS ? "MODBUS" : "XYE",
                 s_config.mode == RS485_MODE_MASTER ? "MASTER" : "SLAVE",
                 rs485_diag_count(), rs485_entity_count());
    }

    ESP_LOGI(TAG, "RS485 initialized: proto=%s, mode=%s, baud=%u, addr=%u, entities=%d",
             s_config.proto == RS485_PROTO_XYE ? "XYE" : "MODBUS",
             s_config.mode == RS485_MODE_MASTER ? "MASTER" : "SLAVE",
             rs485_effective_baud(), s_config.slave_address,
             rs485_entity_count());
}

void rs485_get_config(rs485_config_t *config)
{
    *config = s_config;
}

esp_err_t rs485_set_config(const rs485_config_t *config)
{
    if (config->baud_rate == 0 || config->baud_rate > 115200) {
        return ESP_ERR_INVALID_ARG;
    }

    if (config->mode == s_config.mode &&
        config->baud_rate == s_config.baud_rate &&
        config->slave_address == s_config.slave_address &&
        config->timeout_ms == s_config.timeout_ms &&
        config->proto == s_config.proto) {
        return ESP_OK;
    }

    bool proto_changed = (config->proto != s_config.proto);
    bool poll_was_running = rs485_poll_is_running();   // Fix8: рестарт опроса после смены cfg

    rs485_stop_tasks();

    if (proto_changed) {
        xye_runtime_reset();         // Fix3: свежие журнал/статистика/декодер
    }

    s_config = *config;

    uart_driver_delete(RS485_UART_PORT);
    rs485_uart_init();

    if (s_config.proto == RS485_PROTO_XYE) {
        xye_runtime_ensure();
        xTaskCreate(rs485_xye_task, "rs485_xye", 6144, NULL, 4, &s_xye_task_handle);
        xye_autostart_default_task();   // Fix35: выбрали XYE — query уходит сразу, без «Сохранить»
    } else if (s_config.mode == RS485_MODE_SLAVE) {
        xTaskCreate(rs485_slave_task, "rs485_slave", 4096, NULL, 4, &s_slave_task_handle);
    }

    save_config_to_nvs();

    // Fix8: постоянный опрос возобновляем, если работал до смены конфигурации
    if (poll_was_running && s_config.proto == RS485_PROTO_MODBUS) {
        rs485_poll_start();
    }

    ESP_LOGI(TAG, "Config applied: proto=%s, mode=%s, baud=%u, addr=%u",
             s_config.proto == RS485_PROTO_XYE ? "XYE" : "MODBUS",
             s_config.mode == RS485_MODE_MASTER ? "MASTER" : "SLAVE",
             rs485_effective_baud(), s_config.slave_address);

    return ESP_OK;
}

bool rs485_is_initialized(void)
{
    return s_initialized;
}

void rs485_set_status_ptr(dm4_status_t *status)
{
    s_status = status;
}

// =============================================
// Master API (Modbus)
// =============================================
// Fix8: внутренняя функция без блокировки — весь доступ к UART мастером
// сериализуется мьютексом s_mb_lock (poll-задача + HTTP-обработчики).
// Fix21: «сырой» обмен — отправка, накопление кадра, отрезание эха.
// Валидацию (CRC/адрес/функция/исключение) выполняет вызывающий код:
// обычный мастер-путь — в mb_send_and_wait_unlocked, сканеру нужен доступ
// и к кадрам-исключениям (устройство отвечает ошибкой, но ОНО ЕСТЬ на шине).
// timeout_ms — свой таймаут ожидания ответа (сканер использует свой,
// не общий таймаут из настроек RS485).
static esp_err_t mb_send_and_wait_raw(uint8_t *request, size_t req_len,
                                      uint8_t *response, size_t resp_max, size_t *resp_len,
                                      uint32_t timeout_ms)
{
    if (!s_initialized || s_config.proto != RS485_PROTO_MODBUS) {
        ESP_LOGE(TAG, "Modbus master mode not active");
        return ESP_ERR_INVALID_STATE;
    }

    s_last_master_echo = false;

    uart_flush_input(RS485_UART_PORT);
    int written = uart_write_bytes(RS485_UART_PORT, (const char*)request, req_len);
    if (written != req_len) {
        ESP_LOGE(TAG, "UART write failed");
        return ESP_FAIL;            // <-- ИСПРАВЛЕНО
    }
    s_tx_total += (uint32_t)written;

    // Fix4/5: читаем с накоплением (кадр может прийти порциями). Если трансивер
    // возвращает эхо собственного запроса — вырезаем его из начала буфера,
    // чтобы эхо не разбиралось как «ответ».
    uint8_t acc[256];
    size_t acc_len = 0;
    if (resp_max > sizeof(acc)) resp_max = sizeof(acc);

    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;
    for (;;) {
        int n;
        if (acc_len == 0) {
            // первый блок: ждём в пределах всего таймаута
            int64_t remain_ms = (deadline - esp_timer_get_time()) / 1000LL;
            if (remain_ms <= 0) break;
            n = uart_read_bytes(RS485_UART_PORT, acc, resp_max,
                                pdMS_TO_TICKS((uint32_t)remain_ms));
            if (n <= 0) break;                    // за весь таймаут ничего не пришло
        } else {
            // добор «хвоста» кадра: короткая пауза тишины 30 мс
            n = uart_read_bytes(RS485_UART_PORT, acc + acc_len, resp_max - acc_len,
                                pdMS_TO_TICKS(30));
            if (n <= 0) break;                    // кадр закончился
        }
        acc_len += (size_t)n;
        s_rx_total += (uint32_t)n;
        if (acc_len >= resp_max) break;
    }

    // эхо нашего запроса в начале накопленного буфера — отрезаем
    if (acc_len >= req_len && memcmp(acc, request, req_len) == 0) {
        s_last_master_echo = true;
        memmove(acc, acc + req_len, acc_len - req_len);
        acc_len -= req_len;
        ESP_LOGI(TAG, "Master: request echo discarded");
    }

    if (acc_len == 0) {
        /* Fix23: не засоряем журнал. На каждой безответной попытке раньше
           печатался «Master timeout» — при постоянном опросе молчащего
           устройства warning появлялся в логе каждые ~1-2 с. Теперь варнинг
           печатается не чаще раза в 30 с, со счётчиком таймаутов за окно.
           Точная статистика (ответов/ошибок/«нет ответа») по-прежнему
           видна в веб-интерфейсе у каждого задания и объекта. */
        s_mb_to_count++;
        int64_t now_ms = esp_timer_get_time() / 1000;
        if (now_ms - s_mb_to_last_log_ms >= 30000) {
            if (s_last_master_echo) {
                ESP_LOGW(TAG, "Master: echo present (bus alive), but device did not answer (x%u за ~30 c)",
                         (unsigned)s_mb_to_count);
            } else {
                ESP_LOGW(TAG, "Master timeout (x%u за ~30 c)",
                         (unsigned)s_mb_to_count);
            }
            s_mb_to_last_log_ms = now_ms;
            s_mb_to_count = 0;
        }
        return ESP_ERR_TIMEOUT;
    }

    if (acc_len > resp_max) acc_len = resp_max;
    memcpy(response, acc, acc_len);
    *resp_len = acc_len;
    return ESP_OK;
}

// Полный мастер-обмен с валидацией: CRC, адрес, исключение, функция.
// Возвращает ESP_OK только на «правильный» ответ нормальной функции.
static esp_err_t mb_send_and_wait_unlocked(uint8_t *request, size_t req_len,
                                           uint8_t *response, size_t resp_max, size_t *resp_len)
{
    esp_err_t err = mb_send_and_wait_raw(request, req_len, response, resp_max,
                                         resp_len, s_config.timeout_ms);
    if (err != ESP_OK) {
        if (err == ESP_ERR_TIMEOUT) s_error_count++;
        return err;
    }

    if (*resp_len < 5) {
        s_error_count++;
        return ESP_ERR_INVALID_RESPONSE;
    }

    uint16_t crc_calc = crc16_modbus(response, *resp_len - 2);
    uint16_t crc_recv = response[*resp_len - 2] | (response[*resp_len - 1] << 8);

    if (crc_calc != crc_recv) {
        ESP_LOGE(TAG, "Master CRC mismatch");
        s_error_count++;
        return ESP_ERR_INVALID_CRC;
    }

    if (response[0] != request[0]) {
        ESP_LOGE(TAG, "Master response addr mismatch");
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (response[1] & 0x80) {
        ESP_LOGE(TAG, "Modbus exception: code=0x%02X", response[2]);
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (response[1] != request[1]) {
        ESP_LOGE(TAG, "Function mismatch");
        return ESP_ERR_INVALID_RESPONSE;
    }

    s_frame_count++;
    return ESP_OK;
}

// Fix8: публичный доступ с сериализацией через мьютекс — из HTTP-обработчиков
// и polling-задачи. Таймаут захвата = таймаут ответа + запас.
esp_err_t rs485_master_send_and_wait(uint8_t *request, size_t req_len,
                                     uint8_t *response, size_t resp_max, size_t *resp_len)
{
    if (!s_initialized || s_config.proto != RS485_PROTO_MODBUS) {
        ESP_LOGE(TAG, "Modbus master mode not active");
        return ESP_ERR_INVALID_STATE;
    }

    if (s_mb_lock) {
        uint32_t wait_ms = (uint32_t)s_config.timeout_ms * 2u + 1000u;
        if (xSemaphoreTake(s_mb_lock, pdMS_TO_TICKS(wait_ms)) != pdTRUE) {
            ESP_LOGW(TAG, "Master busy (another transaction in progress)");
            return ESP_ERR_INVALID_STATE;
        }
    }

    esp_err_t err = mb_send_and_wait_unlocked(request, req_len, response, resp_max, resp_len);

    if (s_mb_lock) xSemaphoreGive(s_mb_lock);
    return err;
}

// =============================================
// Fix7: универсальный мастер-запрос чтения.
//   fc_read: 1=Coils, 2=Discrete Inputs, 3=Holding, 4=Input Registers.
//   Для 1/2 в values[] пишутся биты 0/1 (count <= 2000, в один запрос <= 2000 бит).
//
// Fix23: АВТО-РАЗБИЕНИЕ чтения регистров (FC03/FC04). Некоторые устройства
// (в т. ч. счётчики и тепловой насос на slave 20) МОЛЧАТ на запрос более
// 8 регистров за один раз — чтение «не происходит», растут ошибки и
// таймауты. Теперь запрос больше RS485_READ_CHUNK регистров автоматически
// отправляется серией подзапросов по 8 регистров (15 регистров = 8 + 7),
// результаты складываются в values[]. Для устройств без ограничения это
// прозрачно (два запроса вместо одного), для «капризных» — единственный
// способ прочитать 9..15+ регистров.
// =============================================
#define RS485_READ_CHUNK 8   // максимум регистров в одном подзапросе

esp_err_t rs485_master_read(uint8_t slave_addr, uint8_t fc_read,
                            uint16_t reg_addr, uint16_t count, uint16_t *values)
{
    if (fc_read < 1 || fc_read > 4) return ESP_ERR_INVALID_ARG;

    if (fc_read >= 3) {
        if (count == 0 || count > 125) return ESP_ERR_INVALID_ARG;
    } else {
        if (count == 0 || count > 2000) return ESP_ERR_INVALID_ARG;
    }

    // Fix23: серия подзапросов по 8 регистров (рекурсия безвредна: каждый
    // подзапрос <= RS485_READ_CHUNK и дальше не дробится)
    if (fc_read >= 3 && count > RS485_READ_CHUNK) {
        uint16_t done = 0;
        while (done < count) {
            uint16_t part = (count - done > RS485_READ_CHUNK) ? RS485_READ_CHUNK
                                                              : (count - done);
            esp_err_t err = rs485_master_read(slave_addr, fc_read,
                                              reg_addr + done, part,
                                              values + done);
            if (err != ESP_OK) return err;
            done += part;
        }
        return ESP_OK;
    }

    uint8_t request[8];
    request[0] = slave_addr;
    request[1] = fc_read;
    request[2] = (reg_addr >> 8) & 0xFF;
    request[3] = reg_addr & 0xFF;
    request[4] = (count >> 8) & 0xFF;
    request[5] = count & 0xFF;

    uint16_t crc = crc16_modbus(request, 6);
    request[6] = crc & 0xFF;
    request[7] = (crc >> 8) & 0xFF;

    uint8_t response[RS485_MAX_RESPONSE];
    size_t resp_len = 0;

    esp_err_t err = rs485_master_send_and_wait(request, 8, response,
                                               sizeof(response), &resp_len);
    if (err != ESP_OK) return err;

    size_t expected = (fc_read >= 3) ? (5 + count * 2) : (5 + (count + 7) / 8);
    if (resp_len != expected) {
        ESP_LOGE(TAG, "Unexpected response length (%u, expect %u)",
                 (unsigned)resp_len, (unsigned)expected);
        return ESP_ERR_INVALID_RESPONSE;
    }

    uint8_t byte_count = response[2];
    if (byte_count != (fc_read >= 3 ? count * 2 : (count + 7) / 8)) {
        ESP_LOGE(TAG, "Unexpected byte count (%u)", byte_count);
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (fc_read >= 3) {
        for (uint16_t i = 0; i < count; i++) {
            values[i] = (response[3 + i * 2] << 8) | response[4 + i * 2];
        }
    } else {
        // распаковка битов (Coils / Discrete Inputs)
        for (uint16_t i = 0; i < count; i++) {
            uint8_t b = response[3 + i / 8];
            values[i] = (b >> (i % 8)) & 1u;
        }
    }

    return ESP_OK;
}

// =============================================
// Fix7: универсальная мастер-запись.
//   fc_write: 5=Write Single Coil (value 0/1), 6=Write Single Register.
// =============================================
esp_err_t rs485_master_write(uint8_t slave_addr, uint8_t fc_write,
                             uint16_t reg_addr, uint16_t value)
{
    if (fc_write != 5 && fc_write != 6) return ESP_ERR_INVALID_ARG;

    uint16_t val = value;
    if (fc_write == 5) val = value ? 0xFF00u : 0x0000u;   // стандартная кодировка coil

    uint8_t request[8];
    request[0] = slave_addr;
    request[1] = fc_write;
    request[2] = (reg_addr >> 8) & 0xFF;
    request[3] = reg_addr & 0xFF;
    request[4] = (val >> 8) & 0xFF;
    request[5] = val & 0xFF;

    uint16_t crc = crc16_modbus(request, 6);
    request[6] = crc & 0xFF;
    request[7] = (crc >> 8) & 0xFF;

    uint8_t response[8];
    size_t resp_len = 0;

    esp_err_t err = rs485_master_send_and_wait(request, 8, response,
                                               sizeof(response), &resp_len);
    if (err != ESP_OK) return err;

    if (resp_len != 8) {
        ESP_LOGE(TAG, "Unexpected write response length");
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (memcmp(response, request, 6) != 0) {
        ESP_LOGE(TAG, "Write response mismatch");
        return ESP_ERR_INVALID_RESPONSE;
    }

    return ESP_OK;
}

uint32_t rs485_get_frame_count(void) { return s_frame_count; }
uint32_t rs485_get_error_count(void) { return s_error_count; }

// =============================================================
// Fix21: СКАНЕР SLAVE-УСТРОЙСТВ Modbus RTU
// =============================================================
// Отдельная задача перебирает адреса диапазона; каждому адресу посылается
// запрос FC03 (регистр 0, кол-во 1), при тишине — FC04. Отвечало ЧТО-ТО
// (нормальное значение ИЛИ Modbus-исключение с валидным CRC) — устройство
// есть на шине и попадает в список результатов. Скорость/формат — из
// настроек блока RS485; таймаут на запрос — свой (параметр скана).
// Транзакции сериализуются общим s_mb_lock: постоянный опрос «Master
// Modbus» и сканер не сталкиваются на UART, опрос лишь замедляется.
// Результаты НЕ сохраняются в NVS — скан всегда выполняется заново.

// Fix21: константы сканера (RS485_SCAN_MAX_FOUND) — в rs485_manager.h
#define RS485_SCAN_GAP_MS       20      // пауза между адресами

static struct {
    bool        active;                 // сканирование идёт
    bool        finished;               // последний скан завершился (полностью или по «Остановить»)
    bool        stop_req;               // запрос остановки
    uint8_t     from, to;               // диапазон адресов
    uint8_t     cur;                    // текущий адрес
    uint32_t    timeout_ms;             // таймаут одного запроса
    rs485_scan_item_t found[RS485_SCAN_MAX_FOUND];
    int         found_n;
    TaskHandle_t task;
} s_scan = {0};

// Один проб по адресу: fc = 3 или 4, регистр 0, кол-во 1.
// -> 1: устройство ответило (заполнен *out); 0: тишина/мусор; -1: шина недоступна
static int rs485_scan_probe(uint8_t addr, uint8_t fc, uint32_t timeout_ms,
                            rs485_scan_item_t *out)
{
    uint8_t request[8];
    request[0] = addr;
    request[1] = fc;
    request[2] = 0;                     // регистр 0
    request[3] = 0;
    request[4] = 0;                     // кол-во 1
    request[5] = 1;
    uint16_t crc = crc16_modbus(request, 6);
    request[6] = crc & 0xFF;
    request[7] = (crc >> 8) & 0xFF;

    uint8_t response[16];
    size_t resp_len = 0;

    int64_t t0 = esp_timer_get_time();            // замер времени ответа: ДО отправки
    uint32_t wait_ms = timeout_ms * 2u + 1000u;
    if (s_mb_lock &&
        xSemaphoreTake(s_mb_lock, pdMS_TO_TICKS(wait_ms)) != pdTRUE) return -1;

    esp_err_t err = mb_send_and_wait_raw(request, 8, response, sizeof(response),
                                         &resp_len, timeout_ms);

    if (s_mb_lock) xSemaphoreGive(s_mb_lock);

    if (err != ESP_OK || resp_len < 5) return (err == ESP_ERR_INVALID_STATE) ? -1 : 0;

    // валидация кадра сама (кадры-исключения — тоже признак жизни устройства)
    uint16_t crc_calc = crc16_modbus(response, resp_len - 2);
    uint16_t crc_recv = response[resp_len - 2] | (response[resp_len - 1] << 8);
    if (crc_calc != crc_recv) return 0;                 // мусор — считаем тишиной
    if (response[0] != addr) return 0;                  // чужой кадр

    int64_t t_ms = (esp_timer_get_time() - t0) / 1000LL;

    if (response[1] & 0x80) {
        // Modbus-исключение: устройство живо, но регистр 0 (этой функцией) не читается
        out->slave = addr;
        out->fc = fc;
        out->exc = 1;
        out->value = response[2];                       // код исключения для информации
        out->ms = (uint16_t)((t_ms > 65535) ? 65535 : t_ms);
        return 1;
    }
    if (response[1] != fc) return 0;                    // неожиданная функция

    size_t expect = 5 + 2;                              // addr+fc+bc + 2 байта + crc
    if (response[2] != 2 || resp_len < expect) return 0;

    out->slave = addr;
    out->fc = fc;
    out->exc = 0;
    out->value = (response[3] << 8) | response[4];
    out->ms = (uint16_t)((t_ms > 65535) ? 65535 : t_ms);
    return 1;
}

static void rs485_scan_task(void *arg)
{
    ESP_LOGI(TAG, "Scan started: %u..%u, timeout=%u ms",
             s_scan.from, s_scan.to, (unsigned)s_scan.timeout_ms);

    for (uint16_t a = s_scan.from; a <= (uint16_t)s_scan.to && !s_scan.stop_req; a++) {
        s_scan.cur = (uint8_t)a;
        rs485_scan_item_t it = {0};
        int r = rs485_scan_probe((uint8_t)a, 3, s_scan.timeout_ms, &it);
        if (r == 0)                                     // тишина на FC03 — пробуем FC04
            r = rs485_scan_probe((uint8_t)a, 4, s_scan.timeout_ms, &it);
        if (r == 1 && s_scan.found_n < RS485_SCAN_MAX_FOUND) {
            s_scan.found[s_scan.found_n++] = it;
            ESP_LOGI(TAG, "Scan: устройство на адресе %u (FC%u%s), рег.0=%u",
                     a, it.fc, it.exc ? ", исключение" : "", it.value);
        } else if (r == 1) {
            ESP_LOGW(TAG, "Scan: список полон (%d) — адрес %u не добавлен",
                     RS485_SCAN_MAX_FOUND, a);
        }
        vTaskDelay(pdMS_TO_TICKS(RS485_SCAN_GAP_MS));
    }

    s_scan.finished = true;
    s_scan.active = false;
    s_scan.task = NULL;
    ESP_LOGI(TAG, "Scan done: найдено %d устройств(а)", s_scan.found_n);
    vTaskDelete(NULL);
}

bool rs485_scan_start(uint8_t from, uint8_t to, uint32_t timeout_ms)
{
    if (!s_initialized) return false;
    if (s_config.proto != RS485_PROTO_MODBUS) return false;
    // в режиме Slave шиной управляет slave-задача — мастер-скан конфликтовал бы
    if (s_config.mode != RS485_MODE_MASTER) return false;
    if (from < 1 || to < from || to > 247) return false;
    if (s_scan.task) return false;                      // уже идёт

    memset(&s_scan.found, 0, sizeof(s_scan.found));
    s_scan.found_n = 0;
    s_scan.from = from;
    s_scan.to = to;
    s_scan.cur = from;
    s_scan.timeout_ms = (timeout_ms < 20) ? 100u : (timeout_ms > 5000u ? 5000u : timeout_ms);
    s_scan.finished = false;
    s_scan.stop_req = false;
    s_scan.active = true;

    /* running ставим ДО xTaskCreate (урок Fix16: задача могла стартовать
       раньше и сразу увидеть неактивное состояние) */
    if (xTaskCreate(rs485_scan_task, "rs485_scan", 3072, NULL, 3, &s_scan.task) != pdTRUE) {
        s_scan.active = false;
        s_scan.task = NULL;
        ESP_LOGE(TAG, "Scan task create failed");
        return false;
    }
    return true;
}

bool rs485_scan_stop(void)
{
    if (!s_scan.task) return false;
    s_scan.stop_req = true;
    return true;
}

void rs485_scan_clear(void)
{
    memset(&s_scan.found, 0, sizeof(s_scan.found));
    s_scan.found_n = 0;
    s_scan.finished = false;
    s_scan.cur = 0;
}

bool rs485_scan_active(void) { return s_scan.active; }

int rs485_scan_status(rs485_scan_state_t *st, rs485_scan_item_t *out, int max)
{
    if (!st) return -1;
    st->active = s_scan.active;
    st->finished = s_scan.finished;
    st->from = s_scan.from;
    st->to = s_scan.to;
    st->cur = s_scan.cur;
    st->timeout_ms = s_scan.timeout_ms;
    st->found_n = s_scan.found_n;
    if (!out || max <= 0) return s_scan.found_n;
    int n = (s_scan.found_n < max) ? s_scan.found_n : max;
    for (int i = 0; i < n; i++) out[i] = s_scan.found[i];
    return n;
}

// ============================================================== 
// ==============================================================
// Fix3: ПРОТОКОЛ XYE (Midea, VRF-системы) — адаптация программы
// modbus_sniffer.py v1.5 (сниффер + активный мастер + эмулятор
// устройства, прототип Erlang vl4d/xye).
//
// Шина RS-485 (X=A, Y=B, E=GND), 4800 бод, 8N1, модель master/slave.
// Кадр мастера = 16 байт, кадр устройства = 32 байта.
// Формат: 0xAA <поля> CRC 0x55.  CRC = 255 - (сумма байтов тела) % 256,
// тело - кадр БЕЗ байта CRC (включая 0xAA и 0x55); проверка целого
// кадра: сумма ВСЕХ его байт % 256 == 255.
//
// Кадр мастера:  AA cmd id src 0x80 dst payload(7) (255-cmd) CRC 55
// Кадр устройства: AA cmd 0x80 dst id src статус(24) CRC 55
// Команды: 0xC0 опрос, 0xC3 запись, 0xCC блокировка, 0xCD разблокировка.
// Широковещательный адрес устройства: 0xFF (запись без ответа).
// ==============================================================
// ==============================================================

#define XYE_QLEN            16
#define XYE_ALEN            32
#define XYE_PREAMBLE        0xAA
#define XYE_PROLOGUE        0x55
#define XYE_SLICE_MS        130     // слайс на устройство (справочно)
#define XYE_DEFAULT_SRC     0x0E    // типичный id мастера/CCM
#define XYE_RX_CHUNK        64
#define XYE_ECHO_WINDOW_US  300000  // подавление эха собственной передачи
#define XYE_MONITOR_US      2000000 // 2 с — порог "реальное устройство"

// Задача XYE: единая точка приёма/передачи. HTTP-обработчики ставят
// однократные команды в очередь и ждут результата (см. xye_exchange).

typedef struct {
    uint8_t cmd;
    uint8_t id;
    uint8_t payload[7];
    uint32_t timeout_ms;
    EventGroupHandle_t ev;
    volatile bool       answered;
    volatile esp_err_t  err;
    xye_state_t         state;
} xye_req_t;

typedef struct {
    uint8_t data[XYE_ALEN];
    size_t  len;
} xye_frame_t;

typedef struct {
    xye_state_t st;
    bool        monitored;       // на шине слышно реальное устройство — не отвечаем
    int64_t     last_answer_us;  // время последнего СВОЕГО ответа
} xye_emu_unit_t;

static SemaphoreHandle_t s_xye_lock = NULL;      // защита таблиц/журнала
static QueueHandle_t     s_req_q = NULL;         // очередь указателей xye_req_t

static xye_emu_cfg_t   s_emu_cfg = { .enabled = false, .first_id = 2, .count = 1 };
static xye_emu_unit_t  s_emu_units[XYE_EMU_MAX];
static xye_task_t      s_tasks[XYE_MAX_TASKS];
static xye_dev_t       s_devs[XYE_MAX_DEVICES];
static xye_log_t       s_log[XYE_LOG_MAX];
static int             s_log_head = 0;
static int             s_log_count = 0;
static uint32_t        s_log_seq = 0;

static uint32_t s_x_frames = 0;
static uint32_t s_x_req = 0;
static uint32_t s_x_resp = 0;
static uint32_t s_x_crc_err = 0;

// подавление эха
static uint8_t  s_last_tx[XYE_ALEN];
static size_t   s_last_tx_len = 0;
static int64_t  s_last_tx_us = 0;

// буфер декодера (синхронизация по 0xAA, без пауз тишины)
static uint8_t  s_dec[XYE_ALEN * 2];
static size_t   s_dec_len = 0;

static bool xye_cmd_known(uint8_t c)
{
    return c == XYE_C_QUERY || c == XYE_C_SET || c == XYE_C_LOCK || c == XYE_C_UNLOCK;
}

// ---------------------------------------------
// Формирование/проверка кадров
// ---------------------------------------------
static uint8_t xye_crc_from_parts(const uint8_t *head, size_t head_len)
{
    // CRC = 255 - (сумма байтов тела % 256), тело = кадр без CRC-байта
    // (включая 0xAA ... 0x55)
    uint8_t sum = 0;
    for (size_t i = 0; i < head_len; i++) sum += head[i];
    sum += XYE_PROLOGUE;
    return (uint8_t)(255 - sum);
}

static size_t xye_build_frame(uint8_t cmd, uint8_t id, uint8_t src, uint8_t dst,
                              const uint8_t payload[7], uint8_t out[XYE_QLEN])
{
    out[0] = XYE_PREAMBLE;
    out[1] = cmd;
    out[2] = id & 0xFF;
    out[3] = src & 0xFF;
    out[4] = 0x80;
    out[5] = dst & 0xFF;
    for (int i = 0; i < 7; i++) out[6 + i] = payload ? payload[i] : 0x00;
    out[13] = (uint8_t)(255 - (cmd & 0xFF));      // command check
    out[15] = XYE_PROLOGUE;
    out[14] = xye_crc_from_parts(out, 14);        // байты 0..13 + пролог 0x55
    return XYE_QLEN;
}

static bool xye_frame_crc_ok(const uint8_t *f, size_t len)
{
    if (len != XYE_QLEN && len != XYE_ALEN) return false;
    if (f[0] != XYE_PREAMBLE || f[len - 1] != XYE_PROLOGUE) return false;
    uint8_t sum = 0;
    for (size_t i = 0; i < len; i++) sum += f[i];
    return sum == 255;    // сумма всех байт % 256 == 255
}

static bool xye_valid_query(const uint8_t *f)
{
    return f[0] == XYE_PREAMBLE && f[4] == 0x80 && xye_cmd_known(f[1])
           && f[13] == (uint8_t)(255 - f[1])
           && (f[2] <= XYE_MAX_IDS || f[2] == XYE_BROADCAST)
           && f[3] <= XYE_MAX_IDS && f[5] <= XYE_MAX_IDS
           && xye_frame_crc_ok(f, XYE_QLEN);
}

static bool xye_valid_answer(const uint8_t *f)
{
    return f[0] == XYE_PREAMBLE && f[2] == 0x80 && xye_cmd_known(f[1])
           && f[3] <= XYE_MAX_IDS && f[4] <= XYE_MAX_IDS && f[5] <= XYE_MAX_IDS
           && xye_frame_crc_ok(f, XYE_ALEN);
}

// ---------------------------------------------
// Текстовые расшифровки (как в сниффере)
// ---------------------------------------------
static const char *xye_oper_name(uint8_t v)
{
    switch (v) {
        case 0x00: return "выкл";
        case 0x80: return "авто";
        case 0x88: return "охлаждение";
        case 0x82: return "осушение";
        case 0x84: return "нагрев";
        case 0x81: return "вентиляция";
        default:   return NULL;
    }
}

static const char *xye_fan_name(uint8_t v)
{
    switch (v) {
        case 0x80: return "авто";
        case 0x01: return "высокий";
        case 0x02: return "средний";
        case 0x03: return "низкий";
        case 0x04: return "низкий";
        default:   return NULL;
    }
}

static const char *xye_cmd_name(uint8_t cmd)
{
    switch (cmd) {
        case XYE_C_QUERY:  return "опрос статуса";
        case XYE_C_SET:    return "запись настроек";
        case XYE_C_LOCK:   return "блокировка";
        case XYE_C_UNLOCK: return "разблокировка";
        default:           return "XYE команда";
    }
}

static void xye_flags_str(uint8_t v, char *out, size_t n)
{
    v &= 0xFF;
    if (!v) { out[0] = 0; return; }
    int len = 0;
    if (v & 0x01) len += snprintf(out + len, n - len, "%sECO",   len ? "+" : "");
    if (v & 0x02) len += snprintf(out + len, n - len, "%sturbo", len ? "+" : "");
    if (v & 0x04) len += snprintf(out + len, n - len, "%sswing", len ? "+" : "");
    if ((v & 0x88) == 0x88) len += snprintf(out + len, n - len, "%svent", len ? "+" : "");
    else if (v & 0x80)      len += snprintf(out + len, n - len, "%s0x%02X", len ? "+" : "", v);
    if (!len) snprintf(out, n, "0x%02X", v);
}

static void xye_timer_str(uint8_t v, char *out, size_t n)
{
    static const struct { uint8_t bit; const char *nm; } tb[] = {
        { 0x01, "15мин" }, { 0x02, "30мин" }, { 0x04, "1ч"  }, { 0x08, "2ч" },
        { 0x10, "4ч"   }, { 0x20, "8ч"   }, { 0x40, "16ч" },
    };
    v &= 0xFF;
    if (v & 0x80) { snprintf(out, n, "недейств."); return; }
    if (!v) { out[0] = 0; return; }
    int len = 0;
    for (size_t i = 0; i < sizeof(tb) / sizeof(tb[0]); i++) {
        if (v & tb[i].bit) len += snprintf(out + len, n - len, "%s%s", len ? "+" : "", tb[i].nm);
    }
    if (!len) snprintf(out, n, "0x%02X", v);
}

// Температуры T1/T2A/T2B/T3: 0.5°C - 0x30 (по Erlang: (x-40)/2), 40..238
static void xye_half_temp_str(uint8_t raw, char *out, size_t n)
{
    if (raw < 40 || raw > 238) { snprintf(out, n, "—"); return; }
    int tenths = (raw - 40) * 5;    // десятые доли градуса, без float
    snprintf(out, n, "%d.%d", tenths / 10, tenths % 10);
}

static void xye_bits_codes_str(char prefix, uint16_t val, char *out, size_t n)
{
    int len = 0;
    for (int i = 0; i < 16; i++) {
        if (val & (1u << i)) len += snprintf(out + len, n - len, "%s%c%d", len ? "," : "", prefix, i);
    }
    if (!len) out[0] = 0;
}

// Расшифровка полезной нагрузки команды записи 0xC3 (7 байт)
static void xye_decode_set_str(const uint8_t *p, char *out, size_t n)
{
    char b[32];
    int len = 0;
    const char *on = xye_oper_name(p[0]);
    if (on) len += snprintf(out + len, n - len, "режим=%s", on);
    else    len += snprintf(out + len, n - len, "режим=0x%02X", p[0]);
    const char *fn = xye_fan_name(p[1]);
    if (fn) len += snprintf(out + len, n - len, ", вент.=%s", fn);
    else    len += snprintf(out + len, n - len, ", вент.=0x%02X", p[1]);
    if (p[2] == 0xFF) len += snprintf(out + len, n - len, ", уставка=—");
    else              len += snprintf(out + len, n - len, ", уставка=%u °C", p[2]);
    xye_flags_str(p[5], b, sizeof(b));
    if (b[0]) len += snprintf(out + len, n - len, ", флаги=%s", b);
    if (p[3]) { xye_timer_str(p[3], b, sizeof(b)); len += snprintf(out + len, n - len, ", таймер вкл=%s", b[0] ? b : "—"); }
    if (p[4]) { xye_timer_str(p[4], b, sizeof(b)); len += snprintf(out + len, n - len, ", таймер выкл=%s", b[0] ? b : "—"); }
}

// Краткая строка статуса устройства (для журнала/таблицы кадров)
static void xye_status_summary(const xye_state_t *st, char *out, size_t n)
{
    char b[40];
    int len = 0;
    const char *on = xye_oper_name(st->oper);
    if (on) len += snprintf(out + len, n - len, "%s", on);
    else    len += snprintf(out + len, n - len, "0x%02X", st->oper);
    xye_flags_str(st->mode, b, sizeof(b));
    if (b[0]) len += snprintf(out + len, n - len, ", %s", b);
    const char *fn = xye_fan_name(st->fan);
    if (fn) len += snprintf(out + len, n - len, ", вент. %s", fn);
    else    len += snprintf(out + len, n - len, ", вент. 0x%02X", st->fan);
    if (st->temp == 0xFF) len += snprintf(out + len, n - len, ", уставка —");
    else                  len += snprintf(out + len, n - len, ", уставка %u °C", st->temp);
    xye_half_temp_str(st->t1, b, sizeof(b));
    len += snprintf(out + len, n - len, ", T1 %s °C", b);
    if (st->current != 0xFF) len += snprintf(out + len, n - len, ", ток %u А", st->current);
    xye_bits_codes_str('E', st->err, b, sizeof(b));
    if (b[0]) len += snprintf(out + len, n - len, ", ошибки %s", b);
    xye_bits_codes_str('P', st->protect, b, sizeof(b));
    if (b[0]) len += snprintf(out + len, n - len, ", защиты %s", b);
    if (st->locked) len += snprintf(out + len, n - len, ", замок");
}

static void xye_ts_str(char *out, size_t n)
{
    int64_t ms = esp_timer_get_time() / 1000;
    int h = (int)(ms / 3600000LL); ms %= 3600000LL;
    int m = (int)(ms / 60000LL);   ms %= 60000LL;
    int s = (int)(ms / 1000LL);
    int msm = (int)(ms % 1000LL);
    snprintf(out, n, "%02d:%02d:%02d.%03d", h, m, s, msm);
}

static void xye_hex_str(const uint8_t *f, size_t len, char *out, size_t n)
{
    int w = 0;
    for (size_t i = 0; i < len && w < (int)n - 4; i++) {
        w += snprintf(out + w, n - w, "%s%02X", i ? " " : "", f[i]);
    }
}

// ---------------------------------------------
// Сериализация статуса (24 байта, порядок Erlang serialize_state/1)
// ---------------------------------------------
static void xye_serialize_state(const xye_state_t *st, uint8_t *b)
{
    b[0]  = st->cap1;      b[1]  = st->cap2;    b[2]  = st->oper;
    b[3]  = st->fan;       b[4]  = st->temp;    b[5]  = st->t1;
    b[6]  = st->t2a;       b[7]  = st->t2b;     b[8]  = st->t3;
    b[9]  = st->current;   b[10] = st->ff03;    b[11] = st->on;
    b[12] = st->off;       b[13] = st->run;     b[14] = st->mode;
    b[15] = (uint8_t)((st->water & 0x7F) | (st->locked ? 0x80 : 0x00));
    b[16] = (uint8_t)(st->err & 0xFF);      b[17] = (uint8_t)((st->err >> 8) & 0xFF);
    b[18] = (uint8_t)(st->protect & 0xFF);  b[19] = (uint8_t)((st->protect >> 8) & 0xFF);
    b[20] = st->ccm;       b[21] = st->l1;     b[22] = st->l2;     b[23] = st->l3;
}

static void xye_parse_state(uint8_t id, const uint8_t *r, xye_state_t *st)
{
    memset(st, 0, sizeof(*st));
    st->id = id;
    st->cap1 = r[0];  st->cap2 = r[1];   st->oper = r[2];   st->fan = r[3];
    st->temp = r[4];  st->t1 = r[5];     st->t2a = r[6];    st->t2b = r[7];
    st->t3 = r[8];    st->current = r[9]; st->ff03 = r[10]; st->on = r[11];
    st->off = r[12];  st->run = r[13];   st->mode = r[14];
    st->water = (uint8_t)(r[15] & 0x7F);
    st->locked = (r[15] & 0x80) != 0;
    st->err = (uint16_t)(r[16] | (r[17] << 8));
    st->protect = (uint16_t)(r[18] | (r[19] << 8));
    st->ccm = r[20];  st->l1 = r[21];   st->l2 = r[22];    st->l3 = r[23];
}

// Значения по умолчанию — как в XyeState.DEFAULTS оригинала
static void xye_state_defaults(xye_state_t *st, uint8_t id)
{
    memset(st, 0, sizeof(*st));
    st->id = id;
    st->cap1 = 0x30; st->cap2 = 0x10;
    st->oper = 0x88; st->fan = 0x80; st->temp = 20;
    st->t1 = 0x5F; st->t2a = 0x4C; st->t2b = 0xFF; st->t3 = 0x64;
    st->current = 0xFF; st->ff03 = 0xFF;
    st->on = 0; st->off = 0; st->run = 1; st->mode = 0x00;
    st->water = 0x04; st->err = 0; st->protect = 0; st->ccm = 0;
    st->l1 = 0; st->l2 = 0; st->l3 = 0; st->locked = false;
}

static void xye_apply_set(xye_state_t *st, const uint8_t *p)
{
    st->oper = p[0];
    st->fan = p[1];
    st->temp = p[2];
    st->on = p[3];
    st->off = p[4];
    st->mode = p[5];
}

// ---------------------------------------------
// Журнал кадров (кольцевой буфер для веб-интерфейса)
// ---------------------------------------------
static void xye_log_push(const char *dir, int id, uint8_t cmd, const char *info,
                         const uint8_t *f, size_t len, bool crc_ok)
{
    if (!s_xye_lock) return;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(50)) != pdTRUE) return;

    xye_log_t *e = &s_log[s_log_head];
    e->seq = ++s_log_seq;
    xye_ts_str(e->ts, sizeof(e->ts));
    snprintf(e->dir, sizeof(e->dir), "%s", dir);
    e->id = id;
    e->cmd = cmd;
    snprintf(e->info, sizeof(e->info), "%s", info ? info : "");
    xye_hex_str(f, len, e->hex, sizeof(e->hex));
    e->crc_ok = crc_ok;

    s_log_head = (s_log_head + 1) % XYE_LOG_MAX;
    if (s_log_count < XYE_LOG_MAX) s_log_count++;

    xSemaphoreGive(s_xye_lock);
}

static void xye_store_device(uint8_t id, const xye_state_t *st)
{
    if (!s_xye_lock) return;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(50)) != pdTRUE) return;
    xye_dev_t *d = &s_devs[id];
    d->used = true;
    d->id = id;
    d->st = *st;
    d->updated_us = esp_timer_get_time();
    d->count++;
    xSemaphoreGive(s_xye_lock);
}

// ---------------------------------------------
// Эмулятор устройства XYE
// ---------------------------------------------
static int xye_emu_slot(uint8_t id)
{
    if (!s_emu_cfg.enabled) return -1;
    if (id < s_emu_cfg.first_id) return -1;
    if (id >= (uint8_t)(s_emu_cfg.first_id + s_emu_cfg.count)) return -1;
    int i = (int)id - (int)s_emu_cfg.first_id;
    return (i >= 0 && i < XYE_EMU_MAX) ? i : -1;
}

static void xye_emu_send_answer(uint8_t cmd, uint8_t unit_id, uint8_t master_id, xye_emu_unit_t *u)
{
    uint8_t f[XYE_ALEN];
    // AA cmd 0x80 dst(master) id src статус(24) CRC 55
    f[0] = XYE_PREAMBLE;
    f[1] = cmd;
    f[2] = 0x80;
    f[3] = master_id;
    f[4] = unit_id;
    f[5] = XYE_DEFAULT_SRC;
    xye_serialize_state(&u->st, &f[6]);
    f[30] = xye_crc_from_parts(f, 30);   // байты 0..29 + пролог 0x55
    f[31] = XYE_PROLOGUE;

    uart_write_bytes(RS485_UART_PORT, (const char*)f, XYE_ALEN);
    s_tx_total += XYE_ALEN;
    s_last_tx_len = XYE_ALEN;
    memcpy(s_last_tx, f, XYE_ALEN);
    s_last_tx_us = esp_timer_get_time();
    u->last_answer_us = s_last_tx_us;

    char info[100];
    xye_status_summary(&u->st, info, sizeof(info));
    xye_log_push("ОТВЕТ", unit_id, cmd, info, f, XYE_ALEN, true);

    s_x_frames++;
    s_x_resp++;
    xye_store_device(unit_id, &u->st);
}

// Обработка ВАЛИДНОГО запроса мастера (не эхо)
static void xye_emu_dispatch(const uint8_t *f)
{
    if (!s_emu_cfg.enabled) return;

    uint8_t cmd = f[1];
    uint8_t dst_unit = f[2];
    uint8_t master_id = f[3];

    if (dst_unit == XYE_BROADCAST) {
        if (cmd == XYE_C_SET) {
            // строка журнала уже записана в xye_handle_frame — здесь только применяем
            for (int i = 0; i < s_emu_cfg.count && i < XYE_EMU_MAX; i++) {
                xye_emu_unit_t *u = &s_emu_units[i];
                if (!u->monitored) {
                    xye_apply_set(&u->st, &f[6]);
                }
            }
        }
        return;
    }

    int slot = xye_emu_slot(dst_unit);
    if (slot < 0) return;
    xye_emu_unit_t *u = &s_emu_units[slot];
    if (u->monitored) return;

    const uint8_t *payload = &f[6];

    switch (cmd) {
        case XYE_C_QUERY:
            xye_emu_send_answer(XYE_C_QUERY, dst_unit, master_id, u);
            break;
        case XYE_C_SET: {
            xye_apply_set(&u->st, payload);
            char info[110];
            snprintf(info, sizeof(info), "id %u: запись применена (", dst_unit);
            int w = strlen(info);
            xye_decode_set_str(payload, info + w, sizeof(info) - w);
            w = strlen(info);
            snprintf(info + w, sizeof(info) - w, ")");
            xye_log_push("ЗАПИСЬ", dst_unit, cmd, info, f, XYE_QLEN, true);
            xye_emu_send_answer(XYE_C_SET, dst_unit, master_id, u);
            break;
        }
        case XYE_C_LOCK:
            u->st.locked = true;
            xye_log_push("ЗАПИСЬ", dst_unit, cmd, "пульт заблокирован (замок)", f, XYE_QLEN, true);
            xye_emu_send_answer(XYE_C_LOCK, dst_unit, master_id, u);
            break;
        case XYE_C_UNLOCK:
            u->st.locked = false;
            xye_log_push("ЗАПИСЬ", dst_unit, cmd, "замок снят (разблокировка)", f, XYE_QLEN, true);
            xye_emu_send_answer(XYE_C_UNLOCK, dst_unit, master_id, u);
            break;
    }
}

// ---------------------------------------------
// Обработка кадра: журнал, статистика, хранилище, эмулятор
// ---------------------------------------------
static void xye_handle_frame(const uint8_t *f, size_t len)
{
    s_x_frames++;

    // Эхо собственной передачи (некоторые адаптеры/обвязка слышат себя)
    int64_t now = esp_timer_get_time();
    if (s_last_tx_len && len == s_last_tx_len &&
        memcmp(f, s_last_tx, len) == 0 &&
        now - s_last_tx_us < XYE_ECHO_WINDOW_US) {
        xye_log_push("ЭХО", -1, len > 1 ? f[1] : 0, "собственная передача", f, len, xye_frame_crc_ok(f, len));
        return;
    }

    if (!xye_frame_crc_ok(f, len)) {
        s_x_crc_err++;
        xye_log_push("КАДР ?", -1, len > 1 ? f[1] : 0, "битый/чужой кадр", f, len, false);
        return;
    }

    if (len == XYE_QLEN && xye_valid_query(f)) {
        uint8_t id = f[2];
        char info[100];
        snprintf(info, sizeof(info), "%s | мастер 0x%02X", xye_cmd_name(f[1]), f[3]);
        if (f[1] == XYE_C_SET) {
            int w = strlen(info);
            xye_decode_set_str(&f[6], info + w, sizeof(info) - w);
        }
        xye_log_push(id == XYE_BROADCAST ? "ЗАПРОС (ШИР)" : "ЗАПРОС",
                     (id <= XYE_MAX_IDS) ? (int)id : -1, f[1], info, f, len, true);
        s_x_req++;
        xye_emu_dispatch(f);
        return;
    }

    if (len == XYE_ALEN && xye_valid_answer(f)) {
        uint8_t id = f[4];
        xye_state_t st;
        xye_parse_state(id, &f[6], &st);
        char info[100];
        xye_status_summary(&st, info, sizeof(info));
        xye_log_push("ОТВЕТ", id, f[1], info, f, len, true);
        s_x_resp++;
        xye_store_device(id, &st);

        // Режим наблюдения: за нашим id отвечает РЕАЛЬНОЕ устройство
        int slot = xye_emu_slot(id);
        if (slot >= 0) {
            xye_emu_unit_t *u = &s_emu_units[slot];
            if (now - u->last_answer_us > XYE_MONITOR_US) {
                if (!u->monitored) {
                    u->monitored = true;
                    char info2[200];
                    snprintf(info2, sizeof(info2),
                             "id %u: слышен ответ реального устройства — перехожу в наблюдение (не отвечаю)", id);
                    xye_log_push("ОТВЕТ", id, f[1], info2, f, len, true);
                }
            }
        }
        return;
    }

    xye_log_push("КАДР ?", -1, f[1], "неопознанный кадр", f, len, true);
}

// ---------------------------------------------
// Декодер потока: синхронизация по 0xAA, распознавание 16/32 байт.
// Порт Python-класса XyeDecoder (без пауз тишины).
// ---------------------------------------------
static int xye_scan_frames(const uint8_t *data, size_t n, xye_frame_t *out, int max_out)
{
    int found = 0;
    for (size_t k = 0; k < n; k++) {
        uint8_t b = data[k];
        if (s_dec_len >= sizeof(s_dec)) {
            memmove(s_dec, s_dec + 1, s_dec_len - 1);
            s_dec_len--;
        }
        s_dec[s_dec_len++] = b;

        for (;;) {
            if (found >= max_out) break;   // буфер вывода полон — доберём в следующем чтении
            if (s_dec_len && s_dec[0] != XYE_PREAMBLE) {
                size_t i = 1;
                while (i < s_dec_len && s_dec[i] != XYE_PREAMBLE) i++;
                memmove(s_dec, s_dec + i, s_dec_len - i);
                s_dec_len -= i;
                if (!s_dec_len) break;
                continue;
            }
            if (s_dec_len < XYE_QLEN) break;
            if (s_dec_len >= XYE_ALEN && xye_valid_answer(s_dec)) {
                if (found < max_out) {
                    memcpy(out[found].data, s_dec, XYE_ALEN);
                    out[found].len = XYE_ALEN;
                }
                found++;
                memmove(s_dec, s_dec + XYE_ALEN, s_dec_len - XYE_ALEN);
                s_dec_len -= XYE_ALEN;
                continue;
            }
            if (xye_valid_query(s_dec)) {
                if (found < max_out) {
                    memcpy(out[found].data, s_dec, XYE_QLEN);
                    out[found].len = XYE_QLEN;
                }
                found++;
                memmove(s_dec, s_dec + XYE_QLEN, s_dec_len - XYE_QLEN);
                s_dec_len -= XYE_QLEN;
                continue;
            }
            if (s_dec_len >= XYE_ALEN) {
                memmove(s_dec, s_dec + 1, s_dec_len - 1);
                s_dec_len--;
                continue;
            }
            break;   // 16..31 байт — ждём продолжение
        }
    }
    return found;
}

// ---------------------------------------------
// Fix4: ВИРТУАЛЬНЫЙ обмен мастер <-> СВОЙ эмулятор (без выхода в шину).
// Раньше задание/команда на id эмулируемого устройства пропускались
// («нельзя опрашивать сами себя»), а эхо-подавление глушило собственный
// запрос — эмулятор был недостижим с того же DM4. Теперь обмен идёт
// внутри прошивки, журнал помечается «(ВИРТ)».
// ---------------------------------------------
static esp_err_t xye_virtual_exchange(uint8_t cmd, uint8_t id, const uint8_t payload[7],
                                      xye_state_t *out, volatile bool *answered)
{
    uint8_t f[XYE_QLEN];
    xye_build_frame(cmd, id, XYE_DEFAULT_SRC, XYE_DEFAULT_SRC, payload, f);

    char info[100];
    snprintf(info, sizeof(info), "%s | мастер 0x%02X", xye_cmd_name(cmd), (uint8_t)XYE_DEFAULT_SRC);
    if (cmd == XYE_C_SET && payload) {
        int w = strlen(info);
        xye_decode_set_str(payload, info + w, sizeof(info) - w);
    }
    xye_log_push("ЗАПРОС (ВИРТ)", (id <= XYE_MAX_IDS) ? (int)id : -1, cmd, info, f, XYE_QLEN, true);
    s_x_req++;

    int slot = xye_emu_slot(id);
    if (slot < 0 || !s_xye_lock ||
        xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) {
        *answered = false;
        return ESP_ERR_INVALID_STATE;
    }

    xye_emu_unit_t *u = &s_emu_units[slot];
    switch (cmd) {
        case XYE_C_SET:    xye_apply_set(&u->st, payload); break;
        case XYE_C_LOCK:   u->st.locked = true;  break;
        case XYE_C_UNLOCK: u->st.locked = false; break;
        default: break;   // 0xC0 — только опрос
    }
    xye_state_t st = u->st;
    xSemaphoreGive(s_xye_lock);

    // журнал: что применили
    if (cmd == XYE_C_SET) {
        char sinfo[110];
        snprintf(sinfo, sizeof(sinfo), "id %u: запись применена (", id);
        int w = strlen(sinfo);
        xye_decode_set_str(payload, sinfo + w, sizeof(sinfo) - w);
        w = strlen(sinfo);
        snprintf(sinfo + w, sizeof(sinfo) - w, ")");
        xye_log_push("ЗАПИСЬ (ВИРТ)", id, cmd, sinfo, f, XYE_QLEN, true);
    } else if (cmd == XYE_C_LOCK) {
        xye_log_push("ЗАПИСЬ (ВИРТ)", id, cmd, "пульт заблокирован (замок)", f, XYE_QLEN, true);
    } else if (cmd == XYE_C_UNLOCK) {
        xye_log_push("ЗАПИСЬ (ВИРТ)", id, cmd, "замок снят (разблокировка)", f, XYE_QLEN, true);
    }

    // журнал: ответ устройства (настоящий 32-байтный кадр статуса)
    uint8_t ans[XYE_ALEN];
    ans[0] = XYE_PREAMBLE; ans[1] = cmd; ans[2] = 0x80;
    ans[3] = XYE_DEFAULT_SRC; ans[4] = id; ans[5] = XYE_DEFAULT_SRC;
    xye_serialize_state(&st, &ans[6]);
    ans[30] = xye_crc_from_parts(ans, 30);
    ans[31] = XYE_PROLOGUE;

    xye_status_summary(&st, info, sizeof(info));
    xye_log_push("ОТВЕТ (ВИРТ)", id, cmd, info, ans, XYE_ALEN, true);
    s_x_resp++;
    s_x_frames += 2;
    xye_store_device(id, &st);

    if (out) *out = st;
    *answered = true;
    return ESP_OK;
}

// ---------------------------------------------
// Обмен мастер <-> устройство (в задаче XYE)
// ---------------------------------------------
static bool xye_is_pair_answer(const xye_frame_t *fr, uint8_t cmd, uint8_t id)
{
    return fr->len == XYE_ALEN && fr->data[2] == 0x80 && fr->data[1] == cmd
           && fr->data[4] == id && xye_frame_crc_ok(fr->data, fr->len);
}

static esp_err_t xye_do_exchange(uint8_t cmd, uint8_t id, const uint8_t payload[7],
                                 uint32_t timeout_ms, xye_state_t *out, volatile bool *answered)
{
    if (!s_initialized) return ESP_ERR_INVALID_STATE;

    // Fix4: опрос/запись СВОЕГО эмулятора — виртуально, без UART
    if (id != XYE_BROADCAST && xye_emu_slot(id) >= 0) {
        return xye_virtual_exchange(cmd, id, payload, out, answered);
    }

    uint8_t f[XYE_QLEN];
    xye_build_frame(cmd, id, XYE_DEFAULT_SRC, XYE_DEFAULT_SRC, payload, f);
    *answered = false;

    uart_flush_input(RS485_UART_PORT);
    s_dec_len = 0;                       // приём с чистого декодера
    int written = uart_write_bytes(RS485_UART_PORT, (const char*)f, XYE_QLEN);
    if (written != XYE_QLEN) return ESP_FAIL;

    s_last_tx_len = XYE_QLEN;
    memcpy(s_last_tx, f, XYE_QLEN);
    s_last_tx_us = esp_timer_get_time();
    s_tx_total += XYE_QLEN;

    // Fix4: широковещательную запись применяем и к СВОИМ эмулируемым устройствам
    // (эхо запроса подавляется, иначе они бы его не услышали)
    if (id == XYE_BROADCAST && cmd == XYE_C_SET && payload && s_xye_lock &&
        xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) == pdTRUE) {
        int applied = 0;
        for (int i = 0; i < s_emu_cfg.count && i < XYE_EMU_MAX; i++) {
            if (!s_emu_units[i].monitored) {
                xye_apply_set(&s_emu_units[i].st, payload);
                applied++;
            }
        }
        xSemaphoreGive(s_xye_lock);
        if (applied) ESP_LOGI(TAG, "Broadcast set applied to %d emulated units", applied);
    }

    char info[100];
    snprintf(info, sizeof(info), "%s | мастер 0x%02X", xye_cmd_name(cmd), (uint8_t)XYE_DEFAULT_SRC);
    if (cmd == XYE_C_SET && payload) {
        int w = strlen(info);
        xye_decode_set_str(payload, info + w, sizeof(info) - w);
    }
    xye_log_push(id == XYE_BROADCAST ? "ЗАПРОС (ШИР)" : "ЗАПРОС",
                 (id <= XYE_MAX_IDS) ? (int)id : -1, cmd, info, f, XYE_QLEN, true);
    s_x_req++;

    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;
    uint8_t buf[XYE_RX_CHUNK];
    xye_frame_t frames[8];

    while (esp_timer_get_time() < deadline) {
        int n = uart_read_bytes(RS485_UART_PORT, buf, sizeof(buf), pdMS_TO_TICKS(10));
        if (n <= 0) continue;

        int cnt = xye_scan_frames(buf, (size_t)n, frames, 8);
        for (int i = 0; i < cnt; i++) {
            if (!*answered && xye_is_pair_answer(&frames[i], cmd, id)) {
                xye_state_t st;
                xye_parse_state(id, &frames[i].data[6], &st);
                char info2[100];
                xye_status_summary(&st, info2, sizeof(info2));
                xye_log_push("ОТВЕТ", id, cmd, info2, frames[i].data, frames[i].len, true);
                s_x_resp++;
                xye_store_device(id, &st);
                if (out) *out = st;
                *answered = true;
            } else {
                xye_handle_frame(frames[i].data, frames[i].len);
            }
        }
        if (*answered) return ESP_OK;
    }

    return ESP_ERR_TIMEOUT;
}

// ---------------------------------------------
// Однократные команды от HTTP: очередь + событие
// ---------------------------------------------
static void xye_req_exec(xye_req_t *r)
{
    r->err = xye_do_exchange(r->cmd, r->id, r->payload, r->timeout_ms, &r->state, &r->answered);
    if (r->ev) xEventGroupSetBits(r->ev, 0x01);
}

esp_err_t xye_exchange(uint8_t cmd, uint8_t unit_id, const uint8_t payload[7],
                       uint32_t timeout_ms, xye_state_t *out_state, bool *answered)
{
    if (!s_initialized || s_config.proto != RS485_PROTO_XYE) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!xye_cmd_known(cmd)) return ESP_ERR_INVALID_ARG;
    if (unit_id != XYE_BROADCAST && unit_id > XYE_MAX_IDS) return ESP_ERR_INVALID_ARG;
    if (timeout_ms < 50) timeout_ms = 50;
    if (timeout_ms > 5000) timeout_ms = 5000;
    if (answered) *answered = false;
    if (!s_req_q) return ESP_ERR_INVALID_STATE;

    xye_req_t *r = calloc(1, sizeof(*r));
    if (!r) return ESP_ERR_NO_MEM;
    r->cmd = cmd;
    r->id = unit_id;
    if (payload) memcpy(r->payload, payload, 7);
    r->timeout_ms = timeout_ms;
    r->ev = xEventGroupCreate();
    if (!r->ev) { free(r); return ESP_ERR_NO_MEM; }

    if (xQueueSend(s_req_q, &r, pdMS_TO_TICKS(300)) != pdTRUE) {
        vEventGroupDelete(r->ev);
        free(r);
        return ESP_ERR_TIMEOUT;
    }

    EventBits_t bits = xEventGroupWaitBits(r->ev, 0x01, pdTRUE, pdFALSE,
                                           pdMS_TO_TICKS(timeout_ms + 2000));
    esp_err_t err = ESP_ERR_TIMEOUT;
    bool ans = false;
    if (bits & 0x01) {
        err = r->err;
        ans = r->answered;
        if (out_state) *out_state = r->state;
    }
    vEventGroupDelete(r->ev);
    free(r);
    if (answered) *answered = ans;
    return err;
}

// ---------------------------------------------
// Задания активного опроса
// ---------------------------------------------
int xye_task_add(uint8_t id, uint32_t interval_ms, uint32_t timeout_ms)
{
    if (id > XYE_MAX_IDS) return -1;
    if (!s_xye_lock) return -1;
    if (interval_ms < 50) interval_ms = 50;
    if (timeout_ms < 50) timeout_ms = 50;
    if (timeout_ms > 3000) timeout_ms = 3000;

    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return -1;
    int idx = -1;
    for (int i = 0; i < XYE_MAX_TASKS; i++) {
        if (!s_tasks[i].used) { idx = i; break; }
    }
    if (idx >= 0) {
        xye_task_t *t = &s_tasks[idx];
        memset(t, 0, sizeof(*t));
        t->used = true;
        t->paused = false;
        t->id = id;
        t->interval_ms = interval_ms;
        t->timeout_ms = timeout_ms;
        t->next_us = esp_timer_get_time();
    }
    xSemaphoreGive(s_xye_lock);
    return idx;
}

bool xye_task_delete(int idx)
{
    if (idx < 0 || idx >= XYE_MAX_TASKS || !s_xye_lock) return false;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return false;
    bool ok = s_tasks[idx].used;
    if (ok) memset(&s_tasks[idx], 0, sizeof(xye_task_t));
    xSemaphoreGive(s_xye_lock);
    return ok;
}

bool xye_task_set_paused(int idx, bool paused)
{
    if (idx < 0 || idx >= XYE_MAX_TASKS || !s_xye_lock) return false;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return false;
    bool ok = s_tasks[idx].used;
    if (ok) {
        s_tasks[idx].paused = paused;
        if (!paused) s_tasks[idx].next_us = esp_timer_get_time();
    }
    xSemaphoreGive(s_xye_lock);
    return ok;
}

void xye_task_clear(void)
{
    if (!s_xye_lock) return;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return;
    memset(s_tasks, 0, sizeof(s_tasks));
    xSemaphoreGive(s_xye_lock);
}

int xye_task_count(void)
{
    if (!s_xye_lock) return 0;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return 0;
    int n = 0;
    for (int i = 0; i < XYE_MAX_TASKS; i++) if (s_tasks[i].used) n++;
    xSemaphoreGive(s_xye_lock);
    return n;
}

bool xye_task_get(int idx, xye_task_t *out)
{
    if (idx < 0 || idx >= XYE_MAX_TASKS || !out || !s_xye_lock) return false;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return false;
    bool ok = s_tasks[idx].used;
    if (ok) *out = s_tasks[idx];
    xSemaphoreGive(s_xye_lock);
    return ok;
}

// Fix35: авто-задание опроса XYE. Мастер должен быть «в сети» для кондиционера
// сразу: после выбора протокола XYE и после каждой перезагрузки, если списка
// заданий ещё нет, создаём задание id=0 (скан 0-63), интервал 300 мс.
static void xye_autostart_default_task(void)
{
    if (xye_task_count() > 0) return;   // свои задания уже есть — не мешаем
    if (xye_task_add(0, 300, 500) >= 0) {
        ESP_LOGI(TAG, "Fix35: XYE авто-задание опроса: id=0 (скан 0-63), 300 мс");
    }
}

static void xye_tasks_due(void)
{
    int idx = -1;
    uint8_t tid = 0;
    uint32_t tto = 500;
    int64_t now = esp_timer_get_time();

    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(20)) != pdTRUE) return;
    for (int i = 0; i < XYE_MAX_TASKS; i++) {
        xye_task_t *t = &s_tasks[i];
        if (!t->used || t->paused) continue;
        if (now < t->next_us) continue;
        t->next_us = now + (int64_t)t->interval_ms * 1000LL;   // планируем следующий
        // Fix4: id эмулятора больше не пропускается — xye_do_exchange сам
        // выполнит виртуальный обмен и обновит журнал/счётчики
        idx = i;
        if (t->id == 0) {
            // Fix35: «0 = скан 0-63» — по кругу опрашиваем ВСЕ адреса 0..63,
            // кондиционер слышит мастера независимо от своего id
            tid = t->scan_id;
            t->scan_id = (uint8_t)((t->scan_id + 1) % (XYE_MAX_IDS + 1));
        } else {
            tid = t->id;
        }
        tto = t->timeout_ms;
        break;
    }
    xSemaphoreGive(s_xye_lock);

    if (idx < 0) return;

    xye_state_t st;
    bool ans = false;
    esp_err_t err = xye_do_exchange(XYE_C_QUERY, tid, NULL, tto, &st, &ans);

    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (s_tasks[idx].used) {   // задание могли удалить во время обмена
            s_tasks[idx].req++;
            if (err == ESP_OK && ans) s_tasks[idx].resp++;
            else s_tasks[idx].err++;
        }
        xSemaphoreGive(s_xye_lock);
    }
}

// ---------------------------------------------
// Эмулятор: конфигурация и правка состояния
// ---------------------------------------------
esp_err_t xye_emu_configure(bool enabled, uint8_t first_id, uint8_t count)
{
    if (first_id > XYE_MAX_IDS) return ESP_ERR_INVALID_ARG;
    if (count == 0) count = 1;
    if (count > XYE_EMU_MAX) count = XYE_EMU_MAX;
    if ((int)first_id + (int)count - 1 > XYE_MAX_IDS) return ESP_ERR_INVALID_ARG;
    if (!s_xye_lock) return ESP_ERR_INVALID_STATE;

    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return ESP_ERR_INVALID_STATE;
    bool reset = (!s_emu_cfg.enabled || first_id != s_emu_cfg.first_id || count != s_emu_cfg.count);
    s_emu_cfg.enabled = enabled;
    s_emu_cfg.first_id = first_id;
    s_emu_cfg.count = count;
    if (reset) {
        for (int i = 0; i < XYE_EMU_MAX; i++) {
            memset(&s_emu_units[i], 0, sizeof(xye_emu_unit_t));
            xye_state_defaults(&s_emu_units[i].st, (uint8_t)(first_id + i));
            s_emu_units[i].monitored = false;
            s_emu_units[i].last_answer_us = 0;
        }
    }
    xSemaphoreGive(s_xye_lock);

    ESP_LOGI(TAG, "XYE emulator %s: first_id=%u count=%u",
             enabled ? "ENABLED" : "disabled", first_id, count);
    return ESP_OK;
}

void xye_emu_get_cfg(xye_emu_cfg_t *cfg)
{
    if (!cfg) return;
    *cfg = s_emu_cfg;
}

bool xye_emu_get_state(uint8_t unit_id, xye_state_t *out)
{
    int slot = xye_emu_slot(unit_id);
    if (slot < 0 || !out) return false;
    *out = s_emu_units[slot].st;
    return true;
}

bool xye_emu_is_monitored(uint8_t unit_id)
{
    int slot = xye_emu_slot(unit_id);
    return slot >= 0 && s_emu_units[slot].monitored;
}

esp_err_t xye_emu_set_field(uint8_t unit_id, const char *field, int value)
{
    if (!s_emu_cfg.enabled || !field) return ESP_ERR_INVALID_STATE;
    if (value < 0) value = 0;
    if (value > 65535) value = 65535;

    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return ESP_ERR_INVALID_STATE;

    int from = 0, to = s_emu_cfg.count;
    if (unit_id != 0xFF) {
        int slot = xye_emu_slot(unit_id);
        if (slot < 0) { xSemaphoreGive(s_xye_lock); return ESP_ERR_NOT_FOUND; }
        from = slot;
        to = slot + 1;
    }

    bool ok = true;
    for (int i = from; i < to && i < XYE_EMU_MAX; i++) {
        xye_state_t *st = &s_emu_units[i].st;
        if      (!strcmp(field, "oper"))    st->oper = (uint8_t)value;
        else if (!strcmp(field, "fan"))     st->fan = (uint8_t)value;
        else if (!strcmp(field, "temp"))    st->temp = (uint8_t)value;
        else if (!strcmp(field, "t1"))      st->t1 = (uint8_t)value;
        else if (!strcmp(field, "t2a"))     st->t2a = (uint8_t)value;
        else if (!strcmp(field, "t2b"))     st->t2b = (uint8_t)value;
        else if (!strcmp(field, "t3"))      st->t3 = (uint8_t)value;
        else if (!strcmp(field, "current")) st->current = (uint8_t)value;
        else if (!strcmp(field, "ff03"))    st->ff03 = (uint8_t)value;
        else if (!strcmp(field, "run"))     st->run = (uint8_t)value;
        else if (!strcmp(field, "mode"))    st->mode = (uint8_t)value;
        else if (!strcmp(field, "water"))   st->water = (uint8_t)(value ? 0x04 : 0x00);
        else if (!strcmp(field, "err"))     st->err = (uint16_t)value;
        else if (!strcmp(field, "error"))   st->err = (uint16_t)value;
        else if (!strcmp(field, "protect")) st->protect = (uint16_t)value;
        else if (!strcmp(field, "ccm"))     st->ccm = (uint8_t)value;
        else if (!strcmp(field, "l1"))      st->l1 = (uint8_t)value;
        else if (!strcmp(field, "l2"))      st->l2 = (uint8_t)value;
        else if (!strcmp(field, "l3"))      st->l3 = (uint8_t)value;
        else if (!strcmp(field, "lock"))    st->locked = (value != 0);
        else ok = false;
    }

    xSemaphoreGive(s_xye_lock);
    return ok ? ESP_OK : ESP_ERR_INVALID_ARG;
}

// ---------------------------------------------
// Данные для веб-интерфейса
// ---------------------------------------------
void xye_stats_get(uint32_t *frames, uint32_t *req, uint32_t *resp, uint32_t *crc_err)
{
    if (frames)  *frames  = s_x_frames;
    if (req)     *req     = s_x_req;
    if (resp)    *resp    = s_x_resp;
    if (crc_err) *crc_err = s_x_crc_err;
}

int xye_log_get(xye_log_t *out, int max)
{
    if (!out || max <= 0 || !s_xye_lock) return 0;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return 0;
    int n = 0;
    for (int i = 0; i < s_log_count && n < max; i++) {
        int idx = (s_log_head + XYE_LOG_MAX - s_log_count + i) % XYE_LOG_MAX;
        out[n++] = s_log[idx];
    }
    xSemaphoreGive(s_xye_lock);
    return n;
}

int xye_devices_get(xye_dev_t *out, int max)
{
    if (!out || max <= 0 || !s_xye_lock) return 0;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return 0;
    int n = 0;
    for (int i = 0; i < XYE_MAX_DEVICES && n < max; i++) {
        if (s_devs[i].used) out[n++] = s_devs[i];
    }
    xSemaphoreGive(s_xye_lock);
    return n;
}

bool xye_device_state(uint8_t id, xye_state_t *out)
{
    if (id > XYE_MAX_IDS || !out || !s_xye_lock) return false;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return false;
    bool ok = s_devs[id].used;
    if (ok) *out = s_devs[id].st;
    xSemaphoreGive(s_xye_lock);
    return ok;
}

// ---------------------------------------------
// Задача XYE: приём + эмулятор + мастер + однократные команды
// ---------------------------------------------
void xye_runtime_ensure(void)
{
    if (!s_xye_lock) s_xye_lock = xSemaphoreCreateMutex();
    if (!s_req_q)    s_req_q = xQueueCreate(8, sizeof(xye_req_t*));
}

void xye_runtime_reset(void)
{
    if (s_req_q) xQueueReset(s_req_q);   // ждущие HTTP-запросы получат таймаут и освободят память сами
    if (!s_xye_lock) return;
    if (xSemaphoreTake(s_xye_lock, pdMS_TO_TICKS(100)) != pdTRUE) return;
    s_dec_len = 0;
    s_log_head = 0;
    s_log_count = 0;
    s_log_seq = 0;
    s_x_frames = s_x_req = s_x_resp = s_x_crc_err = 0;
    memset(s_devs, 0, sizeof(s_devs));
    s_last_tx_len = 0;
    xSemaphoreGive(s_xye_lock);
}

static void rs485_xye_task(void *arg)
{
    uint8_t buf[XYE_RX_CHUNK];
    xye_frame_t frames[8];

    ESP_LOGI(TAG, "XYE task started: 4800 8N1, master=0x%02X, emulator=%s (first=%u count=%u)",
             (uint8_t)XYE_DEFAULT_SRC, s_emu_cfg.enabled ? "ON" : "off",
             s_emu_cfg.first_id, s_emu_cfg.count);

    for (;;) {
        // Fix5: во время эхо-теста задачи-потребители UART уступают шину
        if (s_bus_test) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }

        int n = uart_read_bytes(RS485_UART_PORT, buf, sizeof(buf), pdMS_TO_TICKS(8));
        if (n > 0) {
            s_rx_total += (uint32_t)n;
            int cnt = xye_scan_frames(buf, (size_t)n, frames, 8);
            for (int i = 0; i < cnt; i++) {
                xye_handle_frame(frames[i].data, frames[i].len);
            }
        }

        // однократные команды от веб-интерфейса
        xye_req_t *r = NULL;
        if (s_req_q && xQueueReceive(s_req_q, &r, 0) == pdTRUE && r) {
            xye_req_exec(r);
        }

        // задания активного опроса (не более одного обмена за итерацию)
        xye_tasks_due();

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// Остановка задач (при смене протокола/конфигурации)
static void rs485_stop_tasks(void)
{
    // Fix8: постоянный опрос останавливаем первым — его транзакции должны
    // закончиться до пересоздания UART (задача завершится за <= 100 мс;
    // ждём не дольше ~3 с — защита от зависания)
    if (s_poll_cfg.running) {
        s_poll_cfg.running = false;
        int wait_ms = 3000;
        while (s_poll_task_handle != NULL && wait_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(20));
            wait_ms -= 20;
        }
    }
    // Fix21: сканер — останавливаем до пересоздания UART. Задача проверяет
    // stop_req между адресами; текущий адрес ограничен двумя пробами по
    // таймауту скана (макс. 2x5 с). Ждём до 12 с, иначе снимаем принудительно.
    if (s_scan.task) {
        s_scan.stop_req = true;
        int wait_ms = 12000;
        while (s_scan.task != NULL && wait_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(20));
            wait_ms -= 20;
        }
        if (s_scan.task) {
            vTaskDelete(s_scan.task);
            s_scan.task = NULL;
        }
        s_scan.active = false;
        s_scan.finished = true;
    }
    if (s_slave_task_handle) {
        vTaskDelete(s_slave_task_handle);
        s_slave_task_handle = NULL;
    }
    if (s_xye_task_handle) {
        vTaskDelete(s_xye_task_handle);
        s_xye_task_handle = NULL;
    }
}

// =============================================
// Fix7: эхо-тест шины УДАЛЁН (владелец решил убрать — проверка шины
// выполняется Modbus Poll через slave-регистры или реальными устройствами).
// =============================================

uint32_t rs485_get_rx_total(void) { return s_rx_total; }
uint32_t rs485_get_tx_total(void) { return s_tx_total; }

// =============================================================
// Fix8: МОДБУС-ОБЪЕКТЫ — сохранённые регистры (имя + MQTT + значение)
// =============================================================
#define MBMAP_NAMESPACE  "mbmap"

static void entities_save_to_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(MBMAP_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "mbmap NVS open failed");
        return;
    }
    /* Fix13: раньше сохраняли только used-записи подряд (компактный blob),
       а при загрузке разворачивали их с нулевого индекса. Если объекты
       удалялись (в списке были «дырки»), после перезагрузки индексы
       СДВИГАЛИСЬ: правила автоматизации (input_channel = индекс объекта)
       начинали смотреть на ДРУГОЙ регистр — ложные срабатывания.
       Теперь blob содержит ВСЕ 32 слота: индексы стабильны всегда. */
    rs485_entity_t slots[RS485_ENTITY_MAX];
    memcpy(slots, s_entities, sizeof(slots));
    nvs_set_blob(h, "ents", slots, sizeof(slots));
    nvs_commit(h);
    nvs_close(h);
}

static void entities_load_from_nvs(void)
{
    if (s_entities_loaded) return;
    s_entities_loaded = true;

    memset(s_entities, 0, sizeof(s_entities));
    nvs_handle_t h;
    if (nvs_open(MBMAP_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return;

    size_t len = 0;
    if (nvs_get_blob(h, "ents", NULL, &len) == ESP_OK && len > 0 &&
        len % sizeof(rs485_entity_t) == 0) {
        rs485_entity_t slots[RS485_ENTITY_MAX];
        if (nvs_get_blob(h, "ents", slots, &len) == ESP_OK) {
            int n = (int)(len / sizeof(rs485_entity_t));
            if (n > RS485_ENTITY_MAX) n = RS485_ENTITY_MAX;
            if (n == RS485_ENTITY_MAX) {
                /* Fix13: новый формат — все 32 слота, индексы как были */
                for (int i = 0; i < RS485_ENTITY_MAX; i++) {
                    if (slots[i].used) {
                        s_entities[i] = slots[i];
                        s_entities[i].ok = false;    // значение получим после первого опроса
                        s_entities[i].last_ms = 0;
                    }
                }
            } else {
                /* старый компактный формат (до Fix13): used-записи подряд.
                   Разворачиваем с нулевого индекса (как раньше) — при первом
                   же сохранении данные перепишутся в новый формат. */
                int di = 0;
                for (int i = 0; i < n; i++) {
                    if (slots[i].used) {
                        s_entities[di] = slots[i];
                        s_entities[di].ok = false;
                        s_entities[di].last_ms = 0;
                        di++;
                    }
                }
            }
        }
    }
    nvs_close(h);
    ESP_LOGI(TAG, "Modbus entities loaded: %d", rs485_entity_count());
}

int rs485_entity_count(void)
{
    int n = 0;
    for (int i = 0; i < RS485_ENTITY_MAX; i++) {
        if (s_entities[i].used) n++;
    }
    return n;
}

bool rs485_entity_get(int idx, rs485_entity_t *out)
{
    if (idx < 0 || idx >= RS485_ENTITY_MAX || !out) return false;
    if (!s_entities[idx].used) return false;
    *out = s_entities[idx];
    return true;
}

int rs485_entity_add(uint8_t slave, uint8_t fc, uint16_t reg, const char *name)
{
    if (slave == 0 || fc < 1 || fc > 4) return -1;

    // уже существует такой регистр — обновляем имя (если задано) и возвращаем индекс
    for (int i = 0; i < RS485_ENTITY_MAX; i++) {
        if (s_entities[i].used && s_entities[i].slave == slave &&
            s_entities[i].fc == fc && s_entities[i].reg == reg) {
            if (name && name[0]) {
                strncpy(s_entities[i].name, name, RS485_ENTITY_NAME_LEN - 1);
                s_entities[i].name[RS485_ENTITY_NAME_LEN - 1] = '\0';
                entities_save_to_nvs();
            }
            return i;
        }
    }

    // ищем свободный слот
    int free_idx = -1;
    for (int i = 0; i < RS485_ENTITY_MAX; i++) {
        if (!s_entities[i].used) { free_idx = i; break; }
    }
    if (free_idx < 0) {
        ESP_LOGW(TAG, "Modbus entity limit reached (%d)", RS485_ENTITY_MAX);
        return -1;
    }

    rs485_entity_t *e = &s_entities[free_idx];
    memset(e, 0, sizeof(*e));
    e->used = true;
    e->slave = slave;
    e->fc = fc;
    e->reg = reg;
    e->mqtt = false;
    if (name && name[0]) {
        strncpy(e->name, name, RS485_ENTITY_NAME_LEN - 1);
        e->name[RS485_ENTITY_NAME_LEN - 1] = '\0';
    }
    entities_save_to_nvs();
    ESP_LOGI(TAG, "Modbus entity added: #%d slave=%u fc=%u reg=%u",
             free_idx, slave, fc, reg);
    return free_idx;
}

bool rs485_entity_set_name(int idx, const char *name)
{
    if (idx < 0 || idx >= RS485_ENTITY_MAX || !s_entities[idx].used) return false;
    if (name) {
        strncpy(s_entities[idx].name, name, RS485_ENTITY_NAME_LEN - 1);
    } else {
        s_entities[idx].name[0] = '\0';
    }
    s_entities[idx].name[RS485_ENTITY_NAME_LEN - 1] = '\0';
    entities_save_to_nvs();
    return true;
}

bool rs485_entity_set_mqtt(int idx, bool en)
{
    if (idx < 0 || idx >= RS485_ENTITY_MAX || !s_entities[idx].used) return false;
    s_entities[idx].mqtt = en;
    entities_save_to_nvs();
    return true;
}

// Fix11: значок NET — публикация объекта в локальную сеть (соседи по mDNS)
bool rs485_entity_set_net(int idx, bool en)
{
    if (idx < 0 || idx >= RS485_ENTITY_MAX || !s_entities[idx].used) return false;
    s_entities[idx].net = en;
    entities_save_to_nvs();
    return true;
}

bool rs485_entity_delete(int idx)
{
    if (idx < 0 || idx >= RS485_ENTITY_MAX || !s_entities[idx].used) return false;
    // удаляем дискавери из HA (публикуем пустой config по адресу регистра)
    rs485_entity_t e = s_entities[idx];
    mqtt_manager_remove_modbus_discovery(&e);

    memset(&s_entities[idx], 0, sizeof(rs485_entity_t));
    entities_save_to_nvs();
    return true;
}

void rs485_entities_save(void) { entities_save_to_nvs(); }

// Fix10: принудительное сохранение конфигурации RS485 в NVS
// (кнопка «Сохранить всё» в веб-интерфейсе, POST /api/save_all)
void rs485_config_save(void) { save_config_to_nvs(); }

// =============================================================
// Fix14: ПОСТОЯННЫЙ ОПРОС — задания «Master Modbus» (несколько slave)
//        + все Modbus-объекты. Миграция со старой одиночной таблицы.
// =============================================================

// --- NVS: задания (blob "diag_tasks") + autostart (mbp_as) ---
static void diag_tasks_to_blob(uint8_t *buf, size_t *len)
{
    size_t off = 0;
    uint8_t n = 0;
    for (int i = 0; i < RS485_DIAG_MAX; i++) {
        if (!s_diag[i].cfg.slave || !s_diag[i].cfg.count) continue;
        n++;
    }
    buf[off++] = n;
    for (int i = 0; i < RS485_DIAG_MAX && off < *len; i++) {
        if (!s_diag[i].cfg.slave || !s_diag[i].cfg.count) continue;
        buf[off++] = s_diag[i].cfg.slave;
        buf[off++] = s_diag[i].cfg.fc;
        buf[off++] = (uint8_t)(s_diag[i].cfg.reg & 0xFF);
        buf[off++] = (uint8_t)(s_diag[i].cfg.reg >> 8);
        buf[off++] = (uint8_t)(s_diag[i].cfg.count & 0xFF);
        buf[off++] = (uint8_t)(s_diag[i].cfg.count >> 8);
        memcpy(buf + off, &s_diag[i].cfg.interval_ms, 4); off += 4;
        memcpy(buf + off, &s_diag[i].cfg.req, 4);         off += 4;
        memcpy(buf + off, &s_diag[i].cfg.resp, 4);        off += 4;
        memcpy(buf + off, &s_diag[i].cfg.err, 4);         off += 4;
        buf[off++] = s_diag[i].cfg.paused ? 1 : 0;
    }
    *len = off;
}

static void diag_tasks_from_blob(const uint8_t *buf, size_t len)
{
    memset(s_diag, 0, sizeof(s_diag));
    if (len < 1) return;
    size_t off = 0;
    uint8_t n = buf[off++];
    for (uint8_t k = 0; k < n && off + 22 <= len && k < RS485_DIAG_MAX; k++) {
        diag_full_t *t = &s_diag[k];
        t->cfg.slave = buf[off++];
        t->cfg.fc    = buf[off++];
        t->cfg.reg   = (uint16_t)(buf[off] | (buf[off + 1] << 8)); off += 2;
        t->cfg.count = (uint16_t)(buf[off] | (buf[off + 1] << 8)); off += 2;
        memcpy(&t->cfg.interval_ms, buf + off, 4); off += 4;
        memcpy(&t->cfg.req,         buf + off, 4); off += 4;
        memcpy(&t->cfg.resp,        buf + off, 4); off += 4;
        memcpy(&t->cfg.err,         buf + off, 4); off += 4;
        t->cfg.paused = (buf[off++] == 1);
        t->cfg.ok = false;
        t->cfg.last_ms = 0;
        if (t->cfg.fc < 1 || t->cfg.fc > 4 || t->cfg.count > RS485_DIAG_MAX_CNT) {
            memset(t, 0, sizeof(*t));
        }
    }
}

static void save_poll_cfg_to_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;
    uint8_t blob[1 + RS485_DIAG_MAX * 23];
    size_t len = sizeof(blob);
    diag_tasks_to_blob(blob, &len);
    nvs_set_blob(h, "diag_tasks", blob, len);
    nvs_set_u8(h, "mbp_as", s_poll_cfg.autostart ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
}

// Fix10: принудительное сохранение заданий постоянного опроса в NVS
void rs485_poll_cfg_save(void) { save_poll_cfg_to_nvs(); }

static void load_poll_cfg_from_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return;
    uint8_t u8 = 0;
    if (nvs_get_u8(h, "mbp_as", &u8) == ESP_OK) s_poll_cfg.autostart = (u8 == 1);

    // Fix14: задания (blob). Если blob нет — миграция со старой одиночной
    // таблицы (Fix8: mbp_sl/mbp_fc/mbp_reg/mbp_cnt/mbp_iv) -> задание №0.
    size_t len = 0;
    if (nvs_get_blob(h, "diag_tasks", NULL, &len) == ESP_OK && len >= 1) {
        uint8_t blob[1 + RS485_DIAG_MAX * 23];
        if (len > sizeof(blob)) len = sizeof(blob);
        if (nvs_get_blob(h, "diag_tasks", blob, &len) == ESP_OK) {
            diag_tasks_from_blob(blob, len);
            /* Fix16: страховка интервала после сбоя/неполного сохранения */
            for (int i = 0; i < RS485_DIAG_MAX; i++) {
                if (s_diag[i].cfg.slave && s_diag[i].cfg.count && s_diag[i].cfg.interval_ms < 100) {
                    s_diag[i].cfg.interval_ms = 1000;
                }
            }
            nvs_close(h);
            return;
        }
    }
    uint8_t u8v = 0; uint16_t u16v = 0; uint32_t u32v = 0;
    if (nvs_get_u8(h, "mbp_sl", &u8v) == ESP_OK && u8v > 0 &&
        nvs_get_u16(h, "mbp_cnt", &u16v) == ESP_OK && u16v > 0) {
        diag_full_t *t = &s_diag[0];
        memset(t, 0, sizeof(*t));
        t->cfg.slave = u8v;
        t->cfg.fc = 3;
        uint8_t fc8 = 0;
        if (nvs_get_u8(h, "mbp_fc", &fc8) == ESP_OK && fc8 >= 1 && fc8 <= 4) t->cfg.fc = fc8;
        nvs_get_u16(h, "mbp_reg", &t->cfg.reg);
        t->cfg.count = (u16v <= RS485_DIAG_MAX_CNT) ? u16v : RS485_DIAG_MAX_CNT;
        t->cfg.interval_ms = 1000;
        if (nvs_get_u32(h, "mbp_iv", &u32v) == ESP_OK && u32v >= 100) t->cfg.interval_ms = u32v;
        ESP_LOGI(TAG, "Migrated legacy poll table -> task 0: slave=%u fc=%u reg=%u count=%u",
                 t->cfg.slave, t->cfg.fc, t->cfg.reg, t->cfg.count);
    }
    nvs_close(h);
}

// --- Fix14: API заданий «Master Modbus» ---
int rs485_diag_count(void)
{
    int n = 0;
    for (int i = 0; i < RS485_DIAG_MAX; i++) {
        if (s_diag[i].cfg.slave && s_diag[i].cfg.count) n++;
    }
    return n;
}

int rs485_diag_add(uint8_t slave, uint8_t fc, uint16_t reg, uint16_t count, uint32_t interval_ms)
{
    if (!slave || fc < 1 || fc > 4 || !count) return -1;
    if (count > RS485_DIAG_MAX_CNT) count = RS485_DIAG_MAX_CNT;
    // дедуп: точно такой же диапазон уже есть — обновим параметры
    for (int i = 0; i < RS485_DIAG_MAX; i++) {
        if (s_diag[i].cfg.slave == slave && s_diag[i].cfg.fc == fc &&
            s_diag[i].cfg.reg == reg && s_diag[i].cfg.count == count) {
            if (interval_ms >= 100) s_diag[i].cfg.interval_ms = interval_ms;
            return i;
        }
    }
    for (int i = 0; i < RS485_DIAG_MAX; i++) {
        if (s_diag[i].cfg.slave && s_diag[i].cfg.count) continue;
        diag_full_t *t = &s_diag[i];
        memset(t, 0, sizeof(*t));
        t->cfg.slave = slave;
        t->cfg.fc = fc;
        t->cfg.reg = reg;
        t->cfg.count = count;
        t->cfg.interval_ms = (interval_ms >= 100) ? interval_ms : 1000;
        return i;
    }
    return -1;
}

bool rs485_diag_delete(int idx)
{
    if (idx < 0 || idx >= RS485_DIAG_MAX) return false;
    if (!s_diag[idx].cfg.slave && !s_diag[idx].cfg.count) return false;
    memset(&s_diag[idx], 0, sizeof(s_diag[idx]));
    return true;
}

bool rs485_diag_set_paused(int idx, bool paused)
{
    if (idx < 0 || idx >= RS485_DIAG_MAX) return false;
    if (!s_diag[idx].cfg.slave && !s_diag[idx].cfg.count) return false;
    s_diag[idx].cfg.paused = paused;
    return true;
}

void rs485_diag_clear(void)
{
    memset(s_diag, 0, sizeof(s_diag));
}

void rs485_diag_save(void) { save_poll_cfg_to_nvs(); }

int rs485_diag_get(int idx, rs485_diag_cfg_t *out, uint16_t *vals, int max_vals)
{
    if (idx < 0 || idx >= RS485_DIAG_MAX || !out) return -1;
    if (!s_diag[idx].cfg.slave && !s_diag[idx].cfg.count) return -1;
    *out = s_diag[idx].cfg;
    if (!vals || max_vals <= 0) return s_diag[idx].cfg.count;
    int n = (s_diag[idx].cfg.count < max_vals) ? s_diag[idx].cfg.count : max_vals;
    for (int i = 0; i < n; i++) vals[i] = s_diag[idx].values[i];
    return n;
}

// один цикл опроса: все задания «Master Modbus» + все объекты
// (+ публикация MQTT состояний объектов)
static void poll_cycle_once(void)
{
    // --- задания «Master Modbus» (несколько slave) ---
    for (int i = 0; i < RS485_DIAG_MAX; i++) {
        diag_full_t *t = &s_diag[i];
        if (!t->cfg.slave || !t->cfg.count || t->cfg.paused) continue;
        uint16_t vals[RS485_DIAG_MAX_CNT];
        t->cfg.req++;
        esp_err_t err = rs485_master_read(t->cfg.slave, t->cfg.fc,
                                          t->cfg.reg, t->cfg.count, vals);
        if (err == ESP_OK) {
            memcpy(t->values, vals, (size_t)t->cfg.count * sizeof(uint16_t));
            t->cfg.resp++;
            t->cfg.ok = true;
        } else {
            t->cfg.err++;
            t->cfg.ok = false;
        }
        t->cfg.last_ms = esp_timer_get_time() / 1000;
    }

    // --- Modbus-объекты (датчики «всегда онлайн») ---
    for (int i = 0; i < RS485_ENTITY_MAX; i++) {
        if (!s_entities[i].used) continue;
        uint16_t v = 0;
        esp_err_t err = rs485_master_read(s_entities[i].slave, s_entities[i].fc,
                                          s_entities[i].reg, 1, &v);
        if (err == ESP_OK) {
            s_entities[i].value = v;
            s_entities[i].ok = true;
            s_entities[i].last_ms = esp_timer_get_time() / 1000;
            if (s_entities[i].mqtt) {
                rs485_entity_t snapshot = s_entities[i];
                mqtt_manager_publish_modbus_state(&snapshot);
            }
        } else {
            s_entities[i].ok = false;
        }
    }
}

static void rs485_poll_task(void *arg)
{
    ESP_LOGI(TAG, "Polling started: interval=%u ms, tasks=%d, entities=%d",
             (unsigned)s_poll_cfg.interval_ms, rs485_diag_count(), rs485_entity_count());

    while (s_poll_cfg.running) {
        poll_cycle_once();

        // пауза по частоте опроса; дробим на шаги по 100 мс, чтобы СТОП срабатывал быстро
        uint32_t remain = s_poll_cfg.interval_ms ? s_poll_cfg.interval_ms : 1000u;
        while (s_poll_cfg.running && remain > 0) {
            uint32_t step = (remain > 100u) ? 100u : remain;
            vTaskDelay(pdMS_TO_TICKS(step));
            remain -= step;
        }
    }

    ESP_LOGI(TAG, "Polling stopped");
    s_poll_task_handle = NULL;
    vTaskDelete(NULL);
}

void rs485_poll_start(void)
{
    if (!s_initialized) {
        ESP_LOGW(TAG, "Poll start: RS485 not initialized");
        return;
    }
    if (s_config.proto != RS485_PROTO_MODBUS) {
        ESP_LOGW(TAG, "Poll start: need Modbus RTU proto");
        return;
    }
    if (s_config.mode != RS485_MODE_MASTER) {
        /* Fix8: в режиме Slave шиной управляет slave-задача — постоянный
           опрос конфликтовал бы с ней за UART. Переключите режим в Master. */
        ESP_LOGW(TAG, "Poll start: need MASTER mode (current: SLAVE)");
        return;
    }
    if (s_poll_task_handle) return;   // уже идёт

    /* Fix16: running ставим ДО создания задачи. Раньше флаг ставился после
       xTaskCreate — на двухъядерном ESP32-S3 новая задача успевала стартовать
       раньше и сразу выходила из цикла while(!running): опрос «стартовал»,
       но задача умирала, и после перезагрузки чтение не возобновлялось. */
    s_poll_cfg.running = true;
    if (xTaskCreate(rs485_poll_task, "rs485_poll", 4096, NULL, 3, &s_poll_task_handle) != pdTRUE) {
        ESP_LOGE(TAG, "Poll task create failed");
        s_poll_cfg.running = false;
        s_poll_task_handle = NULL;
        return;
    }
}

void rs485_poll_stop(void)
{
    s_poll_cfg.running = false;   // задача завершится сама (<= 100 мс)
}

bool rs485_poll_is_running(void)
{
    return s_poll_cfg.running && s_poll_task_handle != NULL;
}

void rs485_poll_apply(const rs485_poll_cfg_t *cfg, bool save_nvs)
{
    if (!cfg) return;
    s_poll_cfg.interval_ms = (cfg->interval_ms >= 100) ? cfg->interval_ms : 100;
    /* Fix15: autostart = «чтение было запущено». «Чтение» включает его,
       «СТОП» выключает; состояние пишется в NVS (save_nvs) и после
       перезагрузки восстанавливается «на свои места» — чтение продолжается,
       если было запущено, и остаётся остановленным, если остановлено. */
    s_poll_cfg.autostart = cfg->running;
    if (save_nvs) save_poll_cfg_to_nvs();

    if (cfg->running) {
        rs485_poll_start();
    } else {
        rs485_poll_stop();
    }
}

void rs485_poll_get_cfg(rs485_poll_cfg_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->interval_ms = s_poll_cfg.interval_ms;
    out->autostart = s_poll_cfg.autostart;
    out->running = rs485_poll_is_running();
}

// =============================================================
// Fix14: «Карта slave-регистров DM4» — записи значка RS485 (NVS blob)
// =============================================================
static void map_save_to_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_blob(h, "map_items", s_map, sizeof(s_map));
    nvs_commit(h);
    nvs_close(h);
}

static void map_load_from_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return;
    size_t len = sizeof(s_map);
    if (nvs_get_blob(h, "map_items", s_map, &len) != ESP_OK || len != sizeof(s_map)) {
        memset(s_map, 0, sizeof(s_map));
    }
    nvs_close(h);

    /* Записи удалённых типов объектов (каналы 0-10В, AIN, кнопки, 1-Wire)
       неактуальны на этой плате — удаляем из карты и NVS при запуске. */
    bool purged = false;
    for (int i = 0; i < RS485_MAP_MAX; i++) {
        if (s_map[i].kind != 0 && s_map[i].kind != RS485_MAP_KIND_GPIO) {
            memset(&s_map[i], 0, sizeof(s_map[i]));
            purged = true;
        }
    }
    if (purged) {
        map_save_to_nvs();
        ESP_LOGI(TAG, "Map: записи устаревших типов удалены — остались только реле 64..69");
    }
}

static bool map_same(const rs485_map_item_t *a, uint8_t kind, uint8_t index, uint8_t dev)
{
    return a->kind == kind && a->index == index && a->dev == dev;
}

bool rs485_map_add(uint8_t kind, uint8_t index, uint8_t dev)
{
    if (kind != RS485_MAP_KIND_GPIO) return false;   // только реле 1..6
    dev = 0;
    // уже есть — ничего не меняем
    for (int i = 0; i < RS485_MAP_MAX; i++) {
        if (map_same(&s_map[i], kind, index, dev)) return true;
    }
    // ищем свободный слот (kind==0)
    for (int i = 0; i < RS485_MAP_MAX; i++) {
        if (s_map[i].kind == 0) {
            s_map[i].kind = kind;
            s_map[i].index = index;
            s_map[i].dev = dev;
            map_save_to_nvs();
            return true;
        }
    }
    return false;
}

bool rs485_map_del(uint8_t kind, uint8_t index, uint8_t dev)
{
    if (kind != RS485_MAP_KIND_GPIO) return false;   // только реле 1..6
    dev = 0;
    bool removed = false;
    for (int i = 0; i < RS485_MAP_MAX; i++) {
        if (map_same(&s_map[i], kind, index, dev)) {
            memset(&s_map[i], 0, sizeof(s_map[i]));
            removed = true;
        }
    }
    if (removed) map_save_to_nvs();
    return removed;
}

int rs485_map_get(rs485_map_item_t *out, int max)
{
    if (!out || max <= 0) return 0;
    int n = 0;
    for (int i = 0; i < RS485_MAP_MAX && n < max; i++) {
        if (s_map[i].kind == 0) continue;
        out[n++] = s_map[i];
    }
    return n;
}

uint16_t rs485_map_addr(const rs485_map_item_t *it)
{
    if (!it) return 0;
    switch (it->kind) {
        case RS485_MAP_KIND_GPIO: return (uint16_t)(0x0040 + it->index);      // 64..69 (реле 1..6)
        default:                  return 0;
    }
}

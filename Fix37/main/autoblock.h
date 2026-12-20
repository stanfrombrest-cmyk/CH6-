// ============================================
// autoblock.h — Fix22: ПОЛЬЗОВАТЕЛЬСКИЕ ФУНКЦИОНАЛЬНЫЕ БЛОКИ (ФБ)
//
// Идея (UDFB, вдохновлено IEC 61131-3): часто используемая комбинация
// условий («температура > X И влажность < Y И время в диапазоне Z»)
// упаковывается в именованный блок с настраиваемыми условиями. Блок
// считает свой итоговый результат (ВЫПОЛНЕН / НЕ ВЫПОЛНЕН) и далее
// используется в правилах автоматизации как обычный источник КОГДА.
//
// Возможности (юзерфрендли):
//   - до 4 условий в блоке, каждое: Modbus-объект (RS485) / сетевой объект
//     (mDNS) / время суток
//     + любое из условий (Диапазон/Больше/Меньше/Равно/Вне диапазона/
//       Изменился на) с гистерезисом;
//   - логика между условиями: И (все) или ИЛИ (любое);
//   - «должно держаться N секунд» — защита от дребезга (условие должно
//     непрерывно выполняться N секунд, прежде чем блок станет ВЫПОЛНЕН);
//   - состояние блока видно в интерфейсе (выполнен/ждёт) и в правилах;
//   - хранение в NVS (namespace "automation", ключ "blocks_json").
//
// Блоки вычисляются в automation_process (каждые 500 мс), итог читается
// движком правил через autoblock_get_result().
// ============================================

#ifndef AUTOBLOCK_H
#define AUTOBLOCK_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "automation.h"   // sensor_type_t, condition_type_t, dm4_status_t

#ifdef __cplusplus
extern "C" {
#endif

#define MAX_AUTO_BLOCKS     6     // максимум функциональных блоков
#define MAX_BLOCK_PARAMS    4     // максимум условий в одном блоке

// Fix23: «ТОГДА» — действие блока при выполнении условий.
//   AUTOBLOCK_ACTION_NONE — действия нет: блок работает как раньше,
//   только источник КОГДА для правил.
//   0..4 — те же действия, что у веток правил (action_type_t из automation.h):
//   0=ВКЛ, 1=ВЫКЛ, 2=Яркость, 3=Переключить, 4=Импульс.
#define AUTOBLOCK_ACTION_NONE   (-1)

// Условие одного параметра блока
typedef struct {
    sensor_type_t    sensor_type;   // 3=Modbus-объект, 4=сетевой объект,
                                    // 6=время (Fix24/Fix30); блоки/кнопки/AIN внутри
                                    // блока не допускаются
    uint8_t          input_channel; // индекс Modbus-объекта (rs485_entity)
    char             net_id[AUT_ID_MAX];  // ID сетевого объекта для SENSOR_TYPE_NETOBJ
    condition_type_t condition_type;
    float            min_value;    // Fix30: для «Точного времени» — минута цели
    float            max_value;
    float            hysteresis;
    uint8_t          days_mask;    // Fix30: бит0=Пн..бит6=Вс; 0 = все дни (для времени)
    uint32_t         date_ymd;     // Fix30: YYYYMMDD для «Точного времени»; 0 = без даты
} autoblock_param_t;

// Функциональный блок
typedef struct {
    uint8_t  id;                     // стабильный ID (для API), индекс в массиве — позиция
    char     name[32];
    bool     enabled;                // выключенный блок всегда «НЕ ВЫПОЛНЕН»
    uint8_t  logic;                  // 0 = И (все условия), 1 = ИЛИ (любое условие)
    uint16_t min_on_s;               // условия должны держаться N секунд (0 = сразу)
    uint8_t  param_count;            // 1..MAX_BLOCK_PARAMS
    autoblock_param_t params[MAX_BLOCK_PARAMS];

    // Fix23: «ТОГДА» — что делать при выполнении условий (и снятии)
    int8_t   action_type;            // AUTOBLOCK_ACTION_NONE или 0..4 (ACTION_*)
    uint8_t  action_target;          // Fix29: 0=реле этого устройства (action_channel 0..5),
                                     //        1=сетевой объект (action_out_id)
    uint8_t  action_channel;         // выход 0..5 (реле 1..6), action_target = 0
    char     action_out_id[AUT_ID_MAX]; // Fix29: ID сетевого объекта (action_target=1)
    uint8_t  action_brightness;      // для действия «Яркость», %
    uint16_t action_pulse_ms;        // для действия «Импульс», мс (0 -> 10)
    uint8_t  action_off_behavior;     // 0 = при снятии условий выключить выход,
                                     // 1 = не трогать (для пары с обратным правилом/блоком)
} autoblock_t;

// Состояние блока (для UI/отладки)
typedef struct {
    bool     result;                 // итог блока (ВЫПОЛНЕН)
    bool     param_met[MAX_BLOCK_PARAMS];
    float    reading[MAX_BLOCK_PARAMS];  // последнее значение источника условия
    float    prev_reading[MAX_BLOCK_PARAMS]; // предыдущее показание (CONDITION_DELTA)
    bool     prev_valid[MAX_BLOCK_PARAMS];
    bool     on_timer_running;       // ждём min_on_s
    uint32_t on_timer_start;
    // Fix23: состояние действия «ТОГДА»
    bool     action_active;          // действие блока применено (выход включён блоком)
    bool     pulse_pending;          // идёт импульс блока (гаснет по своему таймеру)
} autoblock_state_t;

void autoblock_init(void);
// Тик вычисления блоков — вызывается из automation_process (каждые 500 мс)
void autoblock_process(void);

uint8_t autoblock_get_count(void);
bool    autoblock_get(uint8_t idx, autoblock_t *out);
bool    autoblock_get_state(uint8_t idx, autoblock_state_t *out);
// Итог блока для движка правил (выключенный/несуществующий блок -> false)
bool    autoblock_get_result(uint8_t idx);

bool    autoblock_add(const autoblock_t *b, uint8_t *new_idx);
bool    autoblock_update(uint8_t idx, const autoblock_t *b);
bool    autoblock_delete(uint8_t idx);

// Fix22: принудительно сохранить блоки в NVS (кнопка «Сохранить всё»)
void    autoblock_save_all(void);

#ifdef __cplusplus
}
#endif
#endif // AUTOBLOCK_H

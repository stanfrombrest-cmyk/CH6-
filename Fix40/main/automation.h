#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "webserver.h"

#define MAX_AUTOMATION_RULES 8

// Fix29: максимальная длина ID сетевого объекта (hostname до 63 + ':' + вид + индекс).
// В том числе удлинён net_id ветки (52 -> 84): датчики/объекты соседей
// (например DM4) могут иметь длинные ID (ow-датчики, hostname).
#define AUT_ID_MAX  84

// Fix29: цель действия «ТО» ветки
//   0 — реле этого устройства (output_channel 0..5, как во всех прежних
//       версиях — старые правила совместимы без изменений);
//   1 — сетевой объект (out_id, например "dm4-85e180:gpi0"); команда
//       выполняется по сети у устройства-владельца (HTTP /api/net/cmd),
//       свои NET-объекты — локально (очередь net_sync).
typedef enum {
    TARGET_LOCAL = 0,
    TARGET_NET   = 1
} branch_target_t;

// Fix13: правило = набор пар «ЕСЛИ (условие) → ТО (действие)».
// Первая пара (ветка 0) — основная, кнопкой «+» в интерфейсе добавляются
// ещё пары (до MAX_RULE_BRANCHES). Каждая ветка отслеживается независимо:
// при переходе своего условия из false в true ветка выполняет своё действие.
#define MAX_RULE_BRANCHES 4

// Тип источника правила
// Модули, которых нет на плате Waveshare ESP32-S3-Relay-6CH, удалены:
// аналоговый вход (MOTION=0), температура 1-Wire (TEMPERATURE=1) и
// кнопки (BUTTON=2). Числовые значения оставшихся типов сохранены —
// правила из NVS старой прошивки остаются совместимы (ветки с типами
// 0..2 при загрузке пропускаются).
// Fix11: SENSOR_TYPE_NETOBJ — триггер по сетевому объекту (свои NET-объекты
//        и объекты соседних устройств, полученные через mDNS).
//        Ветка хранит ID объекта (branch.net_id), например "dm4-a1b2c3:ain0".
// Fix22: SENSOR_TYPE_BLOCK — триггер по пользовательскому функциональному
//        блоку (autoblock.h). Ветка хранит индекс блока (input_channel):
//        блок считает своё итоговое условие, правило реагирует на него как
//        на обычный источник. condition_type: 0 = «Блок выполнен»,
//        1 = «Блок не выполнен».
// Fix24: SENSOR_TYPE_TIME — триггер «Время» (как в DM4). В ветке хранится
//        диапазон в минутах от 00:00 (min_value/max_value, формат системы
//        — местное время по часовому поясу из «Системы»). Диапазон может
//        переходить через полночь (например 22:00..06:00). condition_type:
//        0 = «Между [от..до] (таймер)», 1 = «После (больше)»,
//        2 = «До (меньше)», 6 = «Точное время» (Fix30: как в DM4 Fix27).
// Fix30: у триггера «Время» можно выбрать дни недели (branch.days_mask:
//        бит0=Пн … бит6=Вс; 0 = все дни) и дату (branch.date_ymd, формат
//        YYYYMMDD; 0 = без даты) — как в DM4 Fix27.
typedef enum {
    SENSOR_TYPE_MODBUS = 3,        // триггер — Modbus-объект (RS485)
    SENSOR_TYPE_NETOBJ = 4,        // триггер — сетевой объект (mDNS)
    SENSOR_TYPE_BLOCK = 5,         // триггер — функциональный блок
    SENSOR_TYPE_TIME = 6           // триггер — время суток (минуты от 00:00)
} sensor_type_t;

// Типы условий (для аналоговых источников)
typedef enum {
    CONDITION_RANGE = 0,           // в диапазоне [min..max]
    CONDITION_GREATER = 1,
    CONDITION_LESS = 2,
    CONDITION_EQUAL = 3,
    CONDITION_OUT_RANGE = 4,       // ВНЕ диапазона [min..max]
    CONDITION_DELTA = 5,           // изменился на >= min_value
    CONDITION_EXACT_TIME = 6       // Fix30: «Точное время» (только для SENSOR_TYPE_TIME):
                                   // условие выполнено в течение минуты min_value
} condition_type_t;

typedef enum {
    ACTION_TURN_ON = 0,
    ACTION_TURN_OFF = 1,
    ACTION_SET_BRIGHTNESS = 2,
    ACTION_TOGGLE = 3,             // переключить выход
    ACTION_PULSE = 4               // Fix15: импульс — включить на pulse_ms, затем выключить
} action_type_t;

/* Fix15: длительность импульса по умолчанию (если pulse_ms = 0 — старые
   правила/не задано). Задаётся в форме правила при выборе действия «Импульс». */
#define AUTOMATION_PULSE_DEFAULT_MS 10

// Fix13: поведение ветки при СНЯТИИ её условия:
//   0 — выключить выход ветки (старое поведение «если-то-иначе»);
//   1 — ничего не делать (правило только включает; выключает обратное правило).
// Раньше выключение выполнялось всегда — взаимные правила («присутствие=1 → ВКЛ»
// и «присутствие=0 → ВЫКЛ») конфликтовали: результат зависел от порядка
// обработки правил и свет «сам» включался/выключался.
typedef enum {
    RULE_OFF_TURN_OFF = 0,         // при снятии условия выключить выход ветки
    RULE_OFF_NOTHING  = 1          // при снятии условия не трогать выход
} rule_off_behavior_t;

// Fix13: одна пара «ЕСЛИ → ТО»
typedef struct {
    sensor_type_t sensor_type;
    uint8_t  input_channel;        // индекс Modbus-объекта (rs485_entity) для SENSOR_TYPE_MODBUS;
                                   // индекс функционального блока для SENSOR_TYPE_BLOCK
    char     net_id[AUT_ID_MAX];   // Fix11/Fix29: ID сетевого объекта для SENSOR_TYPE_NETOBJ
    condition_type_t condition_type;
    float    min_value;
    float    max_value;
    float    hysteresis;           // гистерезис условия (для стабильности порогов)
    uint8_t  target_kind;          // Fix29: branch_target_t — куда идёт действие «ТО»
    uint8_t  output_channel;       // реле 0..5 (реле 1..6), target 0
    char     out_id[AUT_ID_MAX];   // Fix29: ID сетевого объекта для target 1
    action_type_t action;
    uint8_t  brightness;           // для ACTION_SET_BRIGHTNESS
    uint16_t pulse_ms;             // Fix15: длительность импульса для ACTION_PULSE (мс)
    uint8_t  off_behavior;         // rule_off_behavior_t (0/1) — для ACTION_PULSE не используется
    uint8_t  days_mask;            // Fix30: бит0=Пн..бит6=Вс; 0 = все дни (для триггера «Время»)
    uint32_t date_ymd;             // Fix30: YYYYMMDD для «Точного времени»; 0 = без даты
} automation_branch_t;

typedef struct {
    uint8_t  id;
    char     name[32];
    bool     enabled;
    bool     resume_state;
    uint16_t off_delay;            // задержка ВЫКЛЮЧЕНИЯ, с (0 = сразу), общая для веток
    uint16_t on_delay;             // задержка ВКЛЮЧЕНИЯ действия, с (0 = сразу), общая для веток
    uint8_t  branch_count;         // 1..MAX_RULE_BRANCHES (Fix13)
    automation_branch_t branches[MAX_RULE_BRANCHES];
} automation_rule_t;

typedef struct {
    // агрегаты по всем веткам — для HA (binary_sensor), Modbus-регистров и UI
    bool     condition_met;        // ЛЮБАЯ ветка в состоянии «условие выполнено»
    bool     output_active;        // ЛЮБОЙ выход веток активен
    float    last_reading;         // последнее значение источника ветки 0 (для HA sensor)

    // per-branch состояние
    bool     branch_met[MAX_RULE_BRANCHES];
    bool     branch_active[MAX_RULE_BRANCHES];  // действие ветки применено (выход включён ею)
    float    reading[MAX_RULE_BRANCHES];        // последнее значение источника ветки
    float    prev_reading[MAX_RULE_BRANCHES];   // предыдущее показание (CONDITION_DELTA)
    bool     prev_valid[MAX_RULE_BRANCHES];
    bool     pending_action[MAX_RULE_BRANCHES]; // условие выполнено, ждём on_delay
    bool     on_timer_running[MAX_RULE_BRANCHES];
    uint32_t on_timer_start[MAX_RULE_BRANCHES];
    bool     off_timer_running[MAX_RULE_BRANCHES];
    uint32_t off_timer_start[MAX_RULE_BRANCHES];
} automation_state_t;

void automation_set_status_ptr(dm4_status_t *status);
void automation_init(void);
bool automation_process(void);
uint8_t automation_get_rule_count(void);
bool automation_get_rule(uint8_t id, automation_rule_t *rule);
bool automation_add_rule(const automation_rule_t *rule, uint8_t *new_id);
bool automation_update_rule(uint8_t id, const automation_rule_t *rule);
bool automation_delete_rule(uint8_t id);
bool automation_get_state(uint8_t id, automation_state_t *state);

// Fix11: имя сетевого объекта для отображения в списке правил.
// Возвращает true, если объект найден (свой NET-объект или чужой),
// и копирует его имя в out (до out_len символов).
bool automation_netobj_name(const char *id, char *out, size_t out_len);

// Fix10: принудительно записать все правила в NVS (кнопка «Сохранить всё»)
void automation_save_all(void);

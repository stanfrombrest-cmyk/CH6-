#ifndef MQTT_MANAGER_H
#define MQTT_MANAGER_H

#include <stdbool.h>
#include <stdint.h>
#include "webserver.h"
#include "automation.h"   // для automation_rule_t, automation_state_t
#include "rs485_manager.h" // Fix8: rs485_entity_t для публикации Modbus-объектов

typedef struct {
    bool    enabled;
    char    host[64];
    uint16_t port;
    char    user[32];
    char    pass[64];
    char    device_name[32];
    char    prefix[32];        // префикс автодискавери Home Assistant ("homeassistant")
} mqtt_settings_t;

void mqtt_manager_init(const char *mac_str);
void mqtt_manager_start(dm4_status_t *status);
void mqtt_manager_stop(void);
void mqtt_manager_apply_settings(const mqtt_settings_t *settings);
void mqtt_manager_get_settings(mqtt_settings_t *settings);
void mqtt_manager_publish_status(const dm4_status_t *status);
bool mqtt_manager_is_enabled(void);
bool mqtt_manager_is_connected(void);

// device_id (dm4_<mac>) — для превью топиков в интерфейсе
const char *mqtt_manager_get_device_id(void);

// Discovery конкретного реле (иконка MQTT на вкладке «Выходы»)
void mqtt_manager_publish_gpio_discovery(int idx);
void mqtt_manager_remove_gpio_discovery(int idx);
void mqtt_manager_publish_gpio_state(int idx);

// Modbus-объекты RS485 — sensor в HA (unique_id по slave/fc/reg — стабилен при ребуте)
void mqtt_manager_publish_modbus_discovery(const rs485_entity_t *e);
void mqtt_manager_remove_modbus_discovery(const rs485_entity_t *e);
void mqtt_manager_publish_modbus_state(const rs485_entity_t *e);

// Полная переопубликация discovery (после смены префикса/флагов)
void mqtt_manager_refresh_discovery(void);

// Функции для автоматизации
void mqtt_manager_publish_automation(const automation_rule_t *rule, const automation_state_t *state);
void mqtt_manager_publish_automation_state(const automation_rule_t *rule, const automation_state_t *state);
void mqtt_manager_remove_automation(const automation_rule_t *rule);

#endif

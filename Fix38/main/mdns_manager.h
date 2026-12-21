#ifndef MDNS_MANAGER_H
#define MDNS_MANAGER_H

// Fix11: mDNS — обнаружение устройства в локальной сети (вкладка "mDNS").
// Реклама хоста <hostname>.local и сервисов:
//   _http._tcp    порт 80    — веб-интерфейс устройства
//   _kincony._tcp порт 80    — все контроллеры KinCony с этой прошивкой;
//                                именно по этому сервису вкладка "mDNS" ищет
//                                соседние устройства (сейчас показывает список,
//                                в будущих версиях — обмен объектами между
//                                устройствами: выходы/датчики одного DM4 будут
//                                видны на другом).
// Конфиг хранится в NVS namespace "mdns": en (u8), host (str), inst (str).
// Изменения применяются сразу (без перезагрузки): mdns_free() + повторный
// mdns_init() + перерегистрация сервисов.

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "cJSON.h"

#define MDNS_HOST_MAX_LEN    64   // DNS-метка: до 63 символов + '\0'
#define MDNS_INSTANCE_MAX_LEN 32  // имя устройства в списке поиска

typedef struct {
    bool enabled;                    // служба включена
    char hostname[MDNS_HOST_MAX_LEN];  // адрес устройства: http://<hostname>.local
    char instance[MDNS_INSTANCE_MAX_LEN]; // имя в списке устройств (instance name)
} mdns_cfg_t;

// Загрузка конфига из NVS; если включён — запуск службы.
// Вызывать из app_main после webserver_start() (реклама порта 80).
void mdns_manager_init(void);

bool mdns_manager_is_running(void);   // служба сейчас работает
bool mdns_manager_is_enabled(void);   // включена в настройках

// Текущий конфиг (включая значения по умолчанию из MAC)
void mdns_manager_get_cfg(mdns_cfg_t *out);

// Проверка имени хоста: 0 = корректно, иначе код ошибки:
// 1 = пусто, 2 = длина, 3 = недопустимые символы, 4 = начинается/заканчивается дефисом
int mdns_manager_hostname_check(const char *host);

// Применить конфиг: сохранить в NVS и немедленно применить (старт/стоп/переименование).
// hostname перед применением валидируется (см. mdns_manager_hostname_check).
esp_err_t mdns_manager_apply(const mdns_cfg_t *cfg);

// Поиск устройств KinCony в локальной сети (mdns_query_ptr "_kincony._tcp").
// Возвращает cJSON-массив (heap) или NULL; объекты:
//   {instance, hostname, ip, port, type, fw, self}
// Вызывающий обязан вызвать cJSON_Delete(). Блокирует на ~2.5 с (таймаут запроса).
cJSON *mdns_manager_discover(void);

#endif // MDNS_MANAGER_H

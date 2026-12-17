#include "mqtt_manager.h"
#include "esp_log.h"
#include "esp_event.h"         // Fix15: подписка на IP-события
#include "esp_netif.h"          // Fix15: IP_EVENT_STA_GOT_IP / IP_EVENT_ETH_GOT_IP
#include "esp_timer.h"          // Fix15: троттлинг логов
#include "wifi_manager.h"       // Fix15: проверка IP Wi-Fi
#include "mqtt_client.h"
#include "nvs.h"
#include "cJSON.h"
#include "modules.h"
#include "gpio_outputs.h"      // switch/light для 6 реле
#include "net_sync.h"          // Fix35: чистка net-сущностей из HA (чужие объекты)
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <strings.h>
#include <ctype.h>

static const char *TAG = "MQTT_MANAGER";

static char s_device_id[32] = "dm4_unknown";
static mqtt_settings_t s_settings = {
    .enabled = false,
    .host = "192.168.1.2",
    .port = 1883,
    .user = "",
    .pass = "",
    .device_name = "DM4",
    .prefix = "homeassistant"
};

static esp_mqtt_client_handle_t s_client = NULL;
static dm4_status_t *s_status = NULL;

/* HOTFIX: состояние подключения отслеживаем сами, по событиям.
   esp_mqtt_client_is_connected() в ESP-IDF v6 недоступна. */
static volatile bool s_mqtt_connected = false;

/* ==============================================================
   Fix20: ТРАНСПОРТ ПУБЛИКАЦИЙ ВЕРНУТ К СХЕМЕ Fix14 (проверена на
   железе: MQTT работает в обе стороны — switch, ползунок, кнопки).

   История: Fix15 заменил синхронный esp_mqtt_client_publish на
   esp_mqtt_client_enqueue (неблокирующая постановка в outbox).
   Но задача MQTT-клиента разбирает outbox МЕДЛЕННО (~10 сообщ/с),
   а всплески генерят больше: периодический снимок состояний,
   RS485-объекты на каждом опросе, discovery ~40 конфигов при
   (ре)подключении. Outbox переполняется, QoS0-сообщения
   ОТБРАСЫВАЮТСЯ (MQTT_EVENT_DELETED), подтверждения каналов
   запаздывают на глаза — «switch живёт своей жизнью», события
   кнопок пропадают. Кэш «последнего значения» и session_present-
   логика Fix19 маскировали проблему, но не решали её.

   Решение (как в Fix14): esp_mqtt_client_publish пишет в сокет
   СИНХРОННО из вызывающей задачи — сообщение уходит немедленно,
   outbox не растёт, задержка публикации в локальной сети —
   единицы миллисекунд. Все «живые» состояния — QoS0, discovery/
   конфиги — QoS1 + retain, discovery переопубликуется при КАЖДОМ
   CONNECTED (как в Fix14).

   Из Fix15/17/19 сохранены (на транспорт не влияют, но полезны):
   - старт клиента только после получения IP (Ethernet/Wi-Fi);
   - лог обрыва/ошибки не чаще 1 раза в минуту, esp_log_level_set
     глушит встроенные ошибки esp-mqtt, reconnect раз в 30 с;
   - s_mqtt_connected точен только по CONNECTED/DISCONNECTED;
   - мгновенный «авторитетный» отклик каналов ПО ЦЕЛИ (Fix17);
   - фильтр фейда в периодическом снимке (Fix16/17);
   - топик кнопок в снимке совпадает с discovery (Fix19).
   ============================================================== */
static bool s_ip_handlers_registered = false;

// Есть ли валидный IP (Wi-Fi)
static bool mqtt_ip_available(void)
{
    const char *ip;
    if (wifi_is_connected()) {
        ip = wifi_get_ip();
        if (ip && ip[0] && strcmp(ip, "0.0.0.0") != 0) return true;
    }
    return false;
}

// Лог обрыва/ошибки соединения — не чаще 1 раза в минуту
static void mqtt_log_throttled(const char *msg)
{
    static int64_t s_last_warn_us = -1;
    int64_t now = esp_timer_get_time();
    if (s_last_warn_us >= 0 && (now - s_last_warn_us) < 60000000LL) return;
    s_last_warn_us = now;
    ESP_LOGW(TAG, "%s", msg);
}

/* Fix20: публикация — СИНХРОННАЯ (esp_mqtt_client_publish), как в Fix14:
   пакет сразу уходит в сокет из вызывающей задачи, outbox не растёт,
   ничего не отбрасывается. qos/retain передаются как есть.
   Параметр store — рудимент сигнатуры Fix18/19, на транспорт больше
   не влияет (оставлен, чтобы не трогать все места вызова).

   Fix34: пока клиент НЕ подключён (старт после перезагрузки, коннект к
   недоступному брокеру), публикация полностью пропускается — раньше здесь
   происходила главная причина «тормозов после перезагрузки»: задача esp-mqtt
   держит внутренний api_lock ВСЁ время блокирующего esp_transport_connect
   (DNS + TCP до брокера, до network_timeout_ms ~ 10 с), а
   esp_mqtt_client_publish() из задачи httpd / status_update ждёт этот же
   лок. Нажатие выхода, которое публикует состояние в MQTT, замирало на
   несколько секунд ровно до момента подключения MQTT. Теперь при
   !s_mqtt_connected мы вообще не заходим в esp-mqtt API: публикация
   мгновенно пропускается, состояние HA всё равно обновится периодическим
   снимком после подключения (publish_status) и переопубликованием discovery
   по событию CONNECTED. */
static int mqtt_pub_impl(const char *topic, const char *data, int qos, int retain, bool store)
{
    (void)store;
    if (!s_client || !topic || !data) return -1;
    if (!s_mqtt_connected) return -1;   /* Fix34: не берём api_lock, пока esp-mqtt коннектится */
    return esp_mqtt_client_publish(s_client, topic, data, 0, qos, retain);
}

// Обычная публикация (сигнатура сохранена для мест вызова)
static int mqtt_pub(const char *topic, const char *data, int qos, int retain, bool store)
{
    return mqtt_pub_impl(topic, data, qos, retain, store);
}

// «Принудительная» публикация: тот же синхронный транспорт, без кэша
// (кэша больше нет — события кнопок и снимок состояний при CONNECTED
// всегда уходят целиком; повтор того же события кнопки — это два РАЗНЫХ
// события, и оба доезжают)
static int mqtt_pub_force(const char *topic, const char *data, int qos, int retain, bool store)
{
    return mqtt_pub_impl(topic, data, qos, retain, store);
}

static void mqtt_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data);

// Создание и запуск клиента (старт по IP-событию или по настройкам)
static void mqtt_client_start_locked(void)
{
    if (s_client) return;

    char uri[128];
    snprintf(uri, sizeof(uri), "mqtt://%s:%d", s_settings.host, s_settings.port);

    esp_mqtt_client_config_t mqtt_cfg = {
        /* Fix32: стек задачи esp-mqtt задан явно (дефолт ~6144). В этой
           задаче при (ре)подключении выполняется publish_discovery() —
           с объектами соседа в таблице дефолтного стека могло не хватать,
           как это случилось в задаче status_update. */
        .task.stack_size = 8192,
        .broker.address.uri = uri,
        .credentials.username = (s_settings.user[0] != '\0') ? s_settings.user : NULL,
        .credentials.authentication.password = (s_settings.pass[0] != '\0') ? s_settings.pass : NULL,
        /* Fix15: при недоступном брокере — переподключение раз в 30 с
           (по умолчанию esp-mqtt стучался каждые 10 с и тормозил устройство)
           Fix23: поле перенесено из .session в .network — так объявлено
           в актуальном esp-mqtt (session.* — устаревшее расположение)
           Fix33: 30 с — слишком долго для локальной сети: при падении
           брокера MQTT пропадал до полуминуты. 5 с — быстро восстанавливается
           (это неблокирующая внутренняя задача esp-mqtt, устройство
           не тормозит), а шум IDF-тегов заглушён ниже. */
        .network.reconnect_timeout_ms = 5000,
    };

    s_client = esp_mqtt_client_init(&mqtt_cfg);
    if (!s_client) {
        ESP_LOGE(TAG, "Failed to init MQTT client");
        return;
    }

    esp_mqtt_client_register_event(s_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(s_client);
    ESP_LOGI(TAG, "MQTT client started to %s:%d", s_settings.host, s_settings.port);
}

// Fix15: IP получен (Ethernet или Wi-Fi) — запускаем клиента, если включён
static void mqtt_ip_event_handler(void *arg, esp_event_base_t base,
                                  int32_t id, void *data)
{
    (void)arg; (void)base; (void)id; (void)data;
    if (!s_settings.enabled || s_client) return;
    ESP_LOGI(TAG, "Получен IP — запуск MQTT");
    mqtt_client_start_locked();
}

// ==============================
// Helpers
// ==============================
static const char *ha_prefix(void)
{
    return (s_settings.prefix[0] != '\0') ? s_settings.prefix : "homeassistant";
}

// Имя кнопки -> безопасное имя для MQTT-топика (без '/' '+' '#')
static void sanitize_topic_name(const char *in, char *out, size_t out_size)
{
    size_t j = 0;
    for (size_t i = 0; in && in[i] && j < out_size - 1; i++) {
        unsigned char c = (unsigned char)in[i];
        if (c >= 'A' && c <= 'Z') c = (unsigned char)(c - 'A' + 'a');
        if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
            c == '_' || c == '-' || c >= 0x80) {
            out[j++] = (char)c;
        } else {
            out[j++] = '_';
        }
    }
    out[j] = '\0';
}

// ==============================
// NVS helpers
// ==============================
static void load_settings(void)
{
    nvs_handle_t handle;
    if (nvs_open("mqtt", NVS_READONLY, &handle) != ESP_OK) return;

    uint8_t enabled = 0;
    if (nvs_get_u8(handle, "enabled", &enabled) == ESP_OK) {
        s_settings.enabled = (enabled == 1);
    }

    size_t len = sizeof(s_settings.host);
    if (nvs_get_str(handle, "host", s_settings.host, &len) != ESP_OK) {
        strcpy(s_settings.host, "192.168.1.2");
    }

    uint16_t port = 1883;
    if (nvs_get_u16(handle, "port", &port) == ESP_OK) {
        s_settings.port = port;
    }

    len = sizeof(s_settings.user);
    if (nvs_get_str(handle, "user", s_settings.user, &len) != ESP_OK) {
        s_settings.user[0] = '\0';
    }

    len = sizeof(s_settings.pass);
    if (nvs_get_str(handle, "pass", s_settings.pass, &len) != ESP_OK) {
        s_settings.pass[0] = '\0';
    }

    len = sizeof(s_settings.device_name);
    if (nvs_get_str(handle, "device_name", s_settings.device_name, &len) != ESP_OK) {
        strcpy(s_settings.device_name, "DM4");
    }

    len = sizeof(s_settings.prefix);
    if (nvs_get_str(handle, "prefix", s_settings.prefix, &len) != ESP_OK) {
        strcpy(s_settings.prefix, "homeassistant");
    }

    nvs_close(handle);
}

static void save_settings(const mqtt_settings_t *settings)
{
    nvs_handle_t handle;
    if (nvs_open("mqtt", NVS_READWRITE, &handle) != ESP_OK) return;

    nvs_set_u8(handle, "enabled", settings->enabled ? 1 : 0);
    nvs_set_str(handle, "host", settings->host);
    nvs_set_u16(handle, "port", settings->port);
    nvs_set_str(handle, "user", settings->user);
    nvs_set_str(handle, "pass", settings->pass);
    nvs_set_str(handle, "device_name", settings->device_name);
    nvs_set_str(handle, "prefix", settings->prefix);
    nvs_commit(handle);
    nvs_close(handle);

    s_settings = *settings;
}

// ==============================
// Device ID generation
// ==============================
static void generate_device_id(const char *mac_str)
{
    char tmp[13] = {0};
    size_t j = 0;
    for (size_t i = 0; mac_str[i] && j < sizeof(tmp) - 1; i++) {
        if (mac_str[i] != ':' && mac_str[i] != ' ') {
            tmp[j++] = (char)tolower((unsigned char)mac_str[i]);
        }
    }
    tmp[j] = '\0';
    snprintf(s_device_id, sizeof(s_device_id), "dm4_%s", tmp);
}

// ==============================
// Общая "шапка" discovery (device)
// ==============================
static void add_device_block(cJSON *root)
{
    cJSON *dev = cJSON_CreateObject();
    cJSON_AddStringToObject(dev, "identifiers", s_device_id);
    cJSON_AddStringToObject(dev, "name", s_settings.device_name);
    cJSON_AddStringToObject(dev, "manufacturer", "KinCony");
    cJSON_AddStringToObject(dev, "model", "DM4");
    cJSON_AddItemToObject(root, "device", dev);
}

static void publish_retained_json(const char *topic, cJSON *root)
{
    char *json = cJSON_Print(root);
    if (json) {
        mqtt_pub(topic, json, 1, 1, true);   /* retain */
        free(json);
    }
}

void mqtt_manager_publish_gpio_discovery(int idx);
void mqtt_manager_remove_gpio_discovery(int idx);

// ==============================
// Fix35: ЧИСТКА net-сущностей из Home Assistant.
//
// История: до Fix34 discovery включал switch'и СЕТЕВЫХ объектов
// (net_sw_publish_one, темы net_<hostname>_<kind><idx>) — в HA появлялись
// дубли одних и тех же выходов: свой switch устройства-владельца и второй
// switch от соседа, получившего объект по net. Требование (Fix34/Fix35):
// по MQTT чужие выходы НЕ публикуются — сущность в HA создаёт только
// устройство, на котором выход физически присутствует.
//
// Прошивка продолжает ЧИСТИТЬ брокер: для каждого известного ЧУЖОГО
// ch/gpi-объекта публикуется ПУСТОЙ retained-payload в его старый
// config-топик — Home Assistant сама удаляет сущность с пустым retained
// config. Так вычищаются и следы СТАРЫХ прошивок: retained-конфиги живут
// на брокере и после обновления устройства. Управление чужими выходами
// из веб-интерфейса и автоматизации работает как раньше (HTTP /api/net/cmd).
// ==============================
#define NET_SW_MAX 24   // сколько чужих ch/gpi объектов отслеживаем для чистки
typedef struct {
    bool used;
    char id[NET_OBJ_ID_MAX];   // "<hostname>:ch<idx>" / "<hostname>:gpi<idx>" (как в net_sync)
} net_sw_t;
static net_sw_t s_net_sw[NET_SW_MAX];

// Удалить сущность чужого объекта из HA: пустой retained в config-топик
// (HA удаляет сущность с пустым config) + снять подписку на set-топик.
static void net_sw_remove_one(const char *id)
{
    if (!s_client) return;
    char tmp[NET_OBJ_ID_MAX];
    strncpy(tmp, id, sizeof(tmp) - 1);
    tmp[sizeof(tmp) - 1] = '\0';
    char *colon = strchr(tmp, ':');
    if (!colon) return;
    char cfg[224], cmd[224];
    snprintf(cfg, sizeof(cfg), "%s/switch/%s/net_%s_%s/config", ha_prefix(), s_device_id, tmp, colon + 1);
    snprintf(cmd, sizeof(cmd), "%s/switch/%s/net_%s_%s/set",   ha_prefix(), s_device_id, tmp, colon + 1);
    mqtt_pub(cfg, "", 1, 1, true);   // пустой retained удаляет сущность из HA
    esp_mqtt_client_unsubscribe(s_client, cmd);
}

/* Fix35: чистка net-сущностей. Вызывается из publish_discovery() (при
   (ре)подключении) и из publish_status (каждые ~2 с). Таблица s_net_sw
   запоминает, какие объекты уже вычищены в этой сессии, чтобы не слать
   пустые retained-сообщения каждый тик; новые чужие объекты (в т.ч. после
   смены имени соседа) вычищаются при появлении. */
static void mqtt_manager_publish_net_objects(void)
{
    if (!s_client || !s_mqtt_connected) return;

    bool keep[NET_SW_MAX] = {false};

    int total = net_sync_total();
    for (int i = 0; i < total; i++) {
        net_object_t o;
        if (!net_sync_get(i, &o)) break;
        if (o.local) continue;                        // свои объекты публикует сам владелец
        if (o.kind != NET_T_CH && o.kind != NET_T_GPIO) continue;

        int slot = -1;
        for (int k = 0; k < NET_SW_MAX; k++) {
            if (s_net_sw[k].used && strcmp(s_net_sw[k].id, o.id) == 0) { slot = k; break; }
        }
        if (slot < 0) {
            // чужой объект ещё не вычищен в этой сессии — удалить сущность из HA
            for (int k = 0; k < NET_SW_MAX; k++) {
                if (!s_net_sw[k].used) { slot = k; break; }
            }
            if (slot < 0) continue;   // таблица полна — пропускаем (чистка уже была)
            memset(&s_net_sw[slot], 0, sizeof(s_net_sw[slot]));
            s_net_sw[slot].used = true;
            strncpy(s_net_sw[slot].id, o.id, sizeof(s_net_sw[slot].id) - 1);
            net_sw_remove_one(o.id);
            ESP_LOGI(TAG, "NET: сущность соседа %s удалена из Home Assistant (net-объекты в MQTT не публикуются)", o.id);
        }
        keep[slot] = true;
    }

    // объекты, которых больше нет у соседей — слот освобождается
    for (int k = 0; k < NET_SW_MAX; k++) {
        if (s_net_sw[k].used && !keep[k]) {
            memset(&s_net_sw[k], 0, sizeof(s_net_sw[k]));
        }
    }
}

// ==============================
// Discovery всех сущностей (по флагам иконок MQTT)
// ==============================
static void publish_discovery(void)
{
    if (!s_client) return;

    // ---- Modbus-объекты RS485 (сохранённые регистры) — sensor в HA ----
    for (int i = 0; i < RS485_ENTITY_MAX; i++) {
        rs485_entity_t e;
        if (rs485_entity_get(i, &e) && e.mqtt) {
            mqtt_manager_publish_modbus_discovery(&e);
        }
    }

    // ---- Реле 1..6 (switch/light) ----
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        if (!gpio_outputs_present(i)) {          // Fix26: канал удалён — сущности быть не должно
            mqtt_manager_remove_gpio_discovery(i);
            continue;
        }
        if (modules_gpio_mqtt_enabled(i)) {
            mqtt_manager_publish_gpio_discovery(i);
        } else {
            mqtt_manager_remove_gpio_discovery(i);
        }
    }

    // Fix35: чужие выходы (net-объекты) в HA не публикуем — заодно вычищаем
    // следы старых прошивок (retained-конфиги net-сущностей на брокере).
    mqtt_manager_publish_net_objects();
}

// ==============================
// Fix7: discovery/удаление/состояние switch GPIO13/14/21
// Fix25: в режиме ШИМ публикуется light с яркостью (0..100 %), в режиме
// «сухой контакт» — switch. Discovery перепубликуется при смене режима,
// старая сущность удаляется с брокера.
// ==============================
static void gpio_switch_topics(int idx, char *state_topic, size_t st_sz,
                               char *cmd_topic, size_t cmd_sz)
{
    int pin = gpio_outputs_pin(idx);
    snprintf(state_topic, st_sz, "%s/switch/%s/gpio%d/state", ha_prefix(), s_device_id, pin);
    snprintf(cmd_topic, cmd_sz, "%s/switch/%s/gpio%d/set", ha_prefix(), s_device_id, pin);
}

// Fix25: темы light-сущности ШИМ-выхода (состояние, вкл/выкл, яркость)
static void gpio_light_topics(int idx, char *state_topic, size_t st_sz,
                              char *cmd_topic, size_t cmd_sz,
                              char *br_state_topic, size_t bs_sz,
                              char *br_cmd_topic, size_t bc_sz)
{
    int pin = gpio_outputs_pin(idx);
    snprintf(state_topic, st_sz, "%s/light/%s/gpio%d/state", ha_prefix(), s_device_id, pin);
    snprintf(cmd_topic, cmd_sz, "%s/light/%s/gpio%d/set", ha_prefix(), s_device_id, pin);
    snprintf(br_state_topic, bs_sz, "%s/light/%s/gpio%d/brightness", ha_prefix(), s_device_id, pin);
    snprintf(br_cmd_topic, bc_sz, "%s/light/%s/gpio%d/br", ha_prefix(), s_device_id, pin);
}

void mqtt_manager_publish_gpio_discovery(int idx)
{
    if (!s_client || idx < 0 || idx >= GPIO_OUT_COUNT) return;

    int pin = gpio_outputs_pin(idx);
    bool pwm = (gpio_outputs_mode(idx) == GPIO_OUT_MODE_PWM);

    char config_topic[160];
    if (pwm) {
        snprintf(config_topic, sizeof(config_topic), "%s/light/%s/gpio%d/config",
                 ha_prefix(), s_device_id, pin);
    } else {
        snprintf(config_topic, sizeof(config_topic), "%s/switch/%s/gpio%d/config",
                 ha_prefix(), s_device_id, pin);
    }

    cJSON *root = cJSON_CreateObject();
    char name[48];
    snprintf(name, sizeof(name), "%s GPIO%d", s_settings.device_name, pin);
    cJSON_AddStringToObject(root, "name", name);

    char unique[64];
    snprintf(unique, sizeof(unique), "%s_gpio%d", s_device_id, pin);
    cJSON_AddStringToObject(root, "unique_id", unique);

    if (pwm) {
        /* Fix25: ШИМ-выход — light с яркостью (ползунок в Home Assistant) */
        char state_topic[160], cmd_topic[160], br_state[160], br_cmd[160];
        gpio_light_topics(idx, state_topic, sizeof(state_topic),
                          cmd_topic, sizeof(cmd_topic),
                          br_state, sizeof(br_state), br_cmd, sizeof(br_cmd));
        cJSON_AddStringToObject(root, "state_topic", state_topic);
        cJSON_AddStringToObject(root, "command_topic", cmd_topic);
        cJSON_AddStringToObject(root, "brightness_state_topic", br_state);
        cJSON_AddStringToObject(root, "brightness_command_topic", br_cmd);
        cJSON_AddNumberToObject(root, "brightness_scale", 100);
        cJSON_AddStringToObject(root, "payload_on", "ON");
        cJSON_AddStringToObject(root, "payload_off", "OFF");
        /* Fix17: QoS1 — команды HA не теряются, доставка state надёжна */
        cJSON_AddNumberToObject(root, "qos", 1);
        add_device_block(root);
        publish_retained_json(config_topic, root);
        cJSON_Delete(root);
        /* сущность switch от прежнего режима удаляем */
        char old[160];
        snprintf(old, sizeof(old), "%s/switch/%s/gpio%d/config", ha_prefix(), s_device_id, pin);
        mqtt_pub(old, "", 1, 1, true);
    } else {
        char state_topic[160], cmd_topic[160];
        gpio_switch_topics(idx, state_topic, sizeof(state_topic), cmd_topic, sizeof(cmd_topic));
        cJSON_AddStringToObject(root, "state_topic", state_topic);
        cJSON_AddStringToObject(root, "command_topic", cmd_topic);
        cJSON_AddStringToObject(root, "payload_on", "ON");
        cJSON_AddStringToObject(root, "payload_off", "OFF");
        /* Fix17: QoS1 — команды HA не теряются, доставка state надёжна */
        cJSON_AddNumberToObject(root, "qos", 1);
        add_device_block(root);
        publish_retained_json(config_topic, root);
        cJSON_Delete(root);
        /* сущность light от прежнего режима удаляем */
        char old[160];
        snprintf(old, sizeof(old), "%s/light/%s/gpio%d/config", ha_prefix(), s_device_id, pin);
        mqtt_pub(old, "", 1, 1, true);
    }
}

void mqtt_manager_remove_gpio_discovery(int idx)
{
    if (!s_client || idx < 0 || idx >= GPIO_OUT_COUNT) return;
    int pin = gpio_outputs_pin(idx);
    char config_topic[160];
    snprintf(config_topic, sizeof(config_topic), "%s/switch/%s/gpio%d/config",
             ha_prefix(), s_device_id, pin);
    mqtt_pub(config_topic, "", 1, 1, true);
    snprintf(config_topic, sizeof(config_topic), "%s/light/%s/gpio%d/config",
             ha_prefix(), s_device_id, pin);
    mqtt_pub(config_topic, "", 1, 1, true);
}

void mqtt_manager_publish_gpio_state(int idx)
{
    if (!s_client || idx < 0 || idx >= GPIO_OUT_COUNT) return;
    if (!modules_gpio_mqtt_enabled(idx)) return;
    if (!gpio_outputs_present(idx)) return;   // Fix26: канал удалён — состояния нет
    int pin = gpio_outputs_pin(idx);

    if (gpio_outputs_mode(idx) == GPIO_OUT_MODE_PWM) {
        /* Fix25: light — состояние ON/OFF + яркость 0..100 % */
        char state_topic[160], cmd_topic[160], br_state[160], br_cmd[160];
        gpio_light_topics(idx, state_topic, sizeof(state_topic),
                          cmd_topic, sizeof(cmd_topic),
                          br_state, sizeof(br_state), br_cmd, sizeof(br_cmd));
        bool on = gpio_outputs_get(idx);
        mqtt_pub(state_topic, on ? "ON" : "OFF", 0, 0, false);
        char duty[8];
        snprintf(duty, sizeof(duty), "%d", on ? gpio_outputs_duty(idx) : 0);
        mqtt_pub(br_state, duty, 0, 0, false);
        return;
    }

    char state_topic[160];
    snprintf(state_topic, sizeof(state_topic), "%s/switch/%s/gpio%d/state",
             ha_prefix(), s_device_id, pin);
    mqtt_pub(state_topic, gpio_outputs_get(idx) ? "ON" : "OFF", 0, 0, false);   /* Fix20/Fix14: QoS0 */
}

void mqtt_manager_refresh_discovery(void)
{
    if (s_client && s_mqtt_connected) {
        publish_discovery();
    }
}

// ==============================
// Fix8: Modbus-объекты RS485 (sensor, адрес = slave/fc/reg — стабилен при ребуте)
// ==============================
static void modbus_topics(const rs485_entity_t *e, char *cfg_topic, size_t cfg_sz,
                          char *state_topic, size_t state_sz)
{
    if (cfg_topic) {
        snprintf(cfg_topic, cfg_sz, "%s/sensor/%s/mb_s%u_f%u_r%u/config",
                 ha_prefix(), s_device_id, e->slave, e->fc, e->reg);
    }
    if (state_topic) {
        snprintf(state_topic, state_sz, "%s/sensor/%s/mb_s%u_f%u_r%u/state",
                 ha_prefix(), s_device_id, e->slave, e->fc, e->reg);
    }
}

void mqtt_manager_publish_modbus_discovery(const rs485_entity_t *e)
{
    if (!s_client || !e || !e->used) return;

    char config_topic[160], state_topic[160];
    modbus_topics(e, config_topic, sizeof(config_topic), state_topic, sizeof(state_topic));

    cJSON *root = cJSON_CreateObject();
    char name[64];
    if (e->name[0]) {
        snprintf(name, sizeof(name), "%s", e->name);
    } else {
        snprintf(name, sizeof(name), "MB S%u R%u", e->slave, e->reg);
    }
    cJSON_AddStringToObject(root, "name", name);

    char unique[80];
    snprintf(unique, sizeof(unique), "%s_mb_s%u_f%u_r%u", s_device_id, e->slave, e->fc, e->reg);
    cJSON_AddStringToObject(root, "unique_id", unique);

    cJSON_AddStringToObject(root, "state_topic", state_topic);
    cJSON_AddStringToObject(root, "state_class", "measurement");

    add_device_block(root);
    publish_retained_json(config_topic, root);
    cJSON_Delete(root);
}

void mqtt_manager_remove_modbus_discovery(const rs485_entity_t *e)
{
    if (!s_client || !e) return;
    char config_topic[160];
    modbus_topics(e, config_topic, sizeof(config_topic), NULL, 0);
    mqtt_pub(config_topic, "", 1, 1, true);
}

void mqtt_manager_publish_modbus_state(const rs485_entity_t *e)
{
    if (!s_client || !e || !e->used) return;
    if (!e->mqtt) return;   // публикуем только включённые иконкой MQTT
    char state_topic[160];
    modbus_topics(e, NULL, 0, state_topic, sizeof(state_topic));
    char value_str[16];
    snprintf(value_str, sizeof(value_str), "%u", (unsigned)e->value);
    mqtt_pub(state_topic, value_str, 0, 0, false);
}

// Публикация discovery для автоматизации (Fix13: тип источника — ветка 0)
static uint8_t rule_sensor_type(const automation_rule_t *rule)
{
    if (rule->branch_count < 1) return SENSOR_TYPE_MODBUS;
    return rule->branches[0].sensor_type;
}

static void mqtt_manager_publish_all_automation(void)
{
    uint8_t count = automation_get_rule_count();
    for (uint8_t i = 0; i < count; i++) {
        automation_rule_t rule;
        automation_state_t state;
        if (automation_get_rule(i, &rule)) {
            if (!rule.enabled) continue;
            automation_get_state(i, &state);
            mqtt_manager_publish_automation(&rule, &state);
            mqtt_manager_publish_automation_state(&rule, &state);
        }
    }
}

// ==============================
// MQTT event handler
// ==============================
static void mqtt_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = event_data;

    if (event_id == MQTT_EVENT_CONNECTED) {
        ESP_LOGI(TAG, "MQTT connected");
        s_mqtt_connected = true;

        /* Fix20 (как в Fix14): при КАЖДОМ (ре)подключении переопубликуем
           ВСЕ discovery-конфиги (retained в брокере) — HA гарантированно
           видит актуальные конфиги после рестарта брокера/устройства.
           Синхронной публикацией ~40 конфигов уходят за десятки мс. */
        publish_discovery();
        mqtt_manager_publish_all_automation();

        /* Подписки на команды (QoS0) */
        // Подписки на команды реле (switch/light)
        // Fix25: + light-темы ШИМ-выходов (вкл/выкл и яркость)
        for (int i = 0; i < GPIO_OUT_COUNT; i++) {
            char state_topic[160], cmd_topic[160];
            gpio_switch_topics(i, state_topic, sizeof(state_topic), cmd_topic, sizeof(cmd_topic));
            esp_mqtt_client_subscribe(s_client, cmd_topic, 0);
            char l_state[160], l_cmd[160], l_br_state[160], l_br_cmd[160];
            gpio_light_topics(i, l_state, sizeof(l_state), l_cmd, sizeof(l_cmd),
                              l_br_state, sizeof(l_br_state), l_br_cmd, sizeof(l_br_cmd));
            esp_mqtt_client_subscribe(s_client, l_cmd, 0);
            esp_mqtt_client_subscribe(s_client, l_br_cmd, 0);
        }

        /* Fix17/19 (сохранено): сразу после (ре)подключения публикуем
           АКТУАЛЬНЫЕ состояния сущностей — retained-значения каналов/GPIO
           обновляются, а QoS0-сенсоры (кнопки, 1-Wire, AIN) получают
           свежие значения немедленно, не дожидаясь периодического
           publish_status. */
        for (int i = 0; i < GPIO_OUT_COUNT; i++) {
            if (modules_gpio_mqtt_enabled(i)) {
                mqtt_manager_publish_gpio_state(i);
            }
        }
        if (s_status) {
            mqtt_manager_publish_status(s_status);
        }
    }
    else if (event_id == MQTT_EVENT_DISCONNECTED) {
        /* Fix15: без спама — предупреждение не чаще 1 раза в минуту */
        s_mqtt_connected = false;
        mqtt_log_throttled("MQTT отключён (сервер/связь) — переподключение автоматически");
    }
    else if (event_id == MQTT_EVENT_ERROR) {
        /* Fix17 — КЛЮЧЕВАЯ ПОЧИНКА «отскакивающего» выключателя.
           Раньше ERROR сбрасывал s_mqtt_connected, а esp-mqtt при некритичной
           ошибке МОЖЕТ остаться подключённым. Тогда s_mqtt_connected
           оставался false навсегда (до следующего CONNECTED), и mqtt_pub()
           МОЛЧА отбрасывал ВСЕ публикации state — HA шлёт команду, свет
           физически гаснет, а подтверждение в брокер не уходит: тумблер
           в HA возвращался во включённое состояние.
           Теперь флаг соединения точен только по CONNECTED/DISCONNECTED
           (ERROR — просто лог с троттлингом; если ошибка разорвала связь,
           придёт DISCONNECTED и флаг сбросится там). */
        mqtt_log_throttled("MQTT error — переподключение автоматически");
    }
    else if (event_id == MQTT_EVENT_DATA) {
        if (!event->topic || !event->data) return;

        char topic_buf[160];
        if (event->topic_len >= sizeof(topic_buf)) return;
        memcpy(topic_buf, event->topic, event->topic_len);
        topic_buf[event->topic_len] = '\0';

        char *payload = malloc(event->data_len + 1);
        if (!payload) return;
        memcpy(payload, event->data, event->data_len);
        payload[event->data_len] = '\0';

        ESP_LOGI(TAG, "MQTT DATA: topic=%s, data=%s", topic_buf, payload);

        // ---- Fix7/Fix25: команды GPIO-выходов (switch/light из Home Assistant) ----
        do {
            int gidx = -1;
            bool is_brightness = false;   // Fix25: payload — яркость, а не ON/OFF
            for (int i = 0; i < GPIO_OUT_COUNT; i++) {
                char cmd_topic[160];
                char state_topic[160];
                gpio_switch_topics(i, state_topic, sizeof(state_topic), cmd_topic, sizeof(cmd_topic));
                if (strcmp(topic_buf, cmd_topic) == 0) { gidx = i; break; }
                char l_state[160], l_cmd[160], l_br_state[160], l_br_cmd[160];
                gpio_light_topics(i, l_state, sizeof(l_state), l_cmd, sizeof(l_cmd),
                                  l_br_state, sizeof(l_br_state), l_br_cmd, sizeof(l_br_cmd));
                if (strcmp(topic_buf, l_cmd) == 0) { gidx = i; break; }
                if (strcmp(topic_buf, l_br_cmd) == 0) { gidx = i; is_brightness = true; break; }
            }
            if (gidx >= 0) {
                bool on = (strcasecmp(payload, "ON") == 0 || strcmp(payload, "1") == 0 ||
                           strcasecmp(payload, "true") == 0);
                bool off = (strcasecmp(payload, "OFF") == 0 || strcmp(payload, "0") == 0 ||
                            strcasecmp(payload, "false") == 0);
                /* Fix25: числовой payload — яркость ШИМ 0..100 (0 = выкл).
                   На switch-тему для «сухого контакта» цифры игнорируются. */
                char *end = NULL;
                long num = strtol(payload, &end, 10);
                bool numeric = (end && *end == '\0' && payload[0] != '\0');

                if (is_brightness) {
                    if (numeric) {
                        if (gpio_outputs_mode(gidx) == GPIO_OUT_MODE_PWM) {
                            gpio_outputs_set_duty(gidx, (int)num);
                        } else {
                            gpio_outputs_set(gidx, num > 0);
                        }
                        mqtt_manager_publish_gpio_state(gidx);
                        ESP_LOGI(TAG, "GPIO light brightness idx %d -> %ld%%", gidx, num);
                    }
                } else if (on || off) {
                    gpio_outputs_set(gidx, on);
                    mqtt_manager_publish_gpio_state(gidx);
                    ESP_LOGI(TAG, "GPIO switch idx %d -> %s", gidx, on ? "ON" : "OFF");
                } else if (numeric && gpio_outputs_mode(gidx) == GPIO_OUT_MODE_PWM) {
                    /* ON/OFF с числом вместо слова — задать яркость напрямую */
                    gpio_outputs_set_duty(gidx, (int)num);
                    mqtt_manager_publish_gpio_state(gidx);
                    ESP_LOGI(TAG, "GPIO light idx %d -> %ld%%", gidx, num);
                }
                free(payload);
                return;
            }
        } while (0);

        free(payload);
    }
}

// ==============================
// Функции публикации автоматизации
// ==============================
void mqtt_manager_publish_automation(const automation_rule_t *rule, const automation_state_t *state)
{
    if (!s_client || !rule || !state) return;

    char topic[160];
    char unique[64];

    // MODBUS/BLOCK/TIME — binary_sensor (состояние условия ON/OFF);
    // тип источника берём из ветки 0 (правило = несколько веток ЕСЛИ-ТО)
    // BLOCK — тоже binary_sensor (итог блока ВЫПОЛНЕН/НЕ ВЫПОЛНЕН)
    uint8_t st = rule_sensor_type(rule);
    if (st == SENSOR_TYPE_MODBUS || st == SENSOR_TYPE_BLOCK || st == SENSOR_TYPE_TIME) {
        snprintf(topic, sizeof(topic), "%s/binary_sensor/%s/rule_%d/config", ha_prefix(), s_device_id, rule->id);
        snprintf(unique, sizeof(unique), "%s_rule_%d_%s", s_device_id, rule->id,
                 st == SENSOR_TYPE_MODBUS ? "modbus" :
                 (st == SENSOR_TYPE_BLOCK ? "block" : "time"));

        cJSON *root = cJSON_CreateObject();
        char name[64];
        const char *rule_name = rule->name[0] ? rule->name :
            (st == SENSOR_TYPE_MODBUS ? "Modbus Rule" :
             (st == SENSOR_TYPE_BLOCK ? "Block Rule" : "Time Rule"));
        snprintf(name, sizeof(name), "%s (%s)", rule_name,
                 st == SENSOR_TYPE_MODBUS ? "Modbus" :
                 (st == SENSOR_TYPE_BLOCK ? "Block" : "Time"));
        cJSON_AddStringToObject(root, "name", name);
        cJSON_AddStringToObject(root, "unique_id", unique);

        char state_topic[160];
        snprintf(state_topic, sizeof(state_topic), "%s/binary_sensor/%s/rule_%d/state", ha_prefix(), s_device_id, rule->id);
        cJSON_AddStringToObject(root, "state_topic", state_topic);

        add_device_block(root);
        publish_retained_json(topic, root);
        cJSON_Delete(root);
    }
}

void mqtt_manager_publish_automation_state(const automation_rule_t *rule, const automation_state_t *state)
{
    if (!s_client || !rule || !state) return;

    char topic[160];

    // Состояние правила = агрегат по всем веткам (condition_met)
    // BLOCK публикует состояние так же, как MODBUS/TIME
    uint8_t st = rule_sensor_type(rule);
    if (st == SENSOR_TYPE_MODBUS || st == SENSOR_TYPE_BLOCK || st == SENSOR_TYPE_TIME) {
        snprintf(topic, sizeof(topic), "%s/binary_sensor/%s/rule_%d/state", ha_prefix(), s_device_id, rule->id);
        const char *payload = state->condition_met ? "ON" : "OFF";
        mqtt_pub(topic, payload, 0, 0, false);
    }
}

void mqtt_manager_remove_automation(const automation_rule_t *rule)
{
    if (!s_client || !rule) return;

    char topic[160];
    // MODBUS/BLOCK/TIME живут в binary_sensor, остальные — в sensor
    uint8_t st = rule_sensor_type(rule);
    if (st == SENSOR_TYPE_MODBUS || st == SENSOR_TYPE_BLOCK || st == SENSOR_TYPE_TIME) {
        snprintf(topic, sizeof(topic), "%s/binary_sensor/%s/rule_%d/config", ha_prefix(), s_device_id, rule->id);
    } else {
        snprintf(topic, sizeof(topic), "%s/sensor/%s/rule_%d/config", ha_prefix(), s_device_id, rule->id);
    }

    mqtt_pub(topic, "", 1, 1, true);
}

// ==============================
// Public API
// ==============================
void mqtt_manager_init(const char *mac_str)
{
    load_settings();
    if (mac_str) generate_device_id(mac_str);
    ESP_LOGI(TAG, "MQTT device_id: %s, HA prefix: %s", s_device_id, ha_prefix());

    /* Fix15: встроенные ошибки esp-mqtt (каждая попытка переподключения к
       недоступному брокеру) — в ноль; состояние соединения логируем сами,
       с троттлингом. Это убирает «лавину» ошибок, тормозившую устройство.
       Fix33: тот же шум при недоступном брокере идёт из esp-tls /
       transport_base / HTTP_CLIENT (esp-mqtt на обычном mqtt:// тоже ходит
       через них) — в логе Fix32 это были тысячи строк «esp-tls select()
       timeout» / «Failed to open a new connection: 32774». Глушим их тоже:
       обрывы и ошибки по-прежнему пишет MQTT_MANAGER (троттлинг 1/мин). */
    esp_log_level_set("mqtt_client", ESP_LOG_NONE);
    esp_log_level_set("transport", ESP_LOG_NONE);
    esp_log_level_set("transport_tcp", ESP_LOG_NONE);
    esp_log_level_set("transport_base", ESP_LOG_NONE);
    esp_log_level_set("esp-tls", ESP_LOG_NONE);
    esp_log_level_set("HTTP_CLIENT", ESP_LOG_ERROR);

    /* Fix15: старт MQTT только после получения IP — подписка на события
       сети (обработчики безвредны, если MQTT выключен). */
    if (!s_ip_handlers_registered) {
        esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, mqtt_ip_event_handler, NULL);
        esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, mqtt_ip_event_handler, NULL);
        s_ip_handlers_registered = true;
    }
}

void mqtt_manager_start(dm4_status_t *status)
{
    s_status = status;

    if (!s_settings.enabled) {
        ESP_LOGI(TAG, "MQTT disabled, not starting");
        return;
    }

    if (s_client) {
        ESP_LOGW(TAG, "MQTT client already exists");
        return;
    }

    /* Fix15: клиент создаётся только когда устройство уже получило IP.
       Если сеть ещё не поднята (Ethernet/Wi-Fi получают адрес позже старта
       прошивки) — просто ждём события IP_EVENT_STA_GOT_IP /
       IP_EVENT_ETH_GOT_IP: как только IP есть, mqtt_ip_event_handler
       запустит клиента. До этого ни одной попытки соединения и ни одной
       ошибки в лог. */
    if (!mqtt_ip_available()) {
        ESP_LOGI(TAG, "MQTT: жду IP (Ethernet/Wi-Fi) — старт по событию IP");
        return;
    }

    mqtt_client_start_locked();
}

void mqtt_manager_stop(void)
{
    if (s_client) {
        s_mqtt_connected = false;
        esp_mqtt_client_stop(s_client);
        esp_mqtt_client_destroy(s_client);
        s_client = NULL;
        ESP_LOGI(TAG, "MQTT client stopped");
    }
}

void mqtt_manager_apply_settings(const mqtt_settings_t *settings)
{
    bool prefix_changed = (strcmp(s_settings.prefix, settings->prefix) != 0);
    save_settings(settings);

    mqtt_manager_stop();
    if (s_settings.enabled) {
        mqtt_manager_start(s_status);
        // после смены префикса старые топики могли остаться в брокере
        (void)prefix_changed;
    }
}

void mqtt_manager_get_settings(mqtt_settings_t *settings)
{
    *settings = s_settings;
}

void mqtt_manager_publish_status(const dm4_status_t *status)
{
    if (!s_client || !status) return;
    /* Fix34: пока MQTT не подключён — не строим снимок состояний вовсе.
       Раньше каждые 2 с (status_update) собирался полный снимок (~десятки
       тем), и каждая публикация упиралась в api_lock esp-mqtt, который
       во время коннекта занят до 10 с (см. mqtt_pub_impl). */
    if (!s_mqtt_connected) return;

    // Реле (только с включённой иконкой MQTT)
    // В ШИМ-режиме публикуем состояние light и яркость
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        if (!modules_gpio_mqtt_enabled(i)) continue;
        int pin = gpio_outputs_pin(i);
        char topic[160];
        if (gpio_outputs_mode(i) == GPIO_OUT_MODE_PWM) {
            snprintf(topic, sizeof(topic), "%s/light/%s/gpio%d/state", ha_prefix(), s_device_id, pin);
            mqtt_pub(topic, gpio_outputs_get(i) ? "ON" : "OFF", 0, 0, false);
            snprintf(topic, sizeof(topic), "%s/light/%s/gpio%d/brightness", ha_prefix(), s_device_id, pin);
            char duty[8];
            snprintf(duty, sizeof(duty), "%d", gpio_outputs_get(i) ? gpio_outputs_duty(i) : 0);
            mqtt_pub(topic, duty, 0, 0, false);
        } else {
            snprintf(topic, sizeof(topic), "%s/switch/%s/gpio%d/state", ha_prefix(), s_device_id, pin);
            mqtt_pub(topic, gpio_outputs_get(i) ? "ON" : "OFF", 0, 0, false);   /* Fix20/Fix14: QoS0 */
        }
    }

    // Fix35: чистка net-сущностей (чужие выходы публикует только владелец).
    mqtt_manager_publish_net_objects();
}

bool mqtt_manager_is_enabled(void)
{
    return s_settings.enabled;
}

bool mqtt_manager_is_connected(void)
{
    return (s_client != NULL) && s_mqtt_connected;
}

const char *mqtt_manager_get_device_id(void)
{
    return s_device_id;
}

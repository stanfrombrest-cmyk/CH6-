// Fix11: менеджер mDNS (вкладка "mDNS").
// Реклама устройства в локальной сети: хост <hostname>.local + сервисы
// _http._tcp (веб) и _kincony._tcp (экосистема KinCony — сохранено для
// совместимости с другими устройствами; по нему вкладка
// mDNS находит соседние контроллеры). Конфиг в NVS namespace "mdns".
// Изменение конфига применяется сразу: mdns_free() + mdns_init() заново.

#include <string.h>
#include <ctype.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_mac.h"
#include "nvs.h"
#include "mdns.h"
#include "webserver.h"      // DM4_FW_VERSION — единая строка версии прошивки
#include "mdns_manager.h"

static const char *TAG = "MDNS";

static mdns_cfg_t s_cfg;
static bool s_running = false;

// ------------------- вспомогательные -------------------

// Адрес по умолчанию: relay6-<3 последних байта MAC>, например relay6-a1b2c3.
static void default_hostname(char *out, size_t outlen)
{
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(out, outlen, "relay6-%02x%02x%02x",
             mac[3], mac[4], mac[5]);
}

static void cfg_defaults(void)
{
    memset(&s_cfg, 0, sizeof(s_cfg));
    s_cfg.enabled = true;                    // по умолчанию служба включена
    default_hostname(s_cfg.hostname, sizeof(s_cfg.hostname));
    strncpy(s_cfg.instance, "ESP32-S3 Relay 6CH", sizeof(s_cfg.instance) - 1);
    s_cfg.instance[sizeof(s_cfg.instance) - 1] = '\0';
}

static void cfg_load(void)
{
    cfg_defaults();
    nvs_handle_t h;
    if (nvs_open("mdns", NVS_READONLY, &h) != ESP_OK) return;   // первый запуск — defaults

    uint8_t en = 0;
    if (nvs_get_u8(h, "en", &en) == ESP_OK) s_cfg.enabled = (en != 0);

    char buf[64] = {0};
    size_t len = sizeof(buf);
    if (nvs_get_str(h, "host", buf, &len) == ESP_OK && buf[0] != '\0') {
        strncpy(s_cfg.hostname, buf, sizeof(s_cfg.hostname) - 1);
        s_cfg.hostname[sizeof(s_cfg.hostname) - 1] = '\0';
    }
    len = sizeof(buf);
    if (nvs_get_str(h, "inst", buf, &len) == ESP_OK && buf[0] != '\0') {
        strncpy(s_cfg.instance, buf, sizeof(s_cfg.instance) - 1);
        s_cfg.instance[sizeof(s_cfg.instance) - 1] = '\0';
    }
    nvs_close(h);
}

static esp_err_t cfg_save(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open("mdns", NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS open failed: %s", esp_err_to_name(err));
        return err;
    }
    err = nvs_set_u8(h, "en", s_cfg.enabled ? 1 : 0);
    if (err == ESP_OK) err = nvs_set_str(h, "host", s_cfg.hostname);
    if (err == ESP_OK) err = nvs_set_str(h, "inst", s_cfg.instance);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS write failed: %s", esp_err_to_name(err));
    }
    return err;
}

int mdns_manager_hostname_check(const char *host)
{
    if (host == NULL) return 1;
    size_t len = strlen(host);
    if (len == 0) return 1;                    // пусто
    if (len > 63) return 2;                    // DNS-метка не длиннее 63
    for (size_t i = 0; i < len; i++) {
        char c = (char)tolower((unsigned char)host[i]);
        if (!(c >= 'a' && c <= 'z') && !(c >= '0' && c <= '9') && c != '-') return 3;
    }
    if (host[0] == '-' || host[len - 1] == '-') return 4;  // дефис по краям запрещён RFC
    return 0;
}

// ------------------- старт / стоп -------------------

// Полная перерегистрация: останавливает службу, если была запущена, и
// запускает заново с текущими именами и сервисами.
static void do_start(void)
{
    if (s_running) {
        mdns_free();
        s_running = false;
    }

    esp_err_t err = mdns_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "mdns_init failed: %s", esp_err_to_name(err));
        return;
    }

    err = mdns_hostname_set(s_cfg.hostname);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "hostname set failed: %s", esp_err_to_name(err));
    }

    const char *inst = (s_cfg.instance[0] != '\0') ? s_cfg.instance : s_cfg.hostname;
    err = mdns_instance_name_set(inst);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "instance set failed: %s", esp_err_to_name(err));
    }

    // MAC-строка для TXT-записи (однозначная идентификация устройства)
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    char mac_str[13];
    snprintf(mac_str, sizeof(mac_str), "%02x%02x%02x%02x%02x%02x",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    // Сервис 1: веб-интерфейс (браузеры, Bonjour, mDNS-браузеры откроют по имени)
    mdns_txt_item_t http_txt[] = {
        { .key = "path",  .value = "/" },
        { .key = "board", .value = "esp32s3-relay-6ch" },
        { .key = "fw",    .value = DM4_FW_VERSION },
    };
    err = mdns_service_add(NULL, "_http", "_tcp", 80, http_txt, 3);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "service _http add failed: %s", esp_err_to_name(err));
    }

    // Сервис 2: _kincony._tcp — по нему вкладка "mDNS" находит устройства
    mdns_txt_item_t kin_txt[] = {
        { .key = "type", .value = "relay6" },
        { .key = "fw",   .value = DM4_FW_VERSION },
        { .key = "mac",  .value = mac_str },
        { .key = "name", .value = inst },
    };
    err = mdns_service_add(NULL, "_kincony", "_tcp", 80, kin_txt, 4);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "service _kincony add failed: %s", esp_err_to_name(err));
    }

    s_running = true;
    ESP_LOGI(TAG, "mDNS запущен: http://%s.local (instance: %s)", s_cfg.hostname, inst);
}

static void do_stop(void)
{
    if (s_running) {
        mdns_free();
        s_running = false;
        ESP_LOGI(TAG, "mDNS остановлен");
    }
}

// ------------------- публичный API -------------------

void mdns_manager_init(void)
{
    cfg_load();

    if (s_cfg.enabled) {
        do_start();
    } else {
        ESP_LOGI(TAG, "mDNS отключён (включить на вкладке \"mDNS\")");
    }
}

bool mdns_manager_is_running(void)
{
    return s_running;
}

bool mdns_manager_is_enabled(void)
{
    return s_cfg.enabled;
}

void mdns_manager_get_cfg(mdns_cfg_t *out)
{
    if (out == NULL) return;
    *out = s_cfg;
}

esp_err_t mdns_manager_apply(const mdns_cfg_t *cfg)
{
    if (cfg == NULL) return ESP_ERR_INVALID_ARG;

    mdns_cfg_t next = *cfg;

    // нормализация имени хоста: строчные буквы, без пробелов по краям
    size_t j = 0;
    for (size_t i = 0; i < strlen(next.hostname) && j < sizeof(next.hostname) - 1; i++) {
        char c = (char)tolower((unsigned char)next.hostname[i]);
        if (c != ' ' && c != '\t') next.hostname[j++] = c;
    }
    next.hostname[j] = '\0';

    int rc = mdns_manager_hostname_check(next.hostname);
    if (rc != 0) {
        ESP_LOGE(TAG, "hostname rejected (code %d): '%s'", rc, next.hostname);
        return ESP_ERR_INVALID_ARG;
    }

    if (next.instance[0] == '\0') {
        strncpy(next.instance, s_cfg.instance, sizeof(next.instance) - 1);
        next.instance[sizeof(next.instance) - 1] = '\0';
    }

    s_cfg = next;
    esp_err_t err = cfg_save();
    if (err != ESP_OK) return err;

    if (s_cfg.enabled) {
        do_start();   // применяется сразу: новый хост/имя без перезагрузки
    } else {
        do_stop();
    }
    return ESP_OK;
}

cJSON *mdns_manager_discover(void)
{
    cJSON *arr = cJSON_CreateArray();
    if (!arr) return NULL;

    if (!s_running) {
        // служба выключена — запрос невозможен, вернём пустой список
        return arr;
    }

    mdns_result_t *results = NULL;
    esp_err_t err = mdns_query_ptr("_kincony", "_tcp", 2500, 16, &results);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "query_ptr failed: %s", esp_err_to_name(err));
        return arr;   // пустой массив — в UI «ничего не найдено»
    }

    for (mdns_result_t *r = results; r != NULL; r = r->next) {
        if (r->ip_protocol != MDNS_IP_PROTOCOL_V4) continue;   // берём только IPv4-адреса

        cJSON *o = cJSON_CreateObject();
        if (!o) break;

        cJSON_AddStringToObject(o, "instance", r->instance_name ? r->instance_name : "");
        cJSON_AddStringToObject(o, "hostname", r->hostname ? r->hostname : "");

        // r->addr — указатель на связный список адресов (IPv4/IPv6).
        // Ищем первый адрес типа IPv4.
        char ip[16] = "-";
        mdns_ip_addr_t *a = r->addr;
        while (a) {
            if (a->addr.type == ESP_IPADDR_TYPE_V4) {
                esp_ip4addr_ntoa(&a->addr.u_addr.ip4, ip, sizeof(ip));
                break;
            }
            a = a->next;
        }
        cJSON_AddStringToObject(o, "ip", ip);
        cJSON_AddNumberToObject(o, "port", (double)r->port);

        // TXT-записи сервиса: type / fw / mac / name
        const char *type = "", *fw = "";
        for (size_t i = 0; r->txt && i < r->txt_count; i++) {
            if (r->txt[i].key && strcmp(r->txt[i].key, "type") == 0 && r->txt[i].value) type = r->txt[i].value;
            if (r->txt[i].key && strcmp(r->txt[i].key, "fw") == 0 && r->txt[i].value) fw = r->txt[i].value;
        }
        cJSON_AddStringToObject(o, "type", type);
        cJSON_AddStringToObject(o, "fw", fw);
        cJSON_AddBoolToObject(o, "self",
            (r->hostname && strcmp(r->hostname, s_cfg.hostname) == 0));

        cJSON_AddItemToArray(arr, o);
    }

    mdns_query_results_free(results);
    return arr;
}
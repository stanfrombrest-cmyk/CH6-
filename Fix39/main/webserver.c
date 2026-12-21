// ============================================
// webserver.c — HTTP-сервер контроллера на плате
//               Waveshare ESP32-S3-Relay-6CH
//
// SPA-интерфейс (webserver_pages.h, PAGE_MAIN), вкладки:
//   Выходы (6 реле) / RS485 / Автоматизация / Объекты /
//   Настройки / Сохранить / Log / mDNS.
//
// Пересобрано с проекта KinCony DM4: удалены обработчики модулей,
// которых нет на плате (кнопки PCF8574, аналоговые входы ADS1115,
// выходы 0-10В MCP4728, 1-Wire DS18B20, Ethernet). Вся остальная
// логика и REST API сохранены: автоматизация, функциональные блоки,
// RS485 (Modbus/XYE), MQTT, сетевые объекты, образы NVS, Log, mDNS,
// время NTP.
// ============================================

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <stdint.h>          // Fix10: intptr_t (ядро для CPU-зонда)
#include <sys/time.h>        // Fix24: settimeofday (запись RTC в системное время)
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "sdkconfig.h"      // Fix31: CONFIG_LWIP_MAX_SOCKETS (страховка пула сокетов)
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_heap_caps.h"   // Fix10: heap_caps_get_largest_free_block/total_size
#include "nvs.h"             // Fix10: nvs_get_stats (занято/свободно в NVS)
#include "esp_wifi.h"        // Fix10: esp_wifi_sta_get_ap_info (RSSI)
#include "driver/temperature_sensor.h"  // Fix10: температура чипа ESP32-S3
#include "esp_ota_ops.h"     // Fix34: OTA-обновление прошивки из веб-интерфейса
#include "esp_partition.h"   // Fix34: разделы flash (текущий/целевой OTA)
#include "cJSON.h"
#include "webserver.h"
#include "wifi_manager.h"
#include "mqtt_manager.h"
#include "automation.h"
#include "autoblock.h"        // Fix22: функциональные блоки (/api/autoblock)
#include "rs485_manager.h"
#include "modules.h"          // <-- Fix2: флаги модулей RS485/1-WIRE + MQTT-иконки
#include "log_capture.h"      // <-- Fix5: веб-вкладка Log (перехват ESP_LOG)
#include "gpio_outputs.h"     // 6 реле платы ESP32-S3-Relay-6CH
#include "snapshot_manager.h" // <-- Fix8: вкладка «Сохранить» — образы NVS
#include "mdns_manager.h"    // <-- Fix11: mDNS (вкладка "mDNS", поиск устройств)
#include "net_sync.h"        // <-- Fix11: сетевые объекты (обмен между устройствами)
#include "time_manager.h"    // <-- Fix24: время (NTP / RTC DS3231), /api/time

static const char *TAG = "WEBSERVER";
static httpd_handle_t server = NULL;
static dm4_status_t *g_status = NULL;

// DM4_FW_VERSION перенесена в webserver.h (Fix11) — используется и в mDNS TXT-записях.

#include "webserver_pages.h"   // <-- ЭТАП 4: SPA-интерфейс (PAGE_MAIN)


// ============================================
// ОБРАБОТЧИК GET / — SPA-интерфейс
// ============================================
static esp_err_t root_get_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> GET %s", req->uri);
    httpd_resp_set_type(req, "text/html; charset=UTF-8");
    /* HOTFIX: страница не должна кэшироваться браузером — после обновления
       прошивки пользователь всегда получает свежий JS (без утечки таймеров) */
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_send(req, PAGE_MAIN, strlen(PAGE_MAIN));
    return ESP_OK;
}

// ============================================
// ЭТАП 4: редиректы старых страниц на разделы SPA
// user_ctx = якорь раздела (#settings / #automation)
// ============================================
static esp_err_t redirect_handler(httpd_req_t *req) {
    const char *anchor = (const char *)req->user_ctx;
    char loc[48];
    snprintf(loc, sizeof(loc), "/%s", anchor);
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", loc);
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
}

// ============================================
// URL DECODER
// ============================================
static void url_decode(const char *src, char *dst, size_t dst_size) {
    size_t i = 0, j = 0;
    while (src[i] && j < dst_size - 1) {
        if (src[i] == '+') {
            dst[j++] = ' ';
            i++;
        } else if (src[i] == '%' && src[i+1] && src[i+2]) {
            char hex[3] = {src[i+1], src[i+2], '\0'};
            dst[j++] = (char)strtol(hex, NULL, 16);
            i += 3;
        } else {
            dst[j++] = src[i++];
        }
    }
    dst[j] = '\0';
}

static void form_field(const char *buf, const char *key, char *out, size_t out_size) {
    char pat[32];
    snprintf(pat, sizeof(pat), "%s=", key);
    const char *p = strstr(buf, pat);
    if (!p) { out[0] = '\0'; return; }
    /* Fix27: было raw[128] — URL-encode пароля Wi-Fi (каждый спецсимвол = 3
       байта, до ~189) обрезался и сохранялся НЕВЕРНЫЙ пароль */
    char raw[512] = {0};
    snprintf(raw, sizeof(raw), "%s", p + strlen(pat));
    char *amp = strchr(raw, '&');
    if (amp) *amp = '\0';
    url_decode(raw, out, out_size);
}

/* ============================================
   Fix27: ПОЛНОЕ чтение тела запроса.

   Раньше почти все POST-обработчики делали ОДИН httpd_req_recv:
   1) если TCP разбивал тело на части — обработчик видел только кусок,
      JSON/форма не разбирались («пароль Wi-Fi не сохраняется»);
   2) если тело длиннее буфера — обрезалось (та же история с Wi-Fi);
   3) ГЛАВНОЕ: недочитанный остаток тела оставался в сокете
      keep-alive-соединения. Следующий запрос на этом соединении парсер
      esp_http_server начинал разбирать НЕ С "GET /...", а с мусора,
      оставшегося от тела — отсюда падение IllegalInstruction внутри
      httpd_parse_req при первом же обращении браузера к устройству.

   Теперь каждый обработчик читает РОВНО content_len байт: столько,
   сколько влезает в его буфер, а остаток дочитывается и отбрасывается —
   соединение всегда остаётся чистым для следующего запроса.
   ============================================ */
static esp_err_t recv_body(httpd_req_t *req, char *buf, size_t buf_size, int *out_len) {
    int total = (int)req->content_len;
    if (total < 0 || !buf || buf_size < 2) return ESP_FAIL;

    int take = (total < (int)buf_size - 1) ? total : (int)buf_size - 1;
    int received = 0;
    while (received < take) {
        int r = httpd_req_recv(req, buf + received, take - received);
        if (r <= 0) return ESP_FAIL;        // обрыв/таймаут — тело не собрано
        received += r;
    }
    buf[received] = '\0';

    // дочитать и выбросить остаток, не поместившийся в буфер,
    // чтобы в сокете не осталось мусора для следующего запроса
    int rest = total - received;
    while (rest > 0) {
        char sink[256];
        int want = (rest < (int)sizeof(sink)) ? rest : (int)sizeof(sink);
        int r = httpd_req_recv(req, sink, want);
        if (r <= 0) break;
        rest -= r;
    }
    if (out_len) *out_len = received;
    return ESP_OK;
}

// ============================================
// ОБРАБОТЧИК POST /setup — Wi-Fi (форма, ответ JSON)
// Fix2: поле wifi_enabled=on/off — чекбокс "Включить Wi-Fi".
/* Fix16: если форма сохранена через аварийный AP-портал (кнопка DL),
   после ответа устройство перезагружается — чтобы Ethernet/Wi-Fi/MQTT
   поднялись в правильном порядке и устройство вошло в настроенную сеть. */
static void portal_reboot_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(1500));
    esp_restart();
}

static esp_err_t setup_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    /* Fix27: форма ssid+pass+wifi_enabled легко превышает 256 байт в
       URL-encoding — буфер 512 + полное чтение тела (см. recv_body) */
    char buf[512] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    char ssid[32] = {0};
    char pass[64] = {0};
    form_field(buf, "ssid", ssid, sizeof(ssid));
    form_field(buf, "pass", pass, sizeof(pass));

    // чекбокс "Включить Wi-Fi": форма всегда шлёт on/off
    bool wifi_en = (strstr(buf, "wifi_enabled=on") != NULL);

    ESP_LOGI(TAG, "SSID: '%s' (пароль %u симв.), wifi_enabled=%d (тело %d байт)",
             ssid, (unsigned)strlen(pass), wifi_en, ret);

    /* Fix28: результат сохранения доходит до интерфейса. Раньше ошибки NVS
       (или обрезанное тело) молча превращались в «ok», и после
       перезагрузки устройство снова поднимало только AP — пользователь
       не мог понять, почему логин/пароль «не сохраняются». */
    bool saved = false;
    if (strlen(ssid) > 0) {
        saved = wifi_apply_credentials(ssid, pass);
        if (!saved) {
            ESP_LOGE(TAG, "Сохранение Wi-Fi НЕ удалось (SSID '%s')", ssid);
            /* Fix28: статус ошибки В ТЕЛЕ ответа (api() в интерфейсе
               показывает поле error в тосте), код HTTP остаётся 200 */
            httpd_resp_set_type(req, "application/json");
            httpd_resp_sendstr(req,
                "{\"status\":\"error\",\"error\":\"Не удалось сохранить SSID/пароль в NVS — подробности на вкладке Log\"}");
            return ESP_OK;
        }
    } else if (wifi_en && !wifi_is_enabled()) {
        // пустой SSID и Wi-Fi выключен — подключаться не к чему
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "SSID is empty");
        return ESP_OK;
    }

    wifi_set_enabled(wifi_en);

    httpd_resp_set_type(req, "application/json");
    if (wifi_portal_active()) {
        /* Fix16: сохранение через AP-портал — перезагрузка после ответа */
        httpd_resp_sendstr(req, "{\"status\":\"ok\",\"reboot\":true}");
        ESP_LOGW(TAG, "Fix16: Wi-Fi сохранён через AP-портал — перезагрузка через 1.5 с");
        if (xTaskCreate(portal_reboot_task, "portal_rbt", 2048, NULL, 1, NULL) != pdPASS) {
            vTaskDelay(pdMS_TO_TICKS(1500));
            esp_restart();
        }
    } else {
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    }
    return ESP_OK;
}

// ============================================
// Fix2: GET /api/wifi — текущие настройки Wi-Fi для формы
// ============================================
static esp_err_t wifi_api_get_handler(httpd_req_t *req) {
    char ssid[32] = {0};
    char pass[8] = {0};
    wifi_load_credentials(ssid, sizeof(ssid), pass, sizeof(pass));

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    cJSON_AddBoolToObject(root, "enabled", wifi_is_enabled());
    cJSON_AddStringToObject(root, "ssid", ssid);

    char *out = cJSON_Print(root);
    cJSON_Delete(root);
    if (!out) { httpd_resp_send_500(req); return ESP_FAIL; }   /* Fix27: нет памяти — не падаем на strlen(NULL) */
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// ============================================
// GET/POST /api/modules — включение модуля RS485.
// Применяется ТОЛЬКО после перезагрузки (вкладка RS485).
// ============================================
static esp_err_t modules_api_get_handler(httpd_req_t *req) {
    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    cJSON_AddBoolToObject(root, "rs485", modules_rs485_enabled());

    char *out = cJSON_Print(root);
    cJSON_Delete(root);
    if (!out) { httpd_resp_send_500(req); return ESP_FAIL; }   /* Fix27: нет памяти — не падаем на strlen(NULL) */
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

static esp_err_t modules_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[128] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *j;
    j = cJSON_GetObjectItem(root, "rs485");
    if (j && cJSON_IsBool(j)) modules_set_rs485(cJSON_IsTrue(j));

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\",\"reboot_required\":true}");
    return ESP_OK;
}

// ============================================
// ============================================
static esp_err_t settings_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    /* Fix27: MQTT-форма (host+user+pass+name+prefix) может быть ~1 КБ —
       буфер 1024 + полное чтение тела, иначе поля обрезались и
       соединение оставалось с мусором (падение парсера) */
    char buf[1024] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    mqtt_settings_t settings;
    mqtt_manager_get_settings(&settings);

    // чекбокс mqtt_enabled шлётся только когда включён
    settings.enabled = (strstr(buf, "mqtt_enabled=") != NULL);

    char tmp[64] = {0};
    form_field(buf, "mqtt_host", tmp, sizeof(tmp));
    strncpy(settings.host, tmp, sizeof(settings.host) - 1);

    form_field(buf, "mqtt_port", tmp, sizeof(tmp));
    int port = atoi(tmp);
    if (port > 0 && port <= 65535) settings.port = (uint16_t)port;

    form_field(buf, "mqtt_user", tmp, sizeof(tmp));
    strncpy(settings.user, tmp, sizeof(settings.user) - 1);

    form_field(buf, "mqtt_pass", tmp, sizeof(tmp));
    strncpy(settings.pass, tmp, sizeof(settings.pass) - 1);

    form_field(buf, "device_name", tmp, sizeof(tmp));
    strncpy(settings.device_name, tmp, sizeof(settings.device_name) - 1);
    if (settings.device_name[0] == '\0') strcpy(settings.device_name, "DM4");

    // Fix2: префикс автодискавери Home Assistant (по умолчанию homeassistant)
    form_field(buf, "mqtt_prefix", tmp, sizeof(tmp));
    strncpy(settings.prefix, tmp, sizeof(settings.prefix) - 1);
    settings.prefix[sizeof(settings.prefix) - 1] = '\0';
    if (settings.prefix[0] == '\0') strcpy(settings.prefix, "homeassistant");

    mqtt_manager_apply_settings(&settings);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// ОБРАБОТЧИК POST /rs485 — RS485/Modbus (форма, ответ JSON)
// ============================================
static esp_err_t rs485_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[256] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    char tmp[16] = {0};
    rs485_config_t cfg;
    rs485_get_config(&cfg);

    form_field(buf, "mode", tmp, sizeof(tmp));
    cfg.mode = atoi(tmp) == 1 ? RS485_MODE_MASTER : RS485_MODE_SLAVE;
    form_field(buf, "baud", tmp, sizeof(tmp));
    cfg.baud_rate = atoi(tmp);
    form_field(buf, "addr", tmp, sizeof(tmp));
    cfg.slave_address = (uint8_t)atoi(tmp);
    form_field(buf, "timeout", tmp, sizeof(tmp));
    cfg.timeout_ms = (uint16_t)atoi(tmp);

    // Fix3: протокол шины (0=Modbus, 1=XYE/Midea). Поле может отсутствовать
    // (старые клиенты) — тогда сохраняем текущий протокол.
    form_field(buf, "proto", tmp, sizeof(tmp));
    if (tmp[0]) {
        cfg.proto = (atoi(tmp) == 1) ? RS485_PROTO_XYE : RS485_PROTO_MODBUS;
    }

    if (cfg.slave_address == 0 || cfg.slave_address > 247) {
        cfg.slave_address = 1;
    }
    if (cfg.timeout_ms < 10) cfg.timeout_ms = 10;

    esp_err_t err = rs485_set_config(&cfg);
    if (err != ESP_OK) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    /* Fix15: зелёная кнопка «Сохранить» (форма настроек сверху) сохраняет и
       список заданий «Master Modbus» + флаг автопродолжения чтения —
       после перезагрузки всё восстанавливается на свои места. */
    rs485_poll_cfg_save();
    rs485_entities_save();

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix34: СТАТУС ЗАГРУЗКИ КОНТРОЛЛЕРА
// app_main отмечает этапы (webserver_boot_stage), задача статуса раз в 500 мс
// вызывает webserver_boot_tick(): «инициализация завершена + есть IP» -> Готов.
// Бейдж в шапке интерфейса читает поля boot_ready / boot_stage из /api/status.
// (Блок объявлен ДО status_get_handler — обработчик использует переменные.)
// ============================================
static volatile bool s_boot_init_done = false;
static volatile bool s_boot_ready = false;
static char s_boot_stage[64] = "Инициализация...";

void webserver_boot_stage(const char *stage)
{
    if (!stage) return;
    strncpy(s_boot_stage, stage, sizeof(s_boot_stage) - 1);
    s_boot_stage[sizeof(s_boot_stage) - 1] = '\0';
    ESP_LOGI(TAG, "Загрузка: %s", stage);
}

void webserver_boot_init_done(void)
{
    s_boot_init_done = true;
    strncpy(s_boot_stage, "Инициализация завершена — жду IP (Wi-Fi)", sizeof(s_boot_stage) - 1);
    s_boot_stage[sizeof(s_boot_stage) - 1] = '\0';
}

void webserver_boot_tick(bool network_up)
{
    if (s_boot_ready || !s_boot_init_done) return;
    if (network_up) {
        s_boot_ready = true;
        strncpy(s_boot_stage, "Готов к работе", sizeof(s_boot_stage) - 1);
        s_boot_stage[sizeof(s_boot_stage) - 1] = '\0';
        ESP_LOGI(TAG, "Контроллер полностью загрузился и готов выполнять команды");
    }
}

bool webserver_is_boot_ready(void)
{
    return s_boot_ready;
}

// ============================================
// ОБРАБОТЧИК GET /api/status (ЭТАП 4: + eth/mqtt/uptime/heap/name/ver)
// ============================================
static esp_err_t status_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* HOTFIX: опрос раз в секунду — не заваливаем лог */

    if (g_status == NULL) {
        const char *json = "{\"gpio\":[false,false,false,false,false,false],\"ip\":\"0.0.0.0\",\"wifi\":false,\"mqtt\":false,\"uptime\":0,\"heap\":0,\"name\":\"DM4\",\"ver\":\"" DM4_FW_VERSION "\",\"boot_ready\":false,\"boot_stage\":\"Старт\"}";
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, json, strlen(json));
        return ESP_OK;
    }

    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON_AddStringToObject(root, "ip", g_status->ip_address);
    cJSON_AddBoolToObject(root, "wifi", g_status->wifi_connected);

    // Расширенный статус для чипов интерфейса
    cJSON_AddBoolToObject(root, "mqtt", mqtt_manager_is_connected());

    mqtt_settings_t s;
    mqtt_manager_get_settings(&s);
    cJSON_AddStringToObject(root, "name", s.device_name);

    // Флаги для интерфейса (иконки MQTT/NET/RS485, модули, Wi-Fi, префикс HA)
    // NET-иконки (публикация объектов в локальную сеть)
    cJSON *gpio_net = cJSON_AddArrayToObject(root, "gpio_net");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        cJSON_AddItemToArray(gpio_net, cJSON_CreateBool(modules_gpio_net_enabled(i)));
    }
    // Значки RS485 (строки в «Карте slave-регистров»)
    cJSON *rs485_gpio = cJSON_AddArrayToObject(root, "rs485_gpio");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        cJSON_AddItemToArray(rs485_gpio, cJSON_CreateBool(modules_gpio_rs_enabled(i)));
    }
    // Имена реле (для вкладки «Выходы»)
    cJSON *gpio_names = cJSON_AddArrayToObject(root, "gpio_names");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        char nm[CH_NAME_MAX_LEN];
        modules_gpio_name_get(i, nm, sizeof(nm));
        cJSON_AddItemToArray(gpio_names, cJSON_CreateString(nm));
    }
    // Комментарии реле (значок-блокнотик; пустая строка = серый значок)
    cJSON *gpio_comments = cJSON_AddArrayToObject(root, "gpio_comments");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        char cm[MODULES_COMMENT_MAX_LEN];
        modules_gpio_comment_get(i, cm, sizeof(cm));
        cJSON_AddItemToArray(gpio_comments, cJSON_CreateString(cm));
    }
    // Реле 1..6 (состояние + флаг MQTT)
    cJSON *gpio_arr = cJSON_AddArrayToObject(root, "gpio");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        cJSON_AddItemToArray(gpio_arr, cJSON_CreateBool(gpio_outputs_get(i)));
    }
    // Канал на месте или удалён (для карточек «Выходы»)
    cJSON *gpio_pr = cJSON_AddArrayToObject(root, "gpio_present");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        cJSON_AddItemToArray(gpio_pr, cJSON_CreateBool(gpio_outputs_present(i)));
    }
    // Режимы и настройки ШИМ реле (для вкладки «Выходы»)
    cJSON *gpio_mode_arr = cJSON_AddArrayToObject(root, "gpio_mode");
    cJSON *gpio_freq_arr = cJSON_AddArrayToObject(root, "gpio_freq");
    cJSON *gpio_bits_arr = cJSON_AddArrayToObject(root, "gpio_bits");
    cJSON *gpio_duty_arr = cJSON_AddArrayToObject(root, "gpio_duty");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        cJSON_AddItemToArray(gpio_mode_arr, cJSON_CreateNumber((int)gpio_outputs_mode(i)));
        cJSON_AddItemToArray(gpio_freq_arr, cJSON_CreateNumber(gpio_outputs_freq(i)));
        cJSON_AddItemToArray(gpio_bits_arr, cJSON_CreateNumber(gpio_outputs_bits(i)));
        cJSON_AddItemToArray(gpio_duty_arr, cJSON_CreateNumber(gpio_outputs_duty(i)));
    }
    cJSON *gpio_mq = cJSON_AddArrayToObject(root, "gpio_mqtt");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        cJSON_AddItemToArray(gpio_mq, cJSON_CreateBool(modules_gpio_mqtt_enabled(i)));
    }
    /* Fix39: поведение при перезагрузке — реле 1..6 (переходов к реле нет:
       ton/toff = 0 для совместимости с общим окном настроек интерфейса) */
    cJSON *gpio_ton = cJSON_AddArrayToObject(root, "gpio_ton");
    cJSON *gpio_toff = cJSON_AddArrayToObject(root, "gpio_toff");
    cJSON *gpio_boot = cJSON_AddArrayToObject(root, "gpio_boot");
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        float ton = 0, toff = 0;
        int boot = 0;
        gpio_outputs_conf_get(i, &ton, &toff, &boot);
        cJSON_AddItemToArray(gpio_ton, cJSON_CreateNumber((double)ton));
        cJSON_AddItemToArray(gpio_toff, cJSON_CreateNumber((double)toff));
        cJSON_AddItemToArray(gpio_boot, cJSON_CreateNumber(boot));
    }
    cJSON *mods = cJSON_AddObjectToObject(root, "modules");
    cJSON_AddBoolToObject(mods, "rs485", modules_rs485_enabled());
    cJSON_AddBoolToObject(root, "wifi_en", wifi_is_enabled());
    cJSON_AddStringToObject(root, "ha_prefix", s.prefix);
    cJSON_AddStringToObject(root, "dev_id", mqtt_manager_get_device_id());

    cJSON_AddNumberToObject(root, "uptime", (double)(esp_timer_get_time() / 1000000ULL));
    cJSON_AddNumberToObject(root, "heap", (double)esp_get_free_heap_size());
    cJSON_AddStringToObject(root, "ver", DM4_FW_VERSION);

    /* Fix34: индикатор готовности контроллера — бейдж «Загрузка…/Готов» в шапке.
       boot_ready = инициализация завершена И есть IP (Wi-Fi). */
    cJSON_AddBoolToObject(root, "boot_ready", s_boot_ready);
    cJSON_AddStringToObject(root, "boot_stage", s_boot_stage);

    char *response = cJSON_Print(root);
    cJSON_Delete(root);
    if (!response) { httpd_resp_send_500(req); return ESP_FAIL; }   /* Fix27: нет памяти */

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, response, strlen(response));
    free(response);

    return ESP_OK;
}

// ============================================
// ОБРАБОТЧИК POST /api/set_all — «Выключить всё» (все реле ВЫКЛ)
// ============================================
static esp_err_t set_all_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);
    char buffer[128];
    int ret = 0;
    if (recv_body(req, buffer, sizeof(buffer), &ret) != ESP_OK) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buffer);
    if (root == NULL) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    /* «Выключить всё» — гасит все 6 реле (в том числе ШИМ — яркость 0) */
    for (int i = 0; i < GPIO_OUT_COUNT; i++) {
        gpio_outputs_set(i, false);
        mqtt_manager_publish_gpio_state(i);
    }
    ESP_LOGI(TAG, "Set ALL outputs OFF (web)");

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// ЭТАП 4: GET /api/mqtt — текущие настройки MQTT (для формы в интерфейсе)
// ============================================
static esp_err_t mqtt_api_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* HOTFIX: периодический опрос */

    mqtt_settings_t s;
    mqtt_manager_get_settings(&s);

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    cJSON_AddBoolToObject(root, "enabled", s.enabled);
    cJSON_AddStringToObject(root, "host", s.host);
    cJSON_AddNumberToObject(root, "port", (double)s.port);
    cJSON_AddStringToObject(root, "user", s.user);
    cJSON_AddStringToObject(root, "pass", s.pass);   // пароль отдаётся как был введён (старое поведение страницы /settings)
    cJSON_AddStringToObject(root, "device_name", s.device_name);
    cJSON_AddStringToObject(root, "prefix", s.prefix);   // Fix2: префикс автодискавери HA

    char *out = cJSON_Print(root);
    cJSON_Delete(root);
    if (!out) { httpd_resp_send_500(req); return ESP_FAIL; }   /* Fix27: нет памяти */

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// ============================================
// ЭТАП 4: POST /api/system/reboot — перезагрузка из интерфейса
// ============================================
static esp_err_t reboot_post_handler(httpd_req_t *req) {
    ESP_LOGW(TAG, ">>> POST %s — перезагрузка по команде из web", req->uri);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    // дать ответу уйти в сеть, потом перезапуск
    vTaskDelay(pdMS_TO_TICKS(300));
    esp_restart();
    return ESP_OK;   // сюда не доходит
}

// ============================================
// ОБРАБОТЧИК GET /api/automation
// ============================================
static esp_err_t automation_api_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* HOTFIX: периодический опрос */

    cJSON *root = cJSON_CreateObject();
    cJSON *rules_json = cJSON_AddArrayToObject(root, "rules");

    uint8_t count = automation_get_rule_count();
    for (uint8_t i = 0; i < count; i++) {
        automation_rule_t rule;
        automation_state_t state;
        if (automation_get_rule(i, &rule)) {
            automation_get_state(i, &state);

            cJSON *r = cJSON_CreateObject();
            cJSON_AddNumberToObject(r, "id", i);
            cJSON_AddStringToObject(r, "name", rule.name);
            cJSON_AddBoolToObject(r, "enabled", rule.enabled);
            cJSON_AddBoolToObject(r, "resume_state", rule.resume_state);
            cJSON_AddNumberToObject(r, "on_delay", rule.on_delay);
            cJSON_AddNumberToObject(r, "off_delay", rule.off_delay);
            cJSON_AddNumberToObject(r, "branch_count", rule.branch_count);

            /* Fix13: ветки «ЕСЛИ→ТО» */
            cJSON *brs = cJSON_AddArrayToObject(r, "branches");
            uint8_t nb = rule.branch_count;
            if (nb < 1) nb = 1;
            if (nb > MAX_RULE_BRANCHES) nb = MAX_RULE_BRANCHES;
            for (uint8_t b = 0; b < nb; b++) {
                const automation_branch_t *br = &rule.branches[b];
                cJSON *o = cJSON_CreateObject();
                cJSON_AddNumberToObject(o, "sensor_type", br->sensor_type);
                cJSON_AddNumberToObject(o, "input_channel", br->input_channel);
                cJSON_AddNumberToObject(o, "condition_type", br->condition_type);
                cJSON_AddNumberToObject(o, "min_value", br->min_value);
                cJSON_AddNumberToObject(o, "max_value", br->max_value);
                cJSON_AddNumberToObject(o, "hysteresis", br->hysteresis);
                cJSON_AddNumberToObject(o, "output_channel", br->output_channel);
                cJSON_AddNumberToObject(o, "action", br->action);
                cJSON_AddNumberToObject(o, "brightness", br->brightness);
                cJSON_AddNumberToObject(o, "pulse_ms", br->pulse_ms);   // Fix15
                cJSON_AddNumberToObject(o, "off_behavior", br->off_behavior);
                cJSON_AddStringToObject(o, "net_id", br->net_id);
                cJSON_AddNumberToObject(o, "target_kind", br->target_kind);   // Fix29: 0=реле этого устройства, 1=сетевой объект
                cJSON_AddStringToObject(o, "out_id", br->out_id);             // Fix29: ID сетевого объекта (target 1)
                cJSON_AddNumberToObject(o, "days_mask", br->days_mask);       // Fix30: дни триггера «Время»
                cJSON_AddNumberToObject(o, "date_ymd", (double)br->date_ymd); // Fix30: дата «Точного времени»
                cJSON_AddItemToArray(brs, o);
            }

            /* плоские поля ветки 0 — для совместимости со старыми клиентами */
            cJSON_AddNumberToObject(r, "sensor_type", rule.branches[0].sensor_type);
            cJSON_AddNumberToObject(r, "input_channel", rule.branches[0].input_channel);
            cJSON_AddNumberToObject(r, "condition_type", rule.branches[0].condition_type);
            cJSON_AddNumberToObject(r, "min_value", rule.branches[0].min_value);
            cJSON_AddNumberToObject(r, "max_value", rule.branches[0].max_value);
            cJSON_AddNumberToObject(r, "hysteresis", rule.branches[0].hysteresis);
            cJSON_AddNumberToObject(r, "output_channel", rule.branches[0].output_channel);
            cJSON_AddNumberToObject(r, "action", rule.branches[0].action);
            cJSON_AddNumberToObject(r, "brightness", rule.branches[0].brightness);
            cJSON_AddStringToObject(r, "net_id", rule.branches[0].net_id);
            cJSON_AddNumberToObject(r, "target_kind", rule.branches[0].target_kind);   // Fix29
            cJSON_AddStringToObject(r, "out_id", rule.branches[0].out_id);             // Fix29

            cJSON_AddBoolToObject(r, "condition_met", state.condition_met);
            cJSON_AddBoolToObject(r, "output_active", state.output_active);
            cJSON_AddNumberToObject(r, "last_reading", state.last_reading);
            cJSON_AddItemToArray(rules_json, r);
        }
    }

    char *json = cJSON_Print(root);
    if (!json) { cJSON_Delete(root); httpd_resp_send_500(req); return ESP_FAIL; }   /* Fix27: нет памяти */
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    free(json);
    cJSON_Delete(root);
    return ESP_OK;
}

// ============================================
// ОБРАБОТЧИК POST /api/automation
// ============================================
static esp_err_t automation_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    /* Fix13: правило с ветками может превышать 512 байт — читаем до 2 КБ.
       Fix27: буфер 2048+1 — запас под '\0' (тело ровно 2048 больше не
       пишет за границу буфера); тело читается целиком (recv_body). */
    int total = (int)req->content_len;
    if (total <= 0 || total > 2048) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body size");
        return ESP_FAIL;
    }
    char buf[2048 + 1];
    int received = 0;
    if (recv_body(req, buf, sizeof(buf), &received) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *id_obj = cJSON_GetObjectItem(root, "id");
    if (!id_obj || !cJSON_IsNumber(id_obj)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing id");
        return ESP_FAIL;
    }

    int id = id_obj->valueint;

    automation_rule_t rule = {0};
    cJSON *item;
    item = cJSON_GetObjectItem(root, "name"); if (item && cJSON_IsString(item)) strncpy(rule.name, item->valuestring, sizeof(rule.name) - 1);
    item = cJSON_GetObjectItem(root, "enabled"); if (item && cJSON_IsBool(item)) rule.enabled = cJSON_IsTrue(item);
    item = cJSON_GetObjectItem(root, "resume_state"); if (item && cJSON_IsBool(item)) rule.resume_state = cJSON_IsTrue(item);
    item = cJSON_GetObjectItem(root, "off_delay"); if (item && cJSON_IsNumber(item)) rule.off_delay = (uint16_t)item->valueint;
    item = cJSON_GetObjectItem(root, "on_delay");  if (item && cJSON_IsNumber(item)) rule.on_delay = (uint16_t)item->valueint;

    /* Fix13: ветки «ЕСЛИ→ТО». Если веток нет — собрать ветку 0 из плоских
       полей (обратная совместимость со старыми клиентами). */
    cJSON *brs = cJSON_GetObjectItem(root, "branches");
    if (brs && cJSON_IsArray(brs)) {
        int nb = cJSON_GetArraySize(brs);
        if (nb > MAX_RULE_BRANCHES) nb = MAX_RULE_BRANCHES;
        if (nb < 1) nb = 1;
        rule.branch_count = (uint8_t)nb;
        for (int b = 0; b < nb; b++) {
            cJSON *bi = cJSON_GetArrayItem(brs, b);
            if (!bi) continue;
            automation_branch_t *br = &rule.branches[b];
            memset(br, 0, sizeof(*br));
            item = cJSON_GetObjectItem(bi, "sensor_type");    if (item && cJSON_IsNumber(item)) br->sensor_type = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(bi, "input_channel");  if (item && cJSON_IsNumber(item)) br->input_channel = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(bi, "condition_type"); if (item && cJSON_IsNumber(item)) br->condition_type = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(bi, "min_value");      if (item && cJSON_IsNumber(item)) br->min_value = (float)item->valuedouble;
            item = cJSON_GetObjectItem(bi, "max_value");      if (item && cJSON_IsNumber(item)) br->max_value = (float)item->valuedouble;
            item = cJSON_GetObjectItem(bi, "hysteresis");     if (item && cJSON_IsNumber(item)) br->hysteresis = (float)item->valuedouble;
            item = cJSON_GetObjectItem(bi, "output_channel"); if (item && cJSON_IsNumber(item)) br->output_channel = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(bi, "action");         if (item && cJSON_IsNumber(item)) br->action = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(bi, "brightness");     if (item && cJSON_IsNumber(item)) br->brightness = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(bi, "pulse_ms");       if (item && cJSON_IsNumber(item)) br->pulse_ms = (uint16_t)item->valueint;   // Fix15: импульс
            item = cJSON_GetObjectItem(bi, "off_behavior");   if (item && cJSON_IsNumber(item)) {
                br->off_behavior = (item->valueint == 1) ? RULE_OFF_NOTHING : RULE_OFF_TURN_OFF;
            }
            item = cJSON_GetObjectItem(bi, "net_id");
            if (item && cJSON_IsString(item) && item->valuestring) {
                strncpy(br->net_id, item->valuestring, sizeof(br->net_id) - 1);
                br->net_id[sizeof(br->net_id) - 1] = '\0';
            }
            /* Fix29: цель «ТО» — 0=реле этого устройства, 1=сетевой объект */
            item = cJSON_GetObjectItem(bi, "target_kind");
            if (item && cJSON_IsNumber(item)) {
                int tk = item->valueint;
                br->target_kind = (tk == TARGET_NET) ? (uint8_t)TARGET_NET : TARGET_LOCAL;
            }
            item = cJSON_GetObjectItem(bi, "out_id");
            if (item && cJSON_IsString(item) && item->valuestring) {
                strncpy(br->out_id, item->valuestring, sizeof(br->out_id) - 1);
                br->out_id[sizeof(br->out_id) - 1] = '\0';
            }
            if (br->target_kind == TARGET_NET && br->out_id[0] == '\0') br->target_kind = TARGET_LOCAL;
            /* Fix30: календарный фильтр триггера «Время» (дни недели/дата) */
            item = cJSON_GetObjectItem(bi, "days_mask");
            if (item && cJSON_IsNumber(item)) br->days_mask = (uint8_t)(item->valueint & 0x7F);
            item = cJSON_GetObjectItem(bi, "date_ymd");
            if (item && cJSON_IsNumber(item) && item->valuedouble > 0) br->date_ymd = (uint32_t)item->valuedouble;
        }
    } else {
        cJSON *flat = root;
        automation_branch_t *br = &rule.branches[0];
        item = cJSON_GetObjectItem(flat, "sensor_type"); if (item && cJSON_IsNumber(item)) br->sensor_type = item->valueint;
        item = cJSON_GetObjectItem(flat, "input_channel"); if (item && cJSON_IsNumber(item)) br->input_channel = item->valueint;
        item = cJSON_GetObjectItem(flat, "condition_type"); if (item && cJSON_IsNumber(item)) br->condition_type = item->valueint;
        item = cJSON_GetObjectItem(flat, "min_value"); if (item && cJSON_IsNumber(item)) br->min_value = item->valuedouble;
        item = cJSON_GetObjectItem(flat, "max_value"); if (item && cJSON_IsNumber(item)) br->max_value = item->valuedouble;
        item = cJSON_GetObjectItem(flat, "hysteresis"); if (item && cJSON_IsNumber(item)) br->hysteresis = item->valuedouble;
        item = cJSON_GetObjectItem(flat, "output_channel"); if (item && cJSON_IsNumber(item)) br->output_channel = item->valueint;
        item = cJSON_GetObjectItem(flat, "action"); if (item && cJSON_IsNumber(item)) br->action = item->valueint;
        item = cJSON_GetObjectItem(flat, "brightness"); if (item && cJSON_IsNumber(item)) br->brightness = item->valueint;
        item = cJSON_GetObjectItem(flat, "pulse_ms"); if (item && cJSON_IsNumber(item)) br->pulse_ms = (uint16_t)item->valueint;   // Fix15
        item = cJSON_GetObjectItem(flat, "net_id");
        if (item && cJSON_IsString(item) && item->valuestring) {
            strncpy(br->net_id, item->valuestring, sizeof(br->net_id) - 1);
            br->net_id[sizeof(br->net_id) - 1] = '\0';
        }
        /* Fix29: цель «ТО» (плоский формат старых клиентов — всегда локальная) */
        item = cJSON_GetObjectItem(flat, "target_kind");
        if (item && cJSON_IsNumber(item) && item->valueint == TARGET_NET) {
            br->target_kind = TARGET_NET;
            item = cJSON_GetObjectItem(flat, "out_id");
            if (item && cJSON_IsString(item) && item->valuestring) {
                strncpy(br->out_id, item->valuestring, sizeof(br->out_id) - 1);
                br->out_id[sizeof(br->out_id) - 1] = '\0';
            }
            if (br->out_id[0] == '\0') br->target_kind = TARGET_LOCAL;
        }
        br->off_behavior = RULE_OFF_TURN_OFF;
        rule.branch_count = 1;
    }

    // Допустимые типы источника: 3=Modbus-объект,
    // 4=сетевой объект (свои NET + объекты соседей по mDNS),
    // 5=функциональный блок (индекс блока в input_channel),
    // 6=время суток (минуты от 00:00 в min/max).
    // Типы 0..2 (AIN/Temp/кнопка) удалены вместе с модулями платы.
    for (int b = 0; b < rule.branch_count; b++) {
        if (rule.branches[b].sensor_type < SENSOR_TYPE_MODBUS ||
            rule.branches[b].sensor_type > SENSOR_TYPE_TIME) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad sensor_type");
            return ESP_FAIL;
        }
    }

    if (id == -1) {
        uint8_t new_id = 0;
        if (!automation_add_rule(&rule, &new_id)) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Max rules reached");
            return ESP_FAIL;
        }
    } else {
        if (!automation_update_rule((uint8_t)id, &rule)) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid rule id");
            return ESP_FAIL;
        }
    }

    cJSON_Delete(root);
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// ОБРАБОТЧИК DELETE /api/automation/delete
// ============================================
static esp_err_t automation_api_delete_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> DELETE %s", req->uri);

    char query[64] = {0};
    httpd_req_get_url_query_str(req, query, sizeof(query));

    char id_str[8] = {0};
    if (httpd_query_key_value(query, "id", id_str, sizeof(id_str)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing id");
        return ESP_FAIL;
    }

    int id = atoi(id_str);
    if (id < 0 || id >= MAX_AUTOMATION_RULES) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid id");
        return ESP_FAIL;
    }

    if (!automation_delete_rule((uint8_t)id)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Rule not found");
        return ESP_FAIL;
    }

    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix22: ФУНКЦИОНАЛЬНЫЕ БЛОКИ (UDFB)
// GET    /api/autoblock          — список блоков + состояние каждого
// POST   /api/autoblock          — добавить (id=-1) / обновить (id>=0)
// DELETE /api/autoblock/delete   — удалить блок по индексу
// ============================================
static esp_err_t autoblock_api_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* периодический опрос */

    cJSON *root = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(root, "blocks");

    uint8_t count = autoblock_get_count();
    for (uint8_t i = 0; i < count; i++) {
        autoblock_t b;
        autoblock_state_t st;
        if (!autoblock_get(i, &b)) continue;
        autoblock_get_state(i, &st);

        cJSON *o = cJSON_CreateObject();
        /* id = индекс в массиве (как у правил automation: GET возвращает
           позицию, POST принимает её же; стабильный b.id остаётся внутри) */
        cJSON_AddNumberToObject(o, "id", i);
        cJSON_AddStringToObject(o, "name", b.name);
        cJSON_AddBoolToObject(o, "enabled", b.enabled);
        cJSON_AddNumberToObject(o, "logic", b.logic);
        cJSON_AddNumberToObject(o, "min_on_s", b.min_on_s);
        cJSON_AddNumberToObject(o, "param_count", b.param_count);

        /* Fix23: «ТОГДА» — действие блока (для редактора и списка) */
        cJSON_AddNumberToObject(o, "action_type", b.action_type);
        cJSON_AddNumberToObject(o, "action_channel", b.action_channel);
        cJSON_AddNumberToObject(o, "action_brightness", b.action_brightness);
        cJSON_AddNumberToObject(o, "action_pulse_ms", b.action_pulse_ms);
        cJSON_AddNumberToObject(o, "action_off_behavior", b.action_off_behavior);
        cJSON_AddNumberToObject(o, "action_target", b.action_target);   // Fix29: 0=реле этого устройства, 1=сетевой объект
        cJSON_AddStringToObject(o, "action_out_id", b.action_out_id);   // Fix29: ID сетевого объекта (target 1)

        cJSON *ps = cJSON_AddArrayToObject(o, "params");
        for (uint8_t p = 0; p < b.param_count; p++) {
            const autoblock_param_t *pa = &b.params[p];
            cJSON *q = cJSON_CreateObject();
            cJSON_AddNumberToObject(q, "sensor_type", pa->sensor_type);
            cJSON_AddNumberToObject(q, "input_channel", pa->input_channel);
            cJSON_AddStringToObject(q, "net_id", pa->net_id);
            cJSON_AddNumberToObject(q, "condition_type", pa->condition_type);
            cJSON_AddNumberToObject(q, "min_value", pa->min_value);
            cJSON_AddNumberToObject(q, "max_value", pa->max_value);
            cJSON_AddNumberToObject(q, "hysteresis", pa->hysteresis);
            cJSON_AddNumberToObject(q, "days_mask", pa->days_mask);       // Fix30
            cJSON_AddNumberToObject(q, "date_ymd", (double)pa->date_ymd); // Fix30
            cJSON_AddItemToArray(ps, q);
        }

        /* состояние для UI */
        cJSON_AddBoolToObject(o, "result", st.result);
        cJSON *met = cJSON_AddArrayToObject(o, "param_met");
        cJSON *vals = cJSON_AddArrayToObject(o, "reading");
        for (uint8_t p = 0; p < b.param_count; p++) {
            cJSON_AddItemToArray(met, cJSON_CreateBool(st.param_met[p]));
            cJSON_AddItemToArray(vals, cJSON_CreateNumber(st.reading[p]));
        }
        cJSON_AddItemToArray(arr, o);
    }

    char *json = cJSON_Print(root);
    if (!json) { cJSON_Delete(root); httpd_resp_send_500(req); return ESP_FAIL; }   /* Fix27: нет памяти */
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    free(json);
    cJSON_Delete(root);
    return ESP_OK;
}

static esp_err_t autoblock_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    if (req->content_len <= 0 || req->content_len > 2048) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body size");
        return ESP_FAIL;
    }
    /* Fix27: буфер 2048+1 — запас под '\0'; тело читается целиком (recv_body) */
    char buf[2048 + 1];
    int received = 0;
    if (recv_body(req, buf, sizeof(buf), &received) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *id_obj = cJSON_GetObjectItem(root, "id");
    if (!id_obj || !cJSON_IsNumber(id_obj)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing id");
        return ESP_FAIL;
    }
    int id = id_obj->valueint;

    autoblock_t b = {0};
    cJSON *item;
    item = cJSON_GetObjectItem(root, "name");
    if (item && cJSON_IsString(item) && item->valuestring) {
        strncpy(b.name, item->valuestring, sizeof(b.name) - 1);
    }
    item = cJSON_GetObjectItem(root, "enabled"); if (item && cJSON_IsBool(item)) b.enabled = cJSON_IsTrue(item);
    item = cJSON_GetObjectItem(root, "logic");   if (item && cJSON_IsNumber(item)) b.logic = (item->valueint == 1) ? 1 : 0;
    item = cJSON_GetObjectItem(root, "min_on_s");if (item && cJSON_IsNumber(item)) b.min_on_s = (uint16_t)item->valueint;

    /* Fix23: «ТОГДА» — действие. По умолчанию (старый клиент / поле не
       передано) — действия нет, блок остаётся только источником КОГДА. */
    b.action_type = AUTOBLOCK_ACTION_NONE;
    item = cJSON_GetObjectItem(root, "action_type");
    if (item && cJSON_IsNumber(item)) {
        int at = item->valueint;
        if (at >= AUTOBLOCK_ACTION_NONE && at <= 4) b.action_type = (int8_t)at;
    }
    item = cJSON_GetObjectItem(root, "action_channel");      if (item && cJSON_IsNumber(item)) b.action_channel = (uint8_t)item->valueint;
    item = cJSON_GetObjectItem(root, "action_brightness");   if (item && cJSON_IsNumber(item)) b.action_brightness = (uint8_t)item->valueint;
    item = cJSON_GetObjectItem(root, "action_pulse_ms");     if (item && cJSON_IsNumber(item)) b.action_pulse_ms = (uint16_t)item->valueint;
    item = cJSON_GetObjectItem(root, "action_off_behavior"); if (item && cJSON_IsNumber(item)) b.action_off_behavior = (item->valueint == 1) ? 1 : 0;
    /* Fix29: цель «ТОГДА» блока — 0=реле этого устройства, 1=сетевой объект */
    b.action_target = 0;
    item = cJSON_GetObjectItem(root, "action_target");
    if (item && cJSON_IsNumber(item) && item->valueint == 1) b.action_target = 1;
    item = cJSON_GetObjectItem(root, "action_out_id");
    if (item && cJSON_IsString(item) && item->valuestring) {
        strncpy(b.action_out_id, item->valuestring, sizeof(b.action_out_id) - 1);
        b.action_out_id[sizeof(b.action_out_id) - 1] = '\0';
    }
    if (b.action_target == 1 && b.action_out_id[0] == '\0') b.action_target = 0;
    /* валидация действия */
    if (b.action_type >= 0) {
        /* Fix29: на плате 6 реле (0..5) — раньше проверка отсекала реле 5/6 */
        if (b.action_target == 0 && b.action_channel >= GPIO_OUT_COUNT) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad action_channel");
            return ESP_FAIL;
        }
        if (b.action_brightness > 100) b.action_brightness = 100;
        if (b.action_pulse_ms == 0) b.action_pulse_ms = 10;
        if (b.action_off_behavior > 1) b.action_off_behavior = 1;
    }

    cJSON *ps = cJSON_GetObjectItem(root, "params");
    if (ps && cJSON_IsArray(ps)) {
        int np = cJSON_GetArraySize(ps);
        if (np > MAX_BLOCK_PARAMS) np = MAX_BLOCK_PARAMS;
        b.param_count = (uint8_t)np;
        for (int p = 0; p < np; p++) {
            cJSON *pi = cJSON_GetArrayItem(ps, p);
            if (!pi) continue;
            autoblock_param_t *pa = &b.params[p];
            memset(pa, 0, sizeof(*pa));
            item = cJSON_GetObjectItem(pi, "sensor_type");    if (item && cJSON_IsNumber(item)) pa->sensor_type = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(pi, "input_channel");  if (item && cJSON_IsNumber(item)) pa->input_channel = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(pi, "condition_type"); if (item && cJSON_IsNumber(item)) pa->condition_type = (uint8_t)item->valueint;
            item = cJSON_GetObjectItem(pi, "min_value");      if (item && cJSON_IsNumber(item)) pa->min_value = (float)item->valuedouble;
            item = cJSON_GetObjectItem(pi, "max_value");      if (item && cJSON_IsNumber(item)) pa->max_value = (float)item->valuedouble;
            item = cJSON_GetObjectItem(pi, "hysteresis");     if (item && cJSON_IsNumber(item)) pa->hysteresis = (float)item->valuedouble;
            /* Fix30: календарный фильтр «Времени» (дни недели/дата) */
            item = cJSON_GetObjectItem(pi, "days_mask");      if (item && cJSON_IsNumber(item)) pa->days_mask = (uint8_t)(item->valueint & 0x7F);
            item = cJSON_GetObjectItem(pi, "date_ymd");       if (item && cJSON_IsNumber(item) && item->valuedouble > 0) pa->date_ymd = (uint32_t)item->valuedouble;
            item = cJSON_GetObjectItem(pi, "net_id");
            if (item && cJSON_IsString(item) && item->valuestring) {
                strncpy(pa->net_id, item->valuestring, sizeof(pa->net_id) - 1);
                pa->net_id[sizeof(pa->net_id) - 1] = '\0';
            }
            /* В блоках допускаются Modbus(3)/сеть(4)/время суток (6) */
            if (pa->sensor_type != SENSOR_TYPE_MODBUS &&
                pa->sensor_type != SENSOR_TYPE_NETOBJ &&
                pa->sensor_type != SENSOR_TYPE_TIME) {
                cJSON_Delete(root);
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad param sensor_type");
                return ESP_FAIL;
            }
            /* Fix30: «Точное время» (6) допустим только у источника «Время»; остальным
               источникам — как раньше, не выше CONDITION_DELTA (5) */
            if ((pa->sensor_type != SENSOR_TYPE_TIME && pa->condition_type > CONDITION_DELTA) ||
                pa->condition_type > CONDITION_EXACT_TIME) {
                cJSON_Delete(root);
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad param condition_type");
                return ESP_FAIL;
            }
        }
    } else {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing params");
        return ESP_FAIL;
    }
    if (b.param_count < 1) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty block");
        return ESP_FAIL;
    }

    if (id == -1) {
        uint8_t new_idx = 0;
        if (!autoblock_add(&b, &new_idx)) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Max blocks reached");
            return ESP_FAIL;
        }
    } else {
        if (id < 0 || id >= autoblock_get_count() || !autoblock_update((uint8_t)id, &b)) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid block id");
            return ESP_FAIL;
        }
    }

    cJSON_Delete(root);
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

static esp_err_t autoblock_api_delete_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> DELETE %s", req->uri);

    char query[64] = {0};
    httpd_req_get_url_query_str(req, query, sizeof(query));

    char id_str[8] = {0};
    if (httpd_query_key_value(query, "id", id_str, sizeof(id_str)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing id");
        return ESP_FAIL;
    }

    int id = atoi(id_str);
    if (id < 0 || id >= MAX_AUTO_BLOCKS) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid id");
        return ESP_FAIL;
    }

    if (!autoblock_delete((uint8_t)id)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Block not found");
        return ESP_FAIL;
    }

    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// ОБРАБОТЧИК GET /rs485/status (ЭТАП 4: + timeout; Fix2: + enabled)
// ============================================
static esp_err_t rs485_status_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* HOTFIX: периодический опрос */

    rs485_config_t cfg;
    rs485_get_config(&cfg);

    char json[320];
    snprintf(json, sizeof(json),
             "{\"enabled\":%s,\"mode\":%d,\"baud\":%lu,\"addr\":%u,\"timeout\":%u,\"proto\":%d,\"frames\":%lu,\"errors\":%lu"
             ",\"rx\":%lu,\"tx\":%lu}",
             rs485_is_initialized() ? "true" : "false",
             cfg.mode, (unsigned long)cfg.baud_rate, (unsigned)cfg.slave_address,
             (unsigned)cfg.timeout_ms, (int)cfg.proto,
             (unsigned long)rs485_get_frame_count(), (unsigned long)rs485_get_error_count(),
             (unsigned long)rs485_get_rx_total(), (unsigned long)rs485_get_tx_total());

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    return ESP_OK;
}

// Fix7: POST /api/rs485/read — чтение любого типа регистров.
// {"slave":1,"fc":3,"reg":0,"count":4}
// fc: 1=Coils, 2=Discrete Inputs, 3=Holding Registers, 4=Input Registers
static esp_err_t rs485_api_read_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[256];   /* Fix27: 128 → 256 + полное чтение тела */
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }
    buf[ret] = '\0';

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *slave_obj = cJSON_GetObjectItem(root, "slave");
    cJSON *reg_obj   = cJSON_GetObjectItem(root, "reg");
    cJSON *count_obj = cJSON_GetObjectItem(root, "count");
    cJSON *fc_obj    = cJSON_GetObjectItem(root, "fc");

    if (!cJSON_IsNumber(slave_obj) || !cJSON_IsNumber(reg_obj) || !cJSON_IsNumber(count_obj)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing fields");
        return ESP_FAIL;
    }

    uint8_t slave = (uint8_t)slave_obj->valueint;
    uint16_t reg = (uint16_t)reg_obj->valueint;
    uint16_t count = (uint16_t)count_obj->valueint;
    uint8_t fc = (cJSON_IsNumber(fc_obj) && fc_obj->valueint >= 1 && fc_obj->valueint <= 4)
                 ? (uint8_t)fc_obj->valueint : 3;

    if (fc >= 3 && count > 125) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Count too high (max 125)");
        return ESP_FAIL;
    }
    if (fc < 3 && count > 2000) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Count too high (max 2000)");
        return ESP_FAIL;
    }

    uint16_t values[2000];
    esp_err_t err = rs485_master_read(slave, fc, reg, count, values);
    if (err != ESP_OK) {
        cJSON_Delete(root);
        httpd_resp_set_type(req, "application/json");
        if (err == ESP_ERR_TIMEOUT) {
            httpd_resp_sendstr(req, "{\"error\":\"timeout\",\"hint\":\"Устройство не ответило. Проверьте подключение A/B/GND, адрес и скорость устройства.\"}");
        } else if (err == ESP_ERR_INVALID_CRC) {
            httpd_resp_sendstr(req, "{\"error\":\"crc\",\"hint\":\"Ответ пришёл с битым CRC: помехи на линии или неверная скорость.\"}");
        } else {
            httpd_resp_sendstr(req, "{\"error\":\"read failed\",\"hint\":\"Некорректный ответ устройства (длина/функция).\"}");
        }
        return ESP_OK;
    }

    cJSON *resp = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(resp, "values");
    for (uint16_t i = 0; i < count; i++) {
        cJSON_AddItemToArray(arr, cJSON_CreateNumber(values[i]));
    }
    cJSON_AddNumberToObject(resp, "fc", fc);
    cJSON_AddNumberToObject(resp, "reg", reg);

    char *json = cJSON_Print(resp);
    if (!json) { cJSON_Delete(resp); httpd_resp_send_500(req); return ESP_FAIL; }   /* Fix27: нет памяти */
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    free(json);
    cJSON_Delete(resp);
    cJSON_Delete(root);
    return ESP_OK;
}

// POST /api/rs485/write — запись в Coil (fc=5) или Holding Register (fc=6)
// {"slave":1,"fc":6,"reg":0,"value":500}
static esp_err_t rs485_api_write_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[256];   /* Fix27: 128 → 256 + полное чтение тела */
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }
    buf[ret] = '\0';

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *slave_obj = cJSON_GetObjectItem(root, "slave");
    cJSON *reg_obj   = cJSON_GetObjectItem(root, "reg");
    cJSON *value_obj = cJSON_GetObjectItem(root, "value");
    cJSON *fc_obj    = cJSON_GetObjectItem(root, "fc");

    if (!cJSON_IsNumber(slave_obj) || !cJSON_IsNumber(reg_obj) || !cJSON_IsNumber(value_obj)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing fields");
        return ESP_FAIL;
    }

    uint8_t slave = (uint8_t)slave_obj->valueint;
    uint16_t reg = (uint16_t)reg_obj->valueint;
    uint16_t value = (uint16_t)value_obj->valueint;
    uint8_t fc = (cJSON_IsNumber(fc_obj) && fc_obj->valueint == 5) ? 5 : 6;

    esp_err_t err = rs485_master_write(slave, fc, reg, value);
    if (err != ESP_OK) {
        cJSON_Delete(root);
        httpd_resp_set_type(req, "application/json");
        if (err == ESP_ERR_TIMEOUT) {
            httpd_resp_sendstr(req, "{\"error\":\"timeout\",\"hint\":\"Нет ответа устройства. Проверьте A/B/GND, адрес и скорость.\"}");
        } else {
            httpd_resp_sendstr(req, "{\"error\":\"write failed\",\"hint\":\"Некорректный ответ устройства.\"}");
        }
        return ESP_OK;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    cJSON_Delete(root);
    return ESP_OK;
}

// ============================================
// Fix39: POST /api/ch_conf — настройки выхода (окно шестерёнки):
//   {"kind":"gpio","index":0,"boot":1}
// boot — что с реле после перезагрузки: 0 = выключено, 1 = как до перезагрузки.
// ton/toff (переходы) к реле не применимы — принимаются и игнорируются.
// ============================================
static esp_err_t ch_conf_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[160] = {0};
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *kind_j  = cJSON_GetObjectItem(root, "kind");
    cJSON *idx_j   = cJSON_GetObjectItem(root, "index");
    cJSON *ton_j   = cJSON_GetObjectItem(root, "ton");
    cJSON *toff_j  = cJSON_GetObjectItem(root, "toff");
    cJSON *boot_j  = cJSON_GetObjectItem(root, "boot");

    if (!cJSON_IsString(kind_j) || !cJSON_IsNumber(idx_j)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
        return ESP_FAIL;
    }

    float ton  = (float)(cJSON_IsNumber(ton_j)  ? ton_j->valuedouble  : 0.0);
    float toff = (float)(cJSON_IsNumber(toff_j) ? toff_j->valuedouble : 0.0);
    int   boot = cJSON_IsNumber(boot_j) ? boot_j->valueint : 0;
    int   idx  = idx_j->valueint;

    esp_err_t err;
    if (strcmp(kind_j->valuestring, "gpio") == 0) {
        if (idx < 0 || idx >= GPIO_OUT_COUNT) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad index");
            return ESP_FAIL;
        }
        err = gpio_outputs_conf_set(idx, ton, toff, boot);
    } else {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad kind");
        return ESP_FAIL;
    }

    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    if (err != ESP_OK) {
        char msg[96];
        snprintf(msg, sizeof(msg), "{\"status\":\"error\",\"error\":\"%s\"}", esp_err_to_name(err));
        httpd_resp_sendstr(req, msg);
        return ESP_OK;
    }
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// POST /api/gpio — реле 1..6 платы ESP32-S3-Relay-6CH
// + режим «сухой контакт / ШИМ», частота, разрешение, яркость, имя:
// {"pin":0,"name":"Свет в зале"}          — имя выхода
// {"pin":0,"state":true}                  — включить/выключить
// {"pin":0,"mqtt":true}                   — значок MQTT
// {"pin":0,"mode":1,"freq":1000,"bits":10} — режим и настройки ШИМ
// {"pin":0,"duty":50}                     — яркость ШИМ, % (0 = выкл)
// Ошибки конфигурации (несовместимая частота/разрешение) возвращаются
// как {"status":"error","error":"..."} — текст показывается в интерфейсе.
// ============================================
static esp_err_t gpio_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[256] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *pin_j = cJSON_GetObjectItem(root, "pin");
    if (!cJSON_IsNumber(pin_j) || pin_j->valueint < 0 || pin_j->valueint >= GPIO_OUT_COUNT) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad pin");
        return ESP_FAIL;
    }
    int pin = pin_j->valueint;

    /* --- Fix26: удалить канал («Удалить») или вернуть («Вернуть выход») --- */
    cJSON *act_j = cJSON_GetObjectItem(root, "action");
    if (cJSON_IsString(act_j) && act_j->valuestring) {
        if (strcmp(act_j->valuestring, "delete") == 0) {
            gpio_outputs_remove(pin);
            /* сущность Home Assistant снимается с брокера независимо от
               текущего значка MQTT — publish шлёт пустой config (retain) */
            mqtt_manager_remove_gpio_discovery(pin);
            cJSON_Delete(root);
            httpd_resp_set_type(req, "application/json");
            httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
            return ESP_OK;
        }
        if (strcmp(act_j->valuestring, "restore") == 0) {
            gpio_outputs_restore(pin);
            if (modules_gpio_mqtt_enabled(pin) && mqtt_manager_is_connected()) {
                mqtt_manager_publish_gpio_discovery(pin);
                mqtt_manager_publish_gpio_state(pin);
            }
            cJSON_Delete(root);
            httpd_resp_set_type(req, "application/json");
            httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
            return ESP_OK;
        }
        cJSON_Delete(root);
        httpd_resp_set_type(req, "application/json");
        httpd_resp_sendstr(req, "{\"status\":\"error\",\"error\":\"Неизвестное действие\"}");
        return ESP_OK;
    }

    /* --- Fix27: ШИМ убран — режим/частота/разрешение больше не выбираются.
       Старые клиенты могут ещё присылать mode/freq/bits — принимаем и
       игнорируем: выход всегда работает простым реле Вкл/Выкл. --- */
    cJSON *mode_j = cJSON_GetObjectItem(root, "mode");
    cJSON *freq_j = cJSON_GetObjectItem(root, "freq");
    cJSON *bits_j = cJSON_GetObjectItem(root, "bits");
    if (cJSON_IsNumber(mode_j) || cJSON_IsNumber(freq_j) || cJSON_IsNumber(bits_j)) {
        gpio_outputs_configure(pin, GPIO_OUT_MODE_DRY, GPIO_PWM_FREQ_DEFAULT, GPIO_PWM_BITS_DEFAULT);
        if (modules_gpio_mqtt_enabled(pin) && mqtt_manager_is_connected()) {
            mqtt_manager_publish_gpio_discovery(pin);
        }
        mqtt_manager_publish_gpio_state(pin);
    }

    /* --- Fix27: «яркость» без ШИМ трактуется как Вкл/Выкл (0 % = ВЫКЛ) --- */
    cJSON *duty_j = cJSON_GetObjectItem(root, "duty");
    if (cJSON_IsNumber(duty_j)) {
        int pct = duty_j->valueint;
        if (pct < 0) pct = 0;
        if (pct > 100) pct = 100;
        gpio_outputs_set_duty(pin, pct);
        mqtt_manager_publish_gpio_state(pin);
    }

    cJSON *mqtt_j = cJSON_GetObjectItem(root, "mqtt");
    if (cJSON_IsBool(mqtt_j)) {
        bool en = cJSON_IsTrue(mqtt_j);
        modules_gpio_mqtt_set(pin, en);
        if (mqtt_manager_is_connected()) {
            if (en) {
                mqtt_manager_publish_gpio_discovery(pin);
                mqtt_manager_publish_gpio_state(pin);
            } else {
                mqtt_manager_remove_gpio_discovery(pin);
            }
        }
    }

    // Значок RS485 — строка регистра в «Карте slave-регистров»
    cJSON *rs_j = cJSON_GetObjectItem(root, "rs485");
    if (cJSON_IsBool(rs_j)) {
        modules_gpio_rs_set(pin, cJSON_IsTrue(rs_j));
    }

    // Имя выхода (friendly_name в Home Assistant)
    cJSON *nm_j = cJSON_GetObjectItem(root, "name");
    if (cJSON_IsString(nm_j) && nm_j->valuestring) {
        modules_gpio_name_set(pin, nm_j->valuestring);
        // имя попадает в friendly_name дискавери — обновляем, если включено
        if (modules_gpio_mqtt_enabled(pin) && mqtt_manager_is_connected()) {
            mqtt_manager_publish_gpio_discovery(pin);
        }
    }

    cJSON *state_j = cJSON_GetObjectItem(root, "state");
    if (cJSON_IsBool(state_j)) {
        gpio_outputs_set(pin, cJSON_IsTrue(state_j));
        mqtt_manager_publish_gpio_state(pin);
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix9: POST /api/gpio_comment — комментарий GPIO-выхода (значок-блокнотик)
// {"pin":0..2, "comment":"текст"}
// ============================================
static esp_err_t gpio_comment_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[256] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *pin_j = cJSON_GetObjectItem(root, "pin");
    if (!cJSON_IsNumber(pin_j) || pin_j->valueint < 0 || pin_j->valueint >= GPIO_OUT_COUNT) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad pin");
        return ESP_FAIL;
    }

    char comment[MODULES_COMMENT_MAX_LEN] = "";
    cJSON *cm_j = cJSON_GetObjectItem(root, "comment");
    if (cJSON_IsString(cm_j) && cm_j->valuestring) {
        strncpy(comment, cm_j->valuestring, sizeof(comment) - 1);
    }
    modules_gpio_comment_set(pin_j->valueint, comment);

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix8/14: GET /api/rs485/entities — Modbus-объекты + задания «Master Modbus»
// (несколько slave) + состояние постоянного опроса
// ============================================
static esp_err_t rs485_entities_get_handler(httpd_req_t *req) {
    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *arr = cJSON_AddArrayToObject(root, "entities");
    for (int i = 0; i < RS485_ENTITY_MAX; i++) {
        rs485_entity_t e;
        if (!rs485_entity_get(i, &e)) continue;
        cJSON *je = cJSON_CreateObject();
        cJSON_AddNumberToObject(je, "index", i);
        cJSON_AddNumberToObject(je, "slave", e.slave);
        cJSON_AddNumberToObject(je, "fc", e.fc);
        cJSON_AddNumberToObject(je, "reg", e.reg);
        cJSON_AddStringToObject(je, "name", e.name);
        cJSON_AddBoolToObject(je, "mqtt", e.mqtt);
        cJSON_AddBoolToObject(je, "net", e.net);   // Fix11: публикация в сеть
        cJSON_AddNumberToObject(je, "value", e.value);
        cJSON_AddBoolToObject(je, "ok", e.ok);
        cJSON_AddNumberToObject(je, "age_ms", (double)(esp_timer_get_time() / 1000LL - e.last_ms));
        cJSON_AddItemToArray(arr, je);
    }

    // Fix14: задания «Master Modbus» (несколько slave) с живыми значениями
    cJSON_AddBoolToObject(root, "running", rs485_poll_is_running());
    rs485_poll_cfg_t pc;
    rs485_poll_get_cfg(&pc);
    cJSON_AddBoolToObject(root, "autostart", pc.autostart);

    cJSON *tasks = cJSON_AddArrayToObject(root, "tasks");
    uint16_t vals[RS485_DIAG_MAX_CNT];
    for (int i = 0; i < RS485_DIAG_MAX; i++) {
        rs485_diag_cfg_t tc;
        int n = rs485_diag_get(i, &tc, vals, RS485_DIAG_MAX_CNT);
        if (n < 0) continue;
        cJSON *jt = cJSON_CreateObject();
        cJSON_AddNumberToObject(jt, "idx", i);
        cJSON_AddNumberToObject(jt, "slave", tc.slave);
        cJSON_AddNumberToObject(jt, "fc", tc.fc);
        cJSON_AddNumberToObject(jt, "reg", tc.reg);
        cJSON_AddNumberToObject(jt, "count", tc.count);
        cJSON_AddNumberToObject(jt, "interval_ms", (double)tc.interval_ms);
        cJSON_AddBoolToObject(jt, "paused", tc.paused);
        cJSON_AddNumberToObject(jt, "req", (double)tc.req);
        cJSON_AddNumberToObject(jt, "resp", (double)tc.resp);
        cJSON_AddNumberToObject(jt, "err", (double)tc.err);
        cJSON_AddBoolToObject(jt, "ok", tc.ok);
        cJSON_AddNumberToObject(jt, "age_ms",
            tc.last_ms ? (double)(esp_timer_get_time() / 1000LL - tc.last_ms) : -1.0);
        cJSON *jvals = cJSON_AddArrayToObject(jt, "values");
        for (int k = 0; k < n; k++) cJSON_AddItemToArray(jvals, cJSON_CreateNumber(vals[k]));
        cJSON_AddItemToArray(tasks, jt);
    }

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// ============================================
// Fix8: POST /api/rs485/entities — CRUD Modbus-объектов
//   {"action":"add", "slave":1,"fc":3,"reg":100,"name":"Датчик"}  -> создаёт
//   {"action":"set", "index":0, "name":"...", "mqtt":true}        -> правка
//   {"action":"del", "index":0}                                   -> удаление
// ============================================
static esp_err_t rs485_entities_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[320] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *act_j = cJSON_GetObjectItem(root, "action");
    const char *action = (cJSON_IsString(act_j) && act_j->valuestring) ? act_j->valuestring : "";
    char resp[128];

    if (strcmp(action, "add") == 0) {
        cJSON *sl_j = cJSON_GetObjectItem(root, "slave");
        cJSON *fc_j = cJSON_GetObjectItem(root, "fc");
        cJSON *rg_j = cJSON_GetObjectItem(root, "reg");
        if (!cJSON_IsNumber(sl_j) || !cJSON_IsNumber(fc_j) || !cJSON_IsNumber(rg_j) ||
            sl_j->valueint < 1 || sl_j->valueint > 247 ||
            fc_j->valueint < 1 || fc_j->valueint > 4) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
            return ESP_FAIL;
        }
        cJSON *nm_j = cJSON_GetObjectItem(root, "name");
        const char *nm = (cJSON_IsString(nm_j) && nm_j->valuestring) ? nm_j->valuestring : "";
        int idx = rs485_entity_add((uint8_t)sl_j->valueint, (uint8_t)fc_j->valueint,
                                   (uint16_t)rg_j->valueint, nm);
        if (idx < 0) {
            snprintf(resp, sizeof(resp), "{\"status\":\"error\",\"error\":\"no space\"}");
        } else {
            // обновляем дискавери HA для нового объекта
            rs485_entity_t e;
            if (rs485_entity_get(idx, &e)) {
                mqtt_manager_refresh_discovery();
            }
            snprintf(resp, sizeof(resp), "{\"status\":\"ok\",\"index\":%d}", idx);
        }
    } else if (strcmp(action, "set") == 0) {
        cJSON *ix_j = cJSON_GetObjectItem(root, "index");
        if (!cJSON_IsNumber(ix_j)) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad index");
            return ESP_FAIL;
        }
        int idx = ix_j->valueint;
        bool changed = false;
        cJSON *nm_j = cJSON_GetObjectItem(root, "name");
        if (cJSON_IsString(nm_j)) {
            changed |= rs485_entity_set_name(idx, nm_j->valuestring);
        }
        cJSON *mq_j = cJSON_GetObjectItem(root, "mqtt");
        if (cJSON_IsBool(mq_j)) {
            changed |= rs485_entity_set_mqtt(idx, cJSON_IsTrue(mq_j));
        }
        if (changed) {
            rs485_entity_t e;
            if (rs485_entity_get(idx, &e)) {
                mqtt_manager_refresh_discovery();
            }
        }
        snprintf(resp, sizeof(resp), "{\"status\":\"%s\"}", changed ? "ok" : "not_found");
    } else if (strcmp(action, "del") == 0) {
        cJSON *ix_j = cJSON_GetObjectItem(root, "index");
        if (!cJSON_IsNumber(ix_j)) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad index");
            return ESP_FAIL;
        }
        bool ok = rs485_entity_delete(ix_j->valueint);
        snprintf(resp, sizeof(resp), "{\"status\":\"%s\"}", ok ? "ok" : "not_found");
    } else {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad action");
        return ESP_FAIL;
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, resp);
    return ESP_OK;
}

// ============================================
// Fix8/14: POST /api/rs485/poll — управление постоянным опросом «Master Modbus».
// Действия (action):
//   "add"    — добавить задание {slave,fc,reg,count,interval_ms};
//   "del"    — удалить задание {idx};
//   "pause"  — пауза/продолжить задание {idx, paused};
//   "clear"  — удалить все задания;
//   "save"   — сохранить задания в NVS (опрос продолжится после перезагрузки);
// Fix15: КАЖДОЕ изменение (add/del/pause/clear/save) сразу пишется в NVS —
// после перезагрузки список восстанавливается «как был»; отдельная кнопка
// «Сохранить в NVS» больше не нужна.
// Совместимость с Fix8: {"running":true/false, "autostart":..., "save":true}
// без action — старт/стоп/сохранение опроса (список заданий не трогается).
// ============================================
static esp_err_t rs485_poll_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[256] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *act_j = cJSON_GetObjectItem(root, "action");
    const char *action = (cJSON_IsString(act_j) && act_j->valuestring) ? act_j->valuestring : "";

    // постоянный опрос возможен только в режиме Master (шиной управляет
    // slave-задача в режиме Slave — конфликт за UART)
    rs485_config_t c;
    rs485_get_config(&c);
    bool master_mode = (c.mode == RS485_MODE_MASTER);
    const char *err_str = NULL;

    if (strcmp(action, "add") == 0) {
        cJSON *sl_j = cJSON_GetObjectItem(root, "slave");
        cJSON *fc_j = cJSON_GetObjectItem(root, "fc");
        cJSON *rg_j = cJSON_GetObjectItem(root, "reg");
        cJSON *cn_j = cJSON_GetObjectItem(root, "count");
        cJSON *iv_j = cJSON_GetObjectItem(root, "interval_ms");
        if (!cJSON_IsNumber(sl_j) || !cJSON_IsNumber(fc_j) || !cJSON_IsNumber(rg_j) ||
            !cJSON_IsNumber(cn_j) || sl_j->valueint < 1 || sl_j->valueint > 247 ||
            fc_j->valueint < 1 || fc_j->valueint > 4 || cn_j->valueint < 1 ||
            rg_j->valueint < 0 || rg_j->valueint > 65535) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
            return ESP_FAIL;
        }
        uint32_t iv = (cJSON_IsNumber(iv_j) && iv_j->valueint >= 300) ? (uint32_t)iv_j->valueint : 1000;
        int idx = rs485_diag_add((uint8_t)sl_j->valueint, (uint8_t)fc_j->valueint,
                                 (uint16_t)rg_j->valueint, (uint16_t)cn_j->valueint, iv);
        if (idx < 0) {
            err_str = "no space (max 8)";
        } else {
            rs485_diag_save();   /* Fix15: задание сразу в NVS — переживает перезагрузку */
        }
    } else if (strcmp(action, "del") == 0) {
        cJSON *ix_j = cJSON_GetObjectItem(root, "idx");
        if (!cJSON_IsNumber(ix_j) || !rs485_diag_delete(ix_j->valueint)) {
            err_str = "bad idx";
        } else {
            rs485_diag_save();   /* Fix15 */
        }
    } else if (strcmp(action, "pause") == 0) {
        cJSON *ix_j = cJSON_GetObjectItem(root, "idx");
        cJSON *ps_j = cJSON_GetObjectItem(root, "paused");
        if (!cJSON_IsNumber(ix_j) || !cJSON_IsBool(ps_j) ||
            !rs485_diag_set_paused(ix_j->valueint, cJSON_IsTrue(ps_j))) {
            err_str = "bad idx";
        } else {
            rs485_diag_save();   /* Fix15: состояние паузы тоже восстанавливается после ребута */
        }
    } else if (strcmp(action, "clear") == 0) {
        rs485_diag_clear();
        rs485_diag_save();       /* Fix15 */
    } else if (strcmp(action, "save") == 0) {
        rs485_diag_save();
    } else {
        // Fix8-совместимость: running/autostart/save без action
        rs485_poll_cfg_t pc;
        rs485_poll_get_cfg(&pc);
        cJSON *j;
        j = cJSON_GetObjectItem(root, "autostart");   if (cJSON_IsBool(j)) pc.autostart = cJSON_IsTrue(j);
        j = cJSON_GetObjectItem(root, "running");     if (cJSON_IsBool(j)) pc.running = cJSON_IsTrue(j);
        /* Fix15: «Чтение»/«СТОП» сохраняются сразу — после перезагрузки чтение
           возобновляется, если было запущено (и остаётся остановленным, если
           было остановлено). Параметр "save" больше не обязателен. */
        bool save = true;
        if (pc.running && !master_mode) {
            cJSON_Delete(root);
            httpd_resp_set_type(req, "application/json");
            httpd_resp_sendstr(req, "{\"status\":\"error\",\"error\":\"Switch RS485 to Master mode\"}");
            return ESP_OK;
        }
        rs485_poll_apply(&pc, save);
        cJSON_Delete(root);
        httpd_resp_set_type(req, "application/json");
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
        return ESP_OK;
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    if (err_str) {
        char resp[128];
        snprintf(resp, sizeof(resp), "{\"status\":\"error\",\"error\":\"%s\"}", err_str);
        httpd_resp_sendstr(req, resp);
    } else {
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    }
    return ESP_OK;
}

// ============================================
// Fix21: Сканер slave-устройств.
// POST /api/rs485/scan — {"action":"start","from":1,"to":247,"timeout_ms":100}
//                        {"action":"stop"} | {"action":"clear"}
// GET  /api/rs485/scan  — состояние + найденные устройства:
//   {"active":bool,"finished":bool,"from":1,"to":247,"cur":N,"timeout_ms":100,
//    "found_n":M,"found":[{"slave":3,"fc":3,"exc":0,"value":123,"ms":45}]}
// Скан работает в режиме Master (в Slave шиной управляет slave-задача).
// ============================================
static esp_err_t rs485_scan_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[128] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *act_j = cJSON_GetObjectItem(root, "action");
    const char *action = (cJSON_IsString(act_j) && act_j->valuestring) ? act_j->valuestring : "";
    const char *err_str = NULL;

    if (strcmp(action, "start") == 0) {
        cJSON *fr_j = cJSON_GetObjectItem(root, "from");
        cJSON *to_j = cJSON_GetObjectItem(root, "to");
        cJSON *tm_j = cJSON_GetObjectItem(root, "timeout_ms");
        int from = cJSON_IsNumber(fr_j) ? fr_j->valueint : 1;
        int to   = cJSON_IsNumber(to_j) ? to_j->valueint : 247;
        uint32_t tmo = cJSON_IsNumber(tm_j) ? (uint32_t)tm_j->valueint : 100;

        // диагностические сообщения — что именно мешает запуску
        rs485_config_t c;
        rs485_get_config(&c);
        if (c.proto != RS485_PROTO_MODBUS)      err_str = "Переключите протокол в Modbus RTU";
        else if (c.mode != RS485_MODE_MASTER)   err_str = "Переключите RS485 в режим Master";
        else if (from < 1 || to < from || to > 247) err_str = "Неверный диапазон (1..247, от <= до)";
        else if (!rs485_scan_start((uint8_t)from, (uint8_t)to, tmo))
                                                err_str = "Сканирование уже идёт";
    } else if (strcmp(action, "stop") == 0) {
        rs485_scan_stop();
    } else if (strcmp(action, "clear") == 0) {
        rs485_scan_clear();
    } else {
        err_str = "bad action";
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    if (err_str) {
        char resp[160];
        snprintf(resp, sizeof(resp), "{\"status\":\"error\",\"error\":\"%s\"}", err_str);
        httpd_resp_sendstr(req, resp);
    } else {
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    }
    return ESP_OK;
}

static esp_err_t rs485_scan_get_handler(httpd_req_t *req) {
    rs485_scan_state_t st;
    rs485_scan_item_t items[RS485_SCAN_MAX_FOUND];
    int n = rs485_scan_status(&st, items, RS485_SCAN_MAX_FOUND);

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    cJSON_AddBoolToObject(root, "active", st.active);
    cJSON_AddBoolToObject(root, "finished", st.finished);
    cJSON_AddNumberToObject(root, "from", st.from);
    cJSON_AddNumberToObject(root, "to", st.to);
    cJSON_AddNumberToObject(root, "cur", st.cur);
    cJSON_AddNumberToObject(root, "timeout_ms", (double)st.timeout_ms);
    cJSON_AddNumberToObject(root, "found_n", st.found_n);

    cJSON *arr = cJSON_AddArrayToObject(root, "found");
    for (int i = 0; i < n; i++) {
        cJSON *jf = cJSON_CreateObject();
        cJSON_AddNumberToObject(jf, "slave", items[i].slave);
        cJSON_AddNumberToObject(jf, "fc", items[i].fc);
        cJSON_AddBoolToObject(jf, "exc", items[i].exc != 0);
        cJSON_AddNumberToObject(jf, "value", items[i].value);
        cJSON_AddNumberToObject(jf, "ms", items[i].ms);
        cJSON_AddItemToArray(arr, jf);
    }

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// ============================================
// Fix14: GET /api/rs485/map — «Карта slave-регистров DM4»:
// строки, созданные значком RS485, с живыми значениями внутренних регистров.
// ============================================
static esp_err_t rs485_map_get_handler(httpd_req_t *req) {
    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *items = cJSON_AddArrayToObject(root, "items");
    rs485_map_item_t items_[RS485_MAP_MAX];
    int n = rs485_map_get(items_, RS485_MAP_MAX);
    int64_t now_ms = esp_timer_get_time() / 1000LL;
    for (int i = 0; i < n; i++) {
        rs485_map_item_t *it = &items_[i];
        cJSON *jo = cJSON_CreateObject();
        cJSON_AddNumberToObject(jo, "kind", it->kind);
        cJSON_AddNumberToObject(jo, "index", it->index);
        cJSON_AddNumberToObject(jo, "dev", it->dev);
        uint16_t addr = rs485_map_addr(it);
        cJSON_AddNumberToObject(jo, "addr", addr);
        char hex[16];
        snprintf(hex, sizeof(hex), "0x%04X", addr);
        cJSON_AddStringToObject(jo, "hex", hex);

        char desc[64] = "";
        char name[32] = "";
        int access = 0;   // 0 = R, 1 = R/W
        double value = 0;
        bool valid = true;
        switch (it->kind) {
            case RS485_MAP_KIND_GPIO: {
                access = 1;
                /* описание зависит от режима выхода */
                int rpin = gpio_outputs_pin(it->index);
                char rname[CH_NAME_MAX_LEN];
                modules_gpio_name_get(it->index, rname, sizeof(rname));
                if (gpio_outputs_mode(it->index) == GPIO_OUT_MODE_PWM) {
                    snprintf(desc, sizeof(desc), "Реле %d / GPIO%d (ШИМ, x10 %%)",
                             it->index + 1, rpin);
                    value = gpio_outputs_get(it->index) ? gpio_outputs_duty(it->index) * 10.0 : 0;
                } else {
                    snprintf(desc, sizeof(desc), "Реле %d / GPIO%d (0/1)",
                             it->index + 1, rpin);
                    value = gpio_outputs_get(it->index) ? 1 : 0;
                }
                strncpy(name, rname, sizeof(name) - 1);
                name[sizeof(name) - 1] = '\0';
                break;
            }
            default:
                valid = false;
                break;
        }
        cJSON_AddStringToObject(jo, "desc", desc);
        cJSON_AddStringToObject(jo, "name", name);
        cJSON_AddNumberToObject(jo, "access", access);
        cJSON_AddNumberToObject(jo, "value", value);
        cJSON_AddBoolToObject(jo, "valid", valid);
        cJSON_AddNumberToObject(jo, "age_ms", (double)now_ms);
        cJSON_AddItemToArray(items, jo);
    }
    cJSON_AddNumberToObject(root, "count", n);

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// ============================================
// POST /api/rs485/map — добавить/удалить строку карты
//   {"action":"add"|"del", "kind":"gpi", "index":N}
// (значок RS485 у реле на вкладке «Выходы»)
// ============================================
static esp_err_t rs485_map_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[160] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *act_j = cJSON_GetObjectItem(root, "action");
    cJSON *kind_j = cJSON_GetObjectItem(root, "kind");
    if (!cJSON_IsString(act_j) || !cJSON_IsString(kind_j)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
        return ESP_FAIL;
    }
    const char *action = act_j->valuestring;
    const char *kind = kind_j->valuestring;

    cJSON *ix_j  = cJSON_GetObjectItem(root, "index");
    cJSON *bus_j = cJSON_GetObjectItem(root, "bus");
    cJSON *dev_j = cJSON_GetObjectItem(root, "dev");

    uint8_t mk = 0, index = 0, dev = 0;
    bool ok = true;
    if (strcmp(kind, "gpi") == 0) {
        mk = RS485_MAP_KIND_GPIO;
        if (!cJSON_IsNumber(ix_j) || ix_j->valueint < 0 || ix_j->valueint >= GPIO_OUT_COUNT) ok = false;
        else index = (uint8_t)ix_j->valueint;
    } else ok = false;

    bool done = false;
    bool en = false;
    if (ok) {
        if (strcmp(action, "add") == 0) {
            done = rs485_map_add(mk, index, dev);
            en = true;
        } else if (strcmp(action, "del") == 0) {
            done = rs485_map_del(mk, index, dev);
            en = false;
        } else {
            ok = false;
        }
    }

    // фиксируем значок в modules (для подсветки кнопки после F5)
    if (done && mk == RS485_MAP_KIND_GPIO) {
        modules_gpio_rs_set(index, en);
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, done ? "{\"status\":\"ok\"}" : "{\"status\":\"error\",\"error\":\"bad kind/index or map full\"}");
    return ESP_OK;
}

// ============================================
// ВРЕМЯ УСТРОЙСТВА (вкладка «Настройки» → блок «Время»)
// GET  /api/time — конфиг (NTP-сервер, часовой пояс) + текущее время
// POST /api/time — сохранить и применить конфиг
// ============================================
static esp_err_t time_api_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* периодический опрос */

    char ntp[64];
    time_manager_get_ntp(ntp, sizeof(ntp));

    char time_str[24] = "—";
    time_manager_string(time_str, sizeof(time_str));
    char sntp_str[64] = "—";   /* Fix38: статус с диагнозом длиннее — буфер 64 */
    time_manager_sntp_string(sntp_str, sizeof(sntp_str));

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    cJSON_AddStringToObject(root, "ntp", ntp);
    cJSON_AddNumberToObject(root, "tz_min", time_manager_get_tz_min());
    cJSON_AddBoolToObject(root, "time_ok", time_manager_valid());
    cJSON_AddStringToObject(root, "time_str", time_str);
    cJSON_AddBoolToObject(root, "sntp_ok", time_manager_sntp_synced());
    cJSON_AddStringToObject(root, "sntp_str", sntp_str);

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

static esp_err_t time_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    if (req->content_len <= 0 || req->content_len > 512) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body size");
        return ESP_FAIL;
    }
    char buf[512] = {0};
    int received = 0;
    /* Fix27: тело читается целиком (recv_body) */
    if (recv_body(req, buf, sizeof(buf), &received) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *item;
    char ntp[64] = {0};
    item = cJSON_GetObjectItem(root, "ntp");
    if (item && cJSON_IsString(item) && item->valuestring) {
        strncpy(ntp, item->valuestring, sizeof(ntp) - 1);
    }
    int tz_min = time_manager_get_tz_min();
    item = cJSON_GetObjectItem(root, "tz_min");
    if (item && cJSON_IsNumber(item)) tz_min = item->valueint;

    /* применяем конфиг (NVS + SNTP + часовой пояс) */
    esp_err_t err = time_manager_set(ntp, (int16_t)tz_min);

    /* Fix38: ts (epoch из браузера) — автоматическая установка времени, когда
       NTP недоступен (нет интернета / сервер молчит). Часы RTC на плате нет —
       ставим только на систему. Автоматизация («Точное время») после этого
       начинает срабатывать. Вызывается веб-интерфейсом при первом открытии,
       если у устройства времени ещё не было. */
    item = cJSON_GetObjectItem(root, "ts");
    if (err == ESP_OK && item && cJSON_IsNumber(item) && item->valuedouble > (double)TIME_TS_MIN_REAL) {
        time_t bt = (time_t)item->valuedouble;
        struct timeval stv = { .tv_sec = bt, .tv_usec = 0 };
        settimeofday(&stv, NULL);
        struct tm tmv;
        localtime_r(&bt, &tmv);
        ESP_LOGI(TAG, "Время браузера установлено (система): %04d-%02d-%02d %02d:%02d:%02d",
                 tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                 tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
    }
    cJSON_Delete(root);

    char resp[64];
    snprintf(resp, sizeof(resp), "{\"status\":\"%s\"}",
             (err == ESP_OK) ? "ok" : "error");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, resp);
    return ESP_OK;
}

// ============================================
// Fix8: вкладка «Сохранить» — образы системы (NVS)
// ============================================
static esp_err_t snapshot_get_handler(httpd_req_t *req) {
    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON_AddBoolToObject(root, "ready", snapshot_ready());
    cJSON_AddNumberToObject(root, "nvs_size", (double)snapshot_nvs_bytes());
    cJSON_AddNumberToObject(root, "slot_size", (double)snapshot_slot_bytes());
    cJSON_AddNumberToObject(root, "next_slot", snapshot_next_slot());
    cJSON_AddNumberToObject(root, "uptime_s", (double)(esp_timer_get_time() / 1000000LL));

    /* Fix24: текущее время устройства — метка, которую получат новые
       сохранения (NTP/RTC); «время не синхронизировано», если time_ok=false */
    cJSON_AddBoolToObject(root, "time_ok", time_manager_valid());
    {
        char ts[24] = "—";
        time_manager_string(ts, sizeof(ts));
        cJSON_AddStringToObject(root, "time_str", ts);
        cJSON_AddStringToObject(root, "time_src", "NTP");
    }

    /* Fix15: сколько места осталось под настройки — записи NVS, в % */
    {
        nvs_stats_t nst;
        if (nvs_get_stats(NULL, &nst) == ESP_OK && nst.total_entries > 0) {
            cJSON_AddNumberToObject(root, "nvs_total", (double)nst.total_entries);
            cJSON_AddNumberToObject(root, "nvs_used", (double)nst.used_entries);
            cJSON_AddNumberToObject(root, "nvs_free", (double)nst.free_entries);
            cJSON_AddNumberToObject(root, "nvs_free_pct",
                                    (double)(100.0 * (double)nst.free_entries / (double)nst.total_entries));
        }
    }

    snapshot_slot_info_t info[SNAPSHOT_SLOTS];
    int valid = snapshot_info(info);
    cJSON *slots = cJSON_AddArrayToObject(root, "slots");
    for (int i = 0; i < SNAPSHOT_SLOTS; i++) {
        cJSON *js = cJSON_CreateObject();
        cJSON_AddNumberToObject(js, "slot", i + 1);
        cJSON_AddBoolToObject(js, "valid", info[i].valid);
        cJSON_AddNumberToObject(js, "unix_ts", (double)info[i].unix_ts);
        cJSON_AddNumberToObject(js, "uptime_s", (double)info[i].uptime_s);
        cJSON_AddNumberToObject(js, "size", (double)info[i].size);
        cJSON_AddBoolToObject(js, "crc_ok", info[i].crc_ok);
        cJSON_AddItemToArray(slots, js);
    }
    cJSON_AddNumberToObject(root, "valid_count", valid);

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

static esp_err_t snapshot_save_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[64] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }
    cJSON *slot_j = cJSON_GetObjectItem(root, "slot");
    int slot = (cJSON_IsNumber(slot_j) && slot_j->valueint >= 1 && slot_j->valueint <= SNAPSHOT_SLOTS)
               ? slot_j->valueint : snapshot_next_slot();
    cJSON_Delete(root);

    char resp[96];
    esp_err_t err = snapshot_save(slot);
    if (err == ESP_OK) {
        snprintf(resp, sizeof(resp), "{\"status\":\"ok\",\"slot\":%d}", slot);
    } else {
        snprintf(resp, sizeof(resp), "{\"status\":\"error\",\"error\":%d}", (int)err);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, resp);
    return ESP_OK;
}

static esp_err_t snapshot_restore_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[64] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }
    cJSON *slot_j = cJSON_GetObjectItem(root, "slot");
    int slot = cJSON_IsNumber(slot_j) ? slot_j->valueint : -1;
    cJSON_Delete(root);

    esp_err_t err = snapshot_restore_async(slot);
    char resp[96];
    if (err == ESP_OK) {
        snprintf(resp, sizeof(resp), "{\"status\":\"ok\",\"slot\":%d,\"msg\":\"rebooting\"}", slot);
    } else {
        snprintf(resp, sizeof(resp), "{\"status\":\"error\",\"error\":%d}", (int)err);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, resp);
    return ESP_OK;
}

// ============================================
// Fix3: XYE API (протокол Midea) — статус, журнал, задания, команды, эмулятор
// ============================================

// GET /api/rs485/xye — статистика, задания, эмулятор, статусы устройств
static esp_err_t rs485_xye_api_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);

    cJSON *root = cJSON_CreateObject();
    if (!root) { httpd_resp_send_500(req); return ESP_FAIL; }

    rs485_config_t cfg;
    rs485_get_config(&cfg);
    cJSON_AddBoolToObject(root, "xye", cfg.proto == RS485_PROTO_XYE);

    cJSON *stats = cJSON_AddObjectToObject(root, "stats");
    uint32_t fr, rq, rs, ce;
    xye_stats_get(&fr, &rq, &rs, &ce);
    cJSON_AddNumberToObject(stats, "frames", (double)fr);
    cJSON_AddNumberToObject(stats, "req", (double)rq);
    cJSON_AddNumberToObject(stats, "resp", (double)rs);
    cJSON_AddNumberToObject(stats, "crc", (double)ce);

    cJSON *tasks = cJSON_AddArrayToObject(root, "tasks");
    for (int i = 0; i < XYE_MAX_TASKS; i++) {
        xye_task_t t;
        if (!xye_task_get(i, &t)) continue;
        cJSON *o = cJSON_CreateObject();
        cJSON_AddNumberToObject(o, "idx", i);
        cJSON_AddNumberToObject(o, "id", t.id);
        cJSON_AddNumberToObject(o, "interval", (double)t.interval_ms);
        cJSON_AddNumberToObject(o, "timeout", (double)t.timeout_ms);
        cJSON_AddBoolToObject(o, "paused", t.paused);
        cJSON_AddNumberToObject(o, "req", (double)t.req);
        cJSON_AddNumberToObject(o, "resp", (double)t.resp);
        cJSON_AddNumberToObject(o, "err", (double)t.err);
        cJSON_AddItemToArray(tasks, o);
    }

    cJSON *emu = cJSON_AddObjectToObject(root, "emu");
    xye_emu_cfg_t ec;
    xye_emu_get_cfg(&ec);
    cJSON_AddBoolToObject(emu, "enabled", ec.enabled);
    cJSON_AddNumberToObject(emu, "first", ec.first_id);
    cJSON_AddNumberToObject(emu, "count", ec.count);
    cJSON *ids = cJSON_AddArrayToObject(emu, "ids");
    cJSON *mon = cJSON_AddArrayToObject(emu, "monitored");
    for (int i = 0; i < ec.count; i++) {
        uint8_t uid = (uint8_t)(ec.first_id + i);
        cJSON_AddItemToArray(ids, cJSON_CreateNumber(uid));
        cJSON_AddItemToArray(mon, cJSON_CreateBool(xye_emu_is_monitored(uid)));
    }

    // статус эмулируемых устройств (первый — для формы)
    xye_state_t st0;
    if (ec.enabled && xye_emu_get_state(ec.first_id, &st0)) {
        cJSON *st = cJSON_AddObjectToObject(emu, "state");
        cJSON_AddNumberToObject(st, "id", st0.id);
        cJSON_AddNumberToObject(st, "oper", st0.oper);
        cJSON_AddNumberToObject(st, "fan", st0.fan);
        cJSON_AddNumberToObject(st, "temp", st0.temp);
        cJSON_AddNumberToObject(st, "t1", st0.t1);
        cJSON_AddNumberToObject(st, "t2a", st0.t2a);
        cJSON_AddNumberToObject(st, "t2b", st0.t2b);
        cJSON_AddNumberToObject(st, "t3", st0.t3);
        cJSON_AddNumberToObject(st, "current", st0.current);
        cJSON_AddNumberToObject(st, "ff03", st0.ff03);
        cJSON_AddNumberToObject(st, "run", st0.run);
        cJSON_AddNumberToObject(st, "mode", st0.mode);
        cJSON_AddBoolToObject(st, "water", (st0.water & 0x04) != 0);
        cJSON_AddBoolToObject(st, "locked", st0.locked);
        cJSON_AddNumberToObject(st, "err", st0.err);
        cJSON_AddNumberToObject(st, "protect", st0.protect);
    }

    cJSON *devs = cJSON_AddArrayToObject(root, "devices");
    xye_dev_t dv[XYE_MAX_DEVICES];
    int n = xye_devices_get(dv, XYE_MAX_DEVICES);
    int64_t now = esp_timer_get_time();
    for (int i = 0; i < n; i++) {
        cJSON *o = cJSON_CreateObject();
        cJSON_AddNumberToObject(o, "id", dv[i].id);
        cJSON_AddNumberToObject(o, "count", (double)dv[i].count);
        cJSON_AddNumberToObject(o, "age", (double)((now - dv[i].updated_us) / 1000000LL));
        cJSON *st = cJSON_AddObjectToObject(o, "st");
        const xye_state_t *s = &dv[i].st;
        cJSON_AddNumberToObject(st, "oper", s->oper);
        cJSON_AddNumberToObject(st, "fan", s->fan);
        cJSON_AddNumberToObject(st, "temp", s->temp);
        cJSON_AddNumberToObject(st, "t1", s->t1);
        cJSON_AddNumberToObject(st, "t2a", s->t2a);
        cJSON_AddNumberToObject(st, "t2b", s->t2b);
        cJSON_AddNumberToObject(st, "t3", s->t3);
        cJSON_AddNumberToObject(st, "current", s->current);
        cJSON_AddNumberToObject(st, "ff03", s->ff03);
        cJSON_AddNumberToObject(st, "on", s->on);
        cJSON_AddNumberToObject(st, "off", s->off);
        cJSON_AddNumberToObject(st, "run", s->run);
        cJSON_AddNumberToObject(st, "mode", s->mode);
        cJSON_AddNumberToObject(st, "water", s->water);
        cJSON_AddBoolToObject(st, "locked", s->locked);
        cJSON_AddNumberToObject(st, "err", s->err);
        cJSON_AddNumberToObject(st, "protect", s->protect);
        cJSON_AddNumberToObject(st, "ccm", s->ccm);
        cJSON_AddNumberToObject(st, "cap1", s->cap1);
        cJSON_AddNumberToObject(st, "cap2", s->cap2);
        cJSON_AddNumberToObject(st, "l1", s->l1);
        cJSON_AddNumberToObject(st, "l2", s->l2);
        cJSON_AddNumberToObject(st, "l3", s->l3);
        cJSON_AddItemToArray(devs, o);
    }

    char *json = cJSON_Print(root);
    cJSON_Delete(root);
    if (!json) { httpd_resp_send_500(req); return ESP_FAIL; }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    free(json);
    return ESP_OK;
}

// GET /api/rs485/xye/frames — журнал кадров
static esp_err_t rs485_xye_frames_api_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);

    xye_log_t *entries = malloc(sizeof(xye_log_t) * XYE_LOG_MAX);
    if (!entries) { httpd_resp_send_500(req); return ESP_FAIL; }
    int n = xye_log_get(entries, XYE_LOG_MAX);

    cJSON *root = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(root, "frames");
    for (int i = 0; i < n; i++) {
        cJSON *o = cJSON_CreateObject();
        cJSON_AddStringToObject(o, "ts", entries[i].ts);
        cJSON_AddStringToObject(o, "dir", entries[i].dir);
        cJSON_AddNumberToObject(o, "id", entries[i].id);
        cJSON_AddNumberToObject(o, "cmd", entries[i].cmd);
        cJSON_AddStringToObject(o, "info", entries[i].info);
        cJSON_AddStringToObject(o, "hex", entries[i].hex);
        cJSON_AddBoolToObject(o, "crc", entries[i].crc_ok);
        cJSON_AddItemToArray(arr, o);
    }
    free(entries);

    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!json) { httpd_resp_send_500(req); return ESP_FAIL; }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    free(json);
    return ESP_OK;
}

// POST /api/rs485/xye/task — управление заданиями опроса
static esp_err_t rs485_xye_task_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[256] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body"); return ESP_FAIL; }

    cJSON *root = cJSON_Parse(buf);
    if (!root) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON"); return ESP_FAIL; }

    cJSON *act = cJSON_GetObjectItem(root, "action");
    const char *action = cJSON_IsString(act) ? act->valuestring : "";
    cJSON *idx_obj = cJSON_GetObjectItem(root, "idx");
    cJSON *id_obj = cJSON_GetObjectItem(root, "id");
    cJSON *int_obj = cJSON_GetObjectItem(root, "interval");
    cJSON *to_obj = cJSON_GetObjectItem(root, "timeout");

    bool ok = false;
    if (!strcmp(action, "add") && cJSON_IsNumber(id_obj)) {
        uint8_t id = (uint8_t)(id_obj->valueint & 0xFF);
        uint32_t interval = cJSON_IsNumber(int_obj) ? (uint32_t)int_obj->valueint : 300;
        uint32_t timeout = cJSON_IsNumber(to_obj) ? (uint32_t)to_obj->valueint : 500;
        ok = xye_task_add(id, interval, timeout) >= 0;
    } else if (!strcmp(action, "del") && cJSON_IsNumber(idx_obj)) {
        ok = xye_task_delete(idx_obj->valueint);
    } else if (!strcmp(action, "pause") && cJSON_IsNumber(idx_obj)) {
        ok = xye_task_set_paused(idx_obj->valueint, true);
    } else if (!strcmp(action, "resume") && cJSON_IsNumber(idx_obj)) {
        ok = xye_task_set_paused(idx_obj->valueint, false);
    } else if (!strcmp(action, "clear")) {
        xye_task_clear();
        ok = true;
    }
    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, ok ? "{\"status\":\"ok\"}" : "{\"error\":\"failed\"}");
    return ESP_OK;
}

// POST /api/rs485/xye/cmd — однократные команды C0/C3/CC/CD (синхронно)
static esp_err_t rs485_xye_cmd_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[384] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body"); return ESP_FAIL; }

    cJSON *root = cJSON_Parse(buf);
    if (!root) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON"); return ESP_FAIL; }

    cJSON *cmd_obj = cJSON_GetObjectItem(root, "cmd");
    cJSON *id_obj = cJSON_GetObjectItem(root, "id");
    if (!cJSON_IsString(cmd_obj) || !cJSON_IsNumber(id_obj)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing fields");
        return ESP_FAIL;
    }

    uint8_t id = (uint8_t)(id_obj->valueint & 0xFF);
    uint8_t payload[7] = {0};
    uint8_t cmd;

    if (!strcmp(cmd_obj->valuestring, "poll")) {
        cmd = XYE_C_QUERY;
    } else if (!strcmp(cmd_obj->valuestring, "set")) {
        cmd = XYE_C_SET;
        cJSON *j;
        j = cJSON_GetObjectItem(root, "oper");  payload[0] = (uint8_t)(cJSON_IsNumber(j) ? j->valueint : 0x88);
        j = cJSON_GetObjectItem(root, "fan");   payload[1] = (uint8_t)(cJSON_IsNumber(j) ? j->valueint : 0x80);
        j = cJSON_GetObjectItem(root, "temp");  payload[2] = (uint8_t)(cJSON_IsNumber(j) ? j->valueint : 20);
        j = cJSON_GetObjectItem(root, "on");    payload[3] = (uint8_t)(cJSON_IsNumber(j) ? j->valueint : 0);
        j = cJSON_GetObjectItem(root, "off");   payload[4] = (uint8_t)(cJSON_IsNumber(j) ? j->valueint : 0);
        j = cJSON_GetObjectItem(root, "flags"); payload[5] = (uint8_t)(cJSON_IsNumber(j) ? j->valueint : 0);
    } else if (!strcmp(cmd_obj->valuestring, "lock")) {
        cmd = XYE_C_LOCK;
    } else if (!strcmp(cmd_obj->valuestring, "unlock")) {
        cmd = XYE_C_UNLOCK;
    } else {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Unknown cmd");
        return ESP_FAIL;
    }

    cJSON *to_obj = cJSON_GetObjectItem(root, "timeout");
    uint32_t timeout = cJSON_IsNumber(to_obj) ? (uint32_t)to_obj->valueint : 500;

    xye_state_t st;
    bool answered = false;
    esp_err_t err = xye_exchange(cmd, id, payload, timeout, &st, &answered);
    cJSON_Delete(root);

    cJSON *resp = cJSON_CreateObject();
    if (err == ESP_OK && answered) {
        cJSON_AddStringToObject(resp, "status", "ok");
        cJSON_AddBoolToObject(resp, "answered", true);
        cJSON *sj = cJSON_AddObjectToObject(resp, "state");
        cJSON_AddNumberToObject(sj, "oper", st.oper);
        cJSON_AddNumberToObject(sj, "fan", st.fan);
        cJSON_AddNumberToObject(sj, "temp", st.temp);
        cJSON_AddNumberToObject(sj, "t1", st.t1);
        cJSON_AddNumberToObject(sj, "current", st.current);
        cJSON_AddBoolToObject(sj, "locked", st.locked);
    } else if (err == ESP_OK || err == ESP_ERR_TIMEOUT) {
        cJSON_AddStringToObject(resp, "status", "ok");
        cJSON_AddBoolToObject(resp, "answered", false);
    } else {
        cJSON_AddStringToObject(resp, "error", "exchange failed");
    }

    char *json = cJSON_PrintUnformatted(resp);
    cJSON_Delete(resp);
    if (!json) { httpd_resp_send_500(req); return ESP_FAIL; }   /* Fix27: нет памяти */
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    free(json);
    return ESP_OK;
}

// POST /api/rs485/xye/emu — включение/настройка эмулятора
static esp_err_t rs485_xye_emu_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[192] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body"); return ESP_FAIL; }

    cJSON *root = cJSON_Parse(buf);
    if (!root) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON"); return ESP_FAIL; }

    cJSON *en = cJSON_GetObjectItem(root, "enabled");
    cJSON *first = cJSON_GetObjectItem(root, "first");
    cJSON *count = cJSON_GetObjectItem(root, "count");

    bool enabled = cJSON_IsBool(en) ? cJSON_IsTrue(en) : false;
    uint8_t first_id = cJSON_IsNumber(first) ? (uint8_t)first->valueint : 2;
    uint8_t cnt = cJSON_IsNumber(count) ? (uint8_t)count->valueint : 1;

    esp_err_t err = xye_emu_configure(enabled, first_id, cnt);
    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, (err == ESP_OK) ? "{\"status\":\"ok\"}" : "{\"error\":\"invalid args\"}");
    return ESP_OK;
}

// POST /api/rs485/xye/emu/set — правка состояния эмулируемого устройства
static esp_err_t rs485_xye_emu_set_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[256] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body"); return ESP_FAIL; }

    cJSON *root = cJSON_Parse(buf);
    if (!root) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON"); return ESP_FAIL; }

    cJSON *field = cJSON_GetObjectItem(root, "field");
    cJSON *value = cJSON_GetObjectItem(root, "value");
    cJSON *id_obj = cJSON_GetObjectItem(root, "id");

    if (!cJSON_IsString(field) || !cJSON_IsNumber(value)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing fields");
        return ESP_FAIL;
    }

    uint8_t unit_id = cJSON_IsNumber(id_obj) ? (uint8_t)(id_obj->valueint & 0xFF) : 0xFF;
    esp_err_t err = xye_emu_set_field(unit_id, field->valuestring, value->valueint);
    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, (err == ESP_OK) ? "{\"status\":\"ok\"}" : "{\"error\":\"invalid field\"}");
    return ESP_OK;
}

// ============================================
// Fix5: веб-вкладка Log — GET /api/log (инкрементально) + POST /api/log/clear.
// ВАЖНО: обработчики БЕЗ ESP_LOG — иначе опрос вкладки сам заливал бы журнал.
// Ответ — text/plain (сырые строки лога), счётчик — в заголовке X-Log-Total.
// ============================================
#define LOG_API_CHUNK  (20u * 1024u)   // максимум байт журнала за один ответ

static esp_err_t log_api_get_handler(httpd_req_t *req) {
    // параметр ?since=<счётчик> — отдать только новые байты
    uint64_t since = 0;
    size_t ql = httpd_req_get_url_query_len(req);
    if (ql > 0 && ql < 128) {
        char q[128];
        if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
            char v[32] = {0};
            if (httpd_query_key_value(q, "since", v, sizeof(v)) == ESP_OK) {
                since = strtoull(v, NULL, 10);
            }
        }
    }

    bool gap = false;
    uint64_t next = 0;
    char *out = malloc(LOG_API_CHUNK);
    if (!out) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no mem");
        return ESP_FAIL;
    }
    size_t n = log_capture_get(since, out, LOG_API_CHUNK, &gap, &next);

    char total_str[24];
    snprintf(total_str, sizeof(total_str), "%llu", (unsigned long long)log_capture_total());
    char next_str[24];
    snprintf(next_str, sizeof(next_str), "%llu", (unsigned long long)next);
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_set_hdr(req, "X-Log-Total", total_str);
    httpd_resp_set_hdr(req, "X-Log-Next", next_str);
    httpd_resp_set_hdr(req, "X-Log-Gap", gap ? "1" : "0");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t rc = httpd_resp_send(req, out, (int)n);
    free(out);
    return rc;
}

static esp_err_t log_api_clear_handler(httpd_req_t *req) {
    log_capture_clear();
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix10: ИЗМЕРЕНИЕ ЗАГРУЗКИ CPU — зонд на приоритете простоя.
//
// CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS по умолчанию выключен, поэтому
// vTaskGetRunTimeStats недоступен. Зато FreeRTOS в ESP-IDF вращает
// равноприоритетные готовые задачи по кругу на каждом тике
// (configUSE_TIME_SLICING = 1). Зонд с приоритетом tskIDLE_PRIORITY
// крутится бандлайтом и меряет, какую долю окна он выполнялся сам:
// при реальной нагрузке L остаток (1-L) делится поровну между idle и
// зондом, т.е. p = (1-L)/2, откуда L = 1 - 2*p.
// Ядро занято на 100% — зонд «голодает», засекаем тайм-аут окна.
// Метод не требует ничего из sdkconfig и работает на любом ядре.
// ============================================
static volatile float s_cpu_load[2] = { 0.0f, 0.0f };   // % загрузки ядра 0/1

static void cpu_probe_task(void *pv)
{
    int core = (int)(intptr_t)pv;
    volatile float *out = &s_cpu_load[core];
    const int64_t WINDOW_US = 1000000;    // окно измерения — 1 с
    const int64_t STARVE_US = 3000000;    // не запустился за 3 с — ядро занято на 100%
    const int64_t STEP_MAX_US = 50;       // обычный шаг спин-цикла, мкс

    ESP_LOGI(TAG, "CPU probe started on core %d", core);
    while (1) {
        int64_t t0   = esp_timer_get_time();
        int64_t own  = 0;                 // сколько зонд выполнялся сам
        int64_t last = t0;
        int64_t now  = t0;
        while (now - t0 < STARVE_US) {
            now = esp_timer_get_time();
            int64_t d = now - last;
            last = now;
            if (d <= STEP_MAX_US) {
                own += d;                 // работали сами
            }                             // иначе вытеснили нас — время не наше
            if (now - t0 >= WINDOW_US) break;
        }
        int64_t wall = now - t0;
        float L;
        if (wall >= STARVE_US) {
            L = 100.0f;                   // зонд голодает — реальных задач хватает на всё ядро
        } else {
            float p = (float)own / (float)wall;
            L = (1.0f - 2.0f * p) * 100.0f;
            if (L < 0.0f)   L = 0.0f;
            if (L > 100.0f) L = 100.0f;
        }
        *out = L;
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// Fix10: строковое представление причины последнего рестарта
static const char *reset_reason_str(esp_reset_reason_t r)
{
    switch (r) {
        case ESP_RST_POWERON:   return "Включение питания";
        case ESP_RST_EXT:       return "Внешний сброс (кнопка)";
        case ESP_RST_SW:        return "Перезагрузка из веб/прошивки";
        case ESP_RST_PANIC:     return "Авария прошивки (panic)";
        case ESP_RST_INT_WDT:   return "Внутренний watchdog";
        case ESP_RST_TASK_WDT:  return "Task watchdog";
        case ESP_RST_WDT:       return "Другой watchdog";
        case ESP_RST_DEEPSLEEP: return "Выход из deep sleep";
        case ESP_RST_BROWNOUT:  return "Просадка питания (brownout)";
        case ESP_RST_SDIO:      return "Сброс по SDIO";
        case ESP_RST_USB:       return "Сброс по USB";
        case ESP_RST_JTAG:      return "Сброс по JTAG";
        case ESP_RST_EFUSE:     return "Ошибка efuse";
        case ESP_RST_PWR_GLITCH: return "Сбой питания (glitch)";
        case ESP_RST_CPU_LOCKUP: return "Блокировка CPU (double exception)";
        default:                return "Неизвестно";
    }
}

// Fix10: дескриптор датчика температуры чипа (ESP32-S3)
static temperature_sensor_handle_t s_tsens = NULL;

// ============================================
// Fix10: GET /api/system/stats — параметры системы для вкладки Log.
// Внизу журнала: загрузка CPU по ядрам, температура чипа, память
// (свободная/минимум/крупнейший блок/всего), число задач, RSSI Wi-Fi,
// занятость NVS, причина последнего рестарта, аптайм, версия прошивки.
// ============================================
static esp_err_t system_stats_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    // время работы
    cJSON_AddNumberToObject(root, "uptime_s", (double)(esp_timer_get_time() / 1000000ULL));

    // загрузка CPU (зонд на приоритете простоя, по ядрам)
    float c0 = s_cpu_load[0];
    float c1 = s_cpu_load[1];
    cJSON_AddNumberToObject(root, "cpu0", (double)c0);
    cJSON_AddNumberToObject(root, "cpu1", (double)c1);
    cJSON_AddNumberToObject(root, "cpu_avg", (double)((c0 + c1) / 2.0f));

    // температура чипа ESP32-S3
    float chip_temp = -127.0f;
    if (s_tsens != NULL) {
        float v = 0.0f;
        if (temperature_sensor_get_celsius(s_tsens, &v) == ESP_OK) chip_temp = v;
    }
    cJSON_AddNumberToObject(root, "chip_temp", (double)chip_temp);

    // память
    cJSON_AddNumberToObject(root, "heap_free",    (double)esp_get_free_heap_size());
    cJSON_AddNumberToObject(root, "heap_min",     (double)esp_get_minimum_free_heap_size());
    cJSON_AddNumberToObject(root, "heap_largest", (double)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    cJSON_AddNumberToObject(root, "heap_total",   (double)heap_caps_get_total_size(MALLOC_CAP_8BIT));

    // задачи FreeRTOS
    cJSON_AddNumberToObject(root, "tasks", (double)uxTaskGetNumberOfTasks());

    // сеть
    bool wifi_on = (g_status != NULL) ? g_status->wifi_connected : false;
    cJSON_AddBoolToObject(root, "wifi", wifi_on);
    cJSON_AddBoolToObject(root, "mqtt", mqtt_manager_is_connected());
    if (g_status != NULL) {
        cJSON_AddStringToObject(root, "ip", g_status->ip_address);
    } else {
        cJSON_AddStringToObject(root, "ip", "0.0.0.0");
    }
    int rssi = 0;
    {
        wifi_ap_record_t ap;
        memset(&ap, 0, sizeof(ap));
        if (wifi_on && esp_wifi_sta_get_ap_info(&ap) == ESP_OK) rssi = ap.rssi;
    }
    cJSON_AddNumberToObject(root, "rssi", (double)rssi);

    // причина последнего рестарта
    cJSON_AddStringToObject(root, "reset_reason", reset_reason_str(esp_reset_reason()));

    // NVS: занято/доступно записей
    nvs_stats_t nst;
    if (nvs_get_stats(NULL, &nst) == ESP_OK) {
        cJSON_AddNumberToObject(root, "nvs_used", (double)nst.used_entries);
        cJSON_AddNumberToObject(root, "nvs_free", (double)nst.available_entries);
    }

    cJSON_AddStringToObject(root, "ver", DM4_FW_VERSION);

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!out) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// ============================================
// Fix10: POST /api/save_all — «Сохранить всё» с любой страницы.
// Значок в конце ряда вкладок: записывает в NVS всё, что хранится
// буферизованно (правила автоматизации, конфиг RS485, таблица опроса,
// Modbus-объекты, конфигурации/калибровки аналоговых входов).
// Имена/флаги/комментарии, Wi-Fi, MQTT и модули пишутся в NVS
// немедленно при каждом изменении — отдельный вызов им не нужен.
// ============================================
static esp_err_t save_all_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST /api/save_all (значок «Сохранить всё»)");

    automation_save_all();      // правила автоматизации + функциональные блоки (JSON)
    rs485_config_save();        // конфиг RS485: mode/baud/addr/timeout/proto
    rs485_poll_cfg_save();      // таблица постоянного опроса
    rs485_entities_save();      // Modbus-объекты (имена + флаги MQTT)

    ESP_LOGI(TAG, "save_all: automation + rs485(config/poll/entities) — записано в NVS");

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    return ESP_OK;
}

// ============================================
// Fix11: mDNS — вкладка "mDNS".
// GET  /api/mdns          — конфиг + состояние службы
// POST /api/mdns          — сохранить конфиг и применить сразу (без ребута)
// POST /api/mdns/discover — поиск устройств KinCony в локальной сети
// ============================================
static cJSON *mdns_status_json(void) {
    mdns_cfg_t cfg;
    mdns_manager_get_cfg(&cfg);

    cJSON *root = cJSON_CreateObject();
    if (!root) return NULL;
    cJSON_AddBoolToObject(root, "enabled", cfg.enabled);
    cJSON_AddBoolToObject(root, "running", mdns_manager_is_running());
    cJSON_AddStringToObject(root, "hostname", cfg.hostname);
    cJSON_AddStringToObject(root, "instance", cfg.instance);
    cJSON_AddStringToObject(root, "fw", DM4_FW_VERSION);

    char ip[16] = "0.0.0.0";
    if (g_status != NULL && g_status->ip_address[0] != '\0') {
        strncpy(ip, g_status->ip_address, sizeof(ip) - 1);
        ip[sizeof(ip) - 1] = '\0';
    }
    cJSON_AddStringToObject(root, "ip", ip);
    return root;
}

static esp_err_t mdns_send_json(httpd_req_t *req, cJSON *root) {
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!out) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

static esp_err_t mdns_api_get_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> GET /api/mdns");
    return mdns_send_json(req, mdns_status_json());
}

// человекочитаемая причина отказа по коду mdns_manager_hostname_check()
static const char *hostname_err_str(int rc) {
    switch (rc) {
        case 1: return "Имя хоста не может быть пустым";
        case 2: return "Имя хоста слишком длинное (максимум 63 символа)";
        case 3: return "Допускаются только латинские буквы, цифры и дефис";
        case 4: return "Имя не может начинаться или заканчиваться дефисом";
        default: return "Недопустимое имя хоста";
    }
}

static esp_err_t mdns_api_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST /api/mdns");

    char buf[512] = {0};
    int total = 0;
    /* Fix27: старый цикл с «continue» по таймауту мог крутиться вечно,
       когда тело меньше буфера (recv ждал до таймаута — весь httpd
       замер с «Загрузка журнала» на всех вкладках). Теперь тело
       читается целиком по content_len (recv_body). */
    if (recv_body(req, buf, sizeof(buf), &total) != ESP_OK || total <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    // база — текущий конфиг; заменяем только переданные поля
    mdns_cfg_t next;
    mdns_manager_get_cfg(&next);

    cJSON *en_j = cJSON_GetObjectItem(root, "enabled");
    if (cJSON_IsBool(en_j)) next.enabled = cJSON_IsTrue(en_j);

    cJSON *host_j = cJSON_GetObjectItem(root, "hostname");
    if (cJSON_IsString(host_j) && host_j->valuestring) {
        strncpy(next.hostname, host_j->valuestring, sizeof(next.hostname) - 1);
        next.hostname[sizeof(next.hostname) - 1] = '\0';
    }

    cJSON *inst_j = cJSON_GetObjectItem(root, "instance");
    if (cJSON_IsString(inst_j) && inst_j->valuestring) {
        strncpy(next.instance, inst_j->valuestring, sizeof(next.instance) - 1);
        next.instance[sizeof(next.instance) - 1] = '\0';
    }
    cJSON_Delete(root);

    int rc = mdns_manager_hostname_check(next.hostname);
    if (rc != 0) {
        httpd_resp_set_type(req, "application/json");
        cJSON *e = cJSON_CreateObject();
        if (e) {
            cJSON_AddStringToObject(e, "error", hostname_err_str(rc));
            char *out = cJSON_PrintUnformatted(e);
            cJSON_Delete(e);
            if (out) {
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, out);
                free(out);
                return ESP_FAIL;
            }
        }
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad hostname");
        return ESP_FAIL;
    }

    esp_err_t err = mdns_manager_apply(&next);
    if (err != ESP_OK) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "mDNS конфиг применён: en=%d host='%s' inst='%s'",
             next.enabled ? 1 : 0, next.hostname, next.instance);
    return mdns_send_json(req, mdns_status_json());
}

static esp_err_t mdns_discover_post_handler(httpd_req_t *req) {
    // Fix33: поиск устройств теперь делает фоновая задача (mdns_manager.c) —
    // обработчик мгновенно отдаёт кэш и НЕ замораживает веб-сервер на 2.5 с.
    // Авто-поиск вкладки mDNS каждые 15 с больше не блокирует /api/net/cmd.
    ESP_LOGD(TAG, ">>> POST /api/mdns/discover (кэш фонового поиска)");

    cJSON *arr = mdns_manager_discover();
    if (!arr) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        cJSON_Delete(arr);
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    cJSON_AddItemToObject(root, "devices", arr);
    cJSON_AddNumberToObject(root, "count", cJSON_GetArraySize(arr));
    cJSON_AddBoolToObject(root, "running", mdns_manager_is_running());
    return mdns_send_json(req, root);
}

// ============================================
// Fix11 (этап 2): СЕТЕВЫЕ ОБЪЕКТЫ — обмен объектами между устройствами DM4.
//   GET  /api/net/objects?since=<rev> — ЧУЖИЕ устройства забирают наши
//        NET-объекты (rev — хеш набора; если совпал, ответ короткий);
//   GET  /api/net/list                — данные для вкладки «Сетевые объекты»;
//   POST /api/net/publish             — переключение значка NET у объекта
//        {"kind":"ch|gpi|ain|btn|ow|mb","index":N,"bus":0,"dev":0,
//         "addr":"16-ричный адрес (ow)","enabled":true}
// ============================================
static esp_err_t net_objects_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   // опрос соседями каждые 2 с — не логируем подробно

    // параметр ?since=<rev> — короткий ответ, если набор не менялся
    uint32_t since = 0;
    bool has_since = false;
    size_t ql = httpd_req_get_url_query_len(req);
    if (ql > 0 && ql < 128) {
        char q[128];
        if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
            char v[32] = {0};
            if (httpd_query_key_value(q, "since", v, sizeof(v)) == ESP_OK) {
                since = (uint32_t)strtoul(v, NULL, 10);
                has_since = true;
            }
        }
    }

    bool full = true;
    if (has_since && since == net_sync_local_rev()) full = false;

    cJSON *root = net_sync_build_local_json(full);
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!out) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

static esp_err_t net_list_get_handler(httpd_req_t *req) {
    ESP_LOGD(TAG, ">>> GET %s", req->uri);   /* периодический опрос вкладки */

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    mdns_cfg_t mc;
    mdns_manager_get_cfg(&mc);
    cJSON_AddStringToObject(root, "name", mc.instance);
    cJSON_AddStringToObject(root, "hostname", mc.hostname);
    cJSON_AddBoolToObject(root, "mdns_running", mdns_manager_is_running());
    cJSON_AddNumberToObject(root, "poll_ms", NET_POLL_MS);
    cJSON_AddNumberToObject(root, "uptime_s", (double)(esp_timer_get_time() / 1000000LL));

    // свои NET-объекты (кэш net_sync) — тоже показываются на вкладке:
    // «сетевые объекты должны быть видны и на устройстве, которое их отправляет»
    cJSON *local = cJSON_AddArrayToObject(root, "local");
    for (int i = 0; i < net_sync_total(); i++) {
        net_object_t o;
        if (!net_sync_get(i, &o)) break;
        if (!o.local) continue;
        cJSON *jo = cJSON_CreateObject();
        cJSON_AddStringToObject(jo, "id", o.id);
        cJSON_AddNumberToObject(jo, "kind", o.kind);
        cJSON_AddStringToObject(jo, "name", o.name);
        cJSON_AddStringToObject(jo, "unit", o.unit);
        cJSON_AddNumberToObject(jo, "value", (double)o.value);
        cJSON_AddBoolToObject(jo, "on", o.on);
        cJSON_AddBoolToObject(jo, "valid", o.valid);
        cJSON_AddBoolToObject(jo, "w", o.writable);   // Fix30: управляемый / только чтение
        cJSON_AddBoolToObject(jo, "local", true);   // Fix11: маркер для UI
        cJSON_AddStringToObject(jo, "peer_name", mc.instance);
        cJSON_AddStringToObject(jo, "peer_ip", "");
        cJSON_AddNumberToObject(jo, "updated_s", (double)o.updated_s);
        cJSON_AddItemToArray(local, jo);
    }

    // объекты соседей
    cJSON *remote = cJSON_AddArrayToObject(root, "remote");
    for (int i = 0; i < net_sync_total(); i++) {
        net_object_t o;
        if (!net_sync_get(i, &o)) break;
        if (o.local) continue;
        cJSON *jo = cJSON_CreateObject();
        cJSON_AddStringToObject(jo, "id", o.id);
        cJSON_AddNumberToObject(jo, "kind", o.kind);
        cJSON_AddStringToObject(jo, "name", o.name);
        cJSON_AddStringToObject(jo, "unit", o.unit);
        cJSON_AddNumberToObject(jo, "value", (double)o.value);
        cJSON_AddBoolToObject(jo, "on", o.on);
        cJSON_AddBoolToObject(jo, "valid", o.valid);
        cJSON_AddBoolToObject(jo, "w", o.writable);   // Fix30: управляемый / только чтение
        cJSON_AddBoolToObject(jo, "local", false);  // Fix11
        cJSON_AddStringToObject(jo, "peer_name", o.peer_name);
        cJSON_AddStringToObject(jo, "peer_ip", o.peer_ip);
        cJSON_AddNumberToObject(jo, "updated_s", (double)o.updated_s);
        cJSON_AddItemToArray(remote, jo);
    }

    // соседи: кто отвечает, сколько отдаёт объектов, когда видел
    cJSON *peers = cJSON_AddArrayToObject(root, "peers");
    for (int i = 0; i < net_sync_peer_count(); i++) {
        net_peer_t p;
        if (!net_sync_peer_get(i, &p)) break;
        cJSON *jp = cJSON_CreateObject();
        cJSON_AddStringToObject(jp, "name", p.name);
        cJSON_AddStringToObject(jp, "hostname", p.hostname);
        cJSON_AddStringToObject(jp, "ip", p.ip);
        uint32_t now_ms_v = (uint32_t)(esp_timer_get_time() / 1000LL);
        uint32_t seen = (now_ms_v >= p.last_seen_ms) ? (now_ms_v - p.last_seen_ms) / 1000u : 0;
        cJSON_AddNumberToObject(jp, "seen_s", (double)seen);
        cJSON_AddNumberToObject(jp, "objects", p.objects);
        cJSON_AddItemToArray(peers, jp);
    }

    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!out) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// ============================================
// Fix29: POST /api/net/cmd — команда «ТО» сетевому объекту ЭТОГО устройства
// от другого устройства сети (например DM4 переключает наши реле по сети;
// протокол тот же, что у DM4 Fix27/28/29). Тело: {"id":"<hostname>:<вид><индекс>","value":N}
//   value >0 — ВКЛ (0..100), 0 — ВЫКЛ, <0 — переключить (toggle).
// Выполняется только для СВОИХ объектов (net_sync_execute) — чужие ID
// игнорируются, команда не пересылается дальше по цепочке.
// ============================================
static esp_err_t net_cmd_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    if (req->content_len <= 0 || req->content_len > 256) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body size");
        return ESP_FAIL;
    }
    char buf[256] = {0};
    int total = (int)req->content_len;
    int received = 0;
    while (received < total) {
        int ret = httpd_req_recv(req, buf + received, total - received);
        if (ret <= 0) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
            return ESP_FAIL;
        }
        received += ret;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *jid = cJSON_GetObjectItem(root, "id");
    cJSON *jval = cJSON_GetObjectItem(root, "value");
    if (!jid || !cJSON_IsString(jid) || !jid->valuestring[0] || !jval || !cJSON_IsNumber(jval)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Need id and value");
        return ESP_FAIL;
    }

    float value = (float)jval->valuedouble;
    if (value > 100.0f) value = 100.0f;
    if (value < -1.0f) value = -1.0f;   // ниже -1 нет смысла: -1 = toggle

    bool ok = net_sync_execute(jid->valuestring, value);
    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    if (ok) {
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    } else {
        // объект не найден/не является выходом — 404, чтобы сосед видел отказ
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Object not found or not writable");
    }
    return ESP_OK;
}

// ============================================
// Fix29: POST /api/net/toggle — ПЕРЕКЛЮЧИТЬ сетевой объект с вкладки
// «Объекты» (свой ИЛИ соседа — например реле DM4). Тело: {"id":"<hostname>:<вид><индекс>"}
// Команда ставится в очередь net_sync_send_command(id, -1 = toggle):
//   - свой объект выполнится на этом устройстве (net_cmd_task);
//   - чужой уйдёт по HTTP владельцу (POST /api/net/cmd у соседа).
// Так реле другого устройства переключается прямо с этого устройства —
// без правил автоматизации.
// ============================================
static esp_err_t net_toggle_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    if (req->content_len <= 0 || req->content_len > 128) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body size");
        return ESP_FAIL;
    }
    char buf[128] = {0};
    int total = (int)req->content_len;
    int received = 0;
    while (received < total) {
        int ret = httpd_req_recv(req, buf + received, total - received);
        if (ret <= 0) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
            return ESP_FAIL;
        }
        received += ret;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }
    cJSON *jid = cJSON_GetObjectItem(root, "id");
    if (!jid || !cJSON_IsString(jid) || !jid->valuestring[0]) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Need id");
        return ESP_FAIL;
    }

    // -1 = «Переключить»: очередь сама разберёт, свой объект или соседа
    bool ok = net_sync_send_command(jid->valuestring, -1.0f);
    cJSON_Delete(root);

    httpd_resp_set_type(req, "application/json");
    if (ok) {
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    } else {
        // объект неизвестен или очередь полна
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Object not found or command queue full");
    }
    return ESP_OK;
}

static esp_err_t net_publish_post_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, ">>> POST %s", req->uri);

    char buf[160] = {0};
    int ret = 0;
    if (recv_body(req, buf, sizeof(buf), &ret) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *kind_j = cJSON_GetObjectItem(root, "kind");
    cJSON *en_j   = cJSON_GetObjectItem(root, "enabled");
    if (!cJSON_IsString(kind_j) || !cJSON_IsBool(en_j)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fields");
        return ESP_FAIL;
    }
    const char *kind = kind_j->valuestring;
    bool en = cJSON_IsTrue(en_j);
    cJSON *ix_j = cJSON_GetObjectItem(root, "index");
    cJSON *bus_j = cJSON_GetObjectItem(root, "bus");
    cJSON *dev_j = cJSON_GetObjectItem(root, "dev");
    cJSON *addr_j = cJSON_GetObjectItem(root, "addr");

    bool ok = false;
    if (strcmp(kind, "gpi") == 0 && cJSON_IsNumber(ix_j) && ix_j->valueint >= 0 && ix_j->valueint < GPIO_OUT_COUNT) {
        modules_gpio_net_set(ix_j->valueint, en);
        ok = true;
    } else if (strcmp(kind, "mb") == 0 && cJSON_IsNumber(ix_j)) {
        ok = rs485_entity_set_net(ix_j->valueint, en);
    }

    if (ok) {
        net_sync_refresh_local();   // сосед увидит новый набор после следующего опроса
    }

    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    if (ok) {
        httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    } else {
        httpd_resp_sendstr(req, "{\"status\":\"error\",\"error\":\"bad kind/index\"}");
    }
    return ESP_OK;
}

// ============================================
// CORS
// ============================================
static esp_err_t options_handler(httpd_req_t *req) {
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, DELETE, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
}

// Fix33: браузеры сами запрашивают /favicon.ico; отдаём пустой ответ 204,
// чтобы журнал не пачкался 404 ("URI '/favicon.ico' not found").
static esp_err_t favicon_handler(httpd_req_t *req) {
    httpd_resp_set_status(req, "204 No Content");
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
}

// ============================================
// Fix34: OTA-ОБНОВЛЕНИЕ ПРОШИВКИ (вкладка «Настройки» → «Обновление устройства»)
// Файл .bin передаётся по HTTP прямо в свободный раздел OTA (ota_0/ota_1):
// esp_ota_begin -> httpd_req_recv по 8 КБ -> esp_ota_write -> esp_ota_end
// -> esp_ota_set_boot_partition -> ответ браузеру -> перезагрузка.
// Обработчик живёт в задаче httpd: стек webserver 16384, буфер приёма
// статический (обновление всегда одно — s_ota_busy защищает от повтора).
// (Функции webserver_boot_* объявлены выше, перед status_get_handler.)
// ============================================
static volatile bool s_ota_busy = false;

static esp_err_t ota_json_err(httpd_req_t *req, const char *status_line, const char *msg)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_status(req, status_line);
    char buf[288];
    snprintf(buf, sizeof(buf), "{\"status\":\"error\",\"error\":\"%s\"}", msg);
    httpd_resp_send(req, buf, strlen(buf));
    return ESP_FAIL;
}

// GET /api/ota — что сейчас работает и куда запишется обновление
static esp_err_t ota_status_get_handler(httpd_req_t *req)
{
    const esp_partition_t *run  = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    cJSON_AddStringToObject(root, "ver", DM4_FW_VERSION);
    cJSON_AddStringToObject(root, "running", run ? run->label : "?");
    cJSON_AddBoolToObject(root, "ota_ok", next != NULL);
    cJSON_AddBoolToObject(root, "busy", s_ota_busy);
    if (next) {
        cJSON_AddStringToObject(root, "target", next->label);
        cJSON_AddNumberToObject(root, "target_size", (double)next->size);
    }
    httpd_resp_set_type(req, "application/json");
    char *out = cJSON_Print(root);
    cJSON_Delete(root);
    if (!out) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_send(req, out, strlen(out));
    free(out);
    return ESP_OK;
}

// POST /api/ota/upload — тело запроса: сырой образ прошивки .bin
static esp_err_t ota_upload_post_handler(httpd_req_t *req)
{
    if (s_ota_busy) {
        return ota_json_err(req, "409 Conflict", "Обновление уже выполняется, подождите перезагрузки");
    }
    s_ota_busy = true;

    const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);
    if (!target) {
        s_ota_busy = false;
        return ota_json_err(req, "500 Internal Server Error",
            "В таблице разделов нет раздела OTA — прошейте partitions.csv из Fix34 (idf.py partition-table-flash)");
    }

    size_t total = req->content_len;
    if (total == 0) {
        s_ota_busy = false;
        return ota_json_err(req, "400 Bad Request", "Пустой запрос: ожидается файл прошивки (.bin)");
    }
    if ((size_t)total > target->size) {
        s_ota_busy = false;
        ESP_LOGE(TAG, "OTA: образ %u байт не помещается в раздел %s (%u байт)",
                 (unsigned)total, target->label, (unsigned)target->size);
        return ota_json_err(req, "400 Bad Request", "Образ больше раздела OTA — файл не той прошивки?");
    }

    ESP_LOGI(TAG, "OTA: приём прошивки %u байт -> раздел %s", (unsigned)total, target->label);
    esp_ota_handle_t oh = 0;
    esp_err_t err = esp_ota_begin(target, total, &oh);
    if (err != ESP_OK) {
        s_ota_busy = false;
        ESP_LOGE(TAG, "OTA: esp_ota_begin failed: %s", esp_err_to_name(err));
        return ota_json_err(req, "500 Internal Server Error", "esp_ota_begin failed (flash busy?)");
    }

    static char buf[8192];
    size_t remaining = total;
    while (remaining > 0) {
        size_t want = (remaining < sizeof(buf)) ? remaining : sizeof(buf);
        int r = httpd_req_recv(req, buf, want);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;   /* ждём дальше */
        if (r <= 0) {
            esp_ota_abort(oh);
            s_ota_busy = false;
            ESP_LOGE(TAG, "OTA: соединение прервано, осталось %u байт", (unsigned)remaining);
            return ota_json_err(req, "400 Bad Request", "Соединение прервано во время передачи");
        }
        err = esp_ota_write(oh, buf, r);
        if (err != ESP_OK) {
            esp_ota_abort(oh);
            s_ota_busy = false;
            ESP_LOGE(TAG, "OTA: esp_ota_write failed: %s", esp_err_to_name(err));
            return ota_json_err(req, "500 Internal Server Error", "Ошибка записи во flash (esp_ota_write)");
        }
        remaining -= (size_t)r;
    }

    err = esp_ota_end(oh);   /* проверка целостности образа (SHA256) */
    if (err != ESP_OK) {
        s_ota_busy = false;
        ESP_LOGE(TAG, "OTA: esp_ota_end failed: %s", esp_err_to_name(err));
        if (err == ESP_ERR_OTA_VALIDATE_FAILED) {
            return ota_json_err(req, "400 Bad Request", "Образ не прошёл проверку — это точно файл прошивки ESP32 (.bin)?");
        }
        return ota_json_err(req, "500 Internal Server Error", "esp_ota_end failed");
    }

    err = esp_ota_set_boot_partition(target);
    if (err != ESP_OK) {
        s_ota_busy = false;
        ESP_LOGE(TAG, "OTA: esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
        return ota_json_err(req, "500 Internal Server Error", "Не удалось назначить загрузку с нового образа");
    }

    ESP_LOGI(TAG, "OTA: прошивка %u байт принята, загрузка с раздела %s, перезагрузка через 2 с",
             (unsigned)total, target->label);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\",\"reboot\":true}");
    vTaskDelay(pdMS_TO_TICKS(2000));   /* дать ответу уйти в сеть */
    esp_restart();
    return ESP_OK;   /* сюда не доходит */
}

// ============================================
// ЗАПУСК ВЕБ-СЕРВЕРА
// ============================================
static void reg(httpd_handle_t h, const char *uri, httpd_method_t m, esp_err_t (*hd)(httpd_req_t *), void *ctx) {
    httpd_uri_t u = { .uri = uri, .method = m, .handler = hd, .user_ctx = ctx };
    httpd_register_uri_handler(h, &u);
}

void webserver_start(void) {
    if (server != NULL) {
        ESP_LOGW(TAG, "Webserver already running");
        return;
    }

    // Fix10: датчик температуры чипа ESP32-S3 (для вкладки Log)
    // Fix26: конфиг с явными границами (-20..85) на ESP32-S3 приводит к ошибке
    // «temperature_sensor: choose_best_range — Out of testing range» (валидные
    // диапазоны S3: -10..80, -30..50, 50..125), датчик не заводился и температура
    // чипа была n/a.
    // Fix28: в IDF v6.0 temperature_sensor_install(NULL, ...) НЕ поддерживается —
    // первый аргумент обязан быть непустым (ESP_RETURN_ON_FALSE(tsens_config &&
    // ret_tsens) в temperature_sensor.c:135) — отсюда «Invalid argument» в логе
    // загрузки. Передаём TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80) — точное
    // попадание в штатный интервал S3 (-10..80), choose_best_range проходит.
    temperature_sensor_config_t tsens_cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
    if (temperature_sensor_install(&tsens_cfg, &s_tsens) == ESP_OK) {
        if (temperature_sensor_enable(s_tsens) != ESP_OK) {
            s_tsens = NULL;
        }
    } else {
        s_tsens = NULL;
        ESP_LOGW(TAG, "temperature sensor install failed — chip temp will be n/a");
    }

    // Fix10: CPU-зонды по одному на ядро (приоритет простоя, стек 2.5 КБ)
    if (xTaskCreatePinnedToCore(cpu_probe_task, "cpu0_probe", 2560,
                                (void *)(intptr_t)0, tskIDLE_PRIORITY, NULL, 0) != pdPASS) {
        ESP_LOGW(TAG, "cpu0 probe task create failed");
    }
    if (xTaskCreatePinnedToCore(cpu_probe_task, "cpu1_probe", 2560,
                                (void *)(intptr_t)1, tskIDLE_PRIORITY, NULL, 1) != pdPASS) {
        ESP_LOGW(TAG, "cpu1 probe task create failed");
    }

    /* === Fix28: источник краша «Guru Meditation IllegalInstruction в
       httpd_parse_req» найден. Причина: исчерпание сокетов lwIP и
       включённый lru_purge_enable.

       CONFIG_LWIP_MAX_SOCKETS был 10, а esp_http_server по умолчанию
       берёт себе max_open_sockets = LWIP-3 = 7 сессий. Итого httpd
       занимал 7+3=10 сокетов, плюс mDNS 2 (UDP v4/v6), SNTP 1 и DNS 1 —
       суммарно 14 > 10. Как только браузер держал 6 keep-alive
       соединений (быстрые запросы к /api/status и /api/gpio), новые
       подключения не помещались, и сервер «пуржил» наименее давнюю
       сессию: в IDF v6.0 это АСИНХРОННОЕ закрытие через control-очередь —
       сессия удалялась прямо во время обработки следующего запроса на
       том же соединении. Парсер продолжал работать с уже освобождённой
       памятью (scratch-буфер сессии теперь в куче) — отсюда
       IllegalInstruction с порчей кадров и одинаковый дамп при каждом
       падении. Тот же краш убивал POST /setup — поэтому не сохранялись
       и логин/пароль Wi-Fi на вкладке «Настройки».

       Решение: 1) CONFIG_LWIP_MAX_SOCKETS 10 -> 20 (sdkconfig);
       2) max_open_sockets = 8 явно (httpd 8+3=11 сокетов, mDNS 2,
       SNTP 1, DNS 1, запас для net_sync = 15..16 из 20);
       3) lru_purge_enable = false — при 8 свободных сессиях (браузер
       держит максимум 6 на хост) пурж не нужен вообще; когда сессий
       нет, сервер просто не слушает accept (httpd_server: FD_SET
       listen_fd только при httpd_is_sess_available) — соединение
       подождёт и подключится позже, БЕЗ гонки закрытия. */
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.lru_purge_enable = false;
    /* Fix30: 8 -> 10 сессий. Браузер держит до 6 сессий, DM4 опрашивает
       /api/net/list и /api/net/objects каждые 2 с, ещё сосед шлёт команды —
       8 не хватало: приёмник отказывал в accept, опрос соседа валился по
       таймауту, и net-объекты помечались «нет связи» и удалялись. 10+3=13
       сокетов из 20 (CONFIG_LWIP_MAX_SOCKETS) — запас сохранён. */
    /* Fix31: страховка пула сокетов lwIP. Вся сетевая пара рассчитана на
       CONFIG_LWIP_MAX_SOCKETS >= 30: httpd до 11 сокетов (10 сессий +
       слушающий), mDNS 2, MQTT 1, SNTP/DNS 1, исходящие соединения net_sync
       2 (опрос соседа /api/net/objects каждые 2 с + команды /api/net/cmd).
       Прошивка DM4 до Fix31 собиралась со старым sdkconfig, где
       LWIP_MAX_SOCKETS оставался дефолтным (=10): пул был занят httpd и
       браузером, исходящие опросы соседа не помещались — net-объекты CH6
       в DM4 не появлялись вовсе. Теперь, если в сборке окажется «урезанный»
       sdkconfig, сессии httpd ограничиваются так, чтобы соседей опрашивать
       хватало, и в лог пишется явное требование заменить sdkconfig. */
    {
        int lwip_socks = CONFIG_LWIP_MAX_SOCKETS;
        int want_sessions = 10;
        if (lwip_socks < want_sessions + 8) {
            want_sessions = lwip_socks - 8;
            if (want_sessions < 4) want_sessions = 4;
            ESP_LOGE(TAG, "CONFIG_LWIP_MAX_SOCKETS=%d — МАЛО: исходящие опросы "
                          "соседей не помещались в пул сокетов, net-объекты "
                          "соседа не появлялись. Замените sdkconfig из архива "
                          "Fix32 (CONFIG_LWIP_MAX_SOCKETS=30) и пересоберите.",
                     lwip_socks);
        }
        config.max_open_sockets = want_sessions;
        ESP_LOGI(TAG, "Пул сокетов lwIP: %d | сессий httpd: %d | резерв: mDNS 2 + MQTT 1 + SNTP/DNS 1 + net_sync 2",
                 lwip_socks, config.max_open_sockets);
    }
    config.max_uri_handlers = 80;
    config.stack_size = 16384;   /* Fix27: стек 16384 — оставлено */
    config.core_id = 0;

    if (httpd_start(&server, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start webserver");
        return;
    }

    reg(server, "/",                        HTTP_GET,   root_get_handler, NULL);
    reg(server, "/favicon.ico",             HTTP_GET,   favicon_handler,  NULL);

    // ЭТАП 4: старые страницы -> разделы SPA
    reg(server, "/setup",                   HTTP_GET,   redirect_handler, (void *)"#settings");
    reg(server, "/settings",                HTTP_GET,   redirect_handler, (void *)"#settings");
    reg(server, "/automation",              HTTP_GET,   redirect_handler, (void *)"#automation");
    reg(server, "/rs485",                   HTTP_GET,   redirect_handler, (void *)"#rs485");   // Fix2: вкладка RS485

    // формы (ответы JSON)
    reg(server, "/setup",                   HTTP_POST,  setup_post_handler, NULL);
    reg(server, "/settings",                HTTP_POST,  settings_post_handler, NULL);
    reg(server, "/rs485",                   HTTP_POST,  rs485_post_handler, NULL);

    // автоматизация (API этапа 2)
    reg(server, "/api/automation",          HTTP_GET,   automation_api_get_handler, NULL);
    reg(server, "/api/automation",          HTTP_POST,  automation_api_post_handler, NULL);
    reg(server, "/api/automation/delete",   HTTP_DELETE, automation_api_delete_handler, NULL);

    // Fix22: функциональные блоки (UDFB) для автоматизации
    reg(server, "/api/autoblock",           HTTP_GET,   autoblock_api_get_handler, NULL);
    reg(server, "/api/autoblock",           HTTP_POST,  autoblock_api_post_handler, NULL);
    reg(server, "/api/autoblock/delete",    HTTP_DELETE, autoblock_api_delete_handler, NULL);

    // RS485 Modbus API (Fix7: эхо-тест убран; read/write принимают fc)
    reg(server, "/api/rs485/status",        HTTP_GET,   rs485_status_get_handler, NULL);
    reg(server, "/api/rs485/read",          HTTP_POST,  rs485_api_read_handler, NULL);
    reg(server, "/api/rs485/write",         HTTP_POST,  rs485_api_write_handler, NULL);

    // Fix3: RS485 XYE (Midea) API
    reg(server, "/api/rs485/xye",           HTTP_GET,   rs485_xye_api_get_handler, NULL);
    reg(server, "/api/rs485/xye/frames",    HTTP_GET,   rs485_xye_frames_api_get_handler, NULL);
    reg(server, "/api/rs485/xye/task",      HTTP_POST,  rs485_xye_task_api_post_handler, NULL);
    reg(server, "/api/rs485/xye/cmd",       HTTP_POST,  rs485_xye_cmd_api_post_handler, NULL);
    reg(server, "/api/rs485/xye/emu",       HTTP_POST,  rs485_xye_emu_api_post_handler, NULL);
    reg(server, "/api/rs485/xye/emu/set",   HTTP_POST,  rs485_xye_emu_set_api_post_handler, NULL);

    // каналы
    reg(server, "/api/status",              HTTP_GET,   status_get_handler, NULL);
    reg(server, "/api/set_all",             HTTP_POST,  set_all_post_handler, NULL);      // «Выключить всё»

    // MQTT-настройки для формы, перезагрузка
    reg(server, "/api/mqtt",                HTTP_GET,   mqtt_api_get_handler, NULL);
    reg(server, "/api/system/reboot",       HTTP_POST,  reboot_post_handler, NULL);

    // Fix34: OTA-обновление прошивки (вкладка «Настройки» → «Обновление устройства»)
    reg(server, "/api/ota",                 HTTP_GET,   ota_status_get_handler, NULL);
    reg(server, "/api/ota/upload",          HTTP_POST,  ota_upload_post_handler, NULL);

    // Модули, Wi-Fi
    reg(server, "/api/modules",             HTTP_GET,   modules_api_get_handler, NULL);
    reg(server, "/api/modules",             HTTP_POST,  modules_api_post_handler, NULL);
    reg(server, "/api/wifi",                HTTP_GET,   wifi_api_get_handler, NULL);

    // Реле 1..6 (вкл/выкл, режим/ШИМ, имя/комментарий, значки MQTT/NET/RS485)
    reg(server, "/api/ch_conf",             HTTP_POST,  ch_conf_post_handler, NULL);
    reg(server, "/api/gpio",                HTTP_POST,  gpio_post_handler, NULL);
    reg(server, "/api/gpio_comment",        HTTP_POST,  gpio_comment_post_handler, NULL);

    // Modbus-объекты, опрос, образы
    reg(server, "/api/rs485/entities",      HTTP_GET,   rs485_entities_get_handler, NULL);
    reg(server, "/api/rs485/entities",      HTTP_POST,  rs485_entities_post_handler, NULL);
    reg(server, "/api/rs485/poll",          HTTP_POST,  rs485_poll_post_handler, NULL);
    reg(server, "/api/rs485/scan",          HTTP_GET,   rs485_scan_get_handler, NULL);   // Fix21: сканер slave
    reg(server, "/api/rs485/scan",          HTTP_POST,  rs485_scan_post_handler, NULL);  // Fix21: сканер slave
    reg(server, "/api/rs485/map",           HTTP_GET,   rs485_map_get_handler, NULL);    // Fix14
    reg(server, "/api/rs485/map",           HTTP_POST,  rs485_map_post_handler, NULL);   // Fix14
    reg(server, "/api/snapshot",            HTTP_GET,   snapshot_get_handler, NULL);
    reg(server, "/api/snapshot/save",       HTTP_POST,  snapshot_save_handler, NULL);
    reg(server, "/api/snapshot/restore",    HTTP_POST,  snapshot_restore_handler, NULL);

    // Fix5: веб-вкладка Log
    reg(server, "/api/log",                 HTTP_GET,   log_api_get_handler, NULL);
    reg(server, "/api/log/clear",           HTTP_POST,  log_api_clear_handler, NULL);
    // Fix10: параметры системы (вкладка Log) + «Сохранить всё» (значок в ряду вкладок)
    reg(server, "/api/system/stats",        HTTP_GET,   system_stats_get_handler, NULL);
    reg(server, "/api/save_all",            HTTP_POST,  save_all_post_handler, NULL);
    // Fix11: mDNS (вкладка "mDNS") — конфиг, применение и поиск устройств
    reg(server, "/api/mdns",                HTTP_GET,   mdns_api_get_handler, NULL);
    reg(server, "/api/mdns",                HTTP_POST,  mdns_api_post_handler, NULL);
    reg(server, "/api/mdns/discover",       HTTP_POST,  mdns_discover_post_handler, NULL);

    // Fix11 (этап 2): сетевые объекты (обмен между устройствами по mDNS)
    reg(server, "/api/net/objects",         HTTP_GET,   net_objects_get_handler, NULL);
    reg(server, "/api/net/list",            HTTP_GET,   net_list_get_handler, NULL);
    reg(server, "/api/net/publish",         HTTP_POST,  net_publish_post_handler, NULL);
    reg(server, "/api/net/cmd",             HTTP_POST,  net_cmd_post_handler, NULL);     // Fix29: команда от соседа (DM4 <-> CH6)
    reg(server, "/api/net/toggle",          HTTP_POST,  net_toggle_post_handler, NULL);  // Fix29: переключить объект со вкладки «Объекты»

    // Время устройства — NTP-сервер / часовой пояс
    reg(server, "/api/time",                HTTP_GET,   time_api_get_handler, NULL);
    reg(server, "/api/time",                HTTP_POST,  time_api_post_handler, NULL);

    reg(server, "/*",                       HTTP_OPTIONS, options_handler, NULL);

    ESP_LOGI(TAG, "Webserver started (SPA интерфейс, этап 4), порт %d", config.server_port);
}

void webserver_update_status(dm4_status_t *status) {
    g_status = status;
}

bool webserver_is_running(void) {
    return server != NULL;
}

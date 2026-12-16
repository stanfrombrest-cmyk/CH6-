// ============================================
// snapshot_manager.c — Fix8: 3 образа NVS (вкладка «Сохранить»)
// Формат слота: [snap_hdr_t 32 байта][данные NVS целиком]
// Хранилище: первый DATA-раздел SPIFFS/FAT/LITTLEFS (файловой системой
// в проекте DM4 не используется). Плюс: время создания берём из time()
// (0, если SNTP не синхронизировался) + uptime устройства.
// ============================================

#include "snapshot_manager.h"

#include "esp_partition.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "esp_idf_version.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mqtt_manager.h"

#include <string.h>
#include <time.h>
#include <stdlib.h>

#define TAG "SNAPSHOT"

#define SNAP_MAGIC       0x31505344u   // "DSP1" (little-endian)
#define SNAP_VERSION     1u

typedef struct {
    uint32_t magic;       // SNAP_MAGIC
    uint32_t version;     // SNAP_VERSION
    uint32_t size;        // размер данных (байт) — равен размеру NVS-раздела
    uint32_t crc;         // CRC32 по данным
    uint32_t unix_ts;     // время создания (UTC), 0 — не синхронизировано
    uint32_t uptime_s;    // uptime при создании, секунд
    uint32_t reserved[2]; // резерв до 32 байт
} snap_hdr_t;             // 32 байта

// --------------------------------------------
// Разделы flash
// --------------------------------------------
static const esp_partition_t *find_nvs(void);   // Fix9: forward — вызывается из find_storage

static const esp_partition_t *find_storage(void)
{
    // Fix9: сначала ищем раздел с именем "storage" (так он назван в
    // partitions.csv, который идёт с Fix9: data/fat 0x210000, 0x1F0000).
    const esp_partition_t *nvs = find_nvs();
    const esp_partition_t *p =
        esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "storage");
    if (p && (!nvs || p->address != nvs->address)) return p;
    // резерв: любой DATA-раздел SPIFFS/FAT/LITTLEFS (если таблица другая)
    p = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, NULL);
    if (p) return p;
    p = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_FAT, NULL);
    if (p) return p;
#ifdef ESP_PARTITION_SUBTYPE_DATA_LITTLEFS
    p = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_LITTLEFS, NULL);
    if (p) return p;
#endif
    return NULL;
}

static const esp_partition_t *find_nvs(void)
{
    return esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_NVS, NULL);
}

static size_t align_up_4k(size_t v)
{
    return (v + 0xFFFu) & ~(size_t)0xFFFu;
}

size_t snapshot_nvs_bytes(void)
{
    const esp_partition_t *nvs = find_nvs();
    return nvs ? (size_t)nvs->size : 0;
}

size_t snapshot_slot_bytes(void)
{
    const esp_partition_t *st = find_storage();
    const esp_partition_t *nvs = find_nvs();
    if (!st || !nvs) return 0;
    // слот = заголовок (32 Б) + данные NVS, выровненный до 4 КБ (единица стирания)
    return align_up_4k(sizeof(snap_hdr_t) + (size_t)nvs->size);
}

bool snapshot_ready(void)
{
    const esp_partition_t *st = find_storage();
    if (!st) return false;
    size_t need = snapshot_slot_bytes() * SNAPSHOT_SLOTS;
    return need > 0 && (size_t)st->size >= need;
}

// --------------------------------------------
// Заголовок слота
// --------------------------------------------
static bool slot_read_hdr(const esp_partition_t *st, int slot, snap_hdr_t *hdr)
{
    size_t off = (size_t)(slot - 1) * snapshot_slot_bytes();
    esp_err_t err = esp_partition_read(st, off, hdr, sizeof(*hdr));
    if (err != ESP_OK) return false;
    return (hdr->magic == SNAP_MAGIC && hdr->version == SNAP_VERSION &&
            hdr->size > 0 && hdr->size <= snapshot_nvs_bytes());
}

static bool slot_crc_ok(const esp_partition_t *st, int slot, const snap_hdr_t *hdr)
{
    size_t off = (size_t)(slot - 1) * snapshot_slot_bytes() + sizeof(snap_hdr_t);
    uint32_t chunk = 4096;
    uint8_t *buf = malloc(chunk);
    if (!buf) return false;
    uint32_t crc = 0;
    size_t done = 0;
    bool ok = true;
    while (done < hdr->size && ok) {
        size_t n = (hdr->size - done < chunk) ? (hdr->size - done) : chunk;
        if (esp_partition_read(st, off + done, buf, n) != ESP_OK) { ok = false; break; }
        crc = esp_rom_crc32_le(crc, buf, n);
        done += n;
    }
    free(buf);
    return ok && (crc == hdr->crc);
}

int snapshot_info(snapshot_slot_info_t out[SNAPSHOT_SLOTS])
{
    if (!out) return 0;
    const esp_partition_t *st = find_storage();
    int valid = 0;
    for (int i = 0; i < SNAPSHOT_SLOTS; i++) {
        out[i].valid = false;
        out[i].unix_ts = 0;
        out[i].uptime_s = 0;
        out[i].size = 0;
        out[i].crc_ok = false;
        if (!st) continue;
        snap_hdr_t hdr;
        if (!slot_read_hdr(st, i + 1, &hdr)) continue;
        out[i].valid = true;
        out[i].unix_ts = hdr.unix_ts;
        out[i].uptime_s = hdr.uptime_s;
        out[i].size = hdr.size;
        out[i].crc_ok = slot_crc_ok(st, i + 1, &hdr);
        valid++;
    }
    return valid;
}

int snapshot_next_slot(void)
{
    snapshot_slot_info_t info[SNAPSHOT_SLOTS];
    snapshot_info(info);

    // 1) первый пустой слот
    for (int i = 0; i < SNAPSHOT_SLOTS; i++) {
        if (!info[i].valid) return i + 1;
    }
    // 2) самый старый: сравниваем unix_ts; у «несинхронизированного времени»
    //    (unix_ts < 2020-01-01) сравниваем uptime
    const uint32_t TS_MIN_REAL = 1577836800u; // 2020-01-01
    int best = 0;
    for (int i = 1; i < SNAPSHOT_SLOTS; i++) {
        uint32_t ti = info[i].unix_ts >= TS_MIN_REAL ? info[i].unix_ts : info[i].uptime_s;
        uint32_t tb = info[best].unix_ts >= TS_MIN_REAL ? info[best].unix_ts : info[best].uptime_s;
        if (ti < tb) best = i;
    }
    return best + 1;
}

// --------------------------------------------
// Сохранение (безопасно вызывать из HTTP-обработчика)
// --------------------------------------------
esp_err_t snapshot_save(int slot)
{
    if (slot < 1 || slot > SNAPSHOT_SLOTS) return ESP_ERR_INVALID_ARG;
    const esp_partition_t *st = find_storage();
    const esp_partition_t *nvs = find_nvs();
    if (!st || !nvs) {
        ESP_LOGE(TAG, "save: storage/NVS partition not found");
        return ESP_ERR_NOT_FOUND;
    }
    if (!snapshot_ready()) {
        ESP_LOGE(TAG, "save: storage too small (%u bytes)", (unsigned)st->size);
        return ESP_ERR_NO_MEM;
    }

    size_t nvs_size = (size_t)nvs->size;
    uint8_t *buf = malloc(nvs_size);
    if (!buf) {
        ESP_LOGE(TAG, "save: no heap for %u bytes", (unsigned)nvs_size);
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = esp_partition_read(nvs, 0, buf, nvs_size);
    if (err != ESP_OK) {
        free(buf);
        ESP_LOGE(TAG, "save: NVS read failed %d", err);
        return err;
    }

    snap_hdr_t hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.magic = SNAP_MAGIC;
    hdr.version = SNAP_VERSION;
    hdr.size = (uint32_t)nvs_size;
    hdr.crc = esp_rom_crc32_le(0, buf, nvs_size);
    time_t now = time(NULL);
    hdr.unix_ts = (now > 1577836800) ? (uint32_t)now : 0;   // 0, если время не синхронизировано
    hdr.uptime_s = (uint32_t)(esp_timer_get_time() / 1000000LL);

    size_t off = (size_t)(slot - 1) * snapshot_slot_bytes();
    size_t slot_size = snapshot_slot_bytes();
    err = esp_partition_erase_range(st, off, slot_size);
    if (err == ESP_OK) err = esp_partition_write(st, off, &hdr, sizeof(hdr));
    if (err == ESP_OK) err = esp_partition_write(st, off + sizeof(hdr), buf, nvs_size);
    free(buf);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "save slot %d: write failed %d", slot, err);
        return err;
    }

    ESP_LOGI(TAG, "Snapshot saved: slot %d, %u bytes, crc 0x%08x, uptime %u s",
             slot, (unsigned)nvs_size, (unsigned)hdr.crc, (unsigned)hdr.uptime_s);
    return ESP_OK;
}

// --------------------------------------------
// Восстановление (в фоновой задаче + перезагрузка)
// --------------------------------------------
static int s_restore_slot = -1;

static void snapshot_restore_task(void *arg)
{
    (void)arg;
    int slot = s_restore_slot;
    s_restore_slot = -1;

    ESP_LOGW(TAG, "RESTORE slot %d: stopping services...", slot);
    vTaskDelay(pdMS_TO_TICKS(800));            // дать HTTP-ответу уйти клиенту

    esp_wifi_stop();                            // Wi-Fi больше не пишет в NVS
    mqtt_manager_stop();                        // останов MQTT-клиента
    // Веб-сервер оставляем — страница уже показала «идёт восстановление»;
    // NVS-операций в это время обработчики не выполняют (NVS закроем ниже).

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    // закрываем NVS — защищает от конкурентных записей в перезаписываемый раздел
    nvs_flash_deinit();
#endif
    vTaskDelay(pdMS_TO_TICKS(200));

    const esp_partition_t *st = find_storage();
    const esp_partition_t *nvs = find_nvs();
    do {
        if (!st || !nvs) { ESP_LOGE(TAG, "restore: partition not found"); break; }

        snap_hdr_t hdr;
        if (!slot_read_hdr(st, slot, &hdr)) {
            ESP_LOGE(TAG, "restore slot %d: bad header", slot);
            break;
        }
        size_t nvs_size = (size_t)nvs->size;
        if (hdr.size != nvs_size) {
            ESP_LOGE(TAG, "restore slot %d: size mismatch (%u != %u)", slot,
                     (unsigned)hdr.size, (unsigned)nvs_size);
            break;
        }

        uint8_t *buf = malloc(nvs_size);
        if (!buf) { ESP_LOGE(TAG, "restore: no heap"); break; }
        esp_err_t err = esp_partition_read(st,
                                           (size_t)(slot - 1) * snapshot_slot_bytes() + sizeof(snap_hdr_t),
                                           buf, nvs_size);
        if (err != ESP_OK) { free(buf); ESP_LOGE(TAG, "restore: read failed %d", err); break; }

        uint32_t crc = esp_rom_crc32_le(0, buf, nvs_size);
        if (crc != hdr.crc) {
            free(buf);
            ESP_LOGE(TAG, "restore slot %d: CRC mismatch (образ повреждён)", slot);
            break;
        }

        ESP_LOGW(TAG, "RESTORE: erasing NVS and writing %u bytes...", (unsigned)nvs_size);
        err = esp_partition_erase_range(nvs, 0, nvs_size);
        if (err == ESP_OK) err = esp_partition_write(nvs, 0, buf, nvs_size);
        free(buf);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "restore: NVS write failed %d", err);
            break;
        }
        ESP_LOGI(TAG, "RESTORE done, rebooting...");
        vTaskDelay(pdMS_TO_TICKS(300));
        esp_restart();
        return;
    } while (0);

    // сюда попадаем только при ошибке — NVS не тронут, просто перезагружаемся
    ESP_LOGE(TAG, "RESTORE aborted, rebooting with current NVS");
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
}

esp_err_t snapshot_restore_async(int slot)
{
    if (slot < 1 || slot > SNAPSHOT_SLOTS) return ESP_ERR_INVALID_ARG;
    if (s_restore_slot != -1) return ESP_ERR_INVALID_STATE;

    // проверяем слот ДО запуска задачи (заголовок)
    const esp_partition_t *st = find_storage();
    if (!st) return ESP_ERR_NOT_FOUND;
    snap_hdr_t hdr;
    if (!slot_read_hdr(st, slot, &hdr)) return ESP_ERR_INVALID_STATE;

    s_restore_slot = slot;
    if (xTaskCreate(snapshot_restore_task, "snap_restore", 6144, NULL, 5, NULL) != pdTRUE) {
        s_restore_slot = -1;
        return ESP_FAIL;
    }
    return ESP_OK;
}

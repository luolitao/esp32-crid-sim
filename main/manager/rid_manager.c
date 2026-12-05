#include "rid_manager.h"
#include "rid_wifi.h"
#include "rid_patrol.h"
#include "rid_config.h"
#include "rid_standard.h"
#include "rid_messages.h"
#include "rid_gb46750.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include <string.h>
#include <stdlib.h>

#define INST_NVS_NAMESPACE "rid_inst"
#define INST_NVS_KEY "inst_list"
#define INST_PERSIST_MAGIC   0x52494449
#define INST_PERSIST_VERSION 1

static const char *TAG = "RID_MGR";
static SemaphoreHandle_t s_mutex = NULL;
static drone_instance_t s_instances[RID_MAX_INSTANCES];
static int s_instance_count = 0;
static uint32_t s_next_id = 1;
static TaskHandle_t s_dispatcher_task = NULL;
static drone_instance_t *s_current_instance = NULL;

// 队列和消息结构
static QueueHandle_t s_ie_queue = NULL;
#define IE_QUEUE_LEN 10
typedef struct {
    uint8_t payload[256];
    size_t len;
    uint8_t counter;
    uint8_t standard; 
} ie_update_msg_t;

// 持久化结构
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t id;
    rid_standard_t standard;
    bool active;
    uint8_t message_counter;
    rid_config_t config;
} instance_persist_t;

// 锁操作
static void lock(void) { if (s_mutex) xSemaphoreTake(s_mutex, portMAX_DELAY); }
static void unlock(void) { if (s_mutex) xSemaphoreGive(s_mutex); }

// 查找空槽位
static int find_empty_slot(void) {
    for (int i = 0; i < RID_MAX_INSTANCES; i++) {
        if (s_instances[i].id == 0) return i;
    }
    return -1;
}

// 根据 ID 查找实例
static drone_instance_t* find_instance_by_id(uint32_t id) {
    for (int i = 0; i < RID_MAX_INSTANCES; i++) {
        if (s_instances[i].id == id) return &s_instances[i];
    }
    return NULL;
}

// 根据标准查找实例
drone_instance_t* rid_manager_get_instance_by_standard(rid_standard_t standard) {
    lock();
    drone_instance_t *ret = NULL;
    for (int i = 0; i < RID_MAX_INSTANCES; i++) {
        if (s_instances[i].standard == standard && s_instances[i].id != 0) {
            ret = &s_instances[i];
            break;
        }
    }
    unlock();
    return ret;
}

esp_err_t rid_manager_init(void) {
    if (s_mutex == NULL) {
        s_mutex = xSemaphoreCreateMutex();
        if (s_mutex == NULL) return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t rid_manager_create(rid_standard_t standard, const rid_config_t *init_config, uint32_t *out_id) {
    if (!init_config) return ESP_ERR_INVALID_ARG;
    if (rid_manager_init() != ESP_OK) return ESP_ERR_NO_MEM;

    lock();
    // 检查该标准是否已存在
    drone_instance_t *exist = NULL;
    for (int i = 0; i < RID_MAX_INSTANCES; i++) {
        if (s_instances[i].standard == standard && s_instances[i].id != 0) {
            exist = &s_instances[i];
            break;
        }
    }
    if (exist) {
        // 更新配置
        memcpy(&exist->config, init_config, sizeof(rid_config_t));
        rid_patrol_params_from_mode(init_config->flight_mode, init_config, &exist->patrol_params);
        exist->active = false; // 更新后不自动激活
        if (out_id) *out_id = exist->id;
        unlock();
        ESP_LOGI(TAG, "Updated instance for standard %d, ID=%u", standard, exist->id);
        return ESP_OK;
    }

    // 新建
    int slot = find_empty_slot();
    if (slot < 0) {
        unlock();
        return ESP_ERR_NO_MEM;
    }
    drone_instance_t *inst = &s_instances[slot];
    inst->id = s_next_id++;
    inst->standard = standard;
    inst->active = false;
    inst->message_counter = 0;
    memcpy(&inst->config, init_config, sizeof(rid_config_t));
    rid_patrol_params_from_mode(init_config->flight_mode, init_config, &inst->patrol_params);
    s_instance_count++;
    unlock();

    if (out_id) *out_id = inst->id;
    ESP_LOGI(TAG, "Created instance ID=%u, standard=%d", inst->id, standard);
    return ESP_OK;
}

esp_err_t rid_manager_delete(uint32_t id) {
    lock();
    drone_instance_t *inst = find_instance_by_id(id);
    if (!inst) { unlock(); return ESP_ERR_NOT_FOUND; }
    memset(inst, 0, sizeof(drone_instance_t));
    s_instance_count--;
    if (s_current_instance == inst) s_current_instance = NULL;
    unlock();
    ESP_LOGI(TAG, "Deleted instance %u", id);
    return ESP_OK;
}

esp_err_t rid_manager_start(uint32_t id) {
    lock();
    drone_instance_t *inst = find_instance_by_id(id);
    if (!inst) { unlock(); return ESP_ERR_NOT_FOUND; }
    // 停止其他
    for (int i = 0; i < RID_MAX_INSTANCES; i++) {
        if (&s_instances[i] != inst && s_instances[i].active) {
            s_instances[i].active = false;
        }
    }
    inst->active = true;
    s_current_instance = inst;
    unlock();
    ESP_LOGI(TAG, "Started instance %u, stopped others", id);
    return ESP_OK;
}

esp_err_t rid_manager_stop(uint32_t id) {
    lock();
    drone_instance_t *inst = find_instance_by_id(id);
    if (!inst) { unlock(); return ESP_ERR_NOT_FOUND; }
    inst->active = false;
    if (s_current_instance == inst) s_current_instance = NULL;
    unlock();
    ESP_LOGI(TAG, "Stopped instance %u", id);
    return ESP_OK;
}

esp_err_t rid_manager_update_config(uint32_t id, const rid_config_t *new_config) {
    if (!new_config) return ESP_ERR_INVALID_ARG;
    lock();
    drone_instance_t *inst = find_instance_by_id(id);
    if (!inst) { unlock(); return ESP_ERR_NOT_FOUND; }
    memcpy(&inst->config, new_config, sizeof(rid_config_t));
    rid_patrol_params_from_mode(new_config->flight_mode, new_config, &inst->patrol_params);
    unlock();
    ESP_LOGI(TAG, "Updated config for instance %u", id);
    return ESP_OK;
}

esp_err_t rid_manager_get_config(uint32_t id, rid_config_t *out_config) {
    if (!out_config) return ESP_ERR_INVALID_ARG;
    lock();
    drone_instance_t *inst = find_instance_by_id(id);
    if (!inst) { unlock(); return ESP_ERR_NOT_FOUND; }
    memcpy(out_config, &inst->config, sizeof(rid_config_t));
    unlock();
    return ESP_OK;
}

drone_instance_t* rid_manager_find(uint32_t id) {
    lock();
    drone_instance_t *ret = find_instance_by_id(id);
    unlock();
    return ret;
}

drone_instance_t* rid_manager_get_first(void) {
    lock();
    drone_instance_t *ret = NULL;
    for (int i = 0; i < RID_MAX_INSTANCES; i++) {
        if (s_instances[i].id != 0) {
            ret = &s_instances[i];
            break;
        }
    }
    unlock();
    return ret;
}

bool rid_manager_is_active(uint32_t id) {
    lock();
    drone_instance_t *inst = find_instance_by_id(id);
    bool ret = inst ? inst->active : false;
    unlock();
    return ret;
}

rid_standard_t rid_manager_get_standard(uint32_t id) {
    lock();
    drone_instance_t *inst = find_instance_by_id(id);
    rid_standard_t ret = inst ? inst->standard : RID_STANDARD_GB42590;
    unlock();
    return ret;
}

esp_err_t rid_manager_update_standard(uint32_t id, rid_standard_t standard) {
    lock();
    drone_instance_t *inst = find_instance_by_id(id);
    if (!inst) { unlock(); return ESP_ERR_NOT_FOUND; }
    inst->standard = standard;
    unlock();
    ESP_LOGI(TAG, "Updated standard for instance %u to %d", id, standard);
    return ESP_OK;
}

void rid_manager_clear_all(void) {
    lock();
    memset(s_instances, 0, sizeof(s_instances));
    s_instance_count = 0;
    s_current_instance = NULL;
    s_next_id = 1;
    unlock();
    ESP_LOGI(TAG, "Cleared all instances");
}

void rid_manager_for_each(instance_callback_t cb, void *user_ctx) {
    if (!cb) return;
    lock();
    for (int i = 0; i < RID_MAX_INSTANCES; i++) {
        if (s_instances[i].id != 0) {
            cb(&s_instances[i], user_ctx);
        }
    }
    unlock();
}

// NVS 保存
esp_err_t rid_manager_save_all(void) {
    lock();
    int count = 0;
    for (int i = 0; i < RID_MAX_INSTANCES; i++) {
        if (s_instances[i].id != 0) count++;
    }
    if (count == 0) {
        unlock();
        ESP_LOGI(TAG, "No instances to save");
        return ESP_OK;
    }

    instance_persist_t *arr = malloc(count * sizeof(instance_persist_t));
    if (!arr) {
        unlock();
        ESP_LOGE(TAG, "malloc failed");
        return ESP_ERR_NO_MEM;
    }
    int idx = 0;
    for (int i = 0; i < RID_MAX_INSTANCES; i++) {
        if (s_instances[i].id != 0) {
            arr[idx].magic = INST_PERSIST_MAGIC;
            arr[idx].version = INST_PERSIST_VERSION;
            arr[idx].id = s_instances[i].id;
            arr[idx].standard = s_instances[i].standard;
            arr[idx].active = s_instances[i].active;
            arr[idx].message_counter = s_instances[i].message_counter;
            memcpy(&arr[idx].config, &s_instances[i].config, sizeof(rid_config_t));
            idx++;
        }
    }
    unlock();

    nvs_handle_t handle;
    esp_err_t err = nvs_open(INST_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        free(arr);
        return err;
    }
    err = nvs_set_blob(handle, INST_NVS_KEY, arr, count * sizeof(instance_persist_t));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
        ESP_LOGI(TAG, "Saved %d instances (version %d)", count, INST_PERSIST_VERSION);
    } else {
        ESP_LOGE(TAG, "nvs_set_blob failed: %s", esp_err_to_name(err));
    }
    free(arr);
    nvs_close(handle);
    return err;
}

// NVS 加载
esp_err_t rid_manager_load_all(void) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(INST_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;

    size_t blob_size = 0;
    err = nvs_get_blob(handle, INST_NVS_KEY, NULL, &blob_size);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        nvs_close(handle);
        return ESP_ERR_NOT_FOUND;
    } else if (err != ESP_OK) {
        nvs_close(handle);
        return err;
    }

    if (blob_size == 0) {
        nvs_close(handle);
        return ESP_ERR_INVALID_SIZE;
    }

    instance_persist_t *arr = malloc(blob_size);
    if (!arr) {
        nvs_close(handle);
        return ESP_ERR_NO_MEM;
    }

    err = nvs_get_blob(handle, INST_NVS_KEY, arr, &blob_size);
    if (err != ESP_OK) {
        free(arr);
        nvs_close(handle);
        return err;
    }

    int count = blob_size / sizeof(instance_persist_t);
    if (count == 0) {
        free(arr);
        nvs_close(handle);
        return ESP_ERR_INVALID_SIZE;
    }

    // 版本检查
    bool version_mismatch = false;
    for (int i = 0; i < count; i++) {
        if (arr[i].magic != INST_PERSIST_MAGIC || arr[i].version != INST_PERSIST_VERSION) {
            version_mismatch = true;
            break;
        }
    }
    if (version_mismatch) {
        nvs_erase_key(handle, INST_NVS_KEY);
        nvs_commit(handle);
        free(arr);
        nvs_close(handle);
        return ESP_ERR_INVALID_VERSION;
    }

    // 清空并加载
    rid_manager_clear_all();
    uint32_t max_id = 0;
    for (int i = 0; i < count && i < RID_MAX_INSTANCES; i++) {
        instance_persist_t *p = &arr[i];
        drone_instance_t *inst = &s_instances[i];
        inst->id = p->id;
        inst->standard = p->standard;
        inst->active = p->active;
        inst->message_counter = p->message_counter;
        memcpy(&inst->config, &p->config, sizeof(rid_config_t));
        rid_patrol_params_from_mode(inst->config.flight_mode, &inst->config, &inst->patrol_params);
        if (p->id > max_id) max_id = p->id;
        if (inst->active) s_current_instance = inst;
    }
    s_next_id = max_id + 1;
    s_instance_count = count;

    free(arr);
    nvs_close(handle);
    return ESP_OK;
}

// ==================== 队列和调度任务 ====================

static void ie_updater_task(void *arg) {
    ie_update_msg_t msg;
    while (1) {
        if (xQueueReceive(s_ie_queue, &msg, portMAX_DELAY) == pdTRUE) {
            rid_wifi_set_rid_data(msg.payload, msg.len, msg.counter, msg.standard);
            // rid_wifi_send_beacon(msg.payload, msg.len, msg.counter, msg.standard);
        }
    }
}

static void dispatcher_task(void *arg) {
    ESP_LOGI(TAG, "Dispatcher task started");
    TickType_t last_wake = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1000));

        lock();
        drone_instance_t *inst = s_current_instance;
        if (inst == NULL || !inst->active) {
            // 自动查找第一个活跃实例
            for (int i = 0; i < RID_MAX_INSTANCES; i++) {
                if (s_instances[i].active) {
                    inst = &s_instances[i];
                    s_current_instance = inst;
                    ESP_LOGI(TAG, "Auto-selected active instance %u", inst->id);
                    break;
                }
            }
        }
        unlock();

        if (inst && inst->active) {
            // 计算位置
            double lat, lon;
            float heading;
            double time_sec = (double)esp_timer_get_time() / 1e6;
            rid_patrol_calculate(&inst->patrol_params, time_sec, &lat, &lon, &heading);
            rid_config_update_position(&inst->config, (float)lat, (float)lon,
                                        inst->config.altitude_msl,
                                        inst->config.altitude_agl,
                                        inst->config.speed_horizontal,
                                        inst->patrol_params.vert_speed,
                                        heading);

            const rid_standard_meta_t *meta = rid_get_standard_meta(inst->standard);
            if (meta) {
                uint8_t payload[256];
                int payload_len = 0;
                if (meta->msg_count == 0) {
                    payload_len = rid_build_gb46750_payload(&inst->config, payload, sizeof(payload));
                } else {
                    payload_len = rid_pack_messages(payload, meta, &inst->config);
                }
                if (payload_len > 0) {
                    ie_update_msg_t msg;
                    msg.len = payload_len;
                    msg.counter = inst->message_counter;
                    memcpy(msg.payload, payload, payload_len);
                    if (xQueueSend(s_ie_queue, &msg, 0) == pdTRUE) {
                        inst->message_counter++;
                        ESP_LOGD(TAG, "Instance %u RID data queued", inst->id);
                    } else {
                        ESP_LOGW(TAG, "IE queue full, dropping update for instance %u", inst->id);
                    }
                }
            }
        }
    }
}

void rid_manager_start_dispatcher(void) {
    if (s_dispatcher_task) return;
    if (s_ie_queue == NULL) {
        s_ie_queue = xQueueCreate(IE_QUEUE_LEN, sizeof(ie_update_msg_t));
        xTaskCreate(ie_updater_task, "ie_updater", 4096, NULL, 1, NULL);
    }
    xTaskCreate(dispatcher_task, "rid_dispatch", 6144, NULL, 2, &s_dispatcher_task);
    ESP_LOGI(TAG, "Dispatcher and updater tasks created");
}
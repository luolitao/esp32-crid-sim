#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_mac.h"

#include "rid_config.h"
#include "rid_wifi.h"
#include "rid_web_ota.h"
#include "rid_ota.h"
#include "rid_manager.h"

static const char *TAG = "RID_MAIN";

static void ensure_instance_for_standard(rid_standard_t standard, const char *default_uas_id) {
    drone_instance_t *inst = rid_manager_get_instance_by_standard(standard);
    if (inst) {
        ESP_LOGI(TAG, "Instance for standard %d already exists, ID=%u", standard, inst->id);
        return;
    }
    rid_config_t default_config;
    rid_config_init_default(&default_config);
    strncpy(default_config.uas_id, default_uas_id, sizeof(default_config.uas_id)-1);
    default_config.uas_id[sizeof(default_config.uas_id)-1] = '\0';
    // 针对 GB46750 设置特有字段
    if (standard == RID_STANDARD_GB46750) {
        default_config.reg_mark[0] = '\0';
        default_config.op_category = 1;
        default_config.ua_class = 1;
    }
    uint32_t id;
    esp_err_t ret = rid_manager_create(standard, &default_config, &id);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Created default instance for standard %d, ID=%u", standard, id);
    } else {
        ESP_LOGE(TAG, "Failed to create default instance for standard %d: %s", standard, esp_err_to_name(ret));
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "=== ESP32 Multi-Standard Remote ID Simulator ===");

    esp_err_t ret = rid_nvs_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "NVS Init Failed: %s", esp_err_to_name(ret));
        return;
    }

    // 确保实例 NVS 命名空间可用
    nvs_handle_t handle;
    ret = nvs_open("rid_inst", NVS_READWRITE, &handle);
    if (ret == ESP_OK) {
        nvs_close(handle);
        ESP_LOGI(TAG, "NVS namespace rid_inst ready");
    } else {
        ESP_LOGW(TAG, "nvs_open rid_inst: %s, will retry later", esp_err_to_name(ret));
    }

    // 加载全局配置
    ret = rid_nvs_load_config(&g_rid_config);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Failed to load config, using defaults");
    }

    rid_manager_init();

    ret = rid_manager_load_all();
    if (ret == ESP_ERR_INVALID_VERSION) {
        ESP_LOGW(TAG, "NVS data version mismatch, resetting");
        // 擦除实例键
        if (nvs_open("rid_inst", NVS_READWRITE, &handle) == ESP_OK) {
            nvs_erase_key(handle, "inst_list");
            nvs_commit(handle);
            nvs_close(handle);
        }
        // 创建默认实例
        const char *ids[] = {"GB42590-001", "ASTM-001", "GB46750-001"};
        rid_standard_t stds[] = {RID_STANDARD_GB42590, RID_STANDARD_ASTM, RID_STANDARD_GB46750};
        for (int i = 0; i < 3; i++) {
            ensure_instance_for_standard(stds[i], ids[i]);
        }
        rid_manager_save_all();
    } else if (ret == ESP_ERR_NOT_FOUND) {
        ESP_LOGW(TAG, "No instances stored, creating defaults");
        const char *ids[] = {"GB42590-001", "ASTM-001", "GB46750-001"};
        rid_standard_t stds[] = {RID_STANDARD_GB42590, RID_STANDARD_ASTM, RID_STANDARD_GB46750};
        for (int i = 0; i < 3; i++) {
            ensure_instance_for_standard(stds[i], ids[i]);
        }
        rid_manager_save_all();
    } else if (ret != ESP_OK) {
        ESP_LOGE(TAG, "load_all failed: %s", esp_err_to_name(ret));
    } else {
        ESP_LOGI(TAG, "Instances loaded successfully");
    }

    // 激活第一个 active 实例，若无则激活 GB42590
    drone_instance_t *active = NULL;
    rid_standard_t stds[] = {RID_STANDARD_GB42590, RID_STANDARD_ASTM, RID_STANDARD_GB46750};
    for (int i = 0; i < 3; i++) {
        drone_instance_t *inst = rid_manager_get_instance_by_standard(stds[i]);
        if (inst && inst->active) {
            active = inst;
            break;
        }
    }
    if (active) {
        rid_manager_start(active->id);
    } else {
        drone_instance_t *gb42590 = rid_manager_get_instance_by_standard(RID_STANDARD_GB42590);
        if (gb42590) {
            rid_manager_start(gb42590->id);
        }
    }

    // 初始化网络和 Wi-Fi
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    ret = rid_wifi_init(g_rid_config.channel, "ESP32-RID-Simulator");
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi init failed: %s", esp_err_to_name(ret));
        return;
    }

    // 启动 Web OTA 和调度器
    rid_web_ota_init();
    rid_ota_auto_confirm();
    rid_manager_start_dispatcher();

    ESP_LOGI(TAG, "System ready. Web: http://192.168.4.1/");
}
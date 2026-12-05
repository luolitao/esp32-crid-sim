#include "cJSON.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "rid_api.h"
#include "rid_manager.h"
#include "rid_config.h"
#include "rid_auth.h"
#include <string.h>

static const char *TAG = "RID_API";
#define API_BUF_SIZE 1024

// ==================== 工具函数 ====================

// 从 URL 查询字符串提取 id
static bool get_id_from_query(httpd_req_t *req, uint32_t *id) {
    char query[64];
    size_t qlen = sizeof(query);
    if (httpd_req_get_url_query_str(req, query, qlen) != ESP_OK) return false;
    char id_str[16];
    if (httpd_query_key_value(query, "id", id_str, sizeof(id_str)) != ESP_OK) return false;
    *id = (uint32_t)atoi(id_str);
    return true;
}

// 将 rid_config_t 转换为 JSON 对象（由 callback 使用）
static void instance_to_json_cb(drone_instance_t *inst, void *ctx) {
    cJSON *array = (cJSON*)ctx;
    cJSON *obj = cJSON_CreateObject();
    if (!obj) return;
    cJSON_AddNumberToObject(obj, "id", (double)inst->id);
    cJSON_AddNumberToObject(obj, "standard", inst->standard);
    cJSON_AddStringToObject(obj, "uas_id", inst->config.uas_id);
    cJSON_AddNumberToObject(obj, "latitude", inst->config.latitude);
    cJSON_AddNumberToObject(obj, "longitude", inst->config.longitude);
    cJSON_AddNumberToObject(obj, "altitude_msl", inst->config.altitude_msl);
    cJSON_AddNumberToObject(obj, "altitude_agl", inst->config.altitude_agl);
    cJSON_AddNumberToObject(obj, "speed_horizontal", inst->config.speed_horizontal);
    cJSON_AddNumberToObject(obj, "speed_vertical", inst->config.speed_vertical);
    cJSON_AddNumberToObject(obj, "heading", inst->config.heading);
    cJSON_AddNumberToObject(obj, "flight_mode", inst->config.flight_mode);
    cJSON_AddBoolToObject(obj, "active", inst->active);
    // GB42590/ASTM 字段
    cJSON_AddNumberToObject(obj, "id_type", inst->config.id_type);
    cJSON_AddNumberToObject(obj, "ua_type", inst->config.ua_type);
    cJSON_AddNumberToObject(obj, "status", inst->config.status);
    cJSON_AddNumberToObject(obj, "height_type", inst->config.height_type);
    cJSON_AddNumberToObject(obj, "h_acc", inst->config.h_acc);
    cJSON_AddNumberToObject(obj, "v_acc", inst->config.v_acc);
    cJSON_AddNumberToObject(obj, "spd_acc", inst->config.spd_acc);
    cJSON_AddNumberToObject(obj, "ts_acc", inst->config.ts_acc);
    // System 字段
    cJSON_AddNumberToObject(obj, "operator_location_type", inst->config.operator_location_type);
    cJSON_AddNumberToObject(obj, "category_eu", inst->config.category_eu);
    cJSON_AddNumberToObject(obj, "class_eu", inst->config.class_eu);
    cJSON_AddNumberToObject(obj, "area_count", inst->config.area_count);
    cJSON_AddNumberToObject(obj, "area_radius", inst->config.area_radius);
    cJSON_AddNumberToObject(obj, "area_ceiling", inst->config.area_ceiling);
    cJSON_AddNumberToObject(obj, "area_floor", inst->config.area_floor);
    cJSON_AddStringToObject(obj, "drone_name", inst->config.drone_name);
    cJSON_AddStringToObject(obj, "operator_id", inst->config.operator_id);
    // GB46750 特有
    cJSON_AddStringToObject(obj, "reg_mark", inst->config.reg_mark);
    cJSON_AddNumberToObject(obj, "op_category", inst->config.op_category);
    cJSON_AddNumberToObject(obj, "ua_class", inst->config.ua_class);
    cJSON_AddNumberToObject(obj, "gcs_pos_type", inst->config.gcs_pos_type);
    cJSON_AddNumberToObject(obj, "coord_type", inst->config.coord_type);
    cJSON_AddItemToArray(array, obj);
}

// ==================== 公共解析器 ====================

// 从 JSON 解析配置到 rid_config_t，根据标准类型决定解析哪些字段
static bool parse_config_from_json(rid_config_t *cfg, cJSON *json, rid_standard_t standard) {
    if (!cfg || !json) return false;

    cJSON *item;

    // 通用字段（所有标准共用）
    if ((item = cJSON_GetObjectItem(json, "uas_id")))
        strncpy(cfg->uas_id, item->valuestring, sizeof(cfg->uas_id)-1);
    if ((item = cJSON_GetObjectItem(json, "latitude"))) cfg->latitude = item->valuedouble;
    if ((item = cJSON_GetObjectItem(json, "longitude"))) cfg->longitude = item->valuedouble;
    if ((item = cJSON_GetObjectItem(json, "altitude_msl"))) cfg->altitude_msl = item->valuedouble;
    if ((item = cJSON_GetObjectItem(json, "altitude_agl"))) cfg->altitude_agl = item->valuedouble;
    if ((item = cJSON_GetObjectItem(json, "speed_horizontal"))) cfg->speed_horizontal = item->valuedouble;
    if ((item = cJSON_GetObjectItem(json, "speed_vertical"))) cfg->speed_vertical = item->valuedouble;
    if ((item = cJSON_GetObjectItem(json, "heading"))) cfg->heading = item->valuedouble;
    if ((item = cJSON_GetObjectItem(json, "flight_mode"))) cfg->flight_mode = item->valueint;

    // 标准特定字段
    if (standard == RID_STANDARD_GB46750) {
        if ((item = cJSON_GetObjectItem(json, "reg_mark")))
            strncpy(cfg->reg_mark, item->valuestring, sizeof(cfg->reg_mark)-1);
        if ((item = cJSON_GetObjectItem(json, "op_category"))) cfg->op_category = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "ua_class"))) cfg->ua_class = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "gcs_pos_type"))) cfg->gcs_pos_type = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "coord_type"))) cfg->coord_type = item->valueint;
        // 精度字段（与 GB42590 共用，但从 JSON 中读取）
        if ((item = cJSON_GetObjectItem(json, "h_acc"))) cfg->h_acc = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "v_acc"))) cfg->v_acc = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "spd_acc"))) cfg->spd_acc = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "ts_acc"))) cfg->ts_acc = item->valueint;
    } else {
        if ((item = cJSON_GetObjectItem(json, "id_type"))) cfg->id_type = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "ua_type"))) cfg->ua_type = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "status"))) cfg->status = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "height_type"))) cfg->height_type = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "h_acc"))) cfg->h_acc = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "v_acc"))) cfg->v_acc = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "spd_acc"))) cfg->spd_acc = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "ts_acc"))) cfg->ts_acc = item->valueint;
        // System 字段
        if ((item = cJSON_GetObjectItem(json, "operator_location_type"))) cfg->operator_location_type = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "category_eu"))) cfg->category_eu = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "class_eu"))) cfg->class_eu = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "area_count"))) cfg->area_count = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "area_radius"))) cfg->area_radius = item->valueint;
        if ((item = cJSON_GetObjectItem(json, "area_ceiling"))) cfg->area_ceiling = item->valuedouble;
        if ((item = cJSON_GetObjectItem(json, "area_floor"))) cfg->area_floor = item->valuedouble;
        // Self-ID & Operator ID
        if ((item = cJSON_GetObjectItem(json, "drone_name")))
            strncpy(cfg->drone_name, item->valuestring, sizeof(cfg->drone_name)-1);
        if ((item = cJSON_GetObjectItem(json, "operator_id")))
            strncpy(cfg->operator_id, item->valuestring, sizeof(cfg->operator_id)-1);
    }
    return true;
}

// ==================== 校验函数 ====================

static bool validate_config(const rid_config_t *cfg) {
    if (cfg->latitude < -90 || cfg->latitude > 90) return false;
    if (cfg->longitude < -180 || cfg->longitude > 180) return false;
    if (cfg->altitude_msl < -1000 || cfg->altitude_msl > 31767.5) return false;
    if (cfg->altitude_agl < -1000 || cfg->altitude_agl > 31767.5) return false;
    if (cfg->speed_horizontal < 0 || cfg->speed_horizontal > 254.25) return false;
    if (cfg->speed_vertical < -62 || cfg->speed_vertical > 62) return false;
    if (cfg->heading < 0 || cfg->heading >= 360) return false;
    if (cfg->id_type > 4) return false;
    if (cfg->ua_type > 15) return false;
    if (cfg->status > 4) return false;
    if (cfg->height_type > 1) return false;
    if (cfg->h_acc > 12) return false;
    if (cfg->v_acc > 6) return false;
    if (cfg->spd_acc > 4) return false;
    if (cfg->ts_acc > 8) return false;
    if (cfg->op_category > 3) return false;
    if (cfg->ua_class > 4) return false;
    if (cfg->gcs_pos_type > 1) return false;
    if (cfg->coord_type > 1) return false;
    if (cfg->operator_location_type > 2) return false;
    if (cfg->category_eu > 3) return false;
    if (cfg->class_eu > 7) return false;
    if (cfg->area_ceiling < -1000 || cfg->area_ceiling > 31767.5) return false;
    if (cfg->area_floor < -1000 || cfg->area_floor > 31767.5) return false;
    return true;
}

// ==================== API 处理函数 ====================

// GET /api/instances
esp_err_t instances_get_handler(httpd_req_t *req) {
    if (!validate_auth(req)) {
        httpd_resp_set_status(req, "401 Unauthorized");
        httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"C-RID OTA\"");
        return httpd_resp_sendstr(req, "Unauthorized");
    }
    cJSON *root = cJSON_CreateArray();
    rid_manager_for_each(instance_to_json_cb, root);
    char *json_str = cJSON_Print(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    esp_err_t ret = httpd_resp_sendstr(req, json_str);
    free(json_str);
    return ret;
}

// POST /api/instance（创建或更新标准实例）
esp_err_t instance_post_handler(httpd_req_t *req) {
    if (!validate_auth(req)) {
        httpd_resp_set_status(req, "401 Unauthorized");
        httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"C-RID OTA\"");
        return httpd_resp_sendstr(req, "Unauthorized");
    }
    char buf[API_BUF_SIZE];
    int len = httpd_req_recv(req, buf, sizeof(buf)-1);
    if (len <= 0) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"Empty body\"}");
    }
    buf[len] = '\0';
    ESP_LOGI(TAG, "POST data: %s", buf);

    cJSON *json = cJSON_Parse(buf);
    if (!json) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"Invalid JSON\"}");
    }

    cJSON *std_item = cJSON_GetObjectItem(json, "standard");
    if (!std_item || !cJSON_IsNumber(std_item)) {
        cJSON_Delete(json);
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"Missing standard\"}");
    }
    rid_standard_t standard = (rid_standard_t)std_item->valueint;

    rid_config_t cfg;
    rid_config_init_default(&cfg);
    if (!parse_config_from_json(&cfg, json, standard)) {
        cJSON_Delete(json);
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"Invalid config fields\"}");
    }
    if (!validate_config(&cfg)) {
        cJSON_Delete(json);
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"Config values out of range\"}");
    }

    uint32_t id;
    esp_err_t ret = rid_manager_create(standard, &cfg, &id);
    cJSON_Delete(json);
    if (ret != ESP_OK) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"error\":\"Create failed\"}");
    }
    rid_manager_save_all();
    httpd_resp_set_status(req, "201 Created");
    httpd_resp_set_type(req, "application/json");
    char resp[32];
    snprintf(resp, sizeof(resp), "{\"id\":%u}", (unsigned)id);
    return httpd_resp_sendstr(req, resp);
}

// PUT /api/instance?id=xxx（按 ID 更新）
esp_err_t instance_put_handler(httpd_req_t *req) {
    if (!validate_auth(req)) return httpd_resp_sendstr(req, "Unauthorized");
    uint32_t id;
    if (!get_id_from_query(req, &id)) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"Missing id\"}");
    }
    char buf[API_BUF_SIZE];
    int len = httpd_req_recv(req, buf, sizeof(buf)-1);
    if (len <= 0) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"Empty body\"}");
    }
    buf[len] = '\0';
    cJSON *json = cJSON_Parse(buf);
    if (!json) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"Invalid JSON\"}");
    }

    rid_config_t cfg;
    if (rid_manager_get_config(id, &cfg) != ESP_OK) {
        cJSON_Delete(json);
        httpd_resp_set_status(req, "404 Not Found");
        return httpd_resp_sendstr(req, "{\"error\":\"Instance not found\"}");
    }
    cJSON *std_item = cJSON_GetObjectItem(json, "standard");
    rid_standard_t current_std = rid_manager_get_standard(id);
    if (std_item && cJSON_IsNumber(std_item)) {
        rid_standard_t new_std = (rid_standard_t)std_item->valueint;
        rid_manager_update_standard(id, new_std);
        current_std = new_std;
    }
    if (!parse_config_from_json(&cfg, json, current_std)) {
        cJSON_Delete(json);
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"Invalid config\"}");
    }
    if (!validate_config(&cfg)) {
        cJSON_Delete(json);
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"Config out of range\"}");
    }
    esp_err_t ret = rid_manager_update_config(id, &cfg);
    cJSON_Delete(json);
    if (ret != ESP_OK) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"error\":\"Update failed\"}");
    }
    rid_manager_save_all();
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"OK\"}");
}

// DELETE /api/instance?id=xxx
esp_err_t instance_delete_handler(httpd_req_t *req) {
    if (!validate_auth(req)) return httpd_resp_sendstr(req, "Unauthorized");
    uint32_t id;
    if (!get_id_from_query(req, &id)) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"Missing id\"}");
    }
    esp_err_t ret = rid_manager_delete(id);
    if (ret != ESP_OK) {
        httpd_resp_set_status(req, "404 Not Found");
        return httpd_resp_sendstr(req, "{\"error\":\"Not found\"}");
    }
    rid_manager_save_all();
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"OK\"}");
}

// POST /api/instance/start?id=xxx
esp_err_t instance_start_handler(httpd_req_t *req) {
    if (!validate_auth(req)) return httpd_resp_sendstr(req, "Unauthorized");
    uint32_t id;
    if (!get_id_from_query(req, &id)) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"Missing id\"}");
    }
    esp_err_t ret = rid_manager_start(id);
    if (ret != ESP_OK) {
        httpd_resp_set_status(req, "404 Not Found");
        return httpd_resp_sendstr(req, "{\"error\":\"Instance not found\"}");
    }
    rid_manager_save_all();
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"OK\"}");
}

// POST /api/instance/stop?id=xxx
esp_err_t instance_stop_handler(httpd_req_t *req) {
    if (!validate_auth(req)) return httpd_resp_sendstr(req, "Unauthorized");
    uint32_t id;
    if (!get_id_from_query(req, &id)) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"Missing id\"}");
    }
    esp_err_t ret = rid_manager_stop(id);
    if (ret != ESP_OK) {
        httpd_resp_set_status(req, "404 Not Found");
        return httpd_resp_sendstr(req, "{\"error\":\"Instance not found\"}");
    }
    rid_manager_save_all();
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"OK\"}");
}

// POST /api/instance/activate?standard=X
esp_err_t activate_by_standard_handler(httpd_req_t *req) {
    if (!validate_auth(req)) {
        httpd_resp_set_status(req, "401 Unauthorized");
        httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"C-RID OTA\"");
        return httpd_resp_sendstr(req, "Unauthorized");
    }
    char query[64];
    size_t qlen = sizeof(query);
    if (httpd_req_get_url_query_str(req, query, qlen) != ESP_OK) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"Missing query\"}");
    }
    char std_str[8];
    if (httpd_query_key_value(query, "standard", std_str, sizeof(std_str)) != ESP_OK) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"Missing standard\"}");
    }
    int std = atoi(std_str);
    if (std < 0 || std > 2) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "{\"error\":\"Invalid standard\"}");
    }
    drone_instance_t *inst = rid_manager_get_instance_by_standard((rid_standard_t)std);
    if (!inst) {
        httpd_resp_set_status(req, "404 Not Found");
        return httpd_resp_sendstr(req, "{\"error\":\"Instance not found\"}");
    }
    esp_err_t ret = rid_manager_start(inst->id);
    if (ret != ESP_OK) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"error\":\"Activation failed\"}");
    }
    rid_manager_save_all();
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"OK\"}");
}

// POST /api/reset
esp_err_t reset_handler(httpd_req_t *req) {
    if (!validate_auth(req)) {
        httpd_resp_set_status(req, "401 Unauthorized");
        httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"C-RID OTA\"");
        return httpd_resp_sendstr(req, "Unauthorized");
    }
    rid_manager_clear_all();
    nvs_handle_t handle;
    if (nvs_open("rid_inst", NVS_READWRITE, &handle) == ESP_OK) {
        nvs_erase_key(handle, "inst_list");
        nvs_commit(handle);
        nvs_close(handle);
    }
    // 重建三个默认实例
    rid_standard_t standards[] = {RID_STANDARD_GB42590, RID_STANDARD_ASTM, RID_STANDARD_GB46750};
    const char *ids[] = {"GB42590-001", "ASTM-001", "GB46750-001"};
    for (int i = 0; i < 3; i++) {
        rid_config_t cfg;
        rid_config_init_default(&cfg);
        strncpy(cfg.uas_id, ids[i], sizeof(cfg.uas_id)-1);
        if (standards[i] == RID_STANDARD_GB46750) {
            cfg.reg_mark[0] = '\0';
            cfg.op_category = 1;
            cfg.ua_class = 1;
        }
        uint32_t id;
        rid_manager_create(standards[i], &cfg, &id);
    }
    // 默认激活 GB42590
    drone_instance_t *gb42590 = rid_manager_get_instance_by_standard(RID_STANDARD_GB42590);
    if (gb42590) rid_manager_start(gb42590->id);
    rid_manager_save_all();
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"OK\",\"message\":\"Reset done\"}");
}
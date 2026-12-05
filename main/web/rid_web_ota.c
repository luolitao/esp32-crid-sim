#include "sdkconfig.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <time.h>
#include "esp_http_server.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "rid_web_ota.h"
#include "rid_config.h"
#include "rid_ota.h"
#include "rid_manager.h"
#include "rid_patrol.h"
#include "rid_api.h"
#include "rid_auth.h"
#include "rid_static.h"

static const char *TAG = "RID_WEB_OTA";
static httpd_handle_t s_server = NULL;
static volatile bool s_ota_in_progress = false;

static void reboot_delay_task(void *arg) {
    vTaskDelay(pdMS_TO_TICKS(1500));
    esp_restart();
}

void print_partition_size(void) {
    const esp_partition_t *partition = esp_ota_get_running_partition();
    if (partition) {
        ESP_LOGI("TAG", "Running partition: %s", partition->label);
        ESP_LOGI("TAG", "Partition size: %d bytes (%.2f KB)", 
                 partition->size, partition->size / 1024.0f);
    }
}

void print_firmware_info(void) {
    const esp_app_desc_t *app_desc = esp_app_get_description();
    ESP_LOGI("TAG", "Project Name: %s", app_desc->project_name);
    ESP_LOGI("TAG", "Firmware Version: %s", app_desc->version);
    ESP_LOGI("TAG", "Compile Date: %s", app_desc->date);
    ESP_LOGI("TAG", "Compile Time: %s", app_desc->time);
    ESP_LOGI("TAG", "IDF Version: %s", app_desc->idf_ver);
}

// ==================== 系统信息 API ====================
static esp_err_t sysinfo_get_handler(httpd_req_t *req) {
    rid_sys_info_t info;
    rid_get_sys_info(&info);
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "Chip", info.chip_model);
    cJSON_AddStringToObject(root, "Flash", info.flash_size);
    cJSON_AddStringToObject(root, "MAC", info.mac_addr);
    cJSON_AddNumberToObject(root, "Uptime (s)", info.uptime_sec);
    cJSON_AddStringToObject(root, "System Time", info.sys_time);
    cJSON_AddNumberToObject(root, "Free Heap", info.free_heap);
    cJSON_AddStringToObject(root, "Partition", info.partition_name);

    // 新增：固件信息
    const esp_app_desc_t *app_desc = esp_app_get_description();
    if (app_desc) {
        cJSON_AddStringToObject(root, "Project", app_desc->project_name);
        cJSON_AddStringToObject(root, "Firmware Version", app_desc->version);
        cJSON_AddStringToObject(root, "Compile Date", app_desc->date);
        cJSON_AddStringToObject(root, "Compile Time", app_desc->time);
        cJSON_AddStringToObject(root, "IDF Version", app_desc->idf_ver);
    }
    const esp_partition_t *part = esp_ota_get_running_partition();
    if (part) {
        cJSON_AddNumberToObject(root, "Partition Size (KB)", part->size / 1024);
    }

    char *json = cJSON_Print(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    esp_err_t ret = httpd_resp_sendstr(req, json);
    free(json);
    return ret;
}

// ==================== 全局配置（兼容旧接口） ====================
static esp_err_t config_post_handler(httpd_req_t *req) {
    if (!validate_auth(req)) {
        httpd_resp_set_status(req, "401 Unauthorized");
        httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"RID OTA\"");
        return httpd_resp_sendstr(req, "Unauthorized");
    }
    char buf[64];
    int received = httpd_req_recv(req, buf, sizeof(buf)-1);
    if (received <= 0) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "Empty body");
    }
    buf[received] = '\0';
    double lat, lon;
    int mode;
    if (sscanf(buf, "%lf,%lf,%d", &lat, &lon, &mode) != 3) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "Invalid format");
    }
    // 更新 GB42590 实例的位置（简单处理）
    drone_instance_t *inst = rid_manager_get_instance_by_standard(RID_STANDARD_GB42590);
    if (inst) {
        inst->config.latitude = (float)lat;
        inst->config.longitude = (float)lon;
        rid_manager_save_all();
    }
    char resp[64];
    snprintf(resp, sizeof(resp), "Saved: Lat:%.6f, Lon:%.6f", lat, lon);
    return httpd_resp_sendstr(req, resp);
}

// ==================== OTA 分区信息 ====================
static esp_err_t ota_info_get_handler(httpd_req_t *req) {
    // 简化版，只返回当前分区信息
    char running[16], next[16];

    const esp_partition_t *part = esp_ota_get_running_partition();
    rid_ota_get_running_partition(running, sizeof(running));
    rid_ota_get_next_partition(next, sizeof(next));

    cJSON *root = cJSON_CreateObject();
    if (part) {
        cJSON_AddNumberToObject(root, "partition_size", part->size);
        cJSON_AddStringToObject(root, "partition_label", part->label);
    }

    cJSON_AddStringToObject(root, "running_partition", running);
    cJSON_AddStringToObject(root, "next_partition", next);
    char *json = cJSON_Print(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    esp_err_t ret = httpd_resp_sendstr(req, json);
    free(json);
    return ret;
}

// ==================== OTA 处理 ====================
static esp_err_t ota_post_handler(httpd_req_t *req) {
    if (!validate_auth(req)) {
        httpd_resp_set_status(req, "401 Unauthorized");
        httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"RID OTA\"");
        return httpd_resp_sendstr(req, "Unauthorized");
    }
    if (s_ota_in_progress) {
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, "OTA already in progress");
    }
    s_ota_in_progress = true;
    rid_ota_handle_t ota_handle = NULL;
    esp_err_t ret = rid_ota_begin(&ota_handle);
    if (ret != ESP_OK) {
        s_ota_in_progress = false;
        httpd_resp_set_status(req, "500 Internal Server Error");
        char err_msg[64];
        snprintf(err_msg, sizeof(err_msg), "OTA begin failed: %s", esp_err_to_name(ret));
        return httpd_resp_sendstr(req, err_msg);
    }
    char ota_buf[1024];
    int received = 0;
    while ((received = httpd_req_recv(req, ota_buf, sizeof(ota_buf))) > 0) {
        ret = rid_ota_write(ota_handle, (const uint8_t *)ota_buf, received);
        if (ret != ESP_OK) {
            s_ota_in_progress = false;
            httpd_resp_set_status(req, "500 Internal Server Error");
            char err_msg[64];
            snprintf(err_msg, sizeof(err_msg), "Write failed: %s", esp_err_to_name(ret));
            return httpd_resp_sendstr(req, err_msg);
        }
    }
    if (received < 0) {
        rid_ota_end(ota_handle);
        s_ota_in_progress = false;
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "HTTP receive error");
    }
    ret = rid_ota_end(ota_handle);
    s_ota_in_progress = false;
    if (ret != ESP_OK) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        char err_msg[64];
        snprintf(err_msg, sizeof(err_msg), "OTA finalize failed: %s", esp_err_to_name(ret));
        return httpd_resp_sendstr(req, err_msg);
    }
    httpd_resp_set_status(req, "200 OK");
    httpd_resp_sendstr(req, "OTA succeeded. Device is rebooting...");
    xTaskCreate(reboot_delay_task, "reboot_task", 2048, NULL, 5, NULL);
    return ESP_OK;
}

// ==================== 确认 OTA ====================
static esp_err_t confirm_ota_handler(httpd_req_t *req) {
    if (!validate_auth(req)) {
        httpd_resp_set_status(req, "401 Unauthorized");
        httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"RID OTA\"");
        return httpd_resp_sendstr(req, "Unauthorized");
    }
    if (rid_ota_confirm() == ESP_OK) {
        httpd_resp_set_type(req, "text/plain");
        return httpd_resp_sendstr(req, "OK: Firmware confirmed valid.");
    }
    httpd_resp_set_status(req, "400 Bad Request");
    return httpd_resp_sendstr(req, "No pending OTA to confirm.");
}

// ==================== 路由注册 ====================
void rid_web_ota_init(void) {
    if (s_server != NULL) return;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 20;
    config.stack_size = 8192;
    config.task_priority = 10;
    if (httpd_start(&s_server, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start HTTP server");
        return;
    }

    // 静态页面
    httpd_uri_t root = { .uri = "/", .method = HTTP_GET, .handler = serve_index_html };
    httpd_uri_t config_page = { .uri = "/config.html", .method = HTTP_GET, .handler = serve_config_html };
    httpd_uri_t ota_page = { .uri = "/ota.html", .method = HTTP_GET, .handler = serve_ota_html };
    httpd_register_uri_handler(s_server, &root);
    httpd_register_uri_handler(s_server, &config_page);
    httpd_register_uri_handler(s_server, &ota_page);

    // API
    httpd_uri_t api_instances = { .uri = "/api/instances", .method = HTTP_GET, .handler = instances_get_handler };
    httpd_uri_t api_instance_post = { .uri = "/api/instance", .method = HTTP_POST, .handler = instance_post_handler };
    httpd_uri_t api_instance_put = { .uri = "/api/instance", .method = HTTP_PUT, .handler = instance_put_handler };
    // httpd_uri_t api_instance_delete = { .uri = "/api/instance", .method = HTTP_DELETE, .handler = instance_delete_handler };
    httpd_uri_t api_instance_start = { .uri = "/api/instance/start", .method = HTTP_POST, .handler = instance_start_handler };
    httpd_uri_t api_instance_stop = { .uri = "/api/instance/stop", .method = HTTP_POST, .handler = instance_stop_handler };
    httpd_uri_t api_activate = { .uri = "/api/instance/activate", .method = HTTP_POST, .handler = activate_by_standard_handler };
    httpd_uri_t api_reset = { .uri = "/api/reset", .method = HTTP_POST, .handler = reset_handler };
    httpd_uri_t api_sysinfo = { .uri = "/api/sysinfo", .method = HTTP_GET, .handler = sysinfo_get_handler };
    httpd_uri_t api_ota_info = { .uri = "/api/ota/info", .method = HTTP_GET, .handler = ota_info_get_handler };

    httpd_register_uri_handler(s_server, &api_instances);
    httpd_register_uri_handler(s_server, &api_instance_post);
    httpd_register_uri_handler(s_server, &api_instance_put);
    // httpd_register_uri_handler(s_server, &api_instance_delete);
    httpd_register_uri_handler(s_server, &api_instance_start);
    httpd_register_uri_handler(s_server, &api_instance_stop);
    httpd_register_uri_handler(s_server, &api_activate);
    httpd_register_uri_handler(s_server, &api_reset);
    httpd_register_uri_handler(s_server, &api_sysinfo);
    httpd_register_uri_handler(s_server, &api_ota_info);

    // OTA 与配置
    httpd_uri_t ota = { .uri = "/ota", .method = HTTP_POST, .handler = ota_post_handler };
    httpd_uri_t confirm = { .uri = "/confirm_ota", .method = HTTP_GET, .handler = confirm_ota_handler };
    httpd_uri_t config_uri = { .uri = "/config", .method = HTTP_POST, .handler = config_post_handler };
    httpd_register_uri_handler(s_server, &ota);
    httpd_register_uri_handler(s_server, &confirm);
    httpd_register_uri_handler(s_server, &config_uri);

    ESP_LOGI(TAG, "Web server started. Open http://192.168.4.1/");
}
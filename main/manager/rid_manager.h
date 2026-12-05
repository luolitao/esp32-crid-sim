#ifndef RID_MANAGER_H
#define RID_MANAGER_H

#include "rid_config.h"
#include "rid_standard.h"
#include "rid_patrol.h"
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#define RID_MAX_INSTANCES 3

// 实例结构
typedef struct drone_instance {
    uint32_t id;
    rid_standard_t standard;
    rid_config_t config;
    uint8_t message_counter;
    bool active;
    patrol_params_t patrol_params;
} drone_instance_t;

// 管理 API
esp_err_t rid_manager_init(void);
esp_err_t rid_manager_create(rid_standard_t standard, const rid_config_t *init_config, uint32_t *out_id);
esp_err_t rid_manager_delete(uint32_t id);
esp_err_t rid_manager_start(uint32_t id);
esp_err_t rid_manager_stop(uint32_t id);
esp_err_t rid_manager_update_config(uint32_t id, const rid_config_t *new_config);
esp_err_t rid_manager_get_config(uint32_t id, rid_config_t *out_config);
drone_instance_t* rid_manager_find(uint32_t id);
drone_instance_t* rid_manager_get_first(void);
bool rid_manager_is_active(uint32_t id);
rid_standard_t rid_manager_get_standard(uint32_t id);
esp_err_t rid_manager_update_standard(uint32_t id, rid_standard_t standard);
drone_instance_t* rid_manager_get_instance_by_standard(rid_standard_t standard);
void rid_manager_clear_all(void);
esp_err_t rid_manager_save_all(void);
esp_err_t rid_manager_load_all(void);
void rid_manager_start_dispatcher(void);
typedef void (*instance_callback_t)(drone_instance_t *inst, void *user_ctx);
void rid_manager_for_each(instance_callback_t cb, void *user_ctx);

#endif
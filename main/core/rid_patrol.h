#ifndef RID_PATROL_H
#define RID_PATROL_H

#include "rid_config.h"

typedef enum {
    PATROL_SCENARIO_HOVER = 0,
    PATROL_SCENARIO_CIRCLE,
    PATROL_SCENARIO_FIGURE_EIGHT,
    PATROL_SCENARIO_LINE,
    PATROL_SCENARIO_RANDOM_WALK
} patrol_scenario_t;

typedef struct {
    patrol_scenario_t scenario;
    double center_lat, center_lon;
    float altitude_msl, altitude_agl;
    float radius;           // 度数
    float speed;            // 水平速度 (m/s)
    float vert_speed;       // 垂直速度 (m/s)
    float heading_initial;
    float period;           // 周期 (秒)
    float amplitude;        // 8字振幅 (度数)
    float time_offset;      // 相位偏移
} patrol_params_t;

patrol_params_t rid_patrol_default_params(patrol_scenario_t scenario);
void rid_patrol_params_from_mode(uint8_t mode, const rid_config_t *base_cfg, patrol_params_t *out_params);
void rid_patrol_calculate(const patrol_params_t *params, double time_sec,
                          double *lat, double *lon, float *heading);

#endif
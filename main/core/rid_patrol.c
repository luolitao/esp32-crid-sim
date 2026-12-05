#include "rid_patrol.h"
#include <math.h>

static double deg_to_rad(double deg) { return deg * M_PI / 180.0; }
static double rad_to_deg(double rad) { return rad * 180.0 / M_PI; }

patrol_params_t rid_patrol_default_params(patrol_scenario_t scenario) {
    patrol_params_t p = {
        .scenario = scenario,
        .center_lat = 23.14287,
        .center_lon = 113.26026,
        .altitude_msl = 50.0f,
        .altitude_agl = 50.0f,
        .radius = 0.05f,        // 原来 0.005f，增大 10 倍 → 约 5.5km
        .speed = 50.0f,         // 增大速度以保持周期合理（原 10m/s）
        .vert_speed = 0.0f,
        .heading_initial = 0.0f,
        .period = 60.0f,
        .amplitude = 0.02f,     // 原来 0.002f，增大 10 倍
        .time_offset = 0.0f
    };
    switch (scenario) {
        case PATROL_SCENARIO_HOVER:
            p.speed = 0.0f; p.radius = 0.0f; break;
        case PATROL_SCENARIO_CIRCLE:
            p.speed = 10.0f; p.radius = 0.005f; p.period = 60.0f; break;
        case PATROL_SCENARIO_FIGURE_EIGHT:
            p.speed = 10.0f; p.radius = 0.002f; p.amplitude = 0.002f; p.period = 90.0f; break;
        case PATROL_SCENARIO_LINE:
            p.speed = 15.0f; p.radius = 0.0f; p.heading_initial = 45.0f; break;
        case PATROL_SCENARIO_RANDOM_WALK:
            p.speed = 3.0f; p.radius = 0.0f; break;
        default: break;
    }
    return p;
}

void rid_patrol_params_from_mode(uint8_t mode, const rid_config_t *base_cfg, patrol_params_t *out_params) {
    patrol_scenario_t scenario;
    switch (mode) {
        case 0: scenario = PATROL_SCENARIO_CIRCLE; break;
        case 1: scenario = PATROL_SCENARIO_LINE; break;
        case 2: scenario = PATROL_SCENARIO_FIGURE_EIGHT; break;
        case 3: scenario = PATROL_SCENARIO_HOVER; break;
        case 4: scenario = PATROL_SCENARIO_RANDOM_WALK; break;
        default: scenario = PATROL_SCENARIO_HOVER; break;
    }
    *out_params = rid_patrol_default_params(scenario);
    out_params->center_lat = base_cfg->base_latitude;
    out_params->center_lon = base_cfg->base_longitude;
    out_params->altitude_msl = base_cfg->altitude_msl;
    out_params->altitude_agl = base_cfg->altitude_agl;
    out_params->speed = base_cfg->patrol_speed;
    out_params->vert_speed = base_cfg->speed_vertical;
    out_params->time_offset = base_cfg->time_counter * 0.1f;
}



// ==================== 核心计算函数 ====================

void rid_patrol_calculate(const patrol_params_t *params,
                          double time_sec,
                          double *out_lat,
                          double *out_lon,
                          float *out_heading) {
    if (!params) {
        if (out_lat) *out_lat = 0;
        if (out_lon) *out_lon = 0;
        if (out_heading) *out_heading = 0;
        return;
    }

    double lat = params->center_lat;
    double lon = params->center_lon;
    float heading = params->heading_initial;

    // 应用时间偏移，使不同实例错开相位
    double t = time_sec + params->time_offset;

    double rad_radius = deg_to_rad((double)params->radius);
    double rad_amplitude = deg_to_rad((double)params->amplitude);

    switch (params->scenario) {
        case PATROL_SCENARIO_HOVER:
            // 位置不变
            break;

        case PATROL_SCENARIO_CIRCLE: {
            double angle = 2.0 * M_PI * t / params->period;
            lat += rad_radius * sin(angle);
            lon += rad_radius * cos(angle);
            // 航向归一化
            float heading_deg = rad_to_deg(angle + M_PI / 2.0);
            heading = fmodf(heading_deg, 360.0f);
            if (heading < 0) heading += 360.0f;
            break;
        }

        case PATROL_SCENARIO_FIGURE_EIGHT: {
            double angle = 2.0 * M_PI * t / params->period;
            double x = rad_radius * sin(angle);
            double y = rad_amplitude * sin(2.0 * angle) / 2.0;
            lat += x;
            lon += y;
            double dx = rad_radius * cos(angle);
            double dy = rad_amplitude * cos(2.0 * angle);
            float heading_deg = rad_to_deg(atan2(dy, dx));
            heading = fmodf(heading_deg, 360.0f);
            if (heading < 0) heading += 360.0f;
            break;
        }

        case PATROL_SCENARIO_RANDOM_WALK: {
            double phase = t * 0.13;
            lat += 0.00015 * sin(phase * 1.3) + 0.00008 * cos(phase * 0.7);
            lon += 0.00015 * cos(phase * 0.9) + 0.00008 * sin(phase * 1.1);
            heading = fmodf(t * 1.0 + params->heading_initial, 360.0f);
            // 在 rid_patrol_calculate 中，根据场景计算垂直速度
            float calc_vert_speed = params->vert_speed; // 默认使用参数值
            // 对于随机游走，可以加入小幅度变化
            if (params->scenario == PATROL_SCENARIO_RANDOM_WALK) {
                calc_vert_speed = params->vert_speed + 0.2f * sin(t * 0.5);
            }
            // 最后将 calc_vert_speed 赋值给 config->speed_vertical            
            
            if (heading < 0) heading += 360.0f;
            break;
        }

        case PATROL_SCENARIO_LINE: {
            double rad_h = deg_to_rad(params->heading_initial);
            double dist = params->speed * t;
            // 经纬度换算：1度纬度约111.32km，1度经度随纬度变化
            double lat_per_meter = 1.0 / 111320.0;
            double lon_per_meter = 1.0 / (111320.0 * cos(deg_to_rad(lat)));
            lat += dist * sin(rad_h) * lat_per_meter;
            lon += dist * cos(rad_h) * lon_per_meter;
            heading = params->heading_initial;
            break;
        }

        default:
            break;
    }
    
    if (out_lat) {
        *out_lat = lat;
        if (*out_lat > 90.0) *out_lat = 90.0;
        else if (*out_lat < -90.0) *out_lat = -90.0;
    }
    if (out_lon) {
        *out_lon = lon;
        double lon = *out_lon;
        lon = fmod(lon + 180.0, 360.0);
        if (lon < 0) lon += 360.0;
        *out_lon = lon - 180.0;
    }
    if (out_heading) {
        *out_heading = heading;
        float h = *out_heading;
        h = fmodf(h, 360.0f);
        if (h < 0) h += 360.0f;
        *out_heading = h;
    }
}
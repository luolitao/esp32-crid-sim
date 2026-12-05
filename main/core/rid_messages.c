#include "rid_messages.h"
#include "rid_config.h"
#include "rid_utils.h"
#include "rid_standard.h"
#include "rid_gb46750.h"
#include <string.h>
#include <math.h>
#include <time.h>
#include <sys/time.h>
#include "esp_log.h"

static const char *TAG = "RID_MSG";

// ==================== 单消息编码 ====================

void rid_encode_basic_id(const rid_config_t *config, uint8_t *out) {
    memset(out, 0, RID_SINGLE_MSG_SIZE);
    out[0] = (0x01 & 0x0F) | ((RID_MSG_BASIC_ID & 0x0F) << 4);
    out[1] = (config->ua_type & 0x0F) | ((config->id_type & 0x0F) << 4);
    strncpy((char*)(out + 2), config->uas_id, 20);
}

void rid_encode_location(const rid_config_t *config, uint8_t *out) {
    memset(out, 0, RID_SINGLE_MSG_SIZE);
    out[0] = (0x01 & 0x0F) | ((RID_MSG_LOCATION & 0x0F) << 4);
    
    bool is_west = false;
    uint8_t dir = encode_direction(config->heading, &is_west);
    uint8_t speed_mult = (config->speed_horizontal >= 63.75f) ? 1 : 0;
    // Byte1: Status(4) | HeightType(1) | EW_Dir(1) | SpeedMult(1) | Reserved(1)
    out[1] = ((config->status & 0x0F) << 4) |
             ((config->height_type & 0x01) << 3) |
             ((is_west ? 1 : 0) << 2) |
             ((speed_mult & 0x01) << 1);
    out[2] = dir;
    out[3] = encode_speed_h(config->speed_horizontal);
    out[4] = (uint8_t)encode_speed_v(config->speed_vertical);
    
    int32_t lat = encode_lat_lon(config->latitude, true);
    int32_t lon = encode_lat_lon(config->longitude, false);
    write_le32(out + 5, lat);
    write_le32(out + 9, lon);
    
    uint16_t alt_baro = encode_altitude(config->altitude_msl);
    uint16_t alt_geo = encode_altitude(config->altitude_msl); // 此处假设几何高度等于气压高度
    uint16_t height = encode_altitude(config->altitude_agl);
    write_le16(out + 13, alt_baro);
    write_le16(out + 15, alt_geo);
    write_le16(out + 17, height);
    
    // 精度字段（固定值或从 config 读取）
    out[19] = (RID_ACC_10M << 4) | RID_ACC_3M;      // Vert=10m, Horiz=3m
    out[20] = (RID_ACC_UNKNOWN << 4) | RID_ACC_0_3M; // Baro=unknown, Speed=0.3m/s
    
    // 时间戳（当前秒内 0.1s 单位）
    struct timeval tv;
    gettimeofday(&tv, NULL);
    struct tm *tm_utc = gmtime(&tv.tv_sec);
    float sec_of_hour = tm_utc->tm_min * 60.0f + tm_utc->tm_sec + tv.tv_usec / 1e6;
    uint16_t ts = encode_timestamp(sec_of_hour);
    write_le16(out + 21, ts);
    
    out[23] = RID_ACC_TS_0_2S;
}

void rid_encode_system(const rid_config_t *config, uint8_t *out) {
    memset(out, 0, RID_SINGLE_MSG_SIZE);
    out[0] = (0x01 & 0x0F) | ((RID_MSG_SYSTEM & 0x0F) << 4);
    out[1] = (config->operator_location_type & 0x03) | ((config->category_eu & 0x07) << 2);
    
    int32_t lat = encode_lat_lon(config->operator_lat, true);
    int32_t lon = encode_lat_lon(config->operator_lon, false);
    write_le32(out + 2, lat);
    write_le32(out + 6, lon);

    write_le16(out + 10, config->area_count);
    out[12] = config->area_radius;
    uint16_t ceiling = encode_altitude(config->area_ceiling);
    uint16_t floor = encode_altitude(config->area_floor);
    write_le16(out + 13, ceiling);
    write_le16(out + 15, floor);     
    
    out[17] = (config->category_eu & 0x0F) | ((config->class_eu & 0x0F) << 4);
    uint16_t op_alt = encode_altitude(config->operator_alt);
    write_le16(out + 18, op_alt);
    
    struct timeval tv;
    gettimeofday(&tv, NULL);
    uint32_t ts = (uint32_t)(tv.tv_sec - 1546300800);
    write_le32_u32(out + 20, ts);
}

void rid_encode_self_id(const rid_config_t *config, uint8_t *out) {
    memset(out, 0, RID_SINGLE_MSG_SIZE);
    out[0] = (0x01 & 0x0F) | ((RID_MSG_SELF_ID & 0x0F) << 4);
    out[1] = DESC_TYPE_TEXT;
    strncpy((char*)(out + 2), config->drone_name, 23);
}

void rid_encode_operator_id(const rid_config_t *config, uint8_t *out) {
    memset(out, 0, RID_SINGLE_MSG_SIZE);
    out[0] = (0x01 & 0x0F) | ((RID_MSG_OPERATOR_ID & 0x0F) << 4);
    out[1] = 0; // CAA Registration ID
    strncpy((char*)(out + 2), config->operator_id, 20);
}

void rid_encode_auth(const rid_config_t *config, uint8_t *out) {
    memset(out, 0, RID_SINGLE_MSG_SIZE);
    out[0] = (0x01 & 0x0F) | ((RID_MSG_AUTH & 0x0F) << 4);
    out[1] = 0; // AuthType=None
    out[2] = 0; // LastPageIndex
    out[3] = 0; // Length
    struct timeval tv;
    gettimeofday(&tv, NULL);
    uint32_t ts = (uint32_t)(tv.tv_sec - 1546300800);
    write_le32_u32(out + 4, ts);
    // 其余为0
}

// ==================== 打包函数 ====================

int rid_pack_messages(uint8_t *out, const rid_standard_meta_t *meta, const rid_config_t *config) {
    if (!out || !meta || !config) return -1;
    if (meta->msg_count == 0 || meta->builders == NULL) {
        ESP_LOGE(TAG, "Invalid meta for packing");
        return -1;
    }

    uint8_t temp[RID_MAX_PACK_MESSAGES][RID_SINGLE_MSG_SIZE];
    size_t pos = 0;

    // 打包头部：版本(低4位) + 0x19 + msg_count
    uint8_t version_byte = 0xF0 | (meta->protocol_version & 0x0F);
    out[pos++] = version_byte;
    out[pos++] = RID_SINGLE_MSG_SIZE;   // 0x19
    out[pos++] = meta->msg_count;

    // 编码每个单消息，并覆盖低4位为 meta->protocol_version
    for (uint8_t i = 0; i < meta->msg_count; i++) {
        meta->builders[i](config, temp[i]);
        temp[i][0] = (temp[i][0] & 0xF0) | (meta->protocol_version & 0x0F);
        memcpy(out + pos, temp[i], RID_SINGLE_MSG_SIZE);
        pos += RID_SINGLE_MSG_SIZE;
    }

    return (int)pos;
}

// ==================== GB46750 构建器 ====================

int rid_build_gb46750_payload(const rid_config_t *config, uint8_t *out, size_t max_len) {
    if (!config || !out) return -1;
    gb46750_data_t data;
    gb46750_from_config(config, &data);
    return gb46750_encode(&data, out, max_len);
}
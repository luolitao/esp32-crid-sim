#include "sdkconfig.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_mac.h"
#include "esp_log.h"
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/ip4_addr.h"      // 新增，提供 IP4_ADDR 宏

#include "rid_wifi.h"
#include "rid_utils.h"

#define RID_OUI_0  0xFA
#define RID_OUI_1  0x0B
#define RID_OUI_2  0xBC
#define RID_OUI_TYPE 0x0D
#define AP_DEFAULT_PASSWORD "12345678"

static const char *TAG = "RID_WIFI";
static bool s_wifi_driver_inited = false;
static uint8_t mac[6];
static uint8_t s_ie_buffer[256]; 


// 设置 MAC 地址（自动适配）
static void init_mac_address(void) {
    esp_err_t ret = esp_efuse_mac_get_default(mac);
    if (ret == ESP_OK) {
        // EFUSE MAC 有效，使用板载 MAC
        esp_base_mac_addr_set(mac);
        ESP_LOGI(TAG, "Using onboard MAC: %02X:%02X:%02X:%02X:%02X:%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);    
    } else {
        // EFUSE MAC 无效（CRC 错误），使用自定义 MAC
        uint8_t mac[6] = {0x24, 0x0A, 0xC4, 0x00, 0x00, 0x01};
        esp_base_mac_addr_set(mac);
        ESP_LOGW(TAG, "EFUSE MAC CRC error, using custom MAC: %02X:%02X:%02X:%02X:%02X:%02X",
                 mac[0], mac[1], mac[2],mac[3], mac[4], mac[5]); 
    }
}

esp_err_t rid_wifi_init(uint8_t channel, const char *ssid1) {
    init_mac_address();

    if (!s_wifi_driver_inited) {
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        esp_err_t ret = esp_wifi_init(&cfg);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "esp_wifi_init failed: %s", esp_err_to_name(ret));
            return ret;
        }
        s_wifi_driver_inited = true;
    }

    wifi_config_t wifi_config = {};

    // 使用 MAC 地址后四位（例如 34:56）
    char ssid[20]; 
    char mac_suffix[5];                
    snprintf(mac_suffix, sizeof(mac_suffix), "%02X%02X", mac[4],mac[5]);
    snprintf(ssid, sizeof(ssid), "ESP32-SSID-%s", mac_suffix);
    strncpy((char*)wifi_config.ap.ssid, ssid, sizeof(wifi_config.ap.ssid) - 1);
    wifi_config.ap.ssid_len = strlen(ssid);
    strncpy((char*)wifi_config.ap.password, AP_DEFAULT_PASSWORD, sizeof(wifi_config.ap.password) - 1);
    wifi_config.ap.authmode = WIFI_AUTH_WPA2_PSK;
    wifi_config.ap.channel = channel;
    wifi_config.ap.max_connection = 4;
    wifi_config.ap.ssid_hidden = 0;

    esp_wifi_set_mode(WIFI_MODE_AP);
    esp_wifi_set_config(WIFI_IF_AP, &wifi_config);

    esp_netif_t *ap_netif = esp_netif_create_default_wifi_ap();
    esp_netif_ip_info_t ip_info;
    IP4_ADDR(&ip_info.ip, 192, 168, 4, 1);
    IP4_ADDR(&ip_info.gw, 192, 168, 4, 1);
    IP4_ADDR(&ip_info.netmask, 255, 255, 255, 0);
    esp_netif_dhcps_stop(ap_netif);
    esp_netif_set_ip_info(ap_netif, &ip_info);
    esp_netif_dhcps_start(ap_netif);

    esp_wifi_start();

    // 清除所有 Vendor IE
    esp_wifi_set_vendor_ie(false, WIFI_VND_IE_TYPE_BEACON, WIFI_VND_IE_ID_0, NULL);
    esp_wifi_set_vendor_ie(false, WIFI_VND_IE_TYPE_PROBE_RESP, WIFI_VND_IE_ID_0, NULL);

    ESP_LOGI(TAG, "Wi-Fi initialized: AP mode, channel=%d, SSID=%s", channel, ssid);
    return ESP_OK;
}


esp_err_t rid_wifi_set_rid_data(const uint8_t *payload, size_t payload_len, uint8_t counter, rid_standard_t standard) {
    if (!payload || payload_len == 0) return ESP_ERR_INVALID_ARG;
    
    // 使用静态缓冲区而非栈分配
    // uint8_t ie_buffer[256];  // 删除这行
    // 直接使用 s_ie_buffer

    size_t total_len = 2 + 3 + 1 + 1 + payload_len;
    if (total_len > sizeof(s_ie_buffer)) {
        ESP_LOGE(TAG, "IE buffer too small");
        return ESP_ERR_INVALID_SIZE;
    }

    uint8_t *ptr = s_ie_buffer;
    *ptr++ = WIFI_VENDOR_IE_ELEMENT_ID;
    *ptr++ = (uint8_t)(3 + 1 + 1 + payload_len);
    *ptr++ = RID_OUI_0;
    *ptr++ = RID_OUI_1;
    *ptr++ = RID_OUI_2;
    *ptr++ = RID_OUI_TYPE;
    *ptr++ = counter;
    memcpy(ptr, payload, payload_len);    

    // 每16帧打印一次前64字节（调试）
    if (counter % 0x80 == 0){
        // 在 rid_wifi_set_rid_data 中，设置完 Vendor IE 后
        ESP_LOGI(TAG, "Vendor IE Message Counter: %d, total_len: (%d bytes):", counter, total_len);
        ESP_LOG_BUFFER_HEX(TAG, s_ie_buffer, total_len);
    }         

    // 1. 清除旧的 IE（两种类型）
    //esp_wifi_set_vendor_ie(false, WIFI_VND_IE_TYPE_BEACON, WIFI_VND_IE_ID_0, NULL);
    //esp_wifi_set_vendor_ie(false, WIFI_VND_IE_TYPE_PROBE_RESP, WIFI_VND_IE_ID_0, NULL);    
    // 构造 Vendor IE 并设置
    // 2. 设置 Beacon
    esp_wifi_set_vendor_ie(false, WIFI_VND_IE_TYPE_BEACON, WIFI_VND_IE_ID_0, (vendor_ie_data_t *)s_ie_buffer);
    esp_err_t ret = esp_wifi_set_vendor_ie(true, WIFI_VND_IE_TYPE_BEACON, WIFI_VND_IE_ID_0, (vendor_ie_data_t *)s_ie_buffer);
    if (ret == ESP_OK) {
        // 同时设置 Probe Response（可选）
        esp_wifi_set_vendor_ie(false, WIFI_VND_IE_TYPE_PROBE_RESP, WIFI_VND_IE_ID_0, (vendor_ie_data_t *)s_ie_buffer);
        ret = esp_wifi_set_vendor_ie(true, WIFI_VND_IE_TYPE_PROBE_RESP, WIFI_VND_IE_ID_0, (vendor_ie_data_t *)s_ie_buffer);
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Set Vendor IE failed: %s", esp_err_to_name(ret));
    }
    return ret;
}


esp_err_t rid_wifi_send_beacon(const uint8_t *payload, size_t payload_len, uint8_t counter, rid_standard_t standard) {
    if (!payload || payload_len == 0 || standard > 2) return ESP_ERR_INVALID_ARG;
    
    uint8_t beacon[256];
    uint16_t pos = 0;

    uint8_t beacon_mac[6];
    memcpy(beacon_mac, mac, 6);
    // 修改最后两个字节来区分标准：0x58, 0x56, 0x57
    // 或者使用标准索引修改低字节
    // 确保不溢出
    // 为保险，可以只改最后一位
    beacon_mac[5] = mac[5] + standard;

    // MAC Header
    beacon[pos++] = 0x80; beacon[pos++] = 0x00;
    beacon[pos++] = 0x00; beacon[pos++] = 0x00;
    memset(&beacon[pos], 0xFF, 6); pos += 6; // DA广播
    memcpy(&beacon[pos], beacon_mac, 6); pos += 6;  // SA = 自定义MAC
    memcpy(&beacon[pos], beacon_mac, 6); pos += 6;  // BSSID = SA
    beacon[pos++] = 0x00; beacon[pos++] = 0x00;

    // Beacon Body
    memset(&beacon[pos], 0, 8); pos += 8;
    write_le16(&beacon[pos], 100); pos += 2;
    beacon[pos++] = 0x21; beacon[pos++] = 0x04;

    // SSID IE
    const char *ssid = "ESP32-RID-Simulator";
    size_t ssid_len = strlen(ssid);
    beacon[pos++] = 0x00; beacon[pos++] = ssid_len;
    memcpy(&beacon[pos], ssid, ssid_len); pos += ssid_len;

    // Supported Rates
    beacon[pos++] = 0x01; beacon[pos++] = 0x08;
    uint8_t rates[] = {0x82,0x84,0x8b,0x96,0x24,0x30,0x48,0x6c};
    memcpy(&beacon[pos], rates, 8); pos += 8;

    // DS Parameter Set (信道)
    beacon[pos++] = 0x03; beacon[pos++] = 0x01; beacon[pos++] = 6; // 固定信道6

    // Vendor IE (Remote ID)
    size_t vendor_len = 3 + 1 + 1 + payload_len; // OUI + Type + Counter + data
    beacon[pos++] = 0xDD;
    beacon[pos++] = vendor_len;
    beacon[pos++] = 0xFA; beacon[pos++] = 0x0B; beacon[pos++] = 0xBC;
    beacon[pos++] = 0x0D;
    beacon[pos++] = counter;
    memcpy(&beacon[pos], payload, payload_len);
    pos += payload_len;

    // 发送
    esp_err_t ret = esp_wifi_80211_tx(WIFI_IF_AP, beacon, pos, true);
    if (ret != ESP_OK) {
        ESP_LOGE("RID_WIFI", "Send failed: %s", esp_err_to_name(ret));
    }
    return ret;
}
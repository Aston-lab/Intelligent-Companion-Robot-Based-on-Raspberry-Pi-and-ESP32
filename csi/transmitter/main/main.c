#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_mac.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"

// ==================== 配置 ====================
#define TX_AP_SSID        "ESP32_CSI_TX_AP"
#define TX_AP_PASS        "YOUR_WIFI_PASSWORD"
#define PHONE_WIFI_SSID   "YOUR_WIFI_SSID"
#define PHONE_WIFI_PWD    "YOUR_WIFI_PASSWORD"

#define UDP_TARGET_IP     "192.168.20.69"
#define UDP_TARGET_PORT   8888

#define FORWARD_PORT      5555                // 手机命令转发端口

static const char *TAG = "TX";
static int g_udp_sock = -1;           // 发往手机
static int g_ap_bcast_sock = -1;      // AP 广播 CSI 触发

// ★ 必须保存 AP 和 STA 接口指针
static esp_netif_t *ap_netif = NULL;
static esp_netif_t *sta_netif = NULL;

// ==================== AP 广播任务（触发 CSI） ====================
void ap_broadcast_task(void *arg) {
    g_ap_bcast_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (g_ap_bcast_sock < 0) {
        ESP_LOGE(TAG, "AP broadcast socket create failed");
        vTaskDelete(NULL);
        return;
    }

    int broadcast = 1;
    setsockopt(g_ap_bcast_sock, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof(broadcast));

    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(8888),
        .sin_addr.s_addr = inet_addr("192.168.4.2")
    };

    uint8_t buf[] = "CSI_TRIGGER";
    int count = 0;
    while (1) {
        sendto(g_ap_bcast_sock, buf, sizeof(buf), 0, (struct sockaddr *)&addr, sizeof(addr));
        if (++count % 100 == 0) {
            ESP_LOGI(TAG, "AP broadcast running, sent %d packets", count);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    close(g_ap_bcast_sock);
    vTaskDelete(NULL);
}

// ==================== 发往手机的 UDP ====================
void my_udp_init(void) {
    g_udp_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (g_udp_sock < 0) {
        ESP_LOGE(TAG, "Phone UDP socket create failed");
    }
}

void my_udp_send(uint8_t *data, int len) {
    if (g_udp_sock < 0) return;
    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(UDP_TARGET_PORT),
        .sin_addr.s_addr = inet_addr(UDP_TARGET_IP)
    };
    sendto(g_udp_sock, data, len, 0, (struct sockaddr *)&addr, sizeof(addr));
}

// ==================== UDP 转发任务（手机→RX） ====================
void udp_forward_task(void *arg) {
    int sta_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sta_sock < 0) {
        ESP_LOGE(TAG, "Forward STA socket create failed");
        vTaskDelete(NULL);
        return;
    }
    struct sockaddr_in sta_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(FORWARD_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY)
    };
    bind(sta_sock, (struct sockaddr *)&sta_addr, sizeof(sta_addr));

    // 等待 AP 广播套接字创建好
    int retry = 0;
    while (g_ap_bcast_sock < 0 && retry < 50) {
        vTaskDelay(pdMS_TO_TICKS(100));
        retry++;
    }
    if (g_ap_bcast_sock < 0) {
        ESP_LOGE(TAG, "AP broadcast socket not ready");
        close(sta_sock);
        vTaskDelete(NULL);
        return;
    }

    char buf[64];
    while (1) {
        int len = recvfrom(sta_sock, buf, sizeof(buf) - 1, 0, NULL, NULL);
        if (len > 0) {
            buf[len] = 0;
            // 使用 AP 广播套接字转发给 RX（单播到 192.168.4.2）
            struct sockaddr_in rx_addr = {
                .sin_family = AF_INET,
                .sin_port = htons(FORWARD_PORT),
                .sin_addr.s_addr = inet_addr("192.168.4.2")
            };
            sendto(g_ap_bcast_sock, buf, len, 0, (struct sockaddr *)&rx_addr, sizeof(rx_addr));
            ESP_LOGI(TAG, "Forwarded update cmd to RX: %s", buf);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    close(sta_sock);
    vTaskDelete(NULL);
}

// ==================== WiFi 事件 ====================
static void wifi_event_handler(void* arg, esp_event_base_t base, int32_t id, void* data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "STA disconnected, reconnecting...");
        esp_wifi_connect();
    }
    if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t* event = (wifi_event_ap_staconnected_t*) data;
        ESP_LOGI(TAG, "RX device connected, MAC: "MACSTR", AID=%d", MAC2STR(event->mac), event->aid);
    }
    if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t* event = (wifi_event_ap_stadisconnected_t*) data;
        ESP_LOGI(TAG, "RX device disconnected, MAC: "MACSTR, MAC2STR(event->mac));
    }
}

// ==================== 双模 WiFi 初始化（增加 NAT 支持） ====================
void wifi_init(void) {
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    // ★ 保存网络接口指针
    ap_netif = esp_netif_create_default_wifi_ap();
    sta_netif = esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));

    wifi_config_t ap_config = {
        .ap = {
            .ssid = TX_AP_SSID,
            .password = TX_AP_PASS,
            .ssid_len = strlen(TX_AP_SSID),
            .authmode = WIFI_AUTH_WPA2_PSK,
            .max_connection = 4,
            .pmf_cfg = {.required = false},
        },
    };

    wifi_config_t sta_config = {
        .sta = {
            .ssid = PHONE_WIFI_SSID,
            .password = PHONE_WIFI_PWD,
            .pmf_cfg = {.required = false},
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_config));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_config));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_start());

    // ★ 启用 NAT 网络共享
    esp_netif_napt_enable(ap_netif);
    esp_netif_set_default_netif(sta_netif);   // 设置默认路由走 STA（手机热点）

    vTaskDelay(pdMS_TO_TICKS(1500));
    esp_wifi_connect();

    ESP_LOGI(TAG, "============================================");
    ESP_LOGI(TAG, " TX started (channel auto, NAT enabled)");
    ESP_LOGI(TAG, " AP SSID: %s", TX_AP_SSID);
    ESP_LOGI(TAG, " STA SSID: %s", PHONE_WIFI_SSID);
    ESP_LOGI(TAG, " Forward port: %d", FORWARD_PORT);
    ESP_LOGI(TAG, "============================================");
}

// ==================== 主函数 ====================
void app_main(void) {
    wifi_init();
    my_udp_init();

    xTaskCreate(ap_broadcast_task, "ap_bcast", 4096, NULL, 5, NULL);
    xTaskCreate(udp_forward_task, "udp_fwd", 4096, NULL, 5, NULL);

    uint8_t test_buf[] = "TO_PHONE";
    while (1) {
        my_udp_send(test_buf, sizeof(test_buf));
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
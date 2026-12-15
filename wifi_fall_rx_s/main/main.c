#include <string.h>
#include <math.h>
#include <errno.h>
#include <stdlib.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_spiffs.h"
#include "esp_http_client.h"
#include "esp_sntp.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "fcntl.h"
#include <sys/time.h>
#include <time.h>

// ================================
// 配置项
// ================================
#define TX_AP_SSID           "ESP32_CSI_TX_AP"
#define TX_AP_PASS           "YOUR_WIFI_PASSWORD"
#define DEVICE_ID            "wifi-fall-rx"
#define DEVICE_TOKEN         "REPLACE_WITH_DEVICE_TOKEN"
#define PLATFORM_STATUS_URL  "http://8.163.47.15:9000/api/status"
#define HTTP_TIMEOUT_MS      3000
#define VALID_SUBCARRIERS    52
#define BASELINE_SAMPLES     100
#define FEATURE_DIM          16
#define ACTION_NUM           3
#define KNN_K_VALUE          3

#define ACTION_STATIC        0
#define ACTION_WALK          1
#define ACTION_FALL          2

#define SEQ_LEN              30              // 序列帧数（录制及存储的帧数，小于原来的50）
#define SEQ_WINDOW           15              // 识别窗口大小，缩短实时判断延迟
#define MAX_SEQ_SAMPLES      (ACTION_NUM * 24) // 最大序列样本数（每类最多24条，共72条）
#define FALL_SAMPLES_PER_RECORDING 4         // 1 original + 3 augmented, keeps 12 fall recordings within limit
#define CLASSIFY_INTERVAL_FRAMES 3

#define UPDATE_PORT          5555
#define SPIFFS_BASE_PATH     "/spiffs"
#define SPIFFS_PART_LABEL    "storage"

#define HAAR_INPUT_LEN       32
#define FALL_REPORT_MIN_INTERVAL_MS 1000
#define FALL_REPORT_RETRY_INTERVAL_MS 1500
#define RESULT_LOG_INTERVAL_MS      1000
#define FALL_DISPLAY_HOLD_MS        3000
#define FALL_EVENT_COOLDOWN_MS      5000
#define MIN_VALID_EPOCH_SEC  1704067200LL
#define CLOUD_TEMPLATES_URL  "http://8.163.47.15:9000/api/templates"
#define CLOUD_TEMPLATE_SYNC_INTERVAL_MS 10000
#define COMMAND_PENDING_URL  "http://8.163.47.15:9000/api/commands/pending?device_id=" DEVICE_ID "&limit=1"
#define COMMAND_RESULT_URL_BASE "http://8.163.47.15:9000/api/commands"
#define COMMAND_POLL_INTERVAL_MS 1500

// Cross-environment generalization
#define ADAPTIVE_ALPHA         0.002f   // EMA update rate for baseline (~10s to adapt)
#define ADAPTIVE_ALPHA_SLOW    0.0002f  // Slower update when motion is detected
#define MOTION_ENERGY_THRESH   0.03f    // RMS threshold: above = motion, below = static
#define DIFF_ENERGY_GATE       0.005f   // Skip DTW when window energy below this (definitely static)

// Fall event detection: a fall is a short impact followed by quick decay.
#define FALL_CONSISTENCY_THRESH 0.78f   // Min fraction of subcarriers moving same direction
#define FALL_PAPR_THRESH        3.5f    // Max-to-mean ratio of detail energies (feat[4~11])
#define FALL_ENERGY_FRAMES      8       // Recent history window for impact/decay check
#define FALL_IMPACT_ENERGY_THRESH 0.15f // Recent motion-energy peak must exceed this
#define FALL_DECAY_FACTOR       0.35f   // Current energy must fall below peak * factor
#define FALL_DECAY_RATIO        4.0f    // Legacy verifier is disabled; kept for compile compatibility
#define MIN_FALL_SOURCES_FOR_DETECT 3   // Do not report fall before enough fall templates are recorded
#define AUGMENTED_DISTANCE_PENALTY 1.20f
#define FALL_WINDOW_ENERGY_THRESH 0.08f // Whole recognition window must show enough motion

// ================================
// 数据结构
// ================================
typedef struct {
    float amp[VALID_SUBCARRIERS];
    uint32_t timestamp;
} csi_packet_t;

// 单个序列样本
typedef struct {
    float features[SEQ_LEN][FEATURE_DIM];
    uint8_t label;
    uint8_t is_augmented;
    uint16_t source_id;
} sequence_sample_t;

typedef struct {
    bool wifi_connected;
    bool csi_running;
    bool baseline_ready;
    float baseline[VALID_SUBCARRIERS];
    float action_confidence;
    uint8_t current_action;
    // Cross-environment: temporal diff requires previous frame's normalized amplitudes
    float prev_norm[VALID_SUBCARRIERS];
    bool prev_valid;
    float motion_energy;
    float subcarrier_consistency; // fraction of subcarriers moving in same direction
} system_state_t;

typedef struct {
    uint8_t action;
    float confidence;
} status_report_t;

// ================================
// 全局变量
// ================================
static const char *TAG = "CSI_RX";
static QueueHandle_t csi_queue;
static QueueHandle_t status_report_queue;
static system_state_t sys_state = {0};
static float csi_buffer[BASELINE_SAMPLES][VALID_SUBCARRIERS];
static bool time_sync_started = false;
static bool time_synced = false;

// 样本库（内存中加载，最多30个序列）
static sequence_sample_t *sequence_lib = NULL;
static int seq_capacity = 0;
static int seq_sample_count = 0;
static uint16_t next_source_id = 1;

// 录制状态
static bool is_recording = false;
static int recording_label = 0;
static int recording_count = 0;
static float recording_seq[SEQ_LEN][FEATURE_DIM];

// 历史序列环形缓冲区（用于实时识别）
static float history_seq[SEQ_WINDOW][FEATURE_DIM];
static int history_len = 0;
static int history_idx = 0;

// 云端同步状态
static bool pending_upload = false;

static bool ensure_sequence_capacity(int needed) {
    if (needed <= seq_capacity) {
        return true;
    }
    if (needed > MAX_SEQ_SAMPLES) {
        needed = MAX_SEQ_SAMPLES;
    }

    int new_capacity = seq_capacity > 0 ? seq_capacity : 8;
    while (new_capacity < needed) {
        new_capacity += 8;
    }
    if (new_capacity > MAX_SEQ_SAMPLES) {
        new_capacity = MAX_SEQ_SAMPLES;
    }

    sequence_sample_t *new_lib = realloc(sequence_lib,
                                         new_capacity * sizeof(sequence_sample_t));
    if (!new_lib) {
        ESP_LOGE(TAG, "Template library realloc failed: need %d samples (%u bytes), free heap=%u",
                 new_capacity,
                 (unsigned)(new_capacity * sizeof(sequence_sample_t)),
                 (unsigned)esp_get_free_heap_size());
        return false;
    }

    sequence_lib = new_lib;
    seq_capacity = new_capacity;
    ESP_LOGI(TAG, "Template library capacity: %d/%d samples, free heap=%u",
             seq_capacity, MAX_SEQ_SAMPLES, (unsigned)esp_get_free_heap_size());
    return true;
}

// ================================
// 算法声明
// ================================
void hampel_filter(float *data, int len, int window, float threshold);
void gaussian_filter(float *data, int len, float sigma);
void dwt_feature_extract(float *input, float *feat);
float dtw_sequence(float seq1[][FEATURE_DIM], int len1,
                   float seq2[][FEATURE_DIM], int len2, int dim);
void save_all_seq_to_spiffs(void);
void load_all_seq_from_spiffs(void);
static bool append_templates_to_cloud(int start_index, int sample_count);
static bool restore_templates_from_cloud(void);
static void save_all_seq_to_spiffs_synced(void);
static void clear_local_templates_from_cloud(void);
static bool replace_templates_on_cloud(void);
static void save_pending_flag(void);
static void load_pending_flag(void);
uint8_t knn_classify_sequence(float current_seq[][FEATURE_DIM], int len);
static void augment_and_add_sequence(float src_seq[SEQ_LEN][FEATURE_DIM], uint8_t label);
static bool post_fall_status(uint8_t action, float confidence);
static bool enqueue_fall_status(uint8_t action, float confidence);
static void status_report_task(void *arg);
static bool send_knn_sequence_json(int index);
static void count_template_stats(int sample_counts[ACTION_NUM], int source_counts[ACTION_NUM]);
static void start_time_sync(void);
static int64_t current_epoch_ms(void);
static void poll_cloud_commands(void);

// ================================
// CSI 回调
// ================================
void csi_rx_callback(void *ctx, wifi_csi_info_t *info) {
    static uint32_t cb_count = 0;
    static uint32_t drop_len_count = 0;
    static uint32_t queue_fail_count = 0;

    if (!sys_state.csi_running || !info || !info->buf) return;

    int8_t *csi_buf = info->buf;
    uint16_t csi_len = info->len;

    if (info->first_word_invalid) {
        if (csi_len <= 4) return;
        csi_buf += 4;
        csi_len -= 4;
    }
    cb_count++;
    if (csi_len < VALID_SUBCARRIERS * 2) {
        drop_len_count++;
        if (drop_len_count % 100 == 0) {
            ESP_LOGW(TAG, "CSI dropped by length: len=%u drops=%lu callbacks=%lu",
                     csi_len, (unsigned long)drop_len_count, (unsigned long)cb_count);
        }
        return;
    }

    csi_packet_t pkt = {0};
    pkt.timestamp = (uint32_t)(esp_timer_get_time() / 1000);
    for (int i = 0; i < VALID_SUBCARRIERS; i++) {
        int8_t I = csi_buf[i * 2];
        int8_t Q = csi_buf[i * 2 + 1];
        pkt.amp[i] = sqrtf((float)I * I + (float)Q * Q);
    }
    if (!csi_queue || xQueueSend(csi_queue, &pkt, 0) != pdTRUE) {
        queue_fail_count++;
        if (queue_fail_count % 100 == 0) {
            ESP_LOGW(TAG, "CSI queue send failed: fails=%lu callbacks=%lu queue=%p",
                     (unsigned long)queue_fail_count, (unsigned long)cb_count, csi_queue);
        }
    }
    if (cb_count % 100 == 0) {
        ESP_LOGI(TAG, "CSI callback alive: callbacks=%lu len=%u", (unsigned long)cb_count, csi_len);
    }
}

// ================================
// 启动 CSI
// ================================
void start_csi(void) {
    wifi_csi_config_t csi_config = {
        .lltf_en = true,
        .htltf_en = true,
        .stbc_htltf2_en = false,
        .ltf_merge_en = false,
        .channel_filter_en = false,
        .manu_scale = false,
        .shift = 0,
        .dump_ack_en = true,
    };
    esp_wifi_set_csi_config(&csi_config);
    esp_wifi_set_csi_rx_cb(csi_rx_callback, NULL);
    esp_wifi_set_csi(true);
    sys_state.csi_running = true;
    ESP_LOGI(TAG, "✅ CSI started");
}

// ================================
// WiFi 事件
// ================================
static void event_handler(void* arg, esp_event_base_t base, int32_t id, void* data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_CONNECTED) {
        sys_state.wifi_connected = true;
        start_csi();
        start_time_sync();
        // Cloud is authoritative: every connection refreshes local templates from server.
        ESP_LOGI(TAG, "Syncing templates from cloud...");
        restore_templates_from_cloud();
        ESP_LOGI(TAG, "✅ Connected to TX AP");
    }
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        sys_state.wifi_connected = false;
        sys_state.csi_running = false;
        esp_wifi_connect();
    }
}

static void time_sync_notification_cb(struct timeval *tv) {
    (void)tv;
    time_synced = true;
    ESP_LOGI(TAG, "System time synchronized by SNTP");
}

static void start_time_sync(void) {
    if (time_sync_started) {
        return;
    }
    time_sync_started = true;
    setenv("TZ", "CST-8", 1);
    tzset();
    esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, "ntp.aliyun.com");
    esp_sntp_setservername(1, "pool.ntp.org");
    esp_sntp_set_time_sync_notification_cb(time_sync_notification_cb);
    esp_sntp_init();
    ESP_LOGI(TAG, "SNTP time sync started");
}

static int64_t current_epoch_ms(void) {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    if (tv.tv_sec < MIN_VALID_EPOCH_SEC) {
        return 0;
    }
    return (int64_t)tv.tv_sec * 1000LL + (int64_t)tv.tv_usec / 1000LL;
}

// ================================
// 辅助统计函数
// ================================
static float mean_arr(float *x, int n) {
    float s = 0;
    for (int i = 0; i < n; i++) s += x[i];
    return s / n;
}

static float std_arr(float *x, int n, float mean) {
    float s = 0;
    for (int i = 0; i < n; i++) {
        float d = x[i] - mean;
        s += d * d;
    }
    return sqrtf(s / n);
}

static float sum_sq(float *x, int n) {
    float s = 0;
    for (int i = 0; i < n; i++) s += x[i] * x[i];
    return s;
}

// ================================
// Haar DWT 特征提取
// ================================
void dwt_feature_extract(float *input, float *feat) {
    float src[HAAR_INPUT_LEN];
    memcpy(src, input, HAAR_INPUT_LEN * sizeof(float));

    float approx1[HAAR_INPUT_LEN/2];
    float detail1[HAAR_INPUT_LEN/2];
    for (int i = 0; i < HAAR_INPUT_LEN/2; i++) {
        approx1[i] = (src[2*i] + src[2*i + 1]) / 2.0f;
        detail1[i] = (src[2*i] - src[2*i + 1]) / 2.0f;
    }

    int len2 = HAAR_INPUT_LEN/4;
    float approx2[len2];
    float detail2[len2];
    for (int i = 0; i < len2; i++) {
        approx2[i] = (approx1[2*i] + approx1[2*i + 1]) / 2.0f;
        detail2[i] = (approx1[2*i] - approx1[2*i + 1]) / 2.0f;
    }

    float m2 = mean_arr(approx2, len2);
    feat[0] = m2;
    feat[1] = std_arr(approx2, len2, m2);
    feat[2] = approx2[0];
    feat[3] = approx2[0];
    for (int i = 0; i < len2; i++) {
        if (approx2[i] > feat[2]) feat[2] = approx2[i];
        if (approx2[i] < feat[3]) feat[3] = approx2[i];
    }

    feat[4] = sum_sq(&detail2[0], 2);
    feat[5] = sum_sq(&detail2[2], 2);
    feat[6] = sum_sq(&detail2[4], 2);
    feat[7] = sum_sq(&detail2[6], 2);

    feat[8]  = sum_sq(&detail1[0], 4);
    feat[9]  = sum_sq(&detail1[4], 4);
    feat[10] = sum_sq(&detail1[8], 4);
    feat[11] = sum_sq(&detail1[12], 4);

    float m1 = mean_arr(approx1, 16);
    feat[12] = m1;
    feat[13] = std_arr(approx1, 16, m1);
    feat[14] = approx1[0];
    feat[15] = approx1[0];
    for (int i = 0; i < 16; i++) {
        if (approx1[i] > feat[14]) feat[14] = approx1[i];
        if (approx1[i] < feat[15]) feat[15] = approx1[i];
    }

    for (int i = 0; i < FEATURE_DIM; i++) {
        if (isnan(feat[i]) || isinf(feat[i])) feat[i] = 0.0f;
    }
}

// Centralized CSI-to-features pipeline.
// Uses temporal diff (norm[t] - norm[t-1]) to cancel the static environment
// signature, then applies spatial filtering and Haar DWT on the diff signal.
// Also updates the adaptive baseline via EMA (motion-aware dual-rate).
static void process_frame_to_features(const csi_packet_t *pkt, float feat[FEATURE_DIM]) {
    float norm[VALID_SUBCARRIERS];
    float diff[VALID_SUBCARRIERS];

    // 1. Normalize and compute temporal difference
    for (int i = 0; i < VALID_SUBCARRIERS; i++) {
        if (sys_state.baseline[i] < 0.001f) sys_state.baseline[i] = 1.0f;
        norm[i] = pkt->amp[i] / sys_state.baseline[i];
        diff[i] = sys_state.prev_valid ? (norm[i] - sys_state.prev_norm[i]) : 0.0f;
    }

    // 2. Compute frame RMS energy to decide adaptation rate
    float frame_rms = 0.0f;
    for (int i = 0; i < VALID_SUBCARRIERS; i++) {
        frame_rms += diff[i] * diff[i];
    }
    frame_rms = sqrtf(frame_rms / VALID_SUBCARRIERS);
    sys_state.motion_energy = frame_rms;

    // 2.5 Subcarrier direction consistency (fall: nearly all move same way)
    int n_pos = 0, n_neg = 0;
    for (int i = 0; i < VALID_SUBCARRIERS; i++) {
        if (diff[i] > 0) n_pos++;
        else if (diff[i] < 0) n_neg++;
    }
    sys_state.subcarrier_consistency = (float)(n_pos > n_neg ? n_pos : n_neg) / VALID_SUBCARRIERS;

    // 3. Adaptive baseline EMA (slower when motion is present)
    float alpha = (frame_rms > MOTION_ENERGY_THRESH) ? ADAPTIVE_ALPHA_SLOW : ADAPTIVE_ALPHA;
    for (int i = 0; i < VALID_SUBCARRIERS; i++) {
        sys_state.baseline[i] = (1.0f - alpha) * sys_state.baseline[i] + alpha * pkt->amp[i];
    }

    // 4. Spatial filtering on differential signal
    hampel_filter(diff, VALID_SUBCARRIERS, 3, 2.0f);
    gaussian_filter(diff, VALID_SUBCARRIERS, 1.0f);

    // 5. Haar DWT feature extraction from diff
    dwt_feature_extract(diff, feat);

    // 6. Store current norm for next frame
    memcpy(sys_state.prev_norm, norm, sizeof(float) * VALID_SUBCARRIERS);
    sys_state.prev_valid = true;
}

// ================================
// SPIFFS 存储
// ================================
#define SPIFFS_FEATURE_VERSION 3  // v3 = differential features + sample metadata

static void save_all_seq_to_spiffs_internal(bool mark_pending_upload) {
    if (seq_sample_count > 0 && !sequence_lib) {
        ESP_LOGE(TAG, "Cannot save templates: library is not allocated");
        return;
    }

    FILE* f = fopen(SPIFFS_BASE_PATH "/count.txt", "w");
    if (f) {
        fprintf(f, "%d\n%d", seq_sample_count, SPIFFS_FEATURE_VERSION);
        fclose(f);
    }

    char path[32];
    for (int i = 0; i < seq_sample_count; i++) {
        snprintf(path, sizeof(path), "%s/sample_%d.bin", SPIFFS_BASE_PATH, i);
        f = fopen(path, "wb");
        if (f) {
            fwrite(&sequence_lib[i].label, sizeof(uint8_t), 1, f);
            fwrite(&sequence_lib[i].is_augmented, sizeof(uint8_t), 1, f);
            fwrite(&sequence_lib[i].source_id, sizeof(uint16_t), 1, f);
            fwrite(sequence_lib[i].features, sizeof(float), SEQ_LEN * FEATURE_DIM, f);
            fclose(f);
        } else {
            ESP_LOGE(TAG, "Failed to write %s", path);
        }
    }
    pending_upload = mark_pending_upload;
    save_pending_flag();
    ESP_LOGI(TAG, "Saved %d sequences to SPIFFS%s", seq_sample_count,
             mark_pending_upload ? " (local change)" : " (cloud sync)");
}

void save_all_seq_to_spiffs(void) {
    save_all_seq_to_spiffs_internal(true);
}

static void save_all_seq_to_spiffs_synced(void) {
    save_all_seq_to_spiffs_internal(false);
}

static void clear_local_templates_from_cloud(void) {
    seq_sample_count = 0;
    next_source_id = 1;
    save_all_seq_to_spiffs_synced();
    ESP_LOGI(TAG, "Local templates cleared by cloud state.");
}

static bool serialize_template_range(int start_index, int sample_count, uint8_t **out_buf, int *out_len) {
    if (!out_buf || !out_len) return false;
    *out_buf = NULL;
    *out_len = 0;
    if (sample_count < 0 || start_index < 0 || start_index + sample_count > seq_sample_count) {
        return false;
    }

    int sample_bytes = 2 + (int)sizeof(uint16_t) + SEQ_LEN * FEATURE_DIM * (int)sizeof(float);
    int total = 8 + sample_count * sample_bytes;
    uint8_t *buf = malloc(total);
    if (!buf) {
        ESP_LOGE(TAG, "template serialize: malloc(%d) failed", total);
        return false;
    }

    uint32_t ver = SPIFFS_FEATURE_VERSION;
    uint32_t count = sample_count;
    memcpy(buf, &ver, 4);
    memcpy(buf + 4, &count, 4);
    int off = 8;
    for (int i = start_index; i < start_index + sample_count; i++) {
        buf[off++] = sequence_lib[i].label;
        buf[off++] = sequence_lib[i].is_augmented;
        memcpy(buf + off, &sequence_lib[i].source_id, sizeof(uint16_t));
        off += sizeof(uint16_t);
        memcpy(buf + off, sequence_lib[i].features, SEQ_LEN * FEATURE_DIM * sizeof(float));
        off += SEQ_LEN * FEATURE_DIM * sizeof(float);
    }

    *out_buf = buf;
    *out_len = total;
    return true;
}

static bool post_template_blob(const char *path_suffix, const uint8_t *buf, int len, const char *log_name) {
    if (!path_suffix || !buf || len <= 0) return false;

    char url[128];
    snprintf(url, sizeof(url), "%s/%s", CLOUD_TEMPLATES_URL, path_suffix);

    esp_http_client_config_t config = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = HTTP_TIMEOUT_MS,
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) {
        ESP_LOGE(TAG, "%s: HTTP init failed", log_name);
        return false;
    }
    esp_http_client_set_header(client, "Content-Type", "application/octet-stream");
    esp_http_client_set_header(client, "X-ASDUN-Device-Id", DEVICE_ID);
    if (strlen(DEVICE_TOKEN) > 0)
        esp_http_client_set_header(client, "X-ASDUN-Device-Token", DEVICE_TOKEN);
    esp_http_client_set_post_field(client, (const char *)buf, len);

    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);

    if (err == ESP_OK && status >= 200 && status < 300) {
        ESP_LOGI(TAG, "%s succeeded", log_name);
        return true;
    }
    ESP_LOGW(TAG, "%s failed: err=%s HTTP=%d", log_name, esp_err_to_name(err), status);
    return false;
}

static bool json_get_string_value(const char *json, const char *key, char *out, size_t out_size) {
    if (!json || !key || !out || out_size == 0) return false;
    char pattern[48];
    snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    const char *p = strstr(json, pattern);
    if (!p) return false;
    p = strchr(p + strlen(pattern), ':');
    if (!p) return false;
    p++;
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    if (*p != '"') return false;
    p++;
    size_t i = 0;
    while (*p && *p != '"' && i + 1 < out_size) {
        if (*p == '\\' && p[1]) p++;
        out[i++] = *p++;
    }
    out[i] = '\0';
    return i > 0;
}

static bool post_command_result(const char *command_id, bool ok, const char *message) {
    if (!command_id || !command_id[0]) return false;
    char url[192];
    snprintf(url, sizeof(url), "%s/%s/result", COMMAND_RESULT_URL_BASE, command_id);

    char body[384];
    snprintf(body, sizeof(body),
             "{\"device_id\":\"%s\",\"ok\":%s,\"result\":{\"message\":\"%s\",\"samples\":%d},\"error\":\"%s\"}",
             DEVICE_ID,
             ok ? "true" : "false",
             message ? message : "",
             seq_sample_count,
             ok ? "" : (message ? message : "command failed"));

    esp_http_client_config_t config = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = HTTP_TIMEOUT_MS,
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) return false;
    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "X-ASDUN-Device-Id", DEVICE_ID);
    if (strlen(DEVICE_TOKEN) > 0)
        esp_http_client_set_header(client, "X-ASDUN-Device-Token", DEVICE_TOKEN);
    esp_http_client_set_post_field(client, body, strlen(body));
    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    return err == ESP_OK && status >= 200 && status < 300;
}

static bool start_recording_from_cloud(uint8_t label, char *msg, size_t msg_size) {
    if (is_recording) {
        snprintf(msg, msg_size, "already recording");
        return false;
    }
    if (sys_state.wifi_connected) {
        restore_templates_from_cloud();
    }
    is_recording = true;
    recording_label = label;
    recording_count = 0;
    snprintf(msg, msg_size, "recording action %u started", (unsigned)label);
    ESP_LOGI(TAG, "Cloud command: %s", msg);
    return true;
}

static bool execute_cloud_command(const char *command, char *msg, size_t msg_size) {
    if (!command || !command[0]) {
        snprintf(msg, msg_size, "empty command");
        return false;
    }
    if (strcmp(command, "record_static") == 0) {
        return start_recording_from_cloud(ACTION_STATIC, msg, msg_size);
    }
    if (strcmp(command, "record_walk") == 0) {
        return start_recording_from_cloud(ACTION_WALK, msg, msg_size);
    }
    if (strcmp(command, "record_fall") == 0) {
        return start_recording_from_cloud(ACTION_FALL, msg, msg_size);
    }
    if (strcmp(command, "cloud_sync") == 0) {
        bool ok = sys_state.wifi_connected && restore_templates_from_cloud();
        snprintf(msg, msg_size, ok ? "cloud sync complete, samples=%d" : "cloud sync failed", seq_sample_count);
        return ok;
    }
    if (strcmp(command, "clear_local") == 0) {
        seq_sample_count = 0;
        save_all_seq_to_spiffs_synced();
        pending_upload = false;
        save_pending_flag();
        snprintf(msg, msg_size, "local samples cleared; cloud may restore on next sync");
        return true;
    }
    if (strcmp(command, "sample_info") == 0) {
        int sample_counts[ACTION_NUM];
        int source_counts[ACTION_NUM];
        count_template_stats(sample_counts, source_counts);
        snprintf(msg, msg_size, "samples S=%d W=%d F=%d, sources S=%d W=%d F=%d",
                 sample_counts[ACTION_STATIC], sample_counts[ACTION_WALK], sample_counts[ACTION_FALL],
                 source_counts[ACTION_STATIC], source_counts[ACTION_WALK], source_counts[ACTION_FALL]);
        ESP_LOGI(TAG, "Cloud command sample_info: %s", msg);
        return true;
    }
    snprintf(msg, msg_size, "unknown command: %s", command);
    return false;
}

static void poll_cloud_commands(void) {
    if (!sys_state.wifi_connected) return;

    esp_http_client_config_t config = {
        .url = COMMAND_PENDING_URL,
        .method = HTTP_METHOD_GET,
        .timeout_ms = HTTP_TIMEOUT_MS,
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) return;
    esp_http_client_set_header(client, "X-ASDUN-Device-Id", DEVICE_ID);
    if (strlen(DEVICE_TOKEN) > 0)
        esp_http_client_set_header(client, "X-ASDUN-Device-Token", DEVICE_TOKEN);

    char response[1024] = {0};
    esp_err_t err = esp_http_client_open(client, 0);
    int status = 0;
    int len = 0;
    if (err == ESP_OK) {
        esp_http_client_fetch_headers(client);
        status = esp_http_client_get_status_code(client);
        if (status >= 200 && status < 300) {
            while (len < (int)sizeof(response) - 1) {
                int r = esp_http_client_read(client, response + len, sizeof(response) - 1 - len);
                if (r <= 0) break;
                len += r;
            }
            response[len] = '\0';
        }
        esp_http_client_close(client);
    }
    esp_http_client_cleanup(client);
    if (err != ESP_OK || status < 200 || status >= 300 || len <= 0) return;

    char command_id[80] = {0};
    char command[48] = {0};
    if (!json_get_string_value(response, "command_id", command_id, sizeof(command_id)) ||
        !json_get_string_value(response, "command", command, sizeof(command))) {
        return;
    }

    char msg[192] = {0};
    bool ok = execute_cloud_command(command, msg, sizeof(msg));
    ESP_LOGI(TAG, "Cloud command %s (%s): %s", command_id, command, msg);
    if (!post_command_result(command_id, ok, msg)) {
        ESP_LOGW(TAG, "Cloud command result upload failed: %s", command_id);
    }
}

static bool replace_templates_on_cloud(void) {
    uint8_t *buf = NULL;
    int len = 0;
    if (!serialize_template_range(0, seq_sample_count, &buf, &len)) {
        return false;
    }
    bool ok = post_template_blob("upload", buf, len, "Cloud template full sync");
    free(buf);
    return ok;
}

void load_all_seq_from_spiffs(void) {
    FILE* f = fopen(SPIFFS_BASE_PATH "/count.txt", "r");
    if (!f) {
        seq_sample_count = 0;
    } else {
        int version = 0;
        int stored_count = 0;
        if (fscanf(f, "%d\n%d", &stored_count, &version) < 2) {
            version = 1;
        }
        fclose(f);

        if (version != SPIFFS_FEATURE_VERSION) {
            ESP_LOGW(TAG, "Template version mismatch (v%d vs v%d), clearing.",
                     version, SPIFFS_FEATURE_VERSION);
            stored_count = 0;
            f = fopen(SPIFFS_BASE_PATH "/count.txt", "w");
            if (f) { fprintf(f, "%d\n%d", 0, SPIFFS_FEATURE_VERSION); fclose(f); }
        }

        if (stored_count > MAX_SEQ_SAMPLES) stored_count = MAX_SEQ_SAMPLES;
        if (stored_count < 0) stored_count = 0;

        if (!ensure_sequence_capacity(stored_count)) {
            seq_sample_count = 0;
            ESP_LOGE(TAG, "Not enough RAM to load %d templates", stored_count);
            return;
        }

        for (int i = 0; i < stored_count; i++) {
            char path[32];
            snprintf(path, sizeof(path), "%s/sample_%d.bin", SPIFFS_BASE_PATH, i);
            f = fopen(path, "rb");
            if (f) {
                fread(&sequence_lib[i].label, sizeof(uint8_t), 1, f);
                fread(&sequence_lib[i].is_augmented, sizeof(uint8_t), 1, f);
                fread(&sequence_lib[i].source_id, sizeof(uint16_t), 1, f);
                fread(sequence_lib[i].features, sizeof(float), SEQ_LEN * FEATURE_DIM, f);
                fclose(f);
            }
        }
        seq_sample_count = stored_count;
        next_source_id = 1;
        for (int i = 0; i < seq_sample_count; i++) {
            if (sequence_lib[i].source_id >= next_source_id) {
                next_source_id = sequence_lib[i].source_id + 1;
            }
        }
        ESP_LOGI(TAG, "Loaded %d sequences from SPIFFS", seq_sample_count);
    }

    // If local SPIFFS is empty or corrupt, try restoring from cloud backup
    if (seq_sample_count == 0 && sys_state.wifi_connected) {
        ESP_LOGI(TAG, "SPIFFS empty, attempting cloud restore...");
        if (!restore_templates_from_cloud())
            ESP_LOGW(TAG, "Cloud restore failed. Waiting for user calibration.");
    }
}

// Append newly recorded templates to cloud without overwriting existing cloud samples.
// Format is identical to full upload, but count only covers [start_index, start_index + sample_count).
static bool append_templates_to_cloud(int start_index, int sample_count) {
    if (sample_count <= 0) return true;
    if (start_index < 0 || start_index >= seq_sample_count) return false;
    if (start_index + sample_count > seq_sample_count) {
        sample_count = seq_sample_count - start_index;
    }

    uint8_t *buf = NULL;
    int len = 0;
    if (!serialize_template_range(start_index, sample_count, &buf, &len)) {
        return false;
    }
    bool ok = post_template_blob("append", buf, len, "Cloud template append");
    free(buf);
    return ok;
}

// Restore templates from cloud into SPIFFS. Called when local SPIFFS is empty/corrupt.
static bool restore_templates_from_cloud(void) {
    char url[128];
    snprintf(url, sizeof(url), "%s/%s", CLOUD_TEMPLATES_URL, DEVICE_ID);

    esp_http_client_config_t config = {
        .url = url,
        .method = HTTP_METHOD_GET,
        .timeout_ms = HTTP_TIMEOUT_MS,
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) {
        ESP_LOGE(TAG, "restore: HTTP init failed");
        return false;
    }
    esp_http_client_set_header(client, "X-ASDUN-Device-Id", DEVICE_ID);
    if (strlen(DEVICE_TOKEN) > 0)
        esp_http_client_set_header(client, "X-ASDUN-Device-Token", DEVICE_TOKEN);

    esp_err_t err = esp_http_client_open(client, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "restore: open failed: %s", esp_err_to_name(err));
        esp_http_client_cleanup(client);
        return false;
    }
    int content_len = esp_http_client_fetch_headers(client);
    int status = esp_http_client_get_status_code(client);
    if (content_len <= 0 || status < 200 || status >= 300) {
        ESP_LOGW(TAG, "restore: empty response len=%d status=%d", content_len, status);
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        if (status == 404) {
            clear_local_templates_from_cloud();
            return true;
        }
        return false;
    }

    uint8_t *buf = malloc(content_len);
    if (!buf) {
        ESP_LOGE(TAG, "restore: malloc(%d) failed", content_len);
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        return false;
    }
    int read_len = 0;
    while (read_len < content_len) {
        int chunk = esp_http_client_read(client, (char *)buf + read_len, content_len - read_len);
        if (chunk <= 0) {
            break;
        }
        read_len += chunk;
    }
    esp_http_client_close(client);
    esp_http_client_cleanup(client);

    if (read_len != content_len || read_len < 8) {
        ESP_LOGE(TAG, "restore: read incomplete (%d/%d)", read_len, content_len);
        free(buf);
        return false;
    }

    // Check version marker before restoring
    uint32_t ver;
    memcpy(&ver, buf, 4);
    if (ver != SPIFFS_FEATURE_VERSION) {
        ESP_LOGW(TAG, "restore: cloud version %lu != local %d, rejecting", (unsigned long)ver, SPIFFS_FEATURE_VERSION);
        free(buf);
        return false;
    }

    uint32_t count;
    memcpy(&count, buf + 4, 4);
    if (count > MAX_SEQ_SAMPLES) count = MAX_SEQ_SAMPLES;
    int sample_bytes = 2 + (int)sizeof(uint16_t) + SEQ_LEN * FEATURE_DIM * (int)sizeof(float);
    int expected_len = 8 + (int)count * sample_bytes;
    if (read_len < expected_len) {
        ESP_LOGE(TAG, "restore: template payload incomplete (%d/%d)", read_len, expected_len);
        free(buf);
        return false;
    }
    if (!ensure_sequence_capacity((int)count)) {
        ESP_LOGE(TAG, "restore: not enough RAM for %lu templates", (unsigned long)count);
        free(buf);
        return false;
    }

    int off = 8;
    for (int i = 0; i < (int)count; i++) {
        sequence_lib[i].label = buf[off];
        off++;
        sequence_lib[i].is_augmented = buf[off];
        off++;
        memcpy(&sequence_lib[i].source_id, buf + off, sizeof(uint16_t));
        off += sizeof(uint16_t);
        memcpy(sequence_lib[i].features, buf + off, SEQ_LEN * FEATURE_DIM * sizeof(float));
        off += SEQ_LEN * FEATURE_DIM * sizeof(float);
    }
    seq_sample_count = count;
    next_source_id = 1;
    for (int i = 0; i < seq_sample_count; i++) {
        if (sequence_lib[i].source_id >= next_source_id) {
            next_source_id = sequence_lib[i].source_id + 1;
        }
    }
    free(buf);

    // Persist to SPIFFS so next boot finds them locally. This is not a local upload event.
    save_all_seq_to_spiffs_synced();
    ESP_LOGI(TAG, "Restored %lu templates (v%lu) from cloud", (unsigned long)count, (unsigned long)ver);
    return true;
}

// ---- Pending upload flag (survives reboot via SPIFFS) ----

static void save_pending_flag(void) {
    FILE *f = fopen(SPIFFS_BASE_PATH "/pending.txt", "w");
    if (f) { fprintf(f, "%d", pending_upload ? 1 : 0); fclose(f); }
}

static void load_pending_flag(void) {
    FILE *f = fopen(SPIFFS_BASE_PATH "/pending.txt", "r");
    if (f) {
        int v = 0;
        if (fscanf(f, "%d", &v) == 1) pending_upload = (v != 0);
        fclose(f);
    }
}

// ================================
// DTW 距离计算（多维序列）
// ================================
float dtw_sequence(float seq1[][FEATURE_DIM], int len1,
                   float seq2[][FEATURE_DIM], int len2, int dim) {
    float* cost = (float*)malloc(len1 * len2 * sizeof(float));
    if (!cost) return 1e9f;

    for (int i = 0; i < len1; i++) {
        for (int j = 0; j < len2; j++) {
            float dist = 0;
            for (int k = 0; k < dim; k++) {
                float diff = seq1[i][k] - seq2[j][k];
                dist += diff * diff;
            }
            cost[i * len2 + j] = dist;
        }
    }

    for (int i = 0; i < len1; i++) {
        for (int j = 0; j < len2; j++) {
            if (i == 0 && j == 0) continue;
            float min_prev = 1e9f;
            if (i > 0 && j > 0) min_prev = fminf(min_prev, cost[(i-1)*len2 + (j-1)]);
            if (i > 0) min_prev = fminf(min_prev, cost[(i-1)*len2 + j]);
            if (j > 0) min_prev = fminf(min_prev, cost[i*len2 + (j-1)]);
            cost[i*len2 + j] += min_prev;
        }
    }
    float dtw_dist = sqrtf(cost[len1*len2 - 1]);
    free(cost);
    return dtw_dist;
}

// ================================
// KNN 序列分类
// ================================
uint8_t knn_classify_sequence(float current_seq[][FEATURE_DIM], int len) {
    if (seq_sample_count == 0 || !sequence_lib) {
        sys_state.action_confidence = 1.0f;
        return ACTION_STATIC;
    }

    float source_dists[MAX_SEQ_SAMPLES];
    int source_labs[MAX_SEQ_SAMPLES];
    uint16_t source_ids[MAX_SEQ_SAMPLES];
    int source_count = 0;

    for (int i = 0; i < seq_sample_count; i++) {
        float dist = dtw_sequence(current_seq, len,
                                  sequence_lib[i].features, SEQ_LEN, FEATURE_DIM);
        if (sequence_lib[i].is_augmented) {
            dist *= AUGMENTED_DISTANCE_PENALTY;
        }
        uint16_t sid = sequence_lib[i].source_id ? sequence_lib[i].source_id : (uint16_t)(i + 1);
        int found = -1;
        for (int j = 0; j < source_count; j++) {
            if (source_ids[j] == sid && source_labs[j] == sequence_lib[i].label) {
                found = j;
                break;
            }
        }
        if (found >= 0) {
            if (dist < source_dists[found]) {
                source_dists[found] = dist;
            }
        } else if (source_count < MAX_SEQ_SAMPLES) {
            source_ids[source_count] = sid;
            source_labs[source_count] = sequence_lib[i].label;
            source_dists[source_count] = dist;
            source_count++;
        }
    }

    int idx[MAX_SEQ_SAMPLES];
    for (int i = 0; i < source_count; i++) idx[i] = i;
    for (int i = 0; i < source_count; i++) {
        for (int j = 0; j < source_count - i - 1; j++) {
            if (source_dists[idx[j]] > source_dists[idx[j + 1]]) {
                int t = idx[j]; idx[j] = idx[j + 1]; idx[j + 1] = t;
            }
        }
    }

    int vote[ACTION_NUM] = {0};
    const int vote_count = KNN_K_VALUE < source_count ? KNN_K_VALUE : source_count;
    if (vote_count <= 0) {
        sys_state.action_confidence = 1.0f;
        return ACTION_STATIC;
    }
    for (int i = 0; i < vote_count; i++) {
        vote[source_labs[idx[i]]]++;
    }

    int max = vote[0];
    uint8_t res = 0;
    for (int i = 1; i < ACTION_NUM; i++) {
        if (vote[i] > max) {
            max = vote[i];
            res = i;
        }
    }
    sys_state.action_confidence = vote_count > 0 ? (float)max / vote_count : 0.0f;
    return res;
}

static void count_template_stats(int sample_counts[ACTION_NUM], int source_counts[ACTION_NUM]) {
    memset(sample_counts, 0, sizeof(int) * ACTION_NUM);
    memset(source_counts, 0, sizeof(int) * ACTION_NUM);
    if (!sequence_lib) return;

    uint16_t seen_ids[ACTION_NUM][MAX_SEQ_SAMPLES] = {0};
    int seen_count[ACTION_NUM] = {0};

    for (int i = 0; i < seq_sample_count; i++) {
        int label = sequence_lib[i].label;
        if (label < 0 || label >= ACTION_NUM) continue;
        sample_counts[label]++;

        uint16_t sid = sequence_lib[i].source_id ? sequence_lib[i].source_id : (uint16_t)(i + 1);
        bool seen = false;
        for (int j = 0; j < seen_count[label]; j++) {
            if (seen_ids[label][j] == sid) {
                seen = true;
                break;
            }
        }
        if (!seen && seen_count[label] < MAX_SEQ_SAMPLES) {
            seen_ids[label][seen_count[label]++] = sid;
            source_counts[label]++;
        }
    }
}

// Data augmentation: from one recorded sequence, generate 7 augmented copies
// (noise, amplitude-scaled, time-shifted) to improve KNN robustness with
// few-shot user calibration data. Uses an inline LCG PRNG — no stdlib dependency.
static void augment_and_add_sequence(float src_seq[SEQ_LEN][FEATURE_DIM], uint8_t label) {
    static uint32_t rng = 123456789;
#define AUG_RAND()  ((float)((rng = rng * 1103515245 + 12345) & 0x7FFFFFFF) / 2147483648.0f)
    int samples_to_add = (label == ACTION_STATIC) ? 1 : FALL_SAMPLES_PER_RECORDING;
    uint16_t source_id = next_source_id++;

    // Evict oldest templates of same class if library is full (FIFO per class)
    while (seq_sample_count + samples_to_add > MAX_SEQ_SAMPLES) {
        int found = -1;
        for (int i = 0; i < seq_sample_count; i++) {
            if (sequence_lib[i].label == label) { found = i; break; }
        }
        if (found < 0) break;
        for (int i = found; i < seq_sample_count - 1; i++)
            sequence_lib[i] = sequence_lib[i + 1];
        seq_sample_count--;
    }

    if (!ensure_sequence_capacity(seq_sample_count + samples_to_add)) {
        ESP_LOGE(TAG, "Recording dropped: not enough RAM to grow template library");
        return;
    }

    // 1. Original
    if (seq_sample_count < MAX_SEQ_SAMPLES) {
        memcpy(sequence_lib[seq_sample_count].features, src_seq,
               SEQ_LEN * FEATURE_DIM * sizeof(float));
        sequence_lib[seq_sample_count].label = label;
        sequence_lib[seq_sample_count].is_augmented = 0;
        sequence_lib[seq_sample_count].source_id = source_id;
        seq_sample_count++;
    }

    if (label == ACTION_STATIC) {
        ESP_LOGI(TAG, "Added static sample without augmentation, total samples: %d", seq_sample_count);
        return;
    }

    // 2. Noise-augmented copy (sigma=0.03)
    for (int aug = 0; aug < 1 && seq_sample_count < MAX_SEQ_SAMPLES; aug++) {
        memcpy(sequence_lib[seq_sample_count].features, src_seq,
               SEQ_LEN * FEATURE_DIM * sizeof(float));
        for (int t = 0; t < SEQ_LEN; t++) {
            for (int k = 0; k < FEATURE_DIM; k++) {
                // Box-Muller with sequence points between RNG calls
                float u1 = AUG_RAND();
                float u2 = AUG_RAND();
                float g = sqrtf(-2.0f * logf(u1 + 1e-10f)) * cosf(6.2831853f * u2);
                sequence_lib[seq_sample_count].features[t][k] += 0.03f * g;
            }
        }
        sequence_lib[seq_sample_count].label = label;
        sequence_lib[seq_sample_count].is_augmented = 1;
        sequence_lib[seq_sample_count].source_id = source_id;
        seq_sample_count++;
    }

    // 3. Amplitude-scaled copy
    const float scales[] = {1.15f};
    for (int a = 0; a < 1 && seq_sample_count < MAX_SEQ_SAMPLES; a++) {
        memcpy(sequence_lib[seq_sample_count].features, src_seq,
               SEQ_LEN * FEATURE_DIM * sizeof(float));
        for (int t = 0; t < SEQ_LEN; t++) {
            for (int k = 0; k < FEATURE_DIM; k++) {
                sequence_lib[seq_sample_count].features[t][k] *= scales[a];
            }
        }
        sequence_lib[seq_sample_count].label = label;
        sequence_lib[seq_sample_count].is_augmented = 1;
        sequence_lib[seq_sample_count].source_id = source_id;
        seq_sample_count++;
    }

    // 4. Time-shifted copy (+1 frame), pad tail with last frame
    for (int s = 1; s <= 1 && seq_sample_count < MAX_SEQ_SAMPLES; s++) {
        memcpy(sequence_lib[seq_sample_count].features, src_seq + s,
               (SEQ_LEN - s) * FEATURE_DIM * sizeof(float));
        for (int t = SEQ_LEN - s; t < SEQ_LEN; t++) {
            memcpy(sequence_lib[seq_sample_count].features[t],
                   src_seq[SEQ_LEN - 1], FEATURE_DIM * sizeof(float));
        }
        sequence_lib[seq_sample_count].label = label;
        sequence_lib[seq_sample_count].is_augmented = 1;
        sequence_lib[seq_sample_count].source_id = source_id;
        seq_sample_count++;
    }

#undef AUG_RAND
    ESP_LOGI(TAG, "Augmented class %d: +3 copies, total samples: %d", label, seq_sample_count);
}

static bool post_fall_status(uint8_t action, float confidence) {
    const bool fall_detected = action == ACTION_FALL;
    const char *action_name = fall_detected ? "Fall" : "Normal";

    const int64_t ts_ms = current_epoch_ms();
    char body[512];
    if (ts_ms > 0) {
        snprintf(
            body,
            sizeof(body),
            "{\"device_id\":\"%s\",\"role\":\"wifi_fall_rx\",\"display_name\":\"WiFi Fall RX\","
            "\"online\":true,\"merge_status\":true,\"ts_ms\":%lld,"
            "\"status\":{\"wifi_fall_detected\":%s,\"fall_detected\":%s,"
            "\"fall_status\":\"%s\",\"action\":\"%s\",\"action_confidence\":%.0f}}",
            DEVICE_ID,
            (long long)ts_ms,
            fall_detected ? "true" : "false",
            fall_detected ? "true" : "false",
            fall_detected ? "fall" : "normal",
            action_name,
            confidence * 100.0f);
    } else {
        snprintf(
            body,
            sizeof(body),
            "{\"device_id\":\"%s\",\"role\":\"wifi_fall_rx\",\"display_name\":\"WiFi Fall RX\","
            "\"online\":true,\"merge_status\":true,"
            "\"status\":{\"wifi_fall_detected\":%s,\"fall_detected\":%s,"
            "\"fall_status\":\"%s\",\"action\":\"%s\",\"action_confidence\":%.0f}}",
            DEVICE_ID,
            fall_detected ? "true" : "false",
            fall_detected ? "true" : "false",
            fall_detected ? "fall" : "normal",
            action_name,
            confidence * 100.0f);
    }

    esp_http_client_config_t config = {
        .url = PLATFORM_STATUS_URL,
        .method = HTTP_METHOD_POST,
        .timeout_ms = HTTP_TIMEOUT_MS,
    };

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) {
        ESP_LOGE(TAG, "fall status HTTP client init failed");
        return false;
    }

    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "X-ASDUN-Device-Id", DEVICE_ID);
    if (strlen(DEVICE_TOKEN) > 0) {
        esp_http_client_set_header(client, "X-ASDUN-Device-Token", DEVICE_TOKEN);
    }
    esp_http_client_set_post_field(client, body, strlen(body));

    esp_err_t err = esp_http_client_perform(client);
    int status_code = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);

    if (err == ESP_OK && status_code >= 200 && status_code < 300) {
        ESP_LOGI(TAG, "fall status uploaded: %s HTTP %d", action_name, status_code);
        return true;
    }

    ESP_LOGW(TAG, "fall status upload failed: err=%s HTTP=%d", esp_err_to_name(err), status_code);
    return false;
}

static bool enqueue_fall_status(uint8_t action, float confidence) {
    if (!status_report_queue) {
        return false;
    }
    status_report_t report = {
        .action = action,
        .confidence = confidence,
    };
    if (xQueueSend(status_report_queue, &report, 0) == pdTRUE) {
        return true;
    }
    ESP_LOGW(TAG, "fall status queue full, dropping stale report");
    return false;
}

static void status_report_task(void *arg) {
    (void)arg;
    status_report_t report;
    while (1) {
        if (xQueueReceive(status_report_queue, &report, portMAX_DELAY) == pdTRUE) {
            post_fall_status(report.action, report.confidence);
        }
    }
}

static bool send_knn_sequence_json(int index) {
    if (!sequence_lib || index < 0 || index >= seq_sample_count) {
        ESP_LOGW(TAG, "Invalid KNN sample index %d, valid range: 0~%d",
                 index, seq_sample_count > 0 ? seq_sample_count - 1 : 0);
        return false;
    }

    const int json_cap = 20000;
    char *json = malloc(json_cap);
    if (!json) {
        ESP_LOGE(TAG, "KNN sequence JSON malloc failed, free heap=%u",
                 (unsigned)esp_get_free_heap_size());
        return false;
    }

    sequence_sample_t *sample = &sequence_lib[index];
    int off = 0;
    off += snprintf(json + off, json_cap - off,
                    "{\"type\":\"knn_sequence\",\"index\":%d,\"label\":%u,"
                    "\"augmented\":%u,\"source_id\":%u,\"seq_len\":%d,"
                    "\"feature_dim\":%d,\"features\":[",
                    index, sample->label, sample->is_augmented,
                    sample->source_id, SEQ_LEN, FEATURE_DIM);

    for (int t = 0; t < SEQ_LEN && off < json_cap; t++) {
        off += snprintf(json + off, json_cap - off, "[");
        for (int k = 0; k < FEATURE_DIM && off < json_cap; k++) {
            float val = sample->features[t][k];
            if (isnan(val) || isinf(val)) val = 0.0f;
            off += snprintf(json + off, json_cap - off, "%.6f", val);
            if (k < FEATURE_DIM - 1) {
                off += snprintf(json + off, json_cap - off, ",");
            }
        }
        off += snprintf(json + off, json_cap - off, "]");
        if (t < SEQ_LEN - 1) {
            off += snprintf(json + off, json_cap - off, ",");
        }
    }
    off += snprintf(json + off, json_cap - off, "]}");

    if (off >= json_cap) {
        ESP_LOGE(TAG, "KNN sequence JSON too large, index=%d", index);
        free(json);
        return false;
    }

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "KNN sequence socket failed, errno=%d", errno);
        free(json);
        return false;
    }

    int broadcast = 1;
    setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof(broadcast));
    struct sockaddr_in dest = {
        .sin_family = AF_INET,
        .sin_port = htons(9999),
        .sin_addr.s_addr = inet_addr("255.255.255.255")
    };

    int sent = sendto(sock, json, strlen(json), 0, (struct sockaddr *)&dest, sizeof(dest));
    close(sock);
    free(json);

    if (sent < 0) {
        ESP_LOGE(TAG, "KNN sequence send failed, errno=%d", errno);
        return false;
    }

    ESP_LOGI(TAG, "KNN sequence sample %d sent to UDP 9999: label=%u augmented=%u source=%u bytes=%d",
             index, sample->label, sample->is_augmented, sample->source_id, sent);
    return true;
}

// ================================
// 主处理任务
// ================================
void csi_task(void *arg) {
    csi_packet_t pkt;
    int buf_idx = 0;

    int trigger_sock = -1;
    uint32_t last_trigger = 0;

    int update_sock = -1;
    uint8_t last_reported_action = 255;
    uint32_t last_fall_report_ms = 0;
    uint32_t last_report_attempt_ms = 0;
    uint32_t last_result_log_ms = 0;
    uint32_t last_fall_verify_log_ms = 0;
    uint32_t last_fall_event_ms = 0;
    uint32_t fall_display_until_ms = 0;
    float fall_display_confidence = 0.0f;
    uint32_t processed_frames = 0;
    static float me_history[FALL_ENERGY_FRAMES];
    static float papr_history[FALL_ENERGY_FRAMES];
    static float cons_history[FALL_ENERGY_FRAMES];
    static int me_idx = 0;

    while (1) {
        // -------- 主动发包，保证 CSI 流量 --------
        uint32_t now = esp_timer_get_time() / 1000;

        // -------- 开机云端初始化（仅执行一次，在csi_task上下文而非事件回调）--------
        if (now - last_trigger > 20) {
            if (trigger_sock < 0) {
                trigger_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
            }
            if (trigger_sock >= 0) {
                struct sockaddr_in dest = {
                    .sin_family = AF_INET,
                    .sin_port = htons(9),
                    .sin_addr.s_addr = inet_addr("192.168.4.1")
                };
                uint8_t dummy = 0;
                sendto(trigger_sock, &dummy, 1, 0, (struct sockaddr*)&dest, sizeof(dest));
                last_trigger = now;
            }
        }

        // -------- 云端模板同步（云端为准）--------
        {
            static uint32_t last_template_sync_ms = 0;
            if (sys_state.wifi_connected && now - last_template_sync_ms > CLOUD_TEMPLATE_SYNC_INTERVAL_MS) {
                last_template_sync_ms = now;
                ESP_LOGI(TAG, "Polling cloud templates...");
                restore_templates_from_cloud();
            }
        }

        // -------- 网页控制台命令轮询 --------
        {
            static uint32_t last_command_poll_ms = 0;
            if (sys_state.wifi_connected && now - last_command_poll_ms > COMMAND_POLL_INTERVAL_MS) {
                last_command_poll_ms = now;
                poll_cloud_commands();
            }
        }

        // -------- 检查远程更新命令 --------
        if (update_sock < 0) {
            update_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
            if (update_sock >= 0) {
                struct sockaddr_in addr = {
                    .sin_family = AF_INET,
                    .sin_port = htons(UPDATE_PORT),
                    .sin_addr.s_addr = htonl(INADDR_ANY)
                };
                if (bind(update_sock, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
                    ESP_LOGE(TAG, "Update socket bind failed, errno: %d", errno);
                    close(update_sock);
                    update_sock = -1;
                } else {
                    ESP_LOGI(TAG, "Update socket bound to port %d", UPDATE_PORT);
                    fcntl(update_sock, F_SETFL, O_NONBLOCK);
                }
            }
        }

        if (update_sock >= 0) {
            char cmd_buf[64];
            struct sockaddr_in cmd_from = {0};
            socklen_t cmd_from_len = sizeof(cmd_from);
            int len = recvfrom(update_sock, cmd_buf, sizeof(cmd_buf)-1, 0,
                               (struct sockaddr *)&cmd_from, &cmd_from_len);
            if (len > 0) {
                cmd_buf[len] = 0;
                ESP_LOGI(TAG, "Received UDP command: %s", cmd_buf);
                if (strncmp(cmd_buf, "CMD:", 4) == 0) {
                    int cmd_num = atoi(cmd_buf + 4);

                    // CMD:0/1/2 — all append mode: each recording adds 8 augmented copies.
                    // No overwrite; recording same action multiple times accumulates variants.
                    if (cmd_num >= 0 && cmd_num <= 2 && !is_recording) {
                        if (sys_state.wifi_connected) {
                            restore_templates_from_cloud();
                        }
                        is_recording = true;
                        recording_label = cmd_num;
                        recording_count = 0;
                        ESP_LOGI(TAG, "Recording for action %d (append, total now: %d)...",
                                 cmd_num, seq_sample_count);
                    }
                    // 从云端恢复模板到 SPIFFS
                    else if (cmd_num == 3) {
                        ESP_LOGI(TAG, "Manual cloud restore requested...");
                        if (sys_state.wifi_connected) {
                            if (restore_templates_from_cloud())
                                ESP_LOGI(TAG, "Cloud restore complete. %d samples loaded.", seq_sample_count);
                            else
                                ESP_LOGW(TAG, "Cloud restore failed.");
                        } else {
                            ESP_LOGW(TAG, "WiFi not connected, cannot restore from cloud.");
                        }
                    }
                    // 发送 PCA 可视化数据（序列的平均特征）
                    else if (cmd_num == 4) {
                        ESP_LOGI(TAG, "Sending %d samples (avg) via UDP JSON...", seq_sample_count);
                        int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
                        if (sock >= 0) {
                            int broadcast = 1;
                            setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof(broadcast));
                            struct sockaddr_in dest = {
                                .sin_family = AF_INET,
                                .sin_port = htons(9999),
                                .sin_addr.s_addr = inet_addr("255.255.255.255")
                            };

                            int json_cap = 512 + seq_sample_count * (FEATURE_DIM * 18 + 40);
                            if (json_cap < 1024) json_cap = 1024;
                            if (json_cap > 60000) json_cap = 60000;
                            char *json = malloc(json_cap);
                            if (!json) {
                                ESP_LOGE(TAG, "JSON malloc failed, cap=%d free heap=%u",
                                         json_cap, (unsigned)esp_get_free_heap_size());
                                close(sock);
                                continue;
                            }

                            int off = 0;
#define JSON_APPEND(...) do { \
                                if (off < json_cap) { \
                                    off += snprintf(json + off, json_cap - off, __VA_ARGS__); \
                                } \
                            } while (0)

                            JSON_APPEND("{\"count\":%d,\"indices\":[", seq_sample_count);
                            for (int i = 0; i < seq_sample_count; i++) {
                                JSON_APPEND("%d%s", i, i < seq_sample_count - 1 ? "," : "");
                            }
                            JSON_APPEND("],\"labels\":[");
                            for (int i = 0; i < seq_sample_count; i++) {
                                JSON_APPEND("%d%s", sequence_lib[i].label, i < seq_sample_count - 1 ? "," : "");
                            }
                            JSON_APPEND("],\"samples\":[");
                            for (int i = 0; i < seq_sample_count; i++) {
                                float avg[FEATURE_DIM] = {0};
                                for (int t = 0; t < SEQ_LEN; t++)
                                    for (int j = 0; j < FEATURE_DIM; j++)
                                        avg[j] += sequence_lib[i].features[t][j];
                                for (int j = 0; j < FEATURE_DIM; j++)
                                    avg[j] /= SEQ_LEN;

                                JSON_APPEND("[");
                                for (int j = 0; j < FEATURE_DIM; j++) {
                                    float val = avg[j];
                                    if (isnan(val) || isinf(val)) val = 0.0f;
                                    JSON_APPEND("%.4f%s", val, j < FEATURE_DIM - 1 ? "," : "");
                                }
                                JSON_APPEND("]%s", i < seq_sample_count - 1 ? "," : "");
                            }
                            JSON_APPEND("]}");
#undef JSON_APPEND

                            if (off >= json_cap) {
                                ESP_LOGE(TAG, "CMD:4 JSON too large: need=%d cap=%d samples=%d",
                                         off, json_cap, seq_sample_count);
                                free(json);
                                close(sock);
                                continue;
                            }

                            if (cmd_from.sin_addr.s_addr != 0) {
                                dest.sin_addr = cmd_from.sin_addr;
                                ESP_LOGI(TAG, "CMD:4 reply target %s:9999 bytes=%d",
                                         inet_ntoa(dest.sin_addr), off);
                            }

                            int sent = sendto(sock, json, off, 0, (struct sockaddr *)&dest, sizeof(dest));
                            if (sent < 0) {
                                ESP_LOGE(TAG, "CMD:4 JSON send failed, errno=%d bytes=%d", errno, off);
                            } else {
                                ESP_LOGI(TAG, "JSON sent to port 9999, bytes=%d.", sent);
                            }
                            free(json);
                            close(sock);
                        }
                    }
                    // 全清
                    else if (cmd_num == 5) {
                        seq_sample_count = 0;
                        save_all_seq_to_spiffs_synced();
                        pending_upload = false;
                        save_pending_flag();
                        ESP_LOGI(TAG, "Local sample library cleared. Cloud will restore it on next sync.");
                    }
                    // 按标签批量删除
                    else if (cmd_num >= 6 && cmd_num <= 8) {
                        int target = cmd_num - 6;
                        int new_count = 0;
                        for (int i = 0; i < seq_sample_count; i++) {
                            if (sequence_lib[i].label != target)
                                sequence_lib[new_count++] = sequence_lib[i];
                        }
                        int removed = seq_sample_count - new_count;
                        seq_sample_count = new_count;
                        save_all_seq_to_spiffs_synced();
                        ESP_LOGI(TAG, "Removed %d samples of label %d, remaining %d", removed, target, seq_sample_count);
                    }
                    // 删除最后一个
                    else if (cmd_num == 9) {
                        if (seq_sample_count > 0) {
                            seq_sample_count--;
                            save_all_seq_to_spiffs_synced();
                            ESP_LOGI(TAG, "Last sample removed, total now %d", seq_sample_count);
                        }
                    }
                    // 按索引删除
                    else if (cmd_num == 10) {
                        char *colon = strchr(cmd_buf + 4, ':');
                        if (colon) {
                            int index = atoi(colon + 1);
                            if (index >= 0 && index < seq_sample_count) {
                                for (int i = index; i < seq_sample_count - 1; i++)
                                    sequence_lib[i] = sequence_lib[i + 1];
                                seq_sample_count--;
                                save_all_seq_to_spiffs_synced();
                                ESP_LOGI(TAG, "Deleted sample at index %d, remaining %d", index, seq_sample_count);
                            }
                        }
                    }
                    else if (cmd_num == 11) {
                        ESP_LOGI(TAG, "Starting leave-one-out cross-validation...");
                        int correct = 0;
                        int total = seq_sample_count;
                        int confusion[ACTION_NUM][ACTION_NUM] = {0};

                        for (int test_idx = 0; test_idx < total; test_idx++) {
                        // 临时隐藏测试样本
                        sequence_sample_t test_sample = sequence_lib[test_idx];
                        for (int i = test_idx; i < total - 1; i++) {
                            sequence_lib[i] = sequence_lib[i + 1];
                        }
                        seq_sample_count--;

                        // 对测试样本进行预测
                        uint8_t predicted = knn_classify_sequence(test_sample.features, SEQ_LEN);

                        // 恢复样本库
                        for (int i = total - 1; i > test_idx; i--) {
                            sequence_lib[i] = sequence_lib[i - 1];
                        }
                        sequence_lib[test_idx] = test_sample;
                        seq_sample_count = total;

                        // 统计
                        uint8_t true_label = test_sample.label;
                        confusion[true_label][predicted]++;
                        if (predicted == true_label) correct++;
                        }

                        float accuracy = (float)correct / total * 100;
                        ESP_LOGI(TAG, "Accuracy: %.1f%% (%d/%d)", accuracy, correct, total);
                        ESP_LOGI(TAG, "Confusion matrix (row=true, col=pred):");
                        ESP_LOGI(TAG, "       S  W  F");
                        const char *lbl = "SWF";
                        for (int i = 0; i < ACTION_NUM; i++) {
                            ESP_LOGI(TAG, "   %c: %2d %2d %2d", lbl[i], confusion[i][0], confusion[i][1], confusion[i][2]);
                        }
                    }
                    // User calibration guide
                    else if (cmd_num == 12) {
                        int sample_counts[ACTION_NUM];
                        int source_counts[ACTION_NUM];
                        count_template_stats(sample_counts, source_counts);
                        ESP_LOGI(TAG, "=== User Calibration Guide ===");
                        ESP_LOGI(TAG, "Current mode: static vs fall. Do not record walk unless needed later.");
                        ESP_LOGI(TAG, "Recommended sources: CMD:0 static 12~18 times, CMD:2 fall 8~12 times.");
                        ESP_LOGI(TAG, "Fall detection is disabled until fall sources >= %d.", MIN_FALL_SOURCES_FOR_DETECT);
                        ESP_LOGI(TAG, "KNN votes by source_id, not by augmented sample count. K=%d.", KNN_K_VALUE);
                        ESP_LOGI(TAG, "Samples: static=%d walk=%d fall=%d, Sources: static=%d walk=%d fall=%d",
                                 sample_counts[ACTION_STATIC], sample_counts[ACTION_WALK], sample_counts[ACTION_FALL],
                                 source_counts[ACTION_STATIC], source_counts[ACTION_WALK], source_counts[ACTION_FALL]);
                        ESP_LOGI(TAG, "CMD:0 adds 1 original; CMD:2 adds 1 original + 3 augmented. Max %d samples.", MAX_SEQ_SAMPLES);
                        ESP_LOGI(TAG, "CMD:13:index exports one real KNN sequence (30x16) to UDP 9999.");
                        ESP_LOGI(TAG, "Current samples: %d", seq_sample_count);
                    }
                    else if (cmd_num == 13) {
                        char *colon = strchr(cmd_buf + 4, ':');
                        if (!colon) {
                            ESP_LOGI(TAG, "Use CMD:13:INDEX to export one KNN sequence. Current samples: %d",
                                     seq_sample_count);
                        } else {
                            int index = atoi(colon + 1);
                            send_knn_sequence_json(index);
                        }
                    }
                }
            } else if (len < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
                ESP_LOGW(TAG, "recvfrom error: %d", errno);
            }
        }

        // -------- 等待 CSI 就绪 --------
        if (!sys_state.csi_running) {
            static uint32_t last_wait_csi_log_ms = 0;
            uint32_t wait_now = esp_timer_get_time() / 1000;
            if (wait_now - last_wait_csi_log_ms > 2000) {
                ESP_LOGI(TAG, "Waiting for CSI start...");
                last_wait_csi_log_ms = wait_now;
            }
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        if (xQueueReceive(csi_queue, &pkt, pdMS_TO_TICKS(100)) != pdTRUE) {
            static uint32_t last_no_pkt_log_ms = 0;
            uint32_t no_pkt_now = esp_timer_get_time() / 1000;
            if (no_pkt_now - last_no_pkt_log_ms > 2000) {
                ESP_LOGW(TAG, "CSI running but no packets received from queue");
                last_no_pkt_log_ms = no_pkt_now;
            }
            continue;
        }

        // -------- 录制模式 --------
        if (is_recording) {
            float feat[FEATURE_DIM];
            process_frame_to_features(&pkt, feat);
            for (int k = 0; k < FEATURE_DIM; k++) {
                recording_seq[recording_count][k] = feat[k];
            }
            recording_count++;

            if (recording_count >= SEQ_LEN) {
                augment_and_add_sequence(recording_seq, recording_label);
                uint16_t new_source_id = (uint16_t)(next_source_id - 1);
                int append_start = -1;
                int added_count = 0;
                for (int i = 0; i < seq_sample_count; i++) {
                    if (sequence_lib[i].source_id == new_source_id) {
                        if (append_start < 0) append_start = i;
                        added_count++;
                    }
                }
                save_all_seq_to_spiffs_synced();
                if (append_start >= 0 && added_count > 0) {
                    if (append_templates_to_cloud(append_start, added_count)) {
                        // Re-send the current full local library after append so cloud stays
                        // byte-for-byte identical even when local FIFO eviction happened.
                        replace_templates_on_cloud();
                    }
                }
                ESP_LOGI(TAG, "Recorded + augmented class %d, total samples: %d",
                         recording_label, seq_sample_count);
                is_recording = false;
            }
            continue;
        }

        // -------- 基线校准 --------
        if (!sys_state.baseline_ready) {
            memcpy(csi_buffer[buf_idx], pkt.amp, VALID_SUBCARRIERS * sizeof(float));
            buf_idx++;
            if (buf_idx % 20 == 0) {
                ESP_LOGI(TAG, "Baseline collecting: %d/%d", buf_idx, BASELINE_SAMPLES);
            }
            if (buf_idx >= BASELINE_SAMPLES) {
                for (int i = 0; i < VALID_SUBCARRIERS; i++) {
                    sys_state.baseline[i] = 0;
                    for (int j = 0; j < BASELINE_SAMPLES; j++) {
                        sys_state.baseline[i] += csi_buffer[j][i];
                    }
                    sys_state.baseline[i] /= BASELINE_SAMPLES;
                }
                sys_state.baseline_ready = true;
                // Initialize prev_norm so first temporal diff starts near zero
                for (int i = 0; i < VALID_SUBCARRIERS; i++) {
                    sys_state.prev_norm[i] = 1.0f;
                }
                sys_state.prev_valid = true;
                ESP_LOGI(TAG, "Baseline calibrated, adaptive EMA active (alpha=%.4f)", ADAPTIVE_ALPHA);
            }
            continue;
        }

        // -------- 差分特征 + 序列识别 --------
        float feat[FEATURE_DIM];
        process_frame_to_features(&pkt, feat);

        float detail_max = 0.0f;
        float detail_sum = 0.0f;
        for (int k = 4; k <= 11; k++) {
            if (feat[k] > detail_max) detail_max = feat[k];
            detail_sum += feat[k];
        }
        float detail_mean = detail_sum / 8.0f;
        float frame_papr = detail_mean > 1e-9f ? detail_max / detail_mean : 0.0f;

        // 存入历史环形缓冲区
        if (history_len < SEQ_WINDOW) {
            memcpy(history_seq[history_len], feat, FEATURE_DIM * sizeof(float));
            history_len++;
        } else {
            memcpy(history_seq[history_idx], feat, FEATURE_DIM * sizeof(float));
            history_idx = (history_idx + 1) % SEQ_WINDOW;
        }

        // Track recent motion energy for fall decay check
        me_history[me_idx] = sys_state.motion_energy;
        papr_history[me_idx] = frame_papr;
        cons_history[me_idx] = sys_state.subcarrier_consistency;
        me_idx = (me_idx + 1) % FALL_ENERGY_FRAMES;

        processed_frames++;
        if (processed_frames % CLASSIFY_INTERVAL_FRAMES == 0 && history_len >= SEQ_WINDOW) {
            // Energy gate: skip DTW when window energy is near-zero (definitely static)
            float total_energy = 0;
            for (int i = 0; i < SEQ_WINDOW; i++) {
                for (int k = 0; k < FEATURE_DIM; k++) {
                    int pos = (history_idx + i) % SEQ_WINDOW;
                    total_energy += history_seq[pos][k] * history_seq[pos][k];
                }
            }
            total_energy = sqrtf(total_energy / (SEQ_WINDOW * FEATURE_DIM));

            uint8_t action;
            if (total_energy < DIFF_ENERGY_GATE && seq_sample_count > 0) {
                action = ACTION_STATIC;
                sys_state.action_confidence = 0.9f;
            } else {
                float cur_seq[SEQ_WINDOW][FEATURE_DIM];
                for (int i = 0; i < SEQ_WINDOW; i++) {
                    int pos = (history_idx + i) % SEQ_WINDOW;
                    memcpy(cur_seq[i], history_seq[pos], FEATURE_DIM * sizeof(float));
                }
                action = knn_classify_sequence(cur_seq, SEQ_WINDOW);
            }

            const char *act_names[] = {"Static", "Walk", "Fall"};

            // ---- Fall secondary verification: three physics checks at impact ----
            if (0) {
                // 1. Detail-energy PAPR (feat[4..11]): fall impact → sharp spatial pulse
                float d_max = 0, d_sum = 0;
                for (int k = 4; k <= 11; k++) {
                    if (feat[k] > d_max) d_max = feat[k];
                    d_sum += feat[k];
                }
                float d_mean = d_sum / 8.0f;
                float papr = d_mean > 1e-9f ? d_max / d_mean : 0;
                bool papr_ok = papr >= FALL_PAPR_THRESH;

                // 2. Subcarrier consistency: body drop → most subcarriers shift together
                float cons = sys_state.subcarrier_consistency;
                bool cons_ok = cons >= FALL_CONSISTENCY_THRESH;

                // 3. Energy decay: peak in recent history >> current (now still)
                float me_peak = 0;
                for (int m = 0; m < FALL_ENERGY_FRAMES; m++) {
                    if (me_history[m] > me_peak) me_peak = me_history[m];
                }
                bool decay_ok = (sys_state.motion_energy < MOTION_ENERGY_THRESH)
                             && (me_peak > MOTION_ENERGY_THRESH * FALL_DECAY_RATIO);

                int passed = papr_ok + cons_ok + decay_ok;
                if (passed < 2) {
                    action = ACTION_STATIC;
                    sys_state.action_confidence = 0.3f;
                }
                uint32_t verify_now = esp_timer_get_time() / 1000;
                if (action == ACTION_FALL ||
                    verify_now - last_fall_verify_log_ms >= RESULT_LOG_INTERVAL_MS) {
                    ESP_LOGI(TAG, "Fall-verify PAPR=%.1f(%c) Cons=%.2f(%c) Decay=%.4f/%.4f(%c) -> %s",
                             papr, papr_ok ? 'Y':'N',
                             cons, cons_ok ? 'Y':'N',
                             me_peak, sys_state.motion_energy, decay_ok ? 'Y':'N',
                             action == ACTION_FALL ? "FALL" : "reject");
                    last_fall_verify_log_ms = verify_now;
                }
            }

            // ---- Fall event detection: impact peak + quick decay can trigger fall
            // even when the DTW window is diluted by the static frames after impact.
            uint8_t knn_action = action;
            bool knn_fall = knn_action == ACTION_FALL;
            float event_me_peak = 0.0f;
            float event_papr_peak = 0.0f;
            float event_cons_peak = 0.0f;
            for (int m = 0; m < FALL_ENERGY_FRAMES; m++) {
                if (me_history[m] > event_me_peak) event_me_peak = me_history[m];
                if (papr_history[m] > event_papr_peak) event_papr_peak = papr_history[m];
                if (cons_history[m] > event_cons_peak) event_cons_peak = cons_history[m];
            }

            bool impact_energy_ok = event_me_peak >= FALL_IMPACT_ENERGY_THRESH;
            bool event_decay_ok = sys_state.motion_energy <= event_me_peak * FALL_DECAY_FACTOR;
            bool event_papr_ok = event_papr_peak >= FALL_PAPR_THRESH;
            bool event_cons_ok = event_cons_peak >= FALL_CONSISTENCY_THRESH;
            int sample_counts[ACTION_NUM];
            int source_counts[ACTION_NUM];
            count_template_stats(sample_counts, source_counts);
            bool fall_templates_ready = source_counts[ACTION_FALL] >= MIN_FALL_SOURCES_FOR_DETECT;
            bool window_energy_ok = total_energy >= FALL_WINDOW_ENERGY_THRESH;
            bool impact_fall = fall_templates_ready && window_energy_ok && impact_energy_ok && event_decay_ok && event_papr_ok && event_cons_ok;

            bool knn_fall_ok = fall_templates_ready && window_energy_ok && knn_fall && impact_energy_ok && (event_papr_ok || event_cons_ok);
            if (knn_fall_ok || impact_fall) {
                action = ACTION_FALL;
                if (impact_fall && sys_state.action_confidence < 0.75f) {
                    sys_state.action_confidence = 0.75f;
                }
            } else {
                action = fall_templates_ready ? knn_action : ACTION_STATIC;
                if (!fall_templates_ready) {
                    sys_state.action_confidence = 1.0f;
                }
            }

            uint32_t verify_now = esp_timer_get_time() / 1000;
            bool fall_event_accepted = false;
            if (action == ACTION_FALL) {
                bool cooldown_ok = (last_fall_event_ms == 0) ||
                                   (verify_now - last_fall_event_ms >= FALL_EVENT_COOLDOWN_MS);
                if (cooldown_ok) {
                    last_fall_event_ms = verify_now;
                    fall_event_accepted = true;
                } else {
                    action = ACTION_STATIC;
                    sys_state.action_confidence = 0.9f;
                }
            }

            if (action == ACTION_FALL ||
                verify_now - last_fall_verify_log_ms >= RESULT_LOG_INTERVAL_MS) {
                ESP_LOGI(TAG, "Fall-event Ready=%c(src=%d) KNN=%s(%c) Impact=%c Win=%.4f(%c) E=%.4f/%.4f(%c) PAPR=%.1f(%c) Cons=%.2f(%c) Cool=%c -> %s",
                         fall_templates_ready ? 'Y':'N',
                         source_counts[ACTION_FALL],
                         act_names[knn_action],
                         knn_fall_ok ? 'Y':'N',
                         impact_fall ? 'Y':'N',
                         total_energy, window_energy_ok ? 'Y':'N',
                         event_me_peak, sys_state.motion_energy, event_decay_ok ? 'Y':'N',
                         event_papr_peak, event_papr_ok ? 'Y':'N',
                         event_cons_peak, event_cons_ok ? 'Y':'N',
                         fall_event_accepted ? 'Y':'N',
                         action == ACTION_FALL ? "FALL" : "normal");
                last_fall_verify_log_ms = verify_now;
            }

            uint32_t result_now = esp_timer_get_time() / 1000;
            if (action == ACTION_FALL) {
                fall_display_until_ms = result_now + FALL_DISPLAY_HOLD_MS;
                fall_display_confidence = sys_state.action_confidence;
            }

            uint8_t display_action = action;
            float display_confidence = sys_state.action_confidence;
            bool display_held = false;
            if (result_now < fall_display_until_ms) {
                display_action = ACTION_FALL;
                display_confidence = fall_display_confidence;
                display_held = true;
            }

            if (result_now - last_result_log_ms >= RESULT_LOG_INTERVAL_MS) {
                ESP_LOGW(TAG, "[%s%s] confidence: %.0f%% energy: %.4f raw=%s",
                         act_names[display_action],
                         display_held ? " HOLD" : "",
                         display_confidence * 100,
                         total_energy,
                         act_names[action]);
                last_result_log_ms = result_now;
            }
            uint8_t report_action = action == ACTION_FALL ? ACTION_FALL : ACTION_STATIC;
            uint32_t report_now = esp_timer_get_time() / 1000;
            bool should_report = (report_action != last_reported_action) ||
                                 (report_action == ACTION_FALL && report_now - last_fall_report_ms >= FALL_REPORT_MIN_INTERVAL_MS);
            bool retry_allowed = report_now - last_report_attempt_ms >= FALL_REPORT_RETRY_INTERVAL_MS;
            if (should_report && (report_action == ACTION_FALL || retry_allowed || report_action != last_reported_action)) {
                last_report_attempt_ms = report_now;
                if (enqueue_fall_status(report_action, sys_state.action_confidence)) {
                    last_reported_action = report_action;
                    if (report_action == ACTION_FALL) {
                        last_fall_report_ms = report_now;
                    }
                }
            }
        }

        buf_idx = (buf_idx + 1) % BASELINE_SAMPLES;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// ================================
// 主函数
// ================================
void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();

    // 挂载 SPIFFS
    esp_vfs_spiffs_conf_t spiffs_conf = {
        .base_path = SPIFFS_BASE_PATH,
        .partition_label = SPIFFS_PART_LABEL,
        .max_files = 10,
        .format_if_mount_failed = true
    };
    ESP_ERROR_CHECK(esp_vfs_spiffs_register(&spiffs_conf));

    // 加载序列样本
    load_all_seq_from_spiffs();
    load_pending_flag();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);

    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL, NULL);

    wifi_config_t sta_cfg = {
        .sta = {
            .ssid = TX_AP_SSID,
            .password = TX_AP_PASS,
            .pmf_cfg = {.required = false, .capable = false},
        },
    };

    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &sta_cfg);
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_start();

    csi_queue = xQueueCreate(80, sizeof(csi_packet_t));
    status_report_queue = xQueueCreate(8, sizeof(status_report_t));
    if (!csi_queue || !status_report_queue) {
        ESP_LOGE(TAG, "Failed to create queues: csi=%p status=%p", csi_queue, status_report_queue);
        return;
    }
    BaseType_t status_task_ok = xTaskCreate(status_report_task, "status_report_task", 6144, NULL, 4, NULL);
    BaseType_t csi_task_ok = xTaskCreate(csi_task, "csi_task", 20480, NULL, 5, NULL);
    if (status_task_ok != pdPASS || csi_task_ok != pdPASS) {
        ESP_LOGE(TAG, "Task create failed: status=%ld csi=%ld free_heap=%u",
                 (long)status_task_ok, (long)csi_task_ok, (unsigned)esp_get_free_heap_size());
        return;
    }

    vTaskDelay(pdMS_TO_TICKS(500));
    esp_wifi_connect();

    ESP_LOGI(TAG, "======================================");
    ESP_LOGI(TAG, "   🚀 RX DTW Sequence Recognition");
    ESP_LOGI(TAG, "   SPIFFS storage, Haar DWT feature");
    ESP_LOGI(TAG, "======================================");
}

// ================================
// 滤波器
// ================================
void hampel_filter(float *data, int len, int window, float threshold) {
    for (int i = 0; i < len; i++) {
        int s = i < window ? 0 : i - window;
        int e = i > len - window ? len - 1 : i + window;
        int wlen = e - s + 1;
        float sorted[wlen];
        memcpy(sorted, &data[s], wlen * sizeof(float));
        for (int a = 0; a < wlen; a++) {
            for (int b = 0; b < wlen - a - 1; b++) {
                if (sorted[b] > sorted[b + 1]) {
                    float t = sorted[b]; sorted[b] = sorted[b + 1]; sorted[b + 1] = t;
                }
            }
        }
        data[i] = sorted[wlen / 2];
    }
}

void gaussian_filter(float *data, int len, float sigma) {
    float temp[len];
    memcpy(temp, data, len * sizeof(float));
    for (int i = 1; i < len - 1; i++) {
        data[i] = (temp[i - 1] + temp[i] + temp[i + 1]) / 3.0f;
    }
}
// #include <string.h>
// #include <math.h>
// #include <errno.h>
// #include <stdlib.h>
// #include "freertos/FreeRTOS.h"
// #include "freertos/task.h"
// #include "freertos/queue.h"
// #include "esp_system.h"
// #include "esp_wifi.h"
// #include "esp_event.h"
// #include "esp_log.h"
// #include "nvs_flash.h"
// #include "esp_netif.h"
// #include "esp_timer.h"
// #include "esp_spiffs.h"
// #include "esp_http_client.h"
// #include "esp_sntp.h"
// #include "lwip/sockets.h"
// #include "lwip/netdb.h"
// #include "fcntl.h"
// #include <sys/time.h>
// #include <time.h>

// // ================================
// // 配置项
// // ================================
// #define TX_AP_SSID           "ESP32_CSI_TX_AP"
// #define TX_AP_PASS           "YOUR_WIFI_PASSWORD"
// #define DEVICE_ID            "wifi-fall-rx"
// #define DEVICE_TOKEN         "REPLACE_WITH_DEVICE_TOKEN"
// #define PLATFORM_STATUS_URL  "http://8.163.47.15:9000/api/status"
// #define HTTP_TIMEOUT_MS      3000
// #define VALID_SUBCARRIERS    52
// #define BASELINE_SAMPLES     100
// #define FEATURE_DIM          16
// #define ACTION_NUM           3
// #define KNN_K_VALUE          3

// #define ACTION_STATIC        0
// #define ACTION_WALK          1
// #define ACTION_FALL          2

// #define SEQ_LEN              30              // 序列帧数（录制及存储的帧数，小于原来的50）
// #define SEQ_WINDOW           15              // 识别窗口大小，缩短实时判断延迟
// #define MAX_SEQ_SAMPLES      (ACTION_NUM * 10) // 最大序列样本数（每类10个，共30个）
// #define CLASSIFY_INTERVAL_FRAMES 3

// #define UPDATE_PORT          5555
// #define SPIFFS_BASE_PATH     "/spiffs"
// #define SPIFFS_PART_LABEL    "storage"

// #define HAAR_INPUT_LEN       32
// #define FALL_REPORT_MIN_INTERVAL_MS 1000
// #define FALL_REPORT_RETRY_INTERVAL_MS 1500
// #define MIN_VALID_EPOCH_SEC  1704067200LL
// #define CLOUD_TEMPLATES_URL  "http://8.163.47.15:9000/api/templates"

// // Cross-environment generalization
// #define ADAPTIVE_ALPHA         0.002f   // EMA update rate for baseline (~10s to adapt)
// #define ADAPTIVE_ALPHA_SLOW    0.0002f  // Slower update when motion is detected
// #define MOTION_ENERGY_THRESH   0.03f    // RMS threshold: above = motion, below = static
// #define DIFF_ENERGY_GATE       0.005f   // Skip DTW when window energy below this (definitely static)

// // Fall secondary verification: physics checks at impact moment
// #define FALL_CONSISTENCY_THRESH 0.85f   // Min fraction of subcarriers moving same direction
// #define FALL_PAPR_THRESH        3.0f    // Max-to-mean ratio of detail energies (feat[4~11])
// #define FALL_ENERGY_FRAMES      5       // Energy history window for decay check
// #define FALL_DECAY_RATIO        4.0f    // Recent peak vs current energy must exceed this

// // ================================
// // 数据结构
// // ================================
// typedef struct {
//     float amp[VALID_SUBCARRIERS];
//     uint32_t timestamp;
// } csi_packet_t;

// // 单个序列样本
// typedef struct {
//     float features[SEQ_LEN][FEATURE_DIM];
//     uint8_t label;
// } sequence_sample_t;

// typedef struct {
//     bool wifi_connected;
//     bool csi_running;
//     bool baseline_ready;
//     float baseline[VALID_SUBCARRIERS];
//     float action_confidence;
//     uint8_t current_action;
//     // Cross-environment: temporal diff requires previous frame's normalized amplitudes
//     float prev_norm[VALID_SUBCARRIERS];
//     bool prev_valid;
//     float motion_energy;
//     float subcarrier_consistency; // fraction of subcarriers moving in same direction
// } system_state_t;

// typedef struct {
//     uint8_t action;
//     float confidence;
// } status_report_t;

// // ================================
// // 全局变量
// // ================================
// static const char *TAG = "CSI_RX";
// static QueueHandle_t csi_queue;
// static QueueHandle_t status_report_queue;
// static system_state_t sys_state = {0};
// static float csi_buffer[BASELINE_SAMPLES][VALID_SUBCARRIERS];
// static bool time_sync_started = false;
// static bool time_synced = false;

// // 样本库（内存中加载，最多30个序列）
// static sequence_sample_t sequence_lib[MAX_SEQ_SAMPLES];
// static int seq_sample_count = 0;

// // 录制状态
// static bool is_recording = false;
// static int recording_label = 0;
// static int recording_count = 0;
// static float recording_seq[SEQ_LEN][FEATURE_DIM];

// // 历史序列环形缓冲区（用于实时识别）
// static float history_seq[SEQ_WINDOW][FEATURE_DIM];
// static int history_len = 0;
// static int history_idx = 0;

// // 云端同步状态
// static bool pending_upload = false;

// // ================================
// // 算法声明
// // ================================
// void hampel_filter(float *data, int len, int window, float threshold);
// void gaussian_filter(float *data, int len, float sigma);
// void dwt_feature_extract(float *input, float *feat);
// float dtw_sequence(float seq1[][FEATURE_DIM], int len1,
//                    float seq2[][FEATURE_DIM], int len2, int dim);
// void save_all_seq_to_spiffs(void);
// void load_all_seq_from_spiffs(void);
// static bool upload_templates_to_cloud(void);
// static bool restore_templates_from_cloud(void);
// static void save_pending_flag(void);
// static void load_pending_flag(void);
// uint8_t knn_classify_sequence(float current_seq[][FEATURE_DIM], int len);
// static void augment_and_add_sequence(float src_seq[SEQ_LEN][FEATURE_DIM], uint8_t label);
// static bool post_fall_status(uint8_t action, float confidence);
// static bool enqueue_fall_status(uint8_t action, float confidence);
// static void status_report_task(void *arg);
// static void start_time_sync(void);
// static int64_t current_epoch_ms(void);

// // ================================
// // CSI 回调
// // ================================
// void csi_rx_callback(void *ctx, wifi_csi_info_t *info) {
//     if (!sys_state.csi_running || !info || !info->buf) return;

//     int8_t *csi_buf = info->buf;
//     uint16_t csi_len = info->len;

//     if (info->first_word_invalid) {
//         csi_buf += 4;
//         csi_len -= 4;
//     }
//     if (csi_len < VALID_SUBCARRIERS * 2) return;

//     csi_packet_t pkt = {0};
//     pkt.timestamp = (uint32_t)(esp_timer_get_time() / 1000);
//     for (int i = 0; i < VALID_SUBCARRIERS; i++) {
//         int8_t I = csi_buf[i * 2];
//         int8_t Q = csi_buf[i * 2 + 1];
//         pkt.amp[i] = sqrtf((float)I * I + (float)Q * Q);
//     }
//     xQueueSend(csi_queue, &pkt, 0);
// }

// // ================================
// // 启动 CSI
// // ================================
// void start_csi(void) {
//     wifi_csi_config_t csi_config = {
//         .lltf_en = true,
//         .htltf_en = true,
//         .stbc_htltf2_en = false,
//         .ltf_merge_en = false,
//         .channel_filter_en = false,
//         .manu_scale = false,
//         .shift = 0,
//         .dump_ack_en = true,
//     };
//     esp_wifi_set_csi_config(&csi_config);
//     esp_wifi_set_csi_rx_cb(csi_rx_callback, NULL);
//     esp_wifi_set_csi(true);
//     sys_state.csi_running = true;
//     ESP_LOGI(TAG, "✅ CSI started");
// }

// // ================================
// // WiFi 事件
// // ================================
// static void event_handler(void* arg, esp_event_base_t base, int32_t id, void* data) {
//     if (base == WIFI_EVENT && id == WIFI_EVENT_STA_CONNECTED) {
//         sys_state.wifi_connected = true;
//         start_csi();
//         start_time_sync();
//         // If local templates are missing, try cloud restore now that WiFi is up
//         if (seq_sample_count == 0) {
//             ESP_LOGI(TAG, "No local templates, trying cloud restore...");
//             restore_templates_from_cloud();
//         }
//         // If there's an unsent upload from last session, send it now
//         if (pending_upload && seq_sample_count > 0) {
//             ESP_LOGI(TAG, "Pending upload found, syncing...");
//             if (upload_templates_to_cloud()) {
//                 pending_upload = false;
//                 save_pending_flag();
//             }
//         }
//         ESP_LOGI(TAG, "✅ Connected to TX AP");
//     }
//     if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
//         sys_state.wifi_connected = false;
//         sys_state.csi_running = false;
//         esp_wifi_connect();
//     }
// }

// static void time_sync_notification_cb(struct timeval *tv) {
//     (void)tv;
//     time_synced = true;
//     ESP_LOGI(TAG, "System time synchronized by SNTP");
// }

// static void start_time_sync(void) {
//     if (time_sync_started) {
//         return;
//     }
//     time_sync_started = true;
//     setenv("TZ", "CST-8", 1);
//     tzset();
//     esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);
//     esp_sntp_setservername(0, "ntp.aliyun.com");
//     esp_sntp_setservername(1, "pool.ntp.org");
//     esp_sntp_set_time_sync_notification_cb(time_sync_notification_cb);
//     esp_sntp_init();
//     ESP_LOGI(TAG, "SNTP time sync started");
// }

// static int64_t current_epoch_ms(void) {
//     struct timeval tv;
//     gettimeofday(&tv, NULL);
//     if (tv.tv_sec < MIN_VALID_EPOCH_SEC) {
//         return 0;
//     }
//     return (int64_t)tv.tv_sec * 1000LL + (int64_t)tv.tv_usec / 1000LL;
// }

// // ================================
// // 辅助统计函数
// // ================================
// static float mean_arr(float *x, int n) {
//     float s = 0;
//     for (int i = 0; i < n; i++) s += x[i];
//     return s / n;
// }

// static float std_arr(float *x, int n, float mean) {
//     float s = 0;
//     for (int i = 0; i < n; i++) {
//         float d = x[i] - mean;
//         s += d * d;
//     }
//     return sqrtf(s / n);
// }

// static float sum_sq(float *x, int n) {
//     float s = 0;
//     for (int i = 0; i < n; i++) s += x[i] * x[i];
//     return s;
// }

// // ================================
// // Haar DWT 特征提取
// // ================================
// void dwt_feature_extract(float *input, float *feat) {
//     float src[HAAR_INPUT_LEN];
//     memcpy(src, input, HAAR_INPUT_LEN * sizeof(float));

//     float approx1[HAAR_INPUT_LEN/2];
//     float detail1[HAAR_INPUT_LEN/2];
//     for (int i = 0; i < HAAR_INPUT_LEN/2; i++) {
//         approx1[i] = (src[2*i] + src[2*i + 1]) / 2.0f;
//         detail1[i] = (src[2*i] - src[2*i + 1]) / 2.0f;
//     }

//     int len2 = HAAR_INPUT_LEN/4;
//     float approx2[len2];
//     float detail2[len2];
//     for (int i = 0; i < len2; i++) {
//         approx2[i] = (approx1[2*i] + approx1[2*i + 1]) / 2.0f;
//         detail2[i] = (approx1[2*i] - approx1[2*i + 1]) / 2.0f;
//     }

//     float m2 = mean_arr(approx2, len2);
//     feat[0] = m2;
//     feat[1] = std_arr(approx2, len2, m2);
//     feat[2] = approx2[0];
//     feat[3] = approx2[0];
//     for (int i = 0; i < len2; i++) {
//         if (approx2[i] > feat[2]) feat[2] = approx2[i];
//         if (approx2[i] < feat[3]) feat[3] = approx2[i];
//     }

//     feat[4] = sum_sq(&detail2[0], 2);
//     feat[5] = sum_sq(&detail2[2], 2);
//     feat[6] = sum_sq(&detail2[4], 2);
//     feat[7] = sum_sq(&detail2[6], 2);

//     feat[8]  = sum_sq(&detail1[0], 4);
//     feat[9]  = sum_sq(&detail1[4], 4);
//     feat[10] = sum_sq(&detail1[8], 4);
//     feat[11] = sum_sq(&detail1[12], 4);

//     float m1 = mean_arr(approx1, 16);
//     feat[12] = m1;
//     feat[13] = std_arr(approx1, 16, m1);
//     feat[14] = approx1[0];
//     feat[15] = approx1[0];
//     for (int i = 0; i < 16; i++) {
//         if (approx1[i] > feat[14]) feat[14] = approx1[i];
//         if (approx1[i] < feat[15]) feat[15] = approx1[i];
//     }

//     for (int i = 0; i < FEATURE_DIM; i++) {
//         if (isnan(feat[i]) || isinf(feat[i])) feat[i] = 0.0f;
//     }
// }

// // Centralized CSI-to-features pipeline.
// // Uses temporal diff (norm[t] - norm[t-1]) to cancel the static environment
// // signature, then applies spatial filtering and Haar DWT on the diff signal.
// // Also updates the adaptive baseline via EMA (motion-aware dual-rate).
// static void process_frame_to_features(const csi_packet_t *pkt, float feat[FEATURE_DIM]) {
//     float norm[VALID_SUBCARRIERS];
//     float diff[VALID_SUBCARRIERS];

//     // 1. Normalize and compute temporal difference
//     for (int i = 0; i < VALID_SUBCARRIERS; i++) {
//         if (sys_state.baseline[i] < 0.001f) sys_state.baseline[i] = 1.0f;
//         norm[i] = pkt->amp[i] / sys_state.baseline[i];
//         diff[i] = sys_state.prev_valid ? (norm[i] - sys_state.prev_norm[i]) : 0.0f;
//     }

//     // 2. Compute frame RMS energy to decide adaptation rate
//     float frame_rms = 0.0f;
//     for (int i = 0; i < VALID_SUBCARRIERS; i++) {
//         frame_rms += diff[i] * diff[i];
//     }
//     frame_rms = sqrtf(frame_rms / VALID_SUBCARRIERS);
//     sys_state.motion_energy = frame_rms;

//     // 2.5 Subcarrier direction consistency (fall: nearly all move same way)
//     int n_pos = 0, n_neg = 0;
//     for (int i = 0; i < VALID_SUBCARRIERS; i++) {
//         if (diff[i] > 0) n_pos++;
//         else if (diff[i] < 0) n_neg++;
//     }
//     sys_state.subcarrier_consistency = (float)(n_pos > n_neg ? n_pos : n_neg) / VALID_SUBCARRIERS;

//     // 3. Adaptive baseline EMA (slower when motion is present)
//     float alpha = (frame_rms > MOTION_ENERGY_THRESH) ? ADAPTIVE_ALPHA_SLOW : ADAPTIVE_ALPHA;
//     for (int i = 0; i < VALID_SUBCARRIERS; i++) {
//         sys_state.baseline[i] = (1.0f - alpha) * sys_state.baseline[i] + alpha * pkt->amp[i];
//     }

//     // 4. Spatial filtering on differential signal
//     hampel_filter(diff, VALID_SUBCARRIERS, 3, 2.0f);
//     gaussian_filter(diff, VALID_SUBCARRIERS, 1.0f);

//     // 5. Haar DWT feature extraction from diff
//     dwt_feature_extract(diff, feat);

//     // 6. Store current norm for next frame
//     memcpy(sys_state.prev_norm, norm, sizeof(float) * VALID_SUBCARRIERS);
//     sys_state.prev_valid = true;
// }

// // ================================
// // SPIFFS 存储
// // ================================
// #define SPIFFS_FEATURE_VERSION 2  // version 2 = differential features

// void save_all_seq_to_spiffs(void) {
//     FILE* f = fopen(SPIFFS_BASE_PATH "/count.txt", "w");
//     if (f) {
//         fprintf(f, "%d\n%d", seq_sample_count, SPIFFS_FEATURE_VERSION);
//         fclose(f);
//     }

//     char path[32];
//     for (int i = 0; i < seq_sample_count; i++) {
//         snprintf(path, sizeof(path), "%s/sample_%d.bin", SPIFFS_BASE_PATH, i);
//         f = fopen(path, "wb");
//         if (f) {
//             fwrite(&sequence_lib[i].label, sizeof(uint8_t), 1, f);
//             fwrite(sequence_lib[i].features, sizeof(float), SEQ_LEN * FEATURE_DIM, f);
//             fclose(f);
//         } else {
//             ESP_LOGE(TAG, "Failed to write %s", path);
//         }
//     }
//     pending_upload = true;
//     save_pending_flag();
//     ESP_LOGI(TAG, "Saved %d sequences to SPIFFS", seq_sample_count);
// }

// void load_all_seq_from_spiffs(void) {
//     FILE* f = fopen(SPIFFS_BASE_PATH "/count.txt", "r");
//     if (!f) {
//         seq_sample_count = 0;
//     } else {
//         int version = 0;
//         if (fscanf(f, "%d\n%d", &seq_sample_count, &version) < 2) {
//             version = 1;
//         }
//         fclose(f);

//         if (version != SPIFFS_FEATURE_VERSION) {
//             ESP_LOGW(TAG, "Template version mismatch (v%d vs v%d), clearing.",
//                      version, SPIFFS_FEATURE_VERSION);
//             seq_sample_count = 0;
//             f = fopen(SPIFFS_BASE_PATH "/count.txt", "w");
//             if (f) { fprintf(f, "%d\n%d", 0, SPIFFS_FEATURE_VERSION); fclose(f); }
//         }

//         if (seq_sample_count > MAX_SEQ_SAMPLES) seq_sample_count = MAX_SEQ_SAMPLES;

//         for (int i = 0; i < seq_sample_count; i++) {
//             char path[32];
//             snprintf(path, sizeof(path), "%s/sample_%d.bin", SPIFFS_BASE_PATH, i);
//             f = fopen(path, "rb");
//             if (f) {
//                 fread(&sequence_lib[i].label, sizeof(uint8_t), 1, f);
//                 fread(sequence_lib[i].features, sizeof(float), SEQ_LEN * FEATURE_DIM, f);
//                 fclose(f);
//             }
//         }
//         ESP_LOGI(TAG, "Loaded %d sequences from SPIFFS", seq_sample_count);
//     }

//     // If local SPIFFS is empty or corrupt, try restoring from cloud backup
//     if (seq_sample_count == 0 && sys_state.wifi_connected) {
//         ESP_LOGI(TAG, "SPIFFS empty, attempting cloud restore...");
//         if (!restore_templates_from_cloud())
//             ESP_LOGW(TAG, "Cloud restore failed. Waiting for user calibration.");
//     }
// }

// // Upload current templates to cloud as raw binary (SPIFFS backup).
// // Format: [uint32_t version][uint32_t count][for each: uint8_t label + float features[30][16]]
// // Returns true on success, false if upload failed (caller should retry later).
// static bool upload_templates_to_cloud(void) {
//     if (seq_sample_count == 0) return true;  // nothing to upload, consider synced

//     int total = 8 + seq_sample_count * (1 + SEQ_LEN * FEATURE_DIM * (int)sizeof(float));
//     uint8_t *buf = malloc(total);
//     if (!buf) {
//         ESP_LOGE(TAG, "upload: malloc(%d) failed", total);
//         return false;
//     }

//     uint32_t ver = SPIFFS_FEATURE_VERSION;
//     uint32_t count = seq_sample_count;
//     memcpy(buf, &ver, 4);
//     memcpy(buf + 4, &count, 4);
//     int off = 8;
//     for (int i = 0; i < seq_sample_count; i++) {
//         buf[off] = sequence_lib[i].label;
//         off++;
//         memcpy(buf + off, sequence_lib[i].features, SEQ_LEN * FEATURE_DIM * sizeof(float));
//         off += SEQ_LEN * FEATURE_DIM * sizeof(float);
//     }

//     char url[128];
//     snprintf(url, sizeof(url), "%s/upload", CLOUD_TEMPLATES_URL);

//     esp_http_client_config_t config = {
//         .url = url,
//         .method = HTTP_METHOD_POST,
//         .timeout_ms = HTTP_TIMEOUT_MS,
//     };
//     esp_http_client_handle_t client = esp_http_client_init(&config);
//     if (!client) {
//         free(buf);
//         ESP_LOGE(TAG, "upload: HTTP init failed");
//         return false;
//     }
//     esp_http_client_set_header(client, "Content-Type", "application/octet-stream");
//     esp_http_client_set_header(client, "X-ASDUN-Device-Id", DEVICE_ID);
//     if (strlen(DEVICE_TOKEN) > 0)
//         esp_http_client_set_header(client, "X-ASDUN-Device-Token", DEVICE_TOKEN);
//     esp_http_client_set_post_field(client, (const char *)buf, total);

//     esp_err_t err = esp_http_client_perform(client);
//     int status = esp_http_client_get_status_code(client);
//     esp_http_client_cleanup(client);
//     free(buf);

//     if (err == ESP_OK && status >= 200 && status < 300) {
//         ESP_LOGI(TAG, "Templates uploaded to cloud (%d samples)", seq_sample_count);
//         return true;
//     }
//     ESP_LOGW(TAG, "Upload failed: err=%s HTTP=%d", esp_err_to_name(err), status);
//     return false;
// }

// // Restore templates from cloud into SPIFFS. Called when local SPIFFS is empty/corrupt.
// static bool restore_templates_from_cloud(void) {
//     char url[128];
//     snprintf(url, sizeof(url), "%s/%s", CLOUD_TEMPLATES_URL, DEVICE_ID);

//     esp_http_client_config_t config = {
//         .url = url,
//         .method = HTTP_METHOD_GET,
//         .timeout_ms = HTTP_TIMEOUT_MS,
//     };
//     esp_http_client_handle_t client = esp_http_client_init(&config);
//     if (!client) {
//         ESP_LOGE(TAG, "restore: HTTP init failed");
//         return false;
//     }
//     esp_http_client_set_header(client, "X-ASDUN-Device-Id", DEVICE_ID);
//     if (strlen(DEVICE_TOKEN) > 0)
//         esp_http_client_set_header(client, "X-ASDUN-Device-Token", DEVICE_TOKEN);

//     esp_err_t err = esp_http_client_open(client, 0);
//     if (err != ESP_OK) {
//         ESP_LOGE(TAG, "restore: open failed: %s", esp_err_to_name(err));
//         esp_http_client_cleanup(client);
//         return false;
//     }
//     int content_len = esp_http_client_get_content_length(client);
//     int status = esp_http_client_get_status_code(client);
//     if (content_len <= 0 || status < 200 || status >= 300) {
//         ESP_LOGW(TAG, "restore: empty response len=%d status=%d", content_len, status);
//         esp_http_client_close(client);
//         esp_http_client_cleanup(client);
//         return false;
//     }

//     uint8_t *buf = malloc(content_len);
//     if (!buf) {
//         ESP_LOGE(TAG, "restore: malloc(%d) failed", content_len);
//         esp_http_client_close(client);
//         esp_http_client_cleanup(client);
//         return false;
//     }
//     int read_len = esp_http_client_read(client, (char *)buf, content_len);
//     esp_http_client_close(client);
//     esp_http_client_cleanup(client);

//     if (read_len < 8) {
//         ESP_LOGE(TAG, "restore: read too short (%d)", read_len);
//         free(buf);
//         return false;
//     }

//     // Check version marker before restoring
//     uint32_t ver;
//     memcpy(&ver, buf, 4);
//     if (ver != SPIFFS_FEATURE_VERSION) {
//         ESP_LOGW(TAG, "restore: cloud version %lu != local %d, rejecting", ver, SPIFFS_FEATURE_VERSION);
//         free(buf);
//         return false;
//     }

//     uint32_t count;
//     memcpy(&count, buf + 4, 4);
//     if (count > MAX_SEQ_SAMPLES) count = MAX_SEQ_SAMPLES;

//     int off = 8;
//     for (int i = 0; i < (int)count; i++) {
//         sequence_lib[i].label = buf[off];
//         off++;
//         memcpy(sequence_lib[i].features, buf + off, SEQ_LEN * FEATURE_DIM * sizeof(float));
//         off += SEQ_LEN * FEATURE_DIM * sizeof(float);
//     }
//     seq_sample_count = count;
//     free(buf);

//     // Persist to SPIFFS so next boot finds them locally
//     save_all_seq_to_spiffs();
//     // We just synced FROM cloud, so no need to upload back
//     pending_upload = false;
//     save_pending_flag();
//     ESP_LOGI(TAG, "Restored %lu templates (v%lu) from cloud", count, ver);
//     return true;
// }

// // ---- Pending upload flag (survives reboot via SPIFFS) ----

// static void save_pending_flag(void) {
//     FILE *f = fopen(SPIFFS_BASE_PATH "/pending.txt", "w");
//     if (f) { fprintf(f, "%d", pending_upload ? 1 : 0); fclose(f); }
// }

// static void load_pending_flag(void) {
//     FILE *f = fopen(SPIFFS_BASE_PATH "/pending.txt", "r");
//     if (f) {
//         int v = 0;
//         if (fscanf(f, "%d", &v) == 1) pending_upload = (v != 0);
//         fclose(f);
//     }
// }

// // ================================
// // DTW 距离计算（多维序列）
// // ================================
// float dtw_sequence(float seq1[][FEATURE_DIM], int len1,
//                    float seq2[][FEATURE_DIM], int len2, int dim) {
//     float* cost = (float*)malloc(len1 * len2 * sizeof(float));
//     if (!cost) return 1e9f;

//     for (int i = 0; i < len1; i++) {
//         for (int j = 0; j < len2; j++) {
//             float dist = 0;
//             for (int k = 0; k < dim; k++) {
//                 float diff = seq1[i][k] - seq2[j][k];
//                 dist += diff * diff;
//             }
//             cost[i * len2 + j] = dist;
//         }
//     }

//     for (int i = 0; i < len1; i++) {
//         for (int j = 0; j < len2; j++) {
//             if (i == 0 && j == 0) continue;
//             float min_prev = 1e9f;
//             if (i > 0 && j > 0) min_prev = fminf(min_prev, cost[(i-1)*len2 + (j-1)]);
//             if (i > 0) min_prev = fminf(min_prev, cost[(i-1)*len2 + j]);
//             if (j > 0) min_prev = fminf(min_prev, cost[i*len2 + (j-1)]);
//             cost[i*len2 + j] += min_prev;
//         }
//     }
//     float dtw_dist = sqrtf(cost[len1*len2 - 1]);
//     free(cost);
//     return dtw_dist;
// }

// // ================================
// // KNN 序列分类
// // ================================
// uint8_t knn_classify_sequence(float current_seq[][FEATURE_DIM], int len) {
//     if (seq_sample_count == 0) {
//         sys_state.action_confidence = 1.0f;
//         return ACTION_STATIC;
//     }

//     float dists[MAX_SEQ_SAMPLES];
//     int labs[MAX_SEQ_SAMPLES];
//     for (int i = 0; i < seq_sample_count; i++) {
//         dists[i] = dtw_sequence(current_seq, len,
//                                 sequence_lib[i].features, SEQ_LEN, FEATURE_DIM);
//         labs[i] = sequence_lib[i].label;
//     }

//     int idx[MAX_SEQ_SAMPLES];
//     for (int i = 0; i < seq_sample_count; i++) idx[i] = i;
//     for (int i = 0; i < seq_sample_count; i++) {
//         for (int j = 0; j < seq_sample_count - i - 1; j++) {
//             if (dists[idx[j]] > dists[idx[j + 1]]) {
//                 int t = idx[j]; idx[j] = idx[j + 1]; idx[j + 1] = t;
//             }
//         }
//     }

//     int vote[ACTION_NUM] = {0};
//     const int vote_count = KNN_K_VALUE < seq_sample_count ? KNN_K_VALUE : seq_sample_count;
//     for (int i = 0; i < vote_count; i++) {
//         vote[labs[idx[i]]]++;
//     }

//     int max = vote[0];
//     uint8_t res = 0;
//     for (int i = 1; i < ACTION_NUM; i++) {
//         if (vote[i] > max) {
//             max = vote[i];
//             res = i;
//         }
//     }
//     sys_state.action_confidence = vote_count > 0 ? (float)max / vote_count : 0.0f;
//     return res;
// }

// // Data augmentation: from one recorded sequence, generate 7 augmented copies
// // (3 noise, 2 amplitude-scaled, 2 time-shifted) to improve KNN robustness with
// // few-shot user calibration data. Uses an inline LCG PRNG — no stdlib dependency.
// static void augment_and_add_sequence(float src_seq[SEQ_LEN][FEATURE_DIM], uint8_t label) {
//     static uint32_t rng = 123456789;
// #define AUG_RAND()  ((float)((rng = rng * 1103515245 + 12345) & 0x7FFFFFFF) / 2147483648.0f)

//     // 1. Original
//     if (seq_sample_count < MAX_SEQ_SAMPLES) {
//         memcpy(sequence_lib[seq_sample_count].features, src_seq,
//                SEQ_LEN * FEATURE_DIM * sizeof(float));
//         sequence_lib[seq_sample_count].label = label;
//         seq_sample_count++;
//     }

//     // 2. Noise-augmented copies (3x, sigma=0.03)
//     for (int aug = 0; aug < 3 && seq_sample_count < MAX_SEQ_SAMPLES; aug++) {
//         memcpy(sequence_lib[seq_sample_count].features, src_seq,
//                SEQ_LEN * FEATURE_DIM * sizeof(float));
//         for (int t = 0; t < SEQ_LEN; t++) {
//             for (int k = 0; k < FEATURE_DIM; k++) {
//                 // Box-Muller with sequence points between RNG calls
//                 float u1 = AUG_RAND();
//                 float u2 = AUG_RAND();
//                 float g = sqrtf(-2.0f * logf(u1 + 1e-10f)) * cosf(6.2831853f * u2);
//                 sequence_lib[seq_sample_count].features[t][k] += 0.03f * g;
//             }
//         }
//         sequence_lib[seq_sample_count].label = label;
//         seq_sample_count++;
//     }

//     // 3. Amplitude-scaled copies (0.85x, 1.15x)
//     const float scales[] = {0.85f, 1.15f};
//     for (int a = 0; a < 2 && seq_sample_count < MAX_SEQ_SAMPLES; a++) {
//         memcpy(sequence_lib[seq_sample_count].features, src_seq,
//                SEQ_LEN * FEATURE_DIM * sizeof(float));
//         for (int t = 0; t < SEQ_LEN; t++) {
//             for (int k = 0; k < FEATURE_DIM; k++) {
//                 sequence_lib[seq_sample_count].features[t][k] *= scales[a];
//             }
//         }
//         sequence_lib[seq_sample_count].label = label;
//         seq_sample_count++;
//     }

//     // 4. Time-shifted copies (+1, +2 frames), pad tail with last frame
//     for (int s = 1; s <= 2 && seq_sample_count < MAX_SEQ_SAMPLES; s++) {
//         memcpy(sequence_lib[seq_sample_count].features, src_seq + s,
//                (SEQ_LEN - s) * FEATURE_DIM * sizeof(float));
//         for (int t = SEQ_LEN - s; t < SEQ_LEN; t++) {
//             memcpy(sequence_lib[seq_sample_count].features[t],
//                    src_seq[SEQ_LEN - 1], FEATURE_DIM * sizeof(float));
//         }
//         sequence_lib[seq_sample_count].label = label;
//         seq_sample_count++;
//     }

// #undef AUG_RAND
//     ESP_LOGI(TAG, "Augmented class %d: +7 copies, total samples: %d", label, seq_sample_count);
// }

// static bool post_fall_status(uint8_t action, float confidence) {
//     const bool fall_detected = action == ACTION_FALL;
//     const char *action_name = fall_detected ? "Fall" : "Normal";

//     const int64_t ts_ms = current_epoch_ms();
//     char body[512];
//     if (ts_ms > 0) {
//         snprintf(
//             body,
//             sizeof(body),
//             "{\"device_id\":\"%s\",\"role\":\"wifi_fall_rx\",\"display_name\":\"WiFi Fall RX\","
//             "\"online\":true,\"merge_status\":true,\"ts_ms\":%lld,"
//             "\"status\":{\"wifi_fall_detected\":%s,\"fall_detected\":%s,"
//             "\"fall_status\":\"%s\",\"action\":\"%s\",\"action_confidence\":%.0f}}",
//             DEVICE_ID,
//             (long long)ts_ms,
//             fall_detected ? "true" : "false",
//             fall_detected ? "true" : "false",
//             fall_detected ? "fall" : "normal",
//             action_name,
//             confidence * 100.0f);
//     } else {
//         snprintf(
//             body,
//             sizeof(body),
//             "{\"device_id\":\"%s\",\"role\":\"wifi_fall_rx\",\"display_name\":\"WiFi Fall RX\","
//             "\"online\":true,\"merge_status\":true,"
//             "\"status\":{\"wifi_fall_detected\":%s,\"fall_detected\":%s,"
//             "\"fall_status\":\"%s\",\"action\":\"%s\",\"action_confidence\":%.0f}}",
//             DEVICE_ID,
//             fall_detected ? "true" : "false",
//             fall_detected ? "true" : "false",
//             fall_detected ? "fall" : "normal",
//             action_name,
//             confidence * 100.0f);
//     }

//     esp_http_client_config_t config = {
//         .url = PLATFORM_STATUS_URL,
//         .method = HTTP_METHOD_POST,
//         .timeout_ms = HTTP_TIMEOUT_MS,
//     };

//     esp_http_client_handle_t client = esp_http_client_init(&config);
//     if (!client) {
//         ESP_LOGE(TAG, "fall status HTTP client init failed");
//         return false;
//     }

//     esp_http_client_set_header(client, "Content-Type", "application/json");
//     esp_http_client_set_header(client, "X-ASDUN-Device-Id", DEVICE_ID);
//     if (strlen(DEVICE_TOKEN) > 0) {
//         esp_http_client_set_header(client, "X-ASDUN-Device-Token", DEVICE_TOKEN);
//     }
//     esp_http_client_set_post_field(client, body, strlen(body));

//     esp_err_t err = esp_http_client_perform(client);
//     int status_code = esp_http_client_get_status_code(client);
//     esp_http_client_cleanup(client);

//     if (err == ESP_OK && status_code >= 200 && status_code < 300) {
//         ESP_LOGI(TAG, "fall status uploaded: %s HTTP %d", action_name, status_code);
//         return true;
//     }

//     ESP_LOGW(TAG, "fall status upload failed: err=%s HTTP=%d", esp_err_to_name(err), status_code);
//     return false;
// }

// static bool enqueue_fall_status(uint8_t action, float confidence) {
//     if (!status_report_queue) {
//         return false;
//     }
//     status_report_t report = {
//         .action = action,
//         .confidence = confidence,
//     };
//     if (xQueueSend(status_report_queue, &report, 0) == pdTRUE) {
//         return true;
//     }
//     ESP_LOGW(TAG, "fall status queue full, dropping stale report");
//     return false;
// }

// static void status_report_task(void *arg) {
//     (void)arg;
//     status_report_t report;
//     while (1) {
//         if (xQueueReceive(status_report_queue, &report, portMAX_DELAY) == pdTRUE) {
//             post_fall_status(report.action, report.confidence);
//         }
//     }
// }

// // ================================
// // 主处理任务
// // ================================
// void csi_task(void *arg) {
//     csi_packet_t pkt;
//     int buf_idx = 0;

//     int trigger_sock = -1;
//     uint32_t last_trigger = 0;

//     int update_sock = -1;
//     uint8_t last_reported_action = 255;
//     uint32_t last_fall_report_ms = 0;
//     uint32_t last_report_attempt_ms = 0;
//     uint32_t processed_frames = 0;
//     static float me_history[FALL_ENERGY_FRAMES];
//     static int me_idx = 0;

//     while (1) {
//         // -------- 主动发包，保证 CSI 流量 --------
//         uint32_t now = esp_timer_get_time() / 1000;
//         if (now - last_trigger > 20) {
//             if (trigger_sock < 0) {
//                 trigger_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
//             }
//             if (trigger_sock >= 0) {
//                 struct sockaddr_in dest = {
//                     .sin_family = AF_INET,
//                     .sin_port = htons(9),
//                     .sin_addr.s_addr = inet_addr("192.168.4.1")
//                 };
//                 uint8_t dummy = 0;
//                 sendto(trigger_sock, &dummy, 1, 0, (struct sockaddr*)&dest, sizeof(dest));
//                 last_trigger = now;
//             }
//         }

//         // -------- 云端上传重试（离线补传）--------
//         {
//             static uint32_t last_retry_ms = 0;
//             if (pending_upload && sys_state.wifi_connected && now - last_retry_ms > 30000) {
//                 last_retry_ms = now;
//                 ESP_LOGI(TAG, "Retrying cloud upload...");
//                 if (upload_templates_to_cloud()) {
//                     pending_upload = false;
//                     save_pending_flag();
//                     ESP_LOGI(TAG, "Delayed upload succeeded.");
//                 }
//             }
//         }

//         // -------- 检查远程更新命令 --------
//         if (update_sock < 0) {
//             update_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
//             if (update_sock >= 0) {
//                 struct sockaddr_in addr = {
//                     .sin_family = AF_INET,
//                     .sin_port = htons(UPDATE_PORT),
//                     .sin_addr.s_addr = htonl(INADDR_ANY)
//                 };
//                 if (bind(update_sock, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
//                     ESP_LOGE(TAG, "Update socket bind failed, errno: %d", errno);
//                     close(update_sock);
//                     update_sock = -1;
//                 } else {
//                     ESP_LOGI(TAG, "Update socket bound to port %d", UPDATE_PORT);
//                     fcntl(update_sock, F_SETFL, O_NONBLOCK);
//                 }
//             }
//         }

//         if (update_sock >= 0) {
//             char cmd_buf[64];
//             int len = recvfrom(update_sock, cmd_buf, sizeof(cmd_buf)-1, 0, NULL, NULL);
//             if (len > 0) {
//                 cmd_buf[len] = 0;
//                 ESP_LOGI(TAG, "Received UDP command: %s", cmd_buf);
//                 if (strncmp(cmd_buf, "CMD:", 4) == 0) {
//                     int cmd_num = atoi(cmd_buf + 4);

//                     // User calibration: CMD:0 (static) / CMD:1 (walk)
//                     // Deletes old templates of that class, then records + augments.
//                     // CMD:2 (fall) records additively — developer records falls.
//                     if (cmd_num >= 0 && cmd_num <= 2 && !is_recording) {
//                         if (cmd_num == 0 || cmd_num == 1) {
//                             // User calibration: clear existing templates of this class
//                             int new_count = 0;
//                             for (int i = 0; i < seq_sample_count; i++) {
//                                 if (sequence_lib[i].label != cmd_num)
//                                     sequence_lib[new_count++] = sequence_lib[i];
//                             }
//                             seq_sample_count = new_count;
//                             ESP_LOGI(TAG, "User calibration: cleared class %d, remaining: %d",
//                                      cmd_num, seq_sample_count);
//                         }
//                         is_recording = true;
//                         recording_label = cmd_num;
//                         recording_count = 0;
//                         ESP_LOGI(TAG, "Recording for action %d...", cmd_num);
//                     }
//                     // 从云端恢复模板到 SPIFFS
//                     else if (cmd_num == 3) {
//                         ESP_LOGI(TAG, "Manual cloud restore requested...");
//                         if (sys_state.wifi_connected) {
//                             if (restore_templates_from_cloud())
//                                 ESP_LOGI(TAG, "Cloud restore complete. %d samples loaded.", seq_sample_count);
//                             else
//                                 ESP_LOGW(TAG, "Cloud restore failed.");
//                         } else {
//                             ESP_LOGW(TAG, "WiFi not connected, cannot restore from cloud.");
//                         }
//                     }
//                     // 发送 PCA 可视化数据（序列的平均特征）
//                     else if (cmd_num == 4) {
//                         ESP_LOGI(TAG, "Sending %d samples (avg) via UDP JSON...", seq_sample_count);
//                         int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
//                         if (sock >= 0) {
//                             int broadcast = 1;
//                             setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof(broadcast));
//                             struct sockaddr_in dest = {
//                                 .sin_family = AF_INET,
//                                 .sin_port = htons(9999),
//                                 .sin_addr.s_addr = inet_addr("255.255.255.255")
//                             };

//                             char json[12000];
//                             char buf[64];
//                             sprintf(json, "{\"count\":%d,\"indices\":[", seq_sample_count);
//                             for (int i = 0; i < seq_sample_count; i++) {
//                                 sprintf(buf, "%d", i);
//                                 strcat(json, buf);
//                                 if (i < seq_sample_count - 1) strcat(json, ",");
//                             }
//                             strcat(json, "],\"labels\":[");
//                             for (int i = 0; i < seq_sample_count; i++) {
//                                 sprintf(buf, "%d", sequence_lib[i].label);
//                                 strcat(json, buf);
//                                 if (i < seq_sample_count - 1) strcat(json, ",");
//                             }
//                             strcat(json, "],\"samples\":[");
//                             for (int i = 0; i < seq_sample_count; i++) {
//                                 float avg[FEATURE_DIM] = {0};
//                                 for (int t = 0; t < SEQ_LEN; t++)
//                                     for (int j = 0; j < FEATURE_DIM; j++)
//                                         avg[j] += sequence_lib[i].features[t][j];
//                                 for (int j = 0; j < FEATURE_DIM; j++)
//                                     avg[j] /= SEQ_LEN;

//                                 strcat(json, "[");
//                                 for (int j = 0; j < FEATURE_DIM; j++) {
//                                     float val = avg[j];
//                                     if (isnan(val) || isinf(val)) val = 0.0f;
//                                     sprintf(buf, "%.4f", val);
//                                     strcat(json, buf);
//                                     if (j < FEATURE_DIM - 1) strcat(json, ",");
//                                 }
//                                 strcat(json, "]");
//                                 if (i < seq_sample_count - 1) strcat(json, ",");
//                             }
//                             strcat(json, "]}");

//                             sendto(sock, json, strlen(json), 0, (struct sockaddr *)&dest, sizeof(dest));
//                             close(sock);
//                             ESP_LOGI(TAG, "JSON sent to port 9999.");
//                         }
//                     }
//                     // 全清
//                     else if (cmd_num == 5) {
//                         seq_sample_count = 0;
//                         save_all_seq_to_spiffs();
//                         pending_upload = false;
//                         save_pending_flag();
//                         ESP_LOGI(TAG, "Sample library cleared.");
//                     }
//                     // 按标签批量删除
//                     else if (cmd_num >= 6 && cmd_num <= 8) {
//                         int target = cmd_num - 6;
//                         int new_count = 0;
//                         for (int i = 0; i < seq_sample_count; i++) {
//                             if (sequence_lib[i].label != target)
//                                 sequence_lib[new_count++] = sequence_lib[i];
//                         }
//                         int removed = seq_sample_count - new_count;
//                         seq_sample_count = new_count;
//                         save_all_seq_to_spiffs();
//                         ESP_LOGI(TAG, "Removed %d samples of label %d, remaining %d", removed, target, seq_sample_count);
//                     }
//                     // 删除最后一个
//                     else if (cmd_num == 9) {
//                         if (seq_sample_count > 0) {
//                             seq_sample_count--;
//                             save_all_seq_to_spiffs();
//                             ESP_LOGI(TAG, "Last sample removed, total now %d", seq_sample_count);
//                         }
//                     }
//                     // 按索引删除
//                     else if (cmd_num == 10) {
//                         char *colon = strchr(cmd_buf + 4, ':');
//                         if (colon) {
//                             int index = atoi(colon + 1);
//                             if (index >= 0 && index < seq_sample_count) {
//                                 for (int i = index; i < seq_sample_count - 1; i++)
//                                     sequence_lib[i] = sequence_lib[i + 1];
//                                 seq_sample_count--;
//                                 save_all_seq_to_spiffs();
//                                 ESP_LOGI(TAG, "Deleted sample at index %d, remaining %d", index, seq_sample_count);
//                             }
//                         }
//                     }
//                     else if (cmd_num == 11) {
//                         ESP_LOGI(TAG, "Starting leave-one-out cross-validation...");
//                         int correct = 0;
//                         int total = seq_sample_count;
//                         int confusion[ACTION_NUM][ACTION_NUM] = {0};

//                         for (int test_idx = 0; test_idx < total; test_idx++) {
//                         // 临时隐藏测试样本
//                         sequence_sample_t test_sample = sequence_lib[test_idx];
//                         for (int i = test_idx; i < total - 1; i++) {
//                             sequence_lib[i] = sequence_lib[i + 1];
//                         }
//                         seq_sample_count--;

//                         // 对测试样本进行预测
//                         uint8_t predicted = knn_classify_sequence(test_sample.features, SEQ_LEN);

//                         // 恢复样本库
//                         for (int i = total - 1; i > test_idx; i--) {
//                             sequence_lib[i] = sequence_lib[i - 1];
//                         }
//                         sequence_lib[test_idx] = test_sample;
//                         seq_sample_count = total;

//                         // 统计
//                         uint8_t true_label = test_sample.label;
//                         confusion[true_label][predicted]++;
//                         if (predicted == true_label) correct++;
//                         }

//                         float accuracy = (float)correct / total * 100;
//                         ESP_LOGI(TAG, "Accuracy: %.1f%% (%d/%d)", accuracy, correct, total);
//                         ESP_LOGI(TAG, "Confusion matrix (row=true, col=pred):");
//                         ESP_LOGI(TAG, "       S  W  F");
//                         const char *lbl = "SWF";
//                         for (int i = 0; i < ACTION_NUM; i++) {
//                             ESP_LOGI(TAG, "   %c: %2d %2d %2d", lbl[i], confusion[i][0], confusion[i][1], confusion[i][2]);
//                         }
//                     }
//                     // User calibration guide
//                     else if (cmd_num == 12) {
//                         ESP_LOGI(TAG, "=== User Calibration Guide ===");
//                         ESP_LOGI(TAG, "1. Stand still, send CMD:0 (records static + augments)");
//                         ESP_LOGI(TAG, "2. Walk around, send CMD:1 (records walk + augments)");
//                         ESP_LOGI(TAG, "Fall templates (CMD:2) are developer-recorded and preserved.");
//                         ESP_LOGI(TAG, "Current samples: %d", seq_sample_count);
//                     }
//                 }
//             } else if (len < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
//                 ESP_LOGW(TAG, "recvfrom error: %d", errno);
//             }
//         }

//         // -------- 等待 CSI 就绪 --------
//         if (!sys_state.csi_running) {
//             vTaskDelay(pdMS_TO_TICKS(200));
//             continue;
//         }

//         if (xQueueReceive(csi_queue, &pkt, pdMS_TO_TICKS(100)) != pdTRUE) {
//             continue;
//         }

//         // -------- 录制模式 --------
//         if (is_recording) {
//             float feat[FEATURE_DIM];
//             process_frame_to_features(&pkt, feat);
//             for (int k = 0; k < FEATURE_DIM; k++) {
//                 recording_seq[recording_count][k] = feat[k];
//             }
//             recording_count++;

//             if (recording_count >= SEQ_LEN) {
//                 augment_and_add_sequence(recording_seq, recording_label);
//                 save_all_seq_to_spiffs();  // sets pending_upload = true
//                 if (upload_templates_to_cloud()) {
//                     pending_upload = false;
//                     save_pending_flag();
//                 }
//                 // If upload failed, pending_upload stays true → retried in main loop
//                 ESP_LOGI(TAG, "Recorded + augmented class %d, total samples: %d",
//                          recording_label, seq_sample_count);
//                 is_recording = false;
//             }
//             continue;
//         }

//         // -------- 基线校准 --------
//         if (!sys_state.baseline_ready) {
//             memcpy(csi_buffer[buf_idx], pkt.amp, VALID_SUBCARRIERS * sizeof(float));
//             buf_idx++;
//             if (buf_idx >= BASELINE_SAMPLES) {
//                 for (int i = 0; i < VALID_SUBCARRIERS; i++) {
//                     sys_state.baseline[i] = 0;
//                     for (int j = 0; j < BASELINE_SAMPLES; j++) {
//                         sys_state.baseline[i] += csi_buffer[j][i];
//                     }
//                     sys_state.baseline[i] /= BASELINE_SAMPLES;
//                 }
//                 sys_state.baseline_ready = true;
//                 // Initialize prev_norm so first temporal diff starts near zero
//                 for (int i = 0; i < VALID_SUBCARRIERS; i++) {
//                     sys_state.prev_norm[i] = 1.0f;
//                 }
//                 sys_state.prev_valid = true;
//                 ESP_LOGI(TAG, "Baseline calibrated, adaptive EMA active (alpha=%.4f)", ADAPTIVE_ALPHA);
//             }
//             continue;
//         }

//         // -------- 差分特征 + 序列识别 --------
//         float feat[FEATURE_DIM];
//         process_frame_to_features(&pkt, feat);

//         // 存入历史环形缓冲区
//         if (history_len < SEQ_WINDOW) {
//             memcpy(history_seq[history_len], feat, FEATURE_DIM * sizeof(float));
//             history_len++;
//         } else {
//             memcpy(history_seq[history_idx], feat, FEATURE_DIM * sizeof(float));
//             history_idx = (history_idx + 1) % SEQ_WINDOW;
//         }

//         // Track recent motion energy for fall decay check
//         me_history[me_idx] = sys_state.motion_energy;
//         me_idx = (me_idx + 1) % FALL_ENERGY_FRAMES;

//         processed_frames++;
//         if (processed_frames % CLASSIFY_INTERVAL_FRAMES == 0 && history_len >= SEQ_WINDOW) {
//             // Energy gate: skip DTW when window energy is near-zero (definitely static)
//             float total_energy = 0;
//             for (int i = 0; i < SEQ_WINDOW; i++) {
//                 for (int k = 0; k < FEATURE_DIM; k++) {
//                     int pos = (history_idx + i) % SEQ_WINDOW;
//                     total_energy += history_seq[pos][k] * history_seq[pos][k];
//                 }
//             }
//             total_energy = sqrtf(total_energy / (SEQ_WINDOW * FEATURE_DIM));

//             uint8_t action;
//             if (total_energy < DIFF_ENERGY_GATE && seq_sample_count > 0) {
//                 action = ACTION_STATIC;
//                 sys_state.action_confidence = 0.9f;
//             } else {
//                 float cur_seq[SEQ_WINDOW][FEATURE_DIM];
//                 for (int i = 0; i < SEQ_WINDOW; i++) {
//                     int pos = (history_idx + i) % SEQ_WINDOW;
//                     memcpy(cur_seq[i], history_seq[pos], FEATURE_DIM * sizeof(float));
//                 }
//                 action = knn_classify_sequence(cur_seq, SEQ_WINDOW);
//             }

//             // ---- Fall secondary verification: three physics checks at impact ----
//             if (action == ACTION_FALL && seq_sample_count > 0) {
//                 // 1. Detail-energy PAPR (feat[4..11]): fall impact → sharp spatial pulse
//                 float d_max = 0, d_sum = 0;
//                 for (int k = 4; k <= 11; k++) {
//                     if (feat[k] > d_max) d_max = feat[k];
//                     d_sum += feat[k];
//                 }
//                 float d_mean = d_sum / 8.0f;
//                 float papr = d_mean > 1e-9f ? d_max / d_mean : 0;
//                 bool papr_ok = papr >= FALL_PAPR_THRESH;

//                 // 2. Subcarrier consistency: body drop → most subcarriers shift together
//                 float cons = sys_state.subcarrier_consistency;
//                 bool cons_ok = cons >= FALL_CONSISTENCY_THRESH;

//                 // 3. Energy decay: peak in recent history >> current (now still)
//                 float me_peak = 0;
//                 for (int m = 0; m < FALL_ENERGY_FRAMES; m++) {
//                     if (me_history[m] > me_peak) me_peak = me_history[m];
//                 }
//                 bool decay_ok = (sys_state.motion_energy < MOTION_ENERGY_THRESH)
//                              && (me_peak > MOTION_ENERGY_THRESH * FALL_DECAY_RATIO);

//                 int passed = papr_ok + cons_ok + decay_ok;
//                 if (passed < 2) {
//                     action = ACTION_STATIC;
//                     sys_state.action_confidence = 0.3f;
//                 }
//                 ESP_LOGI(TAG, "Fall-verify PAPR=%.1f(%c) Cons=%.2f(%c) Decay=%.4f/%.4f(%c) -> %s",
//                          papr, papr_ok ? 'Y':'N',
//                          cons, cons_ok ? 'Y':'N',
//                          me_peak, sys_state.motion_energy, decay_ok ? 'Y':'N',
//                          action == ACTION_FALL ? "FALL" : "reject");
//             }

//             const char *act_names[] = {"Static", "Walk", "Fall"};
//             ESP_LOGW(TAG, "[%s] confidence: %.0f%% energy: %.4f",
//                      act_names[action], sys_state.action_confidence * 100, total_energy);
//             uint8_t report_action = action == ACTION_FALL ? ACTION_FALL : ACTION_STATIC;
//             uint32_t report_now = esp_timer_get_time() / 1000;
//             bool should_report = (report_action != last_reported_action) ||
//                                  (report_action == ACTION_FALL && report_now - last_fall_report_ms >= FALL_REPORT_MIN_INTERVAL_MS);
//             bool retry_allowed = report_now - last_report_attempt_ms >= FALL_REPORT_RETRY_INTERVAL_MS;
//             if (should_report && (report_action == ACTION_FALL || retry_allowed || report_action != last_reported_action)) {
//                 last_report_attempt_ms = report_now;
//                 if (enqueue_fall_status(report_action, sys_state.action_confidence)) {
//                     last_reported_action = report_action;
//                     if (report_action == ACTION_FALL) {
//                         last_fall_report_ms = report_now;
//                     }
//                 }
//             }
//         }

//         buf_idx = (buf_idx + 1) % BASELINE_SAMPLES;
//         vTaskDelay(pdMS_TO_TICKS(1));
//     }
// }

// // ================================
// // 主函数
// // ================================
// void app_main(void) {
//     esp_err_t ret = nvs_flash_init();
//     if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
//         nvs_flash_erase();
//         nvs_flash_init();
//     }
//     esp_netif_init();
//     esp_event_loop_create_default();
//     esp_netif_create_default_wifi_sta();

//     // 挂载 SPIFFS
//     esp_vfs_spiffs_conf_t spiffs_conf = {
//         .base_path = SPIFFS_BASE_PATH,
//         .partition_label = SPIFFS_PART_LABEL,
//         .max_files = 10,
//         .format_if_mount_failed = true
//     };
//     ESP_ERROR_CHECK(esp_vfs_spiffs_register(&spiffs_conf));

//     // 加载序列样本
//     load_all_seq_from_spiffs();
//     load_pending_flag();

//     wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
//     esp_wifi_init(&cfg);

//     esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL, NULL);

//     wifi_config_t sta_cfg = {
//         .sta = {
//             .ssid = TX_AP_SSID,
//             .password = TX_AP_PASS,
//             .pmf_cfg = {.required = false, .capable = false},
//         },
//     };

//     esp_wifi_set_mode(WIFI_MODE_STA);
//     esp_wifi_set_config(WIFI_IF_STA, &sta_cfg);
//     esp_wifi_set_ps(WIFI_PS_NONE);
//     esp_wifi_start();

//     vTaskDelay(pdMS_TO_TICKS(500));
//     esp_wifi_connect();

//     csi_queue = xQueueCreate(80, sizeof(csi_packet_t));
//     status_report_queue = xQueueCreate(8, sizeof(status_report_t));
//     xTaskCreate(status_report_task, "status_report_task", 8192, NULL, 4, NULL);
//     xTaskCreate(csi_task, "csi_task", 40960, NULL, 5, NULL);

//     ESP_LOGI(TAG, "======================================");
//     ESP_LOGI(TAG, "   🚀 RX DTW Sequence Recognition");
//     ESP_LOGI(TAG, "   SPIFFS storage, Haar DWT feature");
//     ESP_LOGI(TAG, "======================================");
// }

// // ================================
// // 滤波器
// // ================================
// void hampel_filter(float *data, int len, int window, float threshold) {
//     for (int i = 0; i < len; i++) {
//         int s = i < window ? 0 : i - window;
//         int e = i > len - window ? len - 1 : i + window;
//         int wlen = e - s + 1;
//         float sorted[wlen];
//         memcpy(sorted, &data[s], wlen * sizeof(float));
//         for (int a = 0; a < wlen; a++) {
//             for (int b = 0; b < wlen - a - 1; b++) {
//                 if (sorted[b] > sorted[b + 1]) {
//                     float t = sorted[b]; sorted[b] = sorted[b + 1]; sorted[b + 1] = t;
//                 }
//             }
//         }
//         data[i] = sorted[wlen / 2];
//     }
// }

// void gaussian_filter(float *data, int len, float sigma) {
//     float temp[len];
//     memcpy(temp, data, len * sizeof(float));
//     for (int i = 1; i < len - 1; i++) {
//         data[i] = (temp[i - 1] + temp[i] + temp[i + 1]) / 3.0f;
//     }
// }

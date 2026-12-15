#include "raspberry_camera.h"
#include "esp_log.h"
#include "esp_http_client.h"
#include "cJSON.h"
#include "application.h"
#include "sdkconfig.h"   // 用于读取 Kconfig 配置

static const char* TAG = "RaspberryCamera";

RaspberryCamera::RaspberryCamera() {}
RaspberryCamera::~RaspberryCamera() {}

bool RaspberryCamera::Initialize() {
    ESP_LOGI(TAG, "摄像头初始化完成");
    connected_ = true;
    return true;
}

std::string RaspberryCamera::GetServerUrl() {
    // 从 Kconfig 读取树莓派 IP 和端口
    std::string ip = CONFIG_RASPBERRY_PI_IP;
    int port = CONFIG_RASPBERRY_PI_PORT;
    return "http://" + ip + ":" + std::to_string(port);
}

std::string RaspberryCamera::SendHttpRequest(const std::string& path, const std::string& json_data) {
    std::string url = GetServerUrl() + path;
    ESP_LOGI(TAG, "Sending HTTP request to %s", url.c_str());

    esp_http_client_config_t config = {};
    config.url = url.c_str();
    config.method = HTTP_METHOD_POST;          // 默认 POST
    config.timeout_ms = 5000;
    config.buffer_size_tx = 2048;

    // 对于 GET 请求，单独处理
    bool is_get = (json_data.empty() && path.find("get_latest_emotion") != std::string::npos);
    if (is_get) {
        config.method = HTTP_METHOD_GET;
    }

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == NULL) {
        ESP_LOGE(TAG, "Failed to initialize HTTP client");
        return "{\"status\":\"error\",\"message\":\"client init failed\"}";
    }

    esp_http_client_set_header(client, "Content-Type", "application/json");
    if (!is_get && !json_data.empty()) {
        esp_http_client_set_post_field(client, json_data.c_str(), json_data.length());
    }

    esp_err_t err = esp_http_client_perform(client);
    std::string response_str;
    if (err == ESP_OK) {
        int status_code = esp_http_client_get_status_code(client);
        ESP_LOGI(TAG, "HTTP %s -> status=%d", url.c_str(), status_code);
        if (status_code == 200) {
            int content_length = esp_http_client_get_content_length(client);
            if (content_length > 0) {
                char *buffer = (char*)malloc(content_length + 1);
                if (buffer) {
                    int read_len = esp_http_client_read_response(client, buffer, content_length);
                    if (read_len >= 0) {
                        buffer[read_len] = '\0';
                        response_str = std::string(buffer);
                    }
                    free(buffer);
                }
            } else {
                // 没有响应体，返回空对象
                response_str = "{}";
            }
        } else {
            ESP_LOGW(TAG, "HTTP request failed with status: %d", status_code);
            response_str = "{\"status\":\"error\",\"message\":\"HTTP " + std::to_string(status_code) + "\"}";
        }
    } else {
        ESP_LOGE(TAG, "HTTP request failed: %s", esp_err_to_name(err));
        response_str = "{\"status\":\"error\",\"message\":\"" + std::string(esp_err_to_name(err)) + "\"}";
    }

    esp_http_client_cleanup(client);
    return response_str;
}

void RaspberryCamera::InitializeTools() {
#ifdef CONFIG_RASPBERRY_PI_ENABLE
    McpServer::GetInstance().AddTool(
        "camera.enroll_person",
        "人脸录入",
        PropertyList(std::vector<Property>({
            Property("name", kPropertyTypeString, "姓名")
        })),
        [this](const PropertyList& props) -> ReturnValue {
            return this->StartEnrollment(props["name"].value<std::string>());
        }
    );

    McpServer::GetInstance().AddTool(
        "camera.start_emotion_detection",
        "启动情绪检测",
        PropertyList(std::vector<Property>({
            Property("duration", kPropertyTypeInteger, 0, 0, 3600)
        })),
        [this](const PropertyList& props) -> ReturnValue {
            return this->StartEmotionDetection(props["duration"].value<int>());
        }
    );

    McpServer::GetInstance().AddTool(
        "camera.stop_emotion_detection",
        "停止情绪检测",
        PropertyList(),
        [this](const PropertyList& props) -> ReturnValue {
            return this->StopEmotionDetection();
        }
    );

    McpServer::GetInstance().AddTool(
        "camera.get_latest_emotion",
        "获取当前情绪",
        PropertyList(),
        [this](const PropertyList& props) -> ReturnValue {
            return this->GetLatestEmotion();
        }
    );

    ESP_LOGI(TAG, "MCP工具注册完成");
#else
    ESP_LOGW(TAG, "树莓派相机功能未启用，跳过MCP工具注册");
#endif
}

std::string RaspberryCamera::StartEnrollment(const std::string& name) {
    cJSON *json = cJSON_CreateObject();
    cJSON_AddStringToObject(json, "name", name.c_str());
    char *json_str = cJSON_PrintUnformatted(json);
    std::string response = SendHttpRequest("/enroll_person", json_str);
    cJSON_free(json_str);
    cJSON_Delete(json);

    cJSON *resp = cJSON_Parse(response.c_str());
    std::string result = "录入失败";
    if (resp) {
        cJSON *msg = cJSON_GetObjectItem(resp, "message");
        if (cJSON_IsString(msg)) {
            result = msg->valuestring;
        } else {
            cJSON *status = cJSON_GetObjectItem(resp, "status");
            if (cJSON_IsString(status) && strcmp(status->valuestring, "ok") == 0) {
                result = "录入成功：" + name;
            }
        }
        cJSON_Delete(resp);
    }
    return result;
}

std::string RaspberryCamera::StartEmotionDetection(int duration) {
    cJSON *json = cJSON_CreateObject();
    cJSON_AddNumberToObject(json, "duration", duration);
    char *json_str = cJSON_PrintUnformatted(json);
    std::string response = SendHttpRequest("/start_emotion_detection", json_str);
    cJSON_free(json_str);
    cJSON_Delete(json);

    cJSON *resp = cJSON_Parse(response.c_str());
    std::string result = "启动情绪检测失败";
    if (resp) {
        cJSON *msg = cJSON_GetObjectItem(resp, "message");
        if (cJSON_IsString(msg)) {
            result = msg->valuestring;
        }
        cJSON_Delete(resp);
    }
    return result;
}

std::string RaspberryCamera::StopEmotionDetection() {
    std::string response = SendHttpRequest("/stop_emotion_detection", "{}");
    cJSON *resp = cJSON_Parse(response.c_str());
    std::string result = "停止情绪检测失败";
    if (resp) {
        cJSON *msg = cJSON_GetObjectItem(resp, "message");
        if (cJSON_IsString(msg)) {
            result = msg->valuestring;
        }
        cJSON_Delete(resp);
    }
    return result;
}

std::string RaspberryCamera::GetLatestEmotion() {
    std::string response = SendHttpRequest("/get_latest_emotion", "");
    cJSON *resp = cJSON_Parse(response.c_str());
    std::string result = "无法获取情绪";
    if (resp) {
        cJSON *emotion = cJSON_GetObjectItem(resp, "emotion");
        if (cJSON_IsString(emotion)) {
            result = std::string("当前情绪：") + emotion->valuestring;
        }
        cJSON *confidence = cJSON_GetObjectItem(resp, "confidence");
        if (cJSON_IsNumber(confidence)) {
            result += "，置信度：" + std::to_string(confidence->valuedouble);
        }
        cJSON_Delete(resp);
    }
    return result;
}
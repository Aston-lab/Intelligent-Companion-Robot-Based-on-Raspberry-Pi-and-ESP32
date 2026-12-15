#ifndef __RASPBERRY_CAMERA_H__
#define __RASPBERRY_CAMERA_H__

#include <string>
#include "mcp_server.h"

class RaspberryCamera {
public:
    RaspberryCamera();
    ~RaspberryCamera();

    bool Initialize();
    bool IsConnected() const { return connected_; }
    void InitializeTools();

    std::string StartEnrollment(const std::string& person_name);
    std::string StartEmotionDetection(int duration_seconds = 0);
    std::string StopEmotionDetection();
    std::string GetLatestEmotion();

private:
    bool connected_ = false;
    std::string latest_emotion_ = "unknown";
    
    std::string SendHttpRequest(const std::string& path, const std::string& json_data = "");
    std::string GetServerUrl();
};

#endif // RASPBERRY_CAMERA_H
#ifndef DEBUG_VISUALIZATION_H
#define DEBUG_VISUALIZATION_H

#include "config.h"
#include <opencv2/opencv.hpp>
#include <queue>
#include <mutex>
#include <thread>
#include <memory>
#include <vector>
#include <string>
#include <atomic>
#include "json/json.h"

#include <json/json.h>
#include <map>
#include <string>
#include <mutex>
#include <sstream>

class VaribleContainer {
private:
    std::map<std::string, int*> ints;
    std::map<std::string, double*> doubles;
    std::map<std::string, std::string*> strings;
    std::mutex mtx;

    bool existsLocked(const std::string& name) const {
        return ints.count(name) || doubles.count(name) || strings.count(name);
    }

public:
    VaribleContainer() = default;
    ~VaribleContainer() = default;

    bool BindVarbileAsInt(const std::string& name, int* addr) {
        if (!addr) return false;
        std::lock_guard<std::mutex> lock(mtx);
        if (existsLocked(name)) return false;
        ints[name] = addr;
        return true;
    }

    bool BindVarbileAsDouble(const std::string& name, double* addr) {
        if (!addr) return false;
        std::lock_guard<std::mutex> lock(mtx);
        if (existsLocked(name)) return false;
        doubles[name] = addr;
        return true;
    }

    bool BindVarbileAsString(const std::string& name, std::string* addr) {
        if (!addr) return false;
        std::lock_guard<std::mutex> lock(mtx);
        if (existsLocked(name)) return false;
        strings[name] = addr;
        return true;
    }

    bool Delete(const std::string& name) {
        std::lock_guard<std::mutex> lock(mtx);
        size_t erased = 0;
        erased += ints.erase(name);
        erased += doubles.erase(name);
        erased += strings.erase(name);
        return erased > 0;
    }

    std::string GenerateJson() {
        std::lock_guard<std::mutex> lock(mtx);

        Json::Value root;
        Json::Value vars(Json::arrayValue);

        // ints
        for (const auto& kv : ints) {
            Json::Value obj;
            obj["name"] = kv.first;
            obj["type"] = "int";
            obj["value"] = kv.second ? std::to_string(*(kv.second)) : "";
            vars.append(obj);
        }

        // doubles
        for (const auto& kv : doubles) {
            Json::Value obj;
            obj["name"] = kv.first;
            obj["type"] = "double";
            obj["value"] = kv.second ? std::to_string(*(kv.second)) : "";
            vars.append(obj);
        }

        // strings
        for (const auto& kv : strings) {
            Json::Value obj;
            obj["name"] = kv.first;
            obj["type"] = "string";
            obj["value"] = kv.second ? *(kv.second) : "";
            vars.append(obj);
        }

        root["variables"] = vars;

        Json::StreamWriterBuilder writer;
        writer["indentation"] = ""; // 去掉缩进
        return Json::writeString(writer, root);
    }

    // 查询接口
    bool GetInt(const std::string& name, int& out) {
        std::lock_guard<std::mutex> lock(mtx);
        auto it = ints.find(name);
        if (it == ints.end() || !it->second) return false;
        out = *(it->second);
        return true;
    }

    bool GetDouble(const std::string& name, double& out) {
        std::lock_guard<std::mutex> lock(mtx);
        auto it = doubles.find(name);
        if (it == doubles.end() || !it->second) return false;
        out = *(it->second);
        return true;
    }

    bool GetString(const std::string& name, std::string& out) {
        std::lock_guard<std::mutex> lock(mtx);
        auto it = strings.find(name);
        if (it == strings.end() || !it->second) return false;
        out = *(it->second);
        return true;
    }

    // 设置接口
    bool SetInt(const std::string& name, int v) {
        std::lock_guard<std::mutex> lock(mtx);
        auto it = ints.find(name);
        if (it == ints.end() || !it->second) return false;
        *(it->second) = v;
        return true;
    }

    bool SetDouble(const std::string& name, double v) {
        std::lock_guard<std::mutex> lock(mtx);
        auto it = doubles.find(name);
        if (it == doubles.end() || !it->second) return false;
        *(it->second) = v;
        return true;
    }

    bool SetString(const std::string& name, const std::string& v) {
        std::lock_guard<std::mutex> lock(mtx);
        auto it = strings.find(name);
        if (it == strings.end() || !it->second) return false;
        *(it->second) = v;
        return true;
    }

    bool UpdateVariableByType(const std::string& name, const std::string& type, const std::string& valueStr) {
        if (type == "int") {
            try { return SetInt(name, std::stoi(valueStr)); }
            catch (...) { return false; }
        } else if (type == "double") {
            try { return SetDouble(name, std::stod(valueStr)); }
            catch (...) { return false; }
        } else if (type == "string") {
            return SetString(name, valueStr);
        }
        return false;
    }
};


// Color structure for drawing
struct DebugColor {
    uint8_t r, g, b;
    
    DebugColor(uint8_t red = 0, uint8_t green = 0, uint8_t blue = 0) 
        : r(red), g(green), b(blue) {}
};

// Drawing command types
enum class DebugDrawCommandType {
    POINT,
    LINE
};

// Base command structure
struct DebugDrawCommand {
    DebugDrawCommandType type;
    DebugColor color;
    int layer;  // For z-ordering if needed
    
    DebugDrawCommand(DebugDrawCommandType t, DebugColor c, int l = 0) 
        : type(t), color(c), layer(l) {}
    virtual ~DebugDrawCommand() = default;
};

// Point drawing command
struct PointCommand : public DebugDrawCommand {
    int x, y;
    int radius;
    
    PointCommand(int x_pos, int y_pos, int rad, DebugColor col, int layer = 0)
        : DebugDrawCommand(DebugDrawCommandType::POINT, col, layer), 
          x(x_pos), y(y_pos), radius(rad) {}
};

// Line drawing command
struct LineCommand : public DebugDrawCommand {
    int x1, y1, x2, y2;
    int width;
    
    LineCommand(int x1_pos, int y1_pos, int x2_pos, int y2_pos, 
                int w, DebugColor col, int layer = 0)
        : DebugDrawCommand(DebugDrawCommandType::LINE, col, layer),
          x1(x1_pos), y1(y1_pos), x2(x2_pos), y2(y2_pos), width(w) {}
};

// Drawing manager forward declaration
class DebugDrawManager;

// Global drawing manager instance
extern std::unique_ptr<DebugDrawManager> g_debug_draw_manager;

// Forward declaration for the HTTP server and TCP streamer classes
class SimpleHttpServer;
class TcpImageStreamer;

// Drawing manager class declaration
class DebugDrawManager {
public:
    DebugDrawManager();
    ~DebugDrawManager();

    // Add a point drawing command to the queue
    void addPoint(int x, int y, int radius, DebugColor color, int layer = 0);

    // Add a line drawing command to the queue
    void addLine(int x1, int y1, int x2, int y2, int width, DebugColor color, int layer = 0);

    // Overlay all pending drawing commands onto the image
    cv::Mat overlayDrawings(const cv::Mat& input_image);

    // Clear all pending commands
    void clearCommands();

    // Initialize the web server
    void initializeWebServer(int port = 8080);

    // Publish image to web
    void publishImage(const cv::Mat& image);

    // Publish console message to event console
    void publishEventMessage(const std::string& apartment, const std::string& message);

    // Publish key-value pair to variable console
    void publishVariable(const std::string& key, const std::string& value);

    void publishVariable();

    void publishPropertyVariable();

    

    // Start the web server thread
    void startWebServer();

    // Stop the web server
    void stopWebServer();

    // Helper methods for HTTP server access
    std::mutex& getImageMutex() { return image_mutex_; }
    std::mutex& getConsoleMutex() { return console_mutex_; }
    cv::Mat& getCurrentImage() { return current_image_; }
    std::map<std::string, std::string>& getVariableConsoleData() { return variable_console_data_; }
    std::vector<std::pair<std::string, std::string>>& getEventConsoleData() { return event_console_data_; }
    void ChangeVarible();
    void ChangePropertyVarible();
    // Streaming control
    void setStreamingPaused(bool paused) { streaming_paused_ = paused; }
    bool isStreamingPaused() const { return streaming_paused_; }

    // TCP image caching methods
    void setCachedTcpImage(const std::vector<uchar>& image_data);
    std::vector<uchar>& getCachedTcpImage() { return cached_tcp_image_; }
    std::mutex& getTcpImageMutex() { return tcp_image_mutex_; }
    std::unique_ptr<VaribleContainer> varibleContainer_;
    std::unique_ptr<VaribleContainer> propertyVaribleContainer_;
private:
    std::string sendVaribleJson_;
    std::string sendPropertyVaribleJson_;
    Json::Value changeVaribleJson_;
    std::atomic<bool> ischangeVarible = true;
    Json::Value changePropertyVaribleJson_;
    std::atomic<bool> ischangePropertyVarible = true;
    std::queue<std::unique_ptr<DebugDrawCommand>> command_queue_;
    std::mutex queue_mutex_;
    std::mutex image_mutex_;
    std::mutex console_mutex_;
    std::mutex tcp_image_mutex_;

    cv::Mat current_image_;
    std::vector<uchar> cached_tcp_image_;  // Cached TCP image data for HTTP serving
    std::map<std::string, std::string> variable_console_data_;  // Key-value pairs
    std::vector<std::pair<std::string, std::string>> event_console_data_;  // Apartment-message pairs
    std::chrono::steady_clock::time_point last_console_update_time_;
    std::atomic<bool> web_server_running_;
    int web_server_port_;
    std::atomic<bool> streaming_paused_;  // For pause/start functionality

    std::unique_ptr<SimpleHttpServer> http_server_;
    std::unique_ptr<TcpImageStreamer> tcp_streamer_;

    void webServerThread();
    void processCommands(cv::Mat& image);
    std::string getCurrentTime();

    friend class SimpleHttpServer;
    friend class TcpImageStreamer;
};

// Initialize the global drawing manager
void initializeDebugDrawManager();

// Cleanup the global drawing manager
void cleanupDebugDrawManager();

#ifdef DEBUG
    // Debug drawing macros when DEBUG is defined
    #define DEBUG_DRAW_POINT(x, y, radius, color) \
        do { \
            if (g_debug_draw_manager) { \
                g_debug_draw_manager->addPoint(x, y, radius, color); \
            } \
        } while(0)
    
    #define DEBUG_DRAW_LINE(x1, y1, x2, y2, width, color) \
        do { \
            if (g_debug_draw_manager) { \
                g_debug_draw_manager->addLine(x1, y1, x2, y2, width, color); \
            } \
        } while(0)
    
    #define DEBUG_OVERLAY_DRAWINGS(img) \
        (g_debug_draw_manager ? g_debug_draw_manager->overlayDrawings(img) : img)
    
    #define DEBUG_PUBLISH_IMAGE(img) \
        do { \
            if (g_debug_draw_manager) { \
                g_debug_draw_manager->publishImage(img); \
            } \
        } while(0)
    
    #define DEBUG_EVENT_MESSAGE(apartment, msg) \
        do { \
            if (g_debug_draw_manager) { \
                g_debug_draw_manager->publishEventMessage(apartment, msg); \
            } \
        } while(0)

    #define DEBUG_PUBLISH_VARIBLE() \
        do { \
            if (g_debug_draw_manager) { \
                g_debug_draw_manager->publishVariable(); \
            } \
        } while(0)
    #define DEBUG_PUBLISH_PROPERTY_VARIBLE() \
        do { \
            if (g_debug_draw_manager) { \
                g_debug_draw_manager->publishPropertyVariable(); \
            } \
        } while(0)

    #define DEBUG_START_WEBSERVER(port) \
        do { \
            if (g_debug_draw_manager) { \
                g_debug_draw_manager->initializeWebServer(port); \
                g_debug_draw_manager->startWebServer(); \
            } \
        } while(0)

    #define DEBUG_STOP_WEBSERVER() \
        do { \
            if (g_debug_draw_manager) { \
                g_debug_draw_manager->stopWebServer(); \
            } \
        } while(0)

    #define DEBUG_PAUSE_STREAMING() \
        do { \
            if (g_debug_draw_manager) { \
                g_debug_draw_manager->setStreamingPaused(true); \
            } \
        } while(0)

    #define DEBUG_RESUME_STREAMING() \
        do { \
            if (g_debug_draw_manager) { \
                g_debug_draw_manager->setStreamingPaused(false); \
            } \
        } while(0)
    #define DEBUG_BIND_VARIABLE_INT(name,addr) \
        do { \
            if (g_debug_draw_manager) { \
                static_assert(std::is_same<decltype(addr), int*>::value, "addr 不是 int* 类型"); \
                g_debug_draw_manager->varibleContainer_->BindVarbileAsInt(name,addr); \
            } \
        } while(0)
    #define DEBUG_BIND_VARIABLE_DOUBLE(name,addr) \
        do { \
            if (g_debug_draw_manager) { \
                static_assert(std::is_same<decltype(addr), double*>::value, "addr 不是 double* 类型"); \
                g_debug_draw_manager->varibleContainer_->BindVarbileAsDouble(name,addr); \
            } \
        } while(0)
    #define DEBUG_BIND_VARIABLE_STRING(name,addr) \
        do { \
            if (g_debug_draw_manager) { \
                static_assert(std::is_same<decltype(addr), std::string*>::value, "addr 不是 string* 类型"); \
                g_debug_draw_manager->varibleContainer_->BindVarbileAsString(name,addr); \
            } \
        } while(0)
    #define DEBUG_BIND_PROPERTY_VARIABLE_INT(name,addr) \
        do { \
            if (g_debug_draw_manager) { \
                static_assert(std::is_same<decltype(addr), int*>::value, "addr 不是 int* 类型"); \
                g_debug_draw_manager->propertyVaribleContainer_->BindVarbileAsInt(name,addr); \
            } \
        } while(0)
    #define DEBUG_BIND_PROPERTY_VARIABLE_DOUBLE(name,addr) \
        do { \
            if (g_debug_draw_manager) { \
                static_assert(std::is_same<decltype(addr), double*>::value, "addr 不是 double* 类型"); \
                g_debug_draw_manager->propertyVaribleContainer_->BindVarbileAsDouble(name,addr); \
            } \
        } while(0)
    #define DEBUG_BIND_PROPERTY_VARIABLE_STRING(name,addr) \
        do { \
            if (g_debug_draw_manager) { \
                static_assert(std::is_same<decltype(addr), std::string*>::value, "addr 不是 string* 类型"); \
                g_debug_draw_manager->varibleContainer_->BindVarbileAsString(name,addr); \
            } \
        } while(0)
    #define DEBUG_DELETE_VARIABLE(name) \
        do { \
            if (g_debug_draw_manager) { \
                g_debug_draw_manager->varibleContainer_->Delete(name); \
            } \
        } while(0)
     #define DEBUG_CHANGE_VARIBLE() \
     do { \
            if (g_debug_draw_manager) { \
                g_debug_draw_manager->ChangeVarible(); \
            } \
        } while(0)
     #define DEBUG_CHANGE_PROPERTY_VARIBLE() \
    do { \
        if (g_debug_draw_manager) { \
            g_debug_draw_manager->ChangePropertyVarible(); \
        } \
    } while(0)
#else
    // Empty macros when DEBUG is not defined
    #define DEBUG_DRAW_POINT(x, y, radius, color) do {} while(0)
    #define DEBUG_DRAW_LINE(x1, y1, x2, y2, width, color) do {} while(0)
    #define DEBUG_OVERLAY_DRAWINGS(img) (img)
    #define DEBUG_PUBLISH_IMAGE(img) do {} while(0)
    #define DEBUG_PUBLISH_VARIBLE() do {} while(0)
    #define DEBUG_PUBLISH_PROPERTY_VARIBLE() do {} while(0)
    #define DEBUG_EVENT_MESSAGE(apartment, msg) do {} while(0)
    #define DEBUG_VARIABLE(key, value) do {} while(0)
    #define DEBUG_BIND_VARIABLE_INT(name,addr) do {} while(0)
    #define DEBUG_BIND_VARIABLE_DOUBLE(name,addr) do {} while(0)
    #define DEBUG_BIND_VARIABLE_STRING(name,addr) do {} while(0)
    #define DEBUG_BIND_PROPERTY_VARIABLE_INT(name,addr) do {} while(0)
    #define DEBUG_BIND_PROPERTY_VARIABLE_DOUBLE(name,addr) do {} while(0)
    #define DEBUG_BIND_PROPERTY_VARIABLE_STRING(name,addr) do {} while(0)
    #define DEBUG_DELETE_VARIABLE(name) do {} while(0)
    #define DEBUG_START_WEBSERVER(port) do {} while(0)
    #define DEBUG_STOP_WEBSERVER() do {} while(0)
    #define DEBUG_PAUSE_STREAMING() do {} while(0)
    #define DEBUG_RESUME_STREAMING() do {} while(0)
    #define DEBUG_CHANGE_VARIBLE() do {} while(0)
    #define DEBUG_CHANGE_PROPERTY_VARIBLE() do {} while(0)

#endif

// Common colors for convenience
namespace DebugColors {
    static const DebugColor RED(255, 0, 0);
    static const DebugColor GREEN(0, 255, 0);
    static const DebugColor BLUE(0, 0, 255);
    static const DebugColor WHITE(255, 255, 255);
    static const DebugColor BLACK(0, 0, 0);
    static const DebugColor YELLOW(255, 255, 0);
    static const DebugColor CYAN(0, 255, 255);
    static const DebugColor MAGENTA(255, 0, 255);
    static const DebugColor ORANGE(255, 165, 0);
    static const DebugColor PURPLE(128, 0, 128);
}

#endif // DEBUG_VISUALIZATION_H
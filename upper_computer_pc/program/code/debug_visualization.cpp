#include "debug_visualization.h"
#include <iostream>
#include <sstream>
#include <thread>
#include <chrono>
#include <map>
#include <vector>
#include <fstream>
#include <map>
#include "my_log.h"
#include "json/json.h"

#ifdef _WIN32
    #include <winsock2.h>
    #include <ws2tcpip.h>
    #pragma comment(lib, "ws2_32.lib")
    #define close closesocket
    #define socklen_t int
    #define usleep(x) Sleep((x)/1000)
#else
    #include <sys/socket.h>
    #include <netinet/in.h>
    #include <arpa/inet.h>
    #include <unistd.h>
    #include <cstring>
#endif

// 忽略 SIGPIPE (Linux)
#ifndef _WIN32
#include <signal.h>
#endif


ssize_t safeSend(int fd, const void* buf, size_t len) {
    ssize_t ret = send(fd, buf, len, MSG_NOSIGNAL);
    if (ret <= 0) {
        if (errno == EPIPE || errno == ECONNRESET) {
            return -1;  // 客户端已断开
        }
    }
    return ret;
}

ssize_t safeSend(int fd, const std::string& s) {
    return safeSend(fd, s.data(), s.size());
}


// TCP streamer implementation for sending images over TCP
class TcpImageStreamer {
private:
    int server_socket_;
    int client_socket_;
    struct sockaddr_in server_addr_;
    std::atomic<bool> running_;
    std::thread stream_thread_;
    DebugDrawManager* manager_;
    int port_;
    std::mutex client_mutex_;  // Mutex to protect client socket access

public:
    TcpImageStreamer(DebugDrawManager* mgr, int port) : server_socket_(-1), client_socket_(-1), running_(false), manager_(mgr), port_(port) {
        memset(&server_addr_, 0, sizeof(server_addr_));
    }

    ~TcpImageStreamer() {
        stop();
    }

    bool start() {
        if (running_) return false;

#ifdef _WIN32
        WSADATA wsaData;
        if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) {
            std::cerr << "WSAStartup failed" << std::endl;
            return false;
        }
#endif

        // Create TCP socket
        if ((server_socket_ = socket(AF_INET, SOCK_STREAM, 0)) < 0) {
            std::cerr << "TCP socket creation failed" << std::endl;
            return false;
        }

        // Allow reuse of address
        int opt = 1;
        if (setsockopt(server_socket_, SOL_SOCKET, SO_REUSEADDR, (char*)&opt, sizeof(opt)) < 0) {
            std::cerr << "Setsockopt failed" << std::endl;
            return false;
        }

        // Configure server address
        server_addr_.sin_family = AF_INET;
        server_addr_.sin_port = htons(port_);
        server_addr_.sin_addr.s_addr = INADDR_ANY;  // Accept connections on any interface

        if (bind(server_socket_, (struct sockaddr*)&server_addr_, sizeof(server_addr_)) < 0) {
            std::cerr << "Bind failed" << std::endl;
            return false;
        }

        if (listen(server_socket_, 1) < 0) {  // Allow only one client at a time
            std::cerr << "Listen failed" << std::endl;
            return false;
        }

        running_ = true;
        stream_thread_ = std::thread(&TcpImageStreamer::serverLoop, this);

        std::cout << "TCP image streamer started on port " << port_ << std::endl;
        return true;
    }

    void stop() {
        if (!running_) return;

        running_ = false;

        // Close client socket if connected
        {
            std::lock_guard<std::mutex> lock(client_mutex_);
            if (client_socket_ >= 0) {
#ifdef _WIN32
                closesocket(client_socket_);
#else
                close(client_socket_);
#endif
                client_socket_ = -1;
            }
        }

        // Close server socket
        if (server_socket_ >= 0) {
#ifdef _WIN32
            closesocket(server_socket_);
#else
            close(server_socket_);
#endif
        }

        if (stream_thread_.joinable()) {
            stream_thread_.join();
        }

#ifdef _WIN32
        WSACleanup();
#endif
    }

private:
    void serverLoop() {
        while (running_) {
            struct sockaddr_in client_addr;
            socklen_t addr_len = sizeof(client_addr);

            // Accept new client connection
            int new_client_socket = accept(server_socket_, (struct sockaddr*)&client_addr, &addr_len);
            if (new_client_socket < 0) {
                if (running_) {
                    std::cerr << "Accept failed" << std::endl;
                }
                continue;
            }

            // Disconnect previous client if connected
            {
                std::lock_guard<std::mutex> lock(client_mutex_);
                if (client_socket_ >= 0) {
#ifdef _WIN32
                    closesocket(client_socket_);
#else
                    close(client_socket_);
#endif
                }
                client_socket_ = new_client_socket;
            }

            std::cout << "New client connected for image streaming" << std::endl;

            // Start streaming to this client
            streamToClient();
        }
    }

    void streamToClient() {
        while (running_) {
            if (manager_ && !manager_->isStreamingPaused()) {
                // Get the current image from manager and apply any pending drawing commands
                cv::Mat image;
                {
                    std::lock_guard<std::mutex> lock(manager_->getImageMutex());
                    if (!manager_->getCurrentImage().empty()) {
                        // Just get the current image which should already have drawings applied by publishImage
                        image = manager_->getCurrentImage().clone();
                    }
                }

                if (!image.empty()) {
                    // Encode image to JPEG
                    std::vector<uchar> encoded_image;
                    cv::imencode(".jpg", image, encoded_image, {cv::IMWRITE_JPEG_QUALITY, 85});

                    // Send image data via TCP with size header to ensure complete transmission
                    sendImageOverTcp(encoded_image);

                    // Also cache the image in the manager for fallback HTTP serving
                    manager_->setCachedTcpImage(encoded_image);
                }
                // Sleep for 33ms to achieve ~30fps
                std::this_thread::sleep_for(std::chrono::milliseconds(33));
            } else {
                // If paused, sleep longer to reduce CPU usage
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }
    }

   void sendImageOverTcp(const std::vector<uchar>& image_data) {
    int local_client_socket = -1;

    {
        std::lock_guard<std::mutex> lock(client_mutex_);
        if (client_socket_ < 0) return;
        local_client_socket = client_socket_;
    }

    uint32_t img_size = htonl(static_cast<uint32_t>(image_data.size()));
    if (send(local_client_socket, reinterpret_cast<const char*>(&img_size), sizeof(img_size), 0) <= 0) {
        std::lock_guard<std::mutex> lock(client_mutex_);
        if (client_socket_ == local_client_socket) {
#ifdef _WIN32
            closesocket(client_socket_);
#else
            close(client_socket_);
#endif
            client_socket_ = -1;
        }
        return;
    }

    const size_t chunk_size = 8192;
    size_t sent = 0;
    while (sent < image_data.size()) {
        size_t to_send = std::min(chunk_size, image_data.size() - sent);
        ssize_t result = send(local_client_socket, reinterpret_cast<const char*>(image_data.data()) + sent, to_send, 0);
        if (result <= 0) {
            std::lock_guard<std::mutex> lock(client_mutex_);
            if (client_socket_ == local_client_socket) {
#ifdef _WIN32
                closesocket(client_socket_);
#else
                close(client_socket_);
#endif
                client_socket_ = -1;
            }
            return;
        }
        sent += result;
    }
}

};

// Simple HTTP server implementation without external dependencies
class SimpleHttpServer {
private:
    int server_fd;
    int port;
    std::atomic<bool> running;
    std::thread server_thread;
    
    // Access to the DebugDrawManager instance
    DebugDrawManager* manager;

public:
    SimpleHttpServer(DebugDrawManager* mgr, int p) : server_fd(-1), port(p), running(false), manager(mgr) {}

    ~SimpleHttpServer() {
        stop();
    }

    bool start() {
        if (running) return false;

#ifdef _WIN32
        WSADATA wsaData;
        if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) {
            std::cerr << "WSAStartup failed" << std::endl;
            return false;
        }
#endif

        if ((server_fd = socket(AF_INET, SOCK_STREAM, 0)) == 0) {
            std::cerr << "Socket creation failed" << std::endl;
            return false;
        }

        int opt = 1;
        if (setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, (char*)&opt, sizeof(opt))) {
            std::cerr << "Setsockopt failed" << std::endl;
            return false;
        }

        struct sockaddr_in address;
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = INADDR_ANY;
        address.sin_port = htons(port);

        if (bind(server_fd, (struct sockaddr*)&address, sizeof(address)) < 0) {
            std::cerr << "Bind failed" << std::endl;
            return false;
        }

        if (listen(server_fd, 3) < 0) {
            std::cerr << "Listen failed" << std::endl;
            return false;
        }

        running = true;
        server_thread = std::thread(&SimpleHttpServer::serverLoop, this);

        std::cout << "Debug visualization server started on port " << port << std::endl;
        return true;
    }

    void stop() {
        if (!running) return;

        running = false;

        if (server_fd >= 0) {
#ifdef _WIN32
            closesocket(server_fd);
#else
            close(server_fd);
#endif
        }

        if (server_thread.joinable()) {
            server_thread.join();
        }

#ifdef _WIN32
        WSACleanup();
#endif
    }

private:
    void sendVariableData(int client_fd) {
        if(!manager) return;

        std::lock_guard<std::mutex> lock(manager->getConsoleMutex());

        // std::string json = manager->varibleContainer_->GenerateJson();

        sendResponse(client_fd, "application/json", manager->sendVaribleJson_);
    }
    void sendPropertyVariableData(int client_fd) {
        if(!manager) return;

        std::lock_guard<std::mutex> lock(manager->getConsoleMutex());

        // std::string json = manager->varibleContainer_->GenerateJson();

        sendResponse(client_fd, "application/json", manager->sendPropertyVaribleJson_);
    }
    void serverLoop() {
        while (running) {
            struct sockaddr_in client_addr;
            socklen_t addr_len = sizeof(client_addr);

            int client_fd = accept(server_fd, (struct sockaddr*)&client_addr, &addr_len);
            if (client_fd < 0) {
                if (running) {
                    std::cerr << "Accept failed" << std::endl;
                }
                continue;
            }

            // Handle client request in a separate thread
            std::thread(&SimpleHttpServer::handleRequest, this, client_fd).detach();
        }
    }

    void safeSend(int client_fd, const std::string& data) {
    #ifndef _WIN32
        // send 时避免 SIGPIPE 崩溃
        ssize_t ret = send(client_fd, data.c_str(), data.size(), MSG_NOSIGNAL);
        if (ret <= 0) {
            perror("send failed");
            close(client_fd);
            throw std::runtime_error("Client disconnected");
        }
    #else
        int ret = send(client_fd, data.c_str(), (int)data.size(), 0);
        if (ret == SOCKET_ERROR) {
            std::cerr << "send failed: " << WSAGetLastError() << std::endl;
            closesocket(client_fd);
            throw std::runtime_error("Client disconnected");
        }
    #endif
    }

    void handleRequest(int client_fd) {
      #ifndef _WIN32
    static bool sigpipe_ignored = false;
    if (!sigpipe_ignored) {
        signal(SIGPIPE, SIG_IGN);
        sigpipe_ignored = true;
    }
#endif

    char buffer[4096] = {0};
    int read_result = recv(client_fd, buffer, sizeof(buffer) - 1, 0);
    if (read_result <= 0) {
#ifdef _WIN32
        closesocket(client_fd);
#else
        close(client_fd);
#endif
        return;
    }

    std::string request(buffer);
    std::string method, path;

    size_t first_space = request.find(' ');
    if (first_space != std::string::npos) {
        method = request.substr(0, first_space);
        size_t second_space = request.find(' ', first_space + 1);
        if (second_space != std::string::npos) {
            path = request.substr(first_space + 1, second_space - first_space - 1);
        }
    }

    try {
        if (path == "/") {
            sendHtmlPage(client_fd);
        } else if (path == "/stream") {
            sendImage(client_fd);
        } else if (path == "/mjpeg") {
            sendMjpegStream(client_fd);  // safeSend 内部处理
        } else if (path == "/console") {
            sendConsoleMessages(client_fd);
        } else if (path == "/tcp_stream_info") {
            sendTcpStreamInfo(client_fd);
        }
        else if (path == "/variables") {
            sendVariableData(client_fd);
        } 
        else if (path == "/update_variable" && method == "POST") {
            handleUpdateVariable(client_fd, request);
        }
        else if (path == "/property_variables") {
            sendPropertyVariableData(client_fd);
        } 
        else if (path == "/update_property_variable" && method == "POST") {
            handleUpdatePropertyVariable(client_fd, request);
        }
        else if (path == "/events") {
            sendEventData(client_fd);
        }
        else {
            send404(client_fd);
        }
    } catch (const std::exception& e) {
        std::cerr << "[handleRequest] " << e.what() << std::endl;
        // 客户端断开，已关闭 socket
        return;
    }

#ifdef _WIN32
    closesocket(client_fd);
#else
    close(client_fd);
#endif
    }

    void sendResponse(int client_fd, const std::string& content_type, const std::string& body) {
        std::string response = "HTTP/1.1 200 OK\r\n"
                              "Content-Type: " + content_type + "\r\n"
                              "Cache-Control: no-cache, no-store, must-revalidate\r\n"
                              "Pragma: no-cache\r\n"
                              "Expires: 0\r\n"
                              "Connection: close\r\n"
                              "Access-Control-Allow-Origin: *\r\n"
                              "\r\n" + body;

        send(client_fd, response.c_str(), response.length(), 0);
    }

    void send404(int client_fd) {
        std::string response = "HTTP/1.1 404 Not Found\r\n"
                              "Content-Type: text/plain\r\n"
                              "Connection: close\r\n"
                              "\r\n"
                              "404 Not Found";
        send(client_fd, response.c_str(), response.length(), 0);
    }

    void sendHtmlPage(int client_fd) {
        // Read HTML content from file - try multiple possible paths
        std::ifstream html_file;
        std::string html_content;

        // Try different possible paths for the HTML file
        std::vector<std::string> possible_paths = {
            "debug_visualization_ui.html",
            "vision_control_pkg/debug_visualization_ui.html",
            "../vision_control_pkg/debug_visualization_ui.html",
            "../../vision_control_pkg/debug_visualization_ui.html"
        };

        bool file_found = false;
        for (const auto& path : possible_paths) {
            html_file.open(path);
            if (html_file.is_open()) {
                std::string line;
                while (getline(html_file, line)) {
                    html_content += line + "\n";
                }
                html_file.close();
                file_found = true;
                break;
            }
        }

        if (!file_found) {
            // Fallback HTML in case file is not found
            html_content = "<!DOCTYPE html><html><head><title>Debug Visualization</title></head>"
                           "<body><h1>Debug Visualization UI</h1>"
                           "<p>Image: <img src=\"/stream\" width=\"640\" height=\"480\" /></p>"
                           "<div><h3>Variables:</h3><pre id=\"variables\"></pre></div>"
                           "<div><h3>Events:</h3><pre id=\"events\"></pre></div>"
                           "<button onclick=\"toggleStreaming()\" id=\"controlBtn\">Pause</button>"
                           "<script>function toggleStreaming(){/*stub*/}</script>"
                           "</body></html>";
        }

        sendResponse(client_fd, "text/html", html_content);
    }

    void handleUpdateVariable(int client_fd, const std::string& request);
    void handleUpdatePropertyVariable(int client_fd, const std::string& request);

    void sendImage(int client_fd) {
        if (!manager) {
            send404(client_fd);
            return;
        }

        // Try to get the cached TCP image first for better performance
        std::vector<uchar> encoded_image;
        {
            std::lock_guard<std::mutex> lock(manager->getTcpImageMutex());
            if (!manager->getCachedTcpImage().empty()) {
                // Use the cached TCP image data
                encoded_image = manager->getCachedTcpImage();
            }
        }

        // If no cached TCP image, fallback to the regular image
        if (encoded_image.empty()) {
            cv::Mat image;
            {
                std::lock_guard<std::mutex> lock(manager->getImageMutex());
                if (manager->getCurrentImage().empty()) {
                    // Send a placeholder image if no image is available
                    std::string placeholder = R"(HTTP/1.1 204 No Content
Connection: close

)";
                    send(client_fd, placeholder.c_str(), placeholder.length(), 0);
                    return;
                }
                image = manager->getCurrentImage().clone();
            }

            // Encode image to JPEG
            cv::imencode(".jpg", image, encoded_image, {cv::IMWRITE_JPEG_QUALITY, 85});
        }

        // Create HTTP response
        std::string headers = "HTTP/1.1 200 OK\r\n"
                             "Content-Type: image/jpeg\r\n"
                             "Content-Length: " + std::to_string(encoded_image.size()) + "\r\n"
                             "Connection: close\r\n"
                             "\r\n";

        // Send headers
        send(client_fd, headers.c_str(), headers.length(), 0);

        // Send image data
        send(client_fd, reinterpret_cast<const char*>(encoded_image.data()), encoded_image.size(), 0);
    }

    void sendEventData(int client_fd) {
    if (!manager) return;

    std::lock_guard<std::mutex> lock(manager->getConsoleMutex());

    std::string json = "[";
    bool first = true;

    for (auto& p : manager->getEventConsoleData()) {
        if (!first) json += ",";
        json += "{ \"apartment\": \"" + p.first + "\", \"message\": \"" + p.second + "\" }";
        first = false;
    }
    json += "]";

    sendResponse(client_fd, "application/json", json);
}

    void sendMjpegStream(int client_fd) {
        if (!manager) {
            send404(client_fd);
            return;
        }

        // Set up headers for MJPEG stream
        std::string headers = "HTTP/1.1 200 OK\r\n"
                             "Content-Type: multipart/x-mixed-replace; boundary=--boundary\r\n"
                             "Connection: close\r\n"
                             "Access-Control-Allow-Origin: *\r\n"
                             "\r\n";
        send(client_fd, headers.c_str(), headers.length(), 0);

        // Continuously send images as MJPEG stream for 30 seconds max to prevent indefinite blocking
        auto start_time = std::chrono::steady_clock::now();
        const auto timeout = std::chrono::seconds(30);

        while (running) {
            auto current_time = std::chrono::steady_clock::now();
            if (current_time - start_time > timeout) {
                break; // Prevent indefinite streaming
            }

            // Get the current image and apply any pending drawing commands
            cv::Mat image;
            {
                std::lock_guard<std::mutex> lock(manager->getImageMutex());
                if (!manager->getCurrentImage().empty()) {
                    image = manager->overlayDrawings(manager->getCurrentImage().clone());
                }
            }

            if (!image.empty()) {
                // Encode image to JPEG
                std::vector<uchar> encoded_image;
                cv::imencode(".jpg", image, encoded_image, {cv::IMWRITE_JPEG_QUALITY, 85});

                // Create MJPEG frame with boundary
                std::string frame_headers = "--boundary\r\n"
                                           "Content-Type: image/jpeg\r\n"
                                           "Content-Length: " + std::to_string(encoded_image.size()) + "\r\n"
                                           "\r\n";

                // Send frame headers
                // if (safeSend(client_fd, frame_headers.c_str(), frame_headers.length(), 0) <= 0) {
                //     break; // Connection closed
                // }
                safeSend(client_fd,frame_headers);

                // Send image data
#ifdef _WIN32
                if (send(client_fd, reinterpret_cast<const char*>(encoded_image.data()), encoded_image.size(), 0) <= 0) {
#else
                if (send(client_fd, reinterpret_cast<const char*>(encoded_image.data()), encoded_image.size(), MSG_NOSIGNAL) <= 0) {
#endif
                    break; // Connection closed
                }
                

                // Send frame terminator
                std::string frame_terminator = "\r\n";
#ifdef _WIN32
                if (send(client_fd, frame_terminator.c_str(), frame_terminator.length(), 0) <= 0) {
#else
                if (send(client_fd, frame_terminator.c_str(), frame_terminator.length(), MSG_NOSIGNAL) <= 0) {
#endif
                    break; // Connection closed
                }
            }

            // Sleep to control frame rate (~30fps)
            std::this_thread::sleep_for(std::chrono::milliseconds(33));
        }
    }

    void sendTcpStreamInfo(int client_fd) {
        // Send TCP stream configuration information
        std::string info = "{\n"
                          "  \"status\": \"success\",\n"
                          "  \"tcp_port\": 9876,\n"
                          "  \"mjpeg_endpoint\": \"/mjpeg\",\n"
                          "  \"message\": \"TCP image streaming is available on port 9876, MJPEG stream on /mjpeg\"\n"
                          "}";
        sendResponse(client_fd, "application/json", info);
    }

    void sendConsoleMessages(int client_fd) {
        if (!manager) {
            send404(client_fd);
            return;
        }

        std::string response;
        {
            std::lock_guard<std::mutex> lock(manager->getConsoleMutex());

            // Format variable console (key-value pairs, sorted by key)
            std::map<std::string, std::string> var_data = manager->getVariableConsoleData();
            std::string var_console = "<h3>Variables (Key-Value)</h3>\n<div class=\"variable-data\">\n<pre>\n";
            for (const auto& pair : var_data) {
                var_console += pair.first + ": " + pair.second + "\n";
            }
            var_console += "</pre>\n</div>\n";

            // Format event console (apartment-message pairs)
            std::vector<std::pair<std::string, std::string>> event_data = manager->getEventConsoleData();
            std::string event_console = "<h3>Events</h3>\n<div class=\"event-data\">\n<pre>\n";
            for (const auto& pair : event_data) {
                event_console += "[" + pair.first + "] " + pair.second + "\n";
            }
            event_console += "</pre>\n</div>\n";

            response = var_console + event_console;
        }

        // Send response with cache control headers to ensure fresh data
        std::string headers = "HTTP/1.1 200 OK\r\n"
                             "Content-Type: text/html\r\n"
                             "Cache-Control: no-cache, no-store, must-revalidate\r\n"
                             "Pragma: no-cache\r\n"
                             "Expires: 0\r\n"
                             "Connection: close\r\n"
                             "Access-Control-Allow-Origin: *\r\n"
                             "\r\n";
        try {
            send(client_fd, headers.c_str(), headers.length(), 0);
            send(client_fd, response.c_str(), response.length(), 0);
        }
        catch (std::exception e){
            LOG_ERROR("sendConsoleMessages", e.what());
        }
        
    }

    void sendUdpStreamInfo(int client_fd) {
        // Send TCP stream configuration information instead
        std::string info = "{\n"
                          "  \"status\": \"success\",\n" 
                          "  \"tcp_port\": 9876,\n"
                          "  \"message\": \"TCP image streaming is available on port 9876\"\n"
                          "}";
        sendResponse(client_fd, "application/json", info);
    }
};

// Update the DebugDrawManager implementation to use our simple HTTP server and TCP streamer
DebugDrawManager::DebugDrawManager()
    : web_server_running_(false), web_server_port_(8080), http_server_(nullptr), tcp_streamer_(nullptr), streaming_paused_(false), last_console_update_time_(std::chrono::steady_clock::now()) {
        varibleContainer_ = std::make_unique<VaribleContainer>();
        propertyVaribleContainer_ = std::make_unique<VaribleContainer>();
}

DebugDrawManager::~DebugDrawManager() {
    if (web_server_running_) {
        stopWebServer();
    }
}

void DebugDrawManager::initializeWebServer(int port) {
    web_server_port_ = port;
}

void DebugDrawManager::startWebServer() {
    if (web_server_running_) return;

    http_server_ = std::make_unique<SimpleHttpServer>(this, web_server_port_);

    // Start TCP streamer on port 9876
    tcp_streamer_ = std::make_unique<TcpImageStreamer>(this, 9876);

    web_server_running_ = http_server_->start();
    // Start TCP streamer after HTTP server is running
    if (web_server_running_) {
        tcp_streamer_->start();
    }
}

void DebugDrawManager::stopWebServer() {
    if (!web_server_running_) return;

    web_server_running_ = false;

    if (tcp_streamer_) {
        tcp_streamer_->stop();
        tcp_streamer_.reset();
    }

    if (http_server_) {
        http_server_->stop();
        http_server_.reset();
    }
}

// Make image_mutex_ and console_mutex_ public or provide access for the HTTP server
// We need to add these methods to our class - we'll keep the mutexes accessible directly

void DebugDrawManager::publishImage(const cv::Mat& image) {
    if (!web_server_running_) return;

    cv::Mat img_rgb;

    // 将输入图像统一转换为 3 通道 BGR（OpenCV 默认）
    if (image.channels() == 1) {
        // 单通道灰度图 -> 3 通道
        cv::cvtColor(image, img_rgb, cv::COLOR_GRAY2BGR);
    } else if (image.channels() == 3) {
        img_rgb = image.clone();
    } else if (image.channels() == 4) {
        // 如果是带 alpha 通道的图像，去掉 alpha
        cv::cvtColor(image, img_rgb, cv::COLOR_BGRA2BGR);
    } else {
        // 其他情况，直接复制并警告
        img_rgb = image.clone();
        std::cerr << "Warning: image has " << image.channels() << " channels, copied as is." << std::endl;
    }

    // 线程安全地更新当前图像
    {
        std::lock_guard<std::mutex> lock(image_mutex_);
        current_image_ = img_rgb;

        // 应用绘制命令
        if (!command_queue_.empty()) {
            current_image_ = overlayDrawings(current_image_);
        }
    }
}

void DebugDrawManager::publishEventMessage(const std::string& apartment, const std::string& message) {
    std::lock_guard<std::mutex> lock(console_mutex_);
    event_console_data_.push_back({apartment, message});
    last_console_update_time_ = std::chrono::steady_clock::now();
}

void DebugDrawManager::publishVariable(const std::string& key, const std::string& value) {
    if (!web_server_running_) return;

    std::lock_guard<std::mutex> lock(console_mutex_);

    // std::cout << "hh" << std::endl;

    // Update the variable in the map
    variable_console_data_[key] = value;

    // Update timestamp for the latest message to help with real-time updates
    last_console_update_time_ = std::chrono::steady_clock::now();
}

void DebugDrawManager::setCachedTcpImage(const std::vector<uchar>& image_data) {
    std::lock_guard<std::mutex> lock(tcp_image_mutex_);
    cached_tcp_image_ = image_data;
}

std::string DebugDrawManager::getCurrentTime() {
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
    
    char buffer[100];
    strftime(buffer, sizeof(buffer), "%H:%M:%S", localtime(&time_t));
    char result[105];
    snprintf(result, sizeof(result), "%s.%03d", buffer, (int)ms.count());
    return std::string(result);
}

// The other methods remain the same as in the previous implementation
void DebugDrawManager::addPoint(int x, int y, int radius, DebugColor color, int layer) {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    command_queue_.push(std::make_unique<PointCommand>(x, y, radius, color, layer));
}

void DebugDrawManager::addLine(int x1, int y1, int x2, int y2, int width, DebugColor color, int layer) {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    command_queue_.push(std::make_unique<LineCommand>(x1, y1, x2, y2, width, color, layer));
}

void DebugDrawManager::processCommands(cv::Mat& image) {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    
    // Create a copy of commands to process outside the lock
    std::queue<std::unique_ptr<DebugDrawCommand>> temp_queue;
    
    while (!command_queue_.empty()) {
        auto cmd = std::move(command_queue_.front());
        command_queue_.pop();
        
        switch (cmd->type) {
            case DebugDrawCommandType::POINT: {
                PointCommand* point_cmd = static_cast<PointCommand*>(cmd.get());
                cv::circle(image, cv::Point(point_cmd->x, point_cmd->y), 
                           point_cmd->radius, 
                           cv::Scalar(point_cmd->color.b, point_cmd->color.g, point_cmd->color.r), 
                           cv::FILLED);
                break;
            }
            case DebugDrawCommandType::LINE: {
                LineCommand* line_cmd = static_cast<LineCommand*>(cmd.get());
                cv::line(image, 
                         cv::Point(line_cmd->x1, line_cmd->y1), 
                         cv::Point(line_cmd->x2, line_cmd->y2),
                         cv::Scalar(line_cmd->color.b, line_cmd->color.g, line_cmd->color.r),
                         line_cmd->width);
                break;
            }
        }
        
        // Transfer ownership to temp_queue to ensure proper destruction
        temp_queue.push(std::move(cmd));
    }
}

cv::Mat DebugDrawManager::overlayDrawings(const cv::Mat& input_image) {
    cv::Mat result_image = input_image.clone();
    
    // Process all pending drawing commands
    processCommands(result_image);
    
    return result_image;
}

void DebugDrawManager::clearCommands() {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    while (!command_queue_.empty()) {
        command_queue_.pop();
    }
}

// Update the web server thread method to use the new implementation
void DebugDrawManager::webServerThread() {
    // This method is no longer needed as we use the SimpleHttpServer class
}

void DebugDrawManager::publishVariable(){
    std::lock_guard<std::mutex> lock(console_mutex_);
    sendVaribleJson_ = varibleContainer_->GenerateJson();
}

void DebugDrawManager::publishPropertyVariable(){
    std::lock_guard<std::mutex> lock(console_mutex_);
    sendPropertyVaribleJson_ = propertyVaribleContainer_->GenerateJson();
}


void initializeDebugDrawManager() {
    g_debug_draw_manager = std::make_unique<DebugDrawManager>();
}

void cleanupDebugDrawManager() {
    if (g_debug_draw_manager) {
        g_debug_draw_manager->stopWebServer();
        g_debug_draw_manager.reset();
    }
}



void SimpleHttpServer::handleUpdateVariable(int client_fd, const std::string& request) {
    // 找到 header 与 body 分割点
    std::lock_guard<std::mutex> lock(manager->console_mutex_);
    size_t header_end = request.find("\r\n\r\n");
    if (header_end == std::string::npos) {
        send404(client_fd);
        return;
    }
    std::string headers = request.substr(0, header_end);
    std::string body = request.substr(header_end + 4);

    // （省略：根据 Content-Length 循环 recv，假设 body 已完整读入）
    
    // 解析 JSON
    
    Json::CharReaderBuilder builder;
    std::string errs;
    std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
    if (!reader->parse(body.c_str(), body.c_str() + body.size(), &manager->changeVaribleJson_, &errs)) {
        // 解析失败
        std::string respBody = "{\"ok\":false,\"error\":\"json parse error\"}";
        sendResponse(client_fd, "application/json", respBody);
        return;
    }
    manager->ischangeVarible = false;
    std::string respBody = "{\"ok\":true}";
    sendResponse(client_fd, "application/json", respBody);
}
void SimpleHttpServer::handleUpdatePropertyVariable(int client_fd, const std::string& request) {
    // 找到 header 与 body 分割点
    std::lock_guard<std::mutex> lock(manager->console_mutex_);
    size_t header_end = request.find("\r\n\r\n");
    if (header_end == std::string::npos) {
        send404(client_fd);
        return;
    }
    std::string headers = request.substr(0, header_end);
    std::string body = request.substr(header_end + 4);

    // （省略：根据 Content-Length 循环 recv，假设 body 已完整读入）
    
    // 解析 JSON
    
    Json::CharReaderBuilder builder;
    std::string errs;
    std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
    if (!reader->parse(body.c_str(), body.c_str() + body.size(), &manager->changePropertyVaribleJson_, &errs)) {
        // 解析失败
        std::string respBody = "{\"ok\":false,\"error\":\"json parse error\"}";
        sendResponse(client_fd, "application/json", respBody);
        return;
    }
    manager->ischangePropertyVarible = false;
    std::string respBody = "{\"ok\":true}";
    sendResponse(client_fd, "application/json", respBody);
}

void DebugDrawManager::ChangeVarible(){
    if(ischangeVarible)
        return;
    else{
        ischangeVarible = true;
    }
    std::lock_guard<std::mutex> lock(console_mutex_);
    std::string name = changeVaribleJson_.get("name", "").asString();
    std::string type = changeVaribleJson_.get("type", "").asString();
    Json::Value v = changeVaribleJson_["value"];
    std::string valueStr;
    if (v.isString()) {
        valueStr = v.asString();
    } else if (v.isInt() || v.isUInt() || v.isDouble() || v.isBool()) {
        // 转为 string
        valueStr = v.toStyledString(); // 注意：toStyledString 会带换行和空格 —— 你也可以自己格式化
    } else {
        valueStr = "";  // 或者处理其他情况
    }

    bool ok = varibleContainer_->UpdateVariableByType(name, type, valueStr);
    if(!ok){
        LOG_ERROR("DebugDrawManager::ChangeVarible","error : %s %s %s",name,type,valueStr);
    }
}
void DebugDrawManager::ChangePropertyVarible(){
    if(ischangePropertyVarible)
        return;
    else{
        ischangePropertyVarible = true;
    }
    std::lock_guard<std::mutex> lock(console_mutex_);
    std::string name = changePropertyVaribleJson_.get("name", "").asString();
    std::string type = changePropertyVaribleJson_.get("type", "").asString();
    Json::Value v = changePropertyVaribleJson_["value"];
    std::string valueStr;
    if (v.isString()) {
        valueStr = v.asString();
    } else if (v.isInt() || v.isUInt() || v.isDouble() || v.isBool()) {
        // 转为 string
        valueStr = v.toStyledString(); // 注意：toStyledString 会带换行和空格 —— 你也可以自己格式化
    } else {
        valueStr = "";  // 或者处理其他情况
    }

    bool ok = propertyVaribleContainer_->UpdateVariableByType(name, type, valueStr);
    if(!ok){
        LOG_ERROR("DebugDrawManager::ChangePropertyVarible","error : %s %s %s",name,type,valueStr);
    }
    publishPropertyVariable();
}
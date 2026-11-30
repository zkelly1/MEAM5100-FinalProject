#pragma once
#include "Arduino.h"
#include <functional>
#include <map>
#include <utility>
enum HTTPMethod { HTTP_GET, HTTP_POST, HTTP_OPTIONS };
namespace sim_http {
inline bool pending = false;
inline HTTPMethod method = HTTP_GET;
inline String request, response;
inline int status = 0;
}
// Transport adapter only: route handlers, validation and serialization are the
// original webserver.cpp. All callbacks execute on the firmware loop thread.
class WebServer {
    std::map<HTTPMethod, std::function<void()>> handlers;
public:
    explicit WebServer(int) {}
    void enableCORS(bool) {}
    void on(const char*, HTTPMethod method, std::function<void()> handler) { handlers[method] = handler; }
    void onNotFound(std::function<void()>) {}
    void begin() {}
    void sendHeader(const char*, const char*) {}
    String arg(const char*) const { return sim_http::request; }
    void send(int status, const char* = "", const String& body = "") {
        sim_http::status = status; sim_http::response = body;
    }
    void handleClient() {
        if (!sim_http::pending) return;
        sim_http::pending = false;
        handlers.at(sim_http::method)();
    }
};

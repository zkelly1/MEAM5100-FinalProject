/** @file webpage.h
 * Web server settings and functions for the basic control page.
 */
#pragma once

#include "wifi_info.h"

// Limit how long we wait for a request and how many characters we read.
constexpr unsigned long REQUEST_READ_TIMEOUT_MS = 50;
constexpr unsigned int MAX_REQUEST_LINE_LENGTH = 200;

// Defined once in webpage.cpp, on the port from wifi_info.h.
extern WiFiServer server;

void handleWebRequest();
void sendControlPage(WiFiClient &client);

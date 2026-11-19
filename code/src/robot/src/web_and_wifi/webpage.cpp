#include "webpage.h"

// Define a web server on the port we defined.
WiFiServer server(WEB_PORT);

/**
 * @brief Handle one request for the control page.
 * @note Limit request length and read time so motor control can keep running.
 */
void handleWebRequest()
{
    // Check whether a browser has opened a connection to our web server.
    WiFiClient client = server.accept();

    // If no client, there's no requests to be received to the device,
    // therefore let's just return
    if (!client) {
        return;
    }

    // Read the first request line, for example: GET /drive?left=10&right=10 HTTP/1.1
    // Limit the time and length so this does not keep us away from motor control.
    String currentLine = "";
    unsigned long requestStartTime = millis();

    // While the client is on the WiFi network, let's handle the communication with it
    while (client.connected()) {
        // If the request timed out, let's just break
        if (millis() - requestStartTime >= REQUEST_READ_TIMEOUT_MS) {
            break;
        }

        // If the request is too long, let's also break
        if (currentLine.length() >= MAX_REQUEST_LINE_LENGTH) {
            break;
        }

        // If no characters have arrived yet, check again from the top of the loop.
        if (!client.available()) {
            continue;
        }

        // Read one character. A newline means the first request line is complete.
        char nextCharacter = client.read();
        if (nextCharacter == '\n') {
            break;
        }

        // Add this character to the request line we are building.
        currentLine += nextCharacter;
    }

    // Handle the simpler page request first, then finish this connection
    if (currentLine.startsWith("GET / ")) {
        sendControlPage(client);

        // Close this browser connection; the ESP32 stays connected to WiFi.
        client.stop();
        return;
    }

    // For now, only the page route is implemented.
    client.println("HTTP/1.1 404 Not Found");
    client.println("Content-Type: text/plain");
    client.println("Connection: close");
    client.println();
    client.println("Not found.");

    // Close this browser connection; the ESP32 stays connected to WiFi.
    client.stop();
}

/**
 * @brief Send the visible page to the browser.
 * @param client Connected browser client.
 */
void sendControlPage(WiFiClient &client)
{
    // Start the HTTP response: 200 means the page request succeeded.
    client.println("HTTP/1.1 200 OK");
    // Tell the browser that the response is HTML and the connection will close.
    client.println("Content-Type: text/html; charset=utf-8");
    client.println("Connection: close");
    // A blank line separates the HTTP headers from the page content.
    client.println();
    client.print(R"HTML(
<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot control</title>
</head>
<body>
<h1>Robot control</h1>
<p>Set wheel speeds in RPM. Robot commands are not connected yet.</p>
<label>Left speed
<input id="left_speed" type="range" min="-20" max="20" value="0"
       oninput="document.getElementById('left_value').textContent = this.value">
</label><span id="left_value">0</span> RPM<br>
<label>Right speed
<input id="right_speed" type="range" min="-20" max="20" value="0"
       oninput="document.getElementById('right_value').textContent = this.value">
</label><span id="right_value">0</span> RPM<br>
<button onclick="resetSpeeds()">Stop</button>
<script>
// Reset both sliders and their labels; motor control will be added later.
function resetSpeeds() {
    for (const side of ['left', 'right']) {
        document.getElementById(side + '_speed').value = 0;
        document.getElementById(side + '_value').textContent = '0';
    }
}
</script>
</body>
</html>
)HTML");
}

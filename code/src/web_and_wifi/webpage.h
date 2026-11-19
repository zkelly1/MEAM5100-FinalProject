/** @file webpage.h
 * Serve the visual control-page demo. Robot hardware is not connected here.
 */
#pragma once
#include "wifi_info.h"

// Limit how long we wait for a request and how many characters we read.
const unsigned long REQUEST_READ_TIMEOUT_MS = 50;
const unsigned int MAX_REQUEST_LINE_LENGTH = 200;

// Define a web server on the port we defined.
WiFiServer server(WEB_PORT);
void sendControlPage(WiFiClient &client);

/**
 * @brief Handle one request for the visual control page.
 * @note Limit request length and read time so future robot work can keep running.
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

    // This demo only serves the page. Commands will be connected later.
    // Tell the browser when the requested address does not exist.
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
    // A blank line separates the HTTP headers from the page itself.
    client.println();
    // A raw string preserves HTML quotes and newlines without C++ escaping.
    client.print(R"HTML(
<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot control</title>
<style>
:root{color-scheme:dark;font-family:Inter,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;color:#e4edf5;background:#090f17;font-synthesis:none;--muted:#92a4b6;--line:#293747;--mint:#68ecc4}
*{box-sizing:border-box}body{margin:0;background:radial-gradient(ellipse at 50% 0,#172536 0,transparent 65%);min-height:100vh}button,input,select{font:inherit}button,select{cursor:pointer}button{transition:background .16s,border-color .16s,transform .16s}button:active{transform:translateY(1px)}button:focus-visible,input:focus-visible,select:focus-visible{outline:3px solid #68ecc4;outline-offset:5px}
header{max-width:1800px;margin:auto;padding:30px 36px 26px;display:flex;align-items:center;justify-content:space-between;gap:20px}.eyebrow{color:var(--mint);font-size:12px;font-weight:700;letter-spacing:2px;text-transform:uppercase}h1{font-size:30px;letter-spacing:-1px;margin:7px 0 0;font-weight:600}.preview{font-size:13px;color:#b6c5d3;border:1px solid var(--line);border-radius:24px;padding:10px 15px;background:#111c28}.preview:before{content:"";display:inline-block;width:7px;height:7px;background:#e9b966;border-radius:50%;margin-right:9px}
main{max-width:1800px;margin:auto;padding:0 36px 28px}.workspace{display:grid;grid-template-columns:minmax(270px,1fr) minmax(500px,2.1fr) minmax(260px,.95fr);gap:20px;align-items:start}.panel{min-width:0;background:linear-gradient(145deg,#15212e,#101923);border:1px solid var(--line);border-radius:16px;padding:24px;box-shadow:0 14px 40px #00000020}.panel_header{display:flex;justify-content:space-between;align-items:center;gap:14px;padding-bottom:20px;margin-bottom:22px;border-bottom:1px solid var(--line)}h2{font-size:20px;letter-spacing:-.4px;margin:0;font-weight:600}h3{font-size:16px;margin:0;font-weight:600}.caption{font-size:14px;line-height:1.6;color:var(--muted);margin:7px 0 0}.tag{background:#20303f;color:#a8bbc9;font-size:12px;padding:6px 9px;border-radius:5px;white-space:nowrap}
.field_map{width:100%;display:block;border:1px solid #35465a;border-radius:8px;background:#1b2837;margin:8px 0 18px}.map_legend{display:flex;gap:8px;align-items:center;font-size:13px;color:#b5c4d2}.robot_key{width:9px;height:9px;background:var(--mint);border-radius:50%;box-shadow:0 0 10px #68ecc460}
.control_panel{border-top:2px solid #68ecc4;padding:26px}.control_panel> .panel_header{margin-bottom:18px}.control_manual>.panel_header,.control_auto>.panel_header{border:0;padding:0;margin:0}.control_manual .caption{display:none}.drive{display:grid;grid-template-columns:1fr 180px;gap:24px;align-items:center;padding:20px 0}.label,label{display:block;font-size:14px;font-weight:500;margin-bottom:14px;color:#b5c6d6}.drive>.steering{text-align:center}.dpad{display:grid;grid-template-columns:repeat(3,72px);grid-template-rows:repeat(3,62px);gap:8px;justify-content:center;margin-top:20px}.dpad button{padding:0;font-size:14px;background:linear-gradient(#263749,#1b2939);border:1px solid #405267;box-shadow:0 3px 0 #09121b}.dpad button:hover{background:#30485a;border-color:var(--mint)}.dpad .forward{grid-column:2}.dpad .left{grid-column:1;grid-row:2}.dpad .stop{grid-column:2;grid-row:2;border:1px solid #53816e;color:var(--mint);background:#1a3a33;font-size:12px}.dpad .right{grid-column:3;grid-row:2}.dpad .back{grid-column:2;grid-row:3}.steering_note{color:#6f8499;font-size:12px;margin:18px 0 0;letter-spacing:.4px}
.throttle{padding:18px;background:#0c1621;border:1px solid var(--line);border-radius:10px;text-align:center}.throttle label{margin:0;font-size:13px;text-transform:uppercase;letter-spacing:1.5px}.speed_value{margin:9px 0 13px;font-family:ui-monospace,SFMono-Regular,monospace;font-size:30px;color:var(--mint)}.speed_value span{font-size:12px;color:var(--muted)}.throttle_rail{height:156px;display:flex;justify-content:center;gap:16px}.throttle_scale{display:flex;flex-direction:column;justify-content:space-between;font-family:ui-monospace,monospace;font-size:11px;color:#7890a5;text-align:right;width:20px}.throttle input[type=range]{writing-mode:vertical-lr;direction:rtl;appearance:none;-webkit-appearance:none;width:12px;height:156px;margin:0;background:linear-gradient(to top,var(--mint) 0%,var(--mint) var(--throttle-fill,50%),#2b3b4d var(--throttle-fill,50%),#2b3b4d 100%);border-radius:6px;cursor:ns-resize}.throttle input::-webkit-slider-thumb{appearance:none;-webkit-appearance:none;width:42px;height:18px;border-radius:4px;border:1px solid #d9fff4;background:linear-gradient(#d1ffef,#73d8ba);box-shadow:0 4px 10px #0007}.throttle input::-moz-range-thumb{width:42px;height:18px;border-radius:4px;border:1px solid #d9fff4;background:#9ce9d2}.throttle_percent{font-size:12px;color:#9eb2c6;margin-top:14px}
button{border:1px solid #3d5064;border-radius:7px;background:#1b2b3c;color:#e0ebf4;padding:11px 17px;font-size:14px;font-weight:600}button:hover{background:#293f53}.manipulator{display:flex;justify-content:space-between;align-items:center;gap:14px;padding:16px 0;border-top:1px solid var(--line);border-bottom:1px solid var(--line)}.manipulator .label{margin:0}.manipulator button{padding:9px 16px}.control_auto{margin-top:20px}.control_auto .caption{display:none}.control_auto label{margin:15px 0 8px;font-size:13px}select{width:100%;padding:12px 14px;background:#0d1722;border:1px solid #35495b;border-radius:7px;color:#dce6f0;font-size:14px}.routine{padding:12px 0}.routine h3,.routine p{display:none}.routine_footer{display:flex;justify-content:space-between;font-size:12px;color:var(--muted)}.actions{display:flex;gap:10px}.primary{flex:1;background:var(--mint);color:#08291f;border-color:var(--mint)}.primary:hover{background:#97f5d9}.stop_all{width:100%;margin-top:16px;background:#291d27;border-color:#68414c;color:#ff9eaa}.stop_all:hover{background:#49242f}
.telemetry{margin:0;display:flex;flex-direction:column;gap:24px;border:1px solid var(--line);border-radius:16px;padding:24px;background:#111c28}.metric{padding-bottom:24px;border-bottom:1px solid var(--line)}.metric:last-child{border:0;padding:0}.metric dt{font-size:18px;font-weight:600;color:#b8c9d9;margin-bottom:14px}.metric dd{margin:0;font-size:38px;letter-spacing:-1.5px;font-weight:500;font-family:ui-monospace,SFMono-Regular,monospace}.metric small{font-size:16px;color:var(--muted);letter-spacing:0}.metric .ready{font-size:21px;letter-spacing:-.5px;color:var(--mint);font-family:inherit}.dot{display:inline-block;width:7px;height:7px;border-radius:50%;background:var(--mint);margin-right:8px;box-shadow:0 0 10px #68ecc440}.stamina{height:7px;background:#2b3b4d;border-radius:5px;margin-top:17px;overflow:hidden}.stamina span{display:block;width:82%;height:100%;background:var(--mint)}.beacon_waves{display:flex;gap:8px;margin-top:20px}.wave_option{min-width:0;flex:1;border:1px solid #36495c;padding:9px;border-radius:7px;color:#8399ad}.wave_option svg{display:block;width:100%;height:40px}.wave_option span{display:block;font-size:12px;white-space:nowrap}.wave_option strong{display:block;margin-top:6px;font-size:12px;letter-spacing:.3px}.wave_option.detected{color:var(--mint);background:#17372f;border:1px solid #56b89a}footer{display:flex;justify-content:space-between;gap:14px;margin-top:20px;font-size:12px;color:#8093a7}#demo_feedback{color:#a2c8ba}
@media(min-width:1500px){.drive{grid-template-columns:1fr 200px}.dpad{grid-template-columns:repeat(3,84px);grid-template-rows:repeat(3,66px)}}
@media(max-width:1150px){.workspace{grid-template-columns:minmax(240px,1fr) minmax(450px,2fr)}.telemetry{grid-column:1/-1;display:grid;grid-template-columns:1.3fr 1fr 1fr}.metric{border:0;padding:0}}
@media(max-width:760px){header{padding:22px 18px}.preview{font-size:11px;padding:8px}h1{font-size:25px}main{padding:0 16px 20px}.workspace{grid-template-columns:minmax(0,1fr)}.control_panel{grid-row:1;padding:20px}.telemetry{grid-column:auto;display:flex}.drive{grid-template-columns:minmax(0,1fr) 130px;gap:12px}.dpad{grid-template-columns:repeat(3,49px);grid-template-rows:repeat(3,54px);gap:5px}.throttle{padding:14px 10px}.panel{padding:20px}.metric{border-bottom:1px solid var(--line);padding-bottom:22px}.manipulator button{padding:10px}.steering_note{font-size:11px}footer{flex-direction:column}}
@media(prefers-reduced-motion:reduce){button{transition:none}}
/* Make field position the largest visual area; retain the existing controls. */
.workspace{grid-template-columns:minmax(430px,1.9fr) minmax(400px,1.35fr) minmax(290px,1fr)}
.map_panel{padding:26px}.map_panel .field_map{margin:28px 0 22px}
.control_panel .drive{grid-template-columns:minmax(0,1fr) 130px;gap:12px}.control_panel .dpad{grid-template-columns:repeat(3,48px);grid-template-rows:repeat(3,54px);gap:6px}.control_panel .throttle{padding:16px 10px}
.beacon_waves{gap:7px}.wave_option{font-weight:400;padding:8px 5px;background:transparent;box-shadow:none;cursor:pointer}.wave_option:hover{background:#263c4c}.wave_option span{font-size:14px}.wave_option small{font-size:11px;display:block;margin-top:4px;letter-spacing:0;white-space:nowrap}.wave_option svg{overflow:hidden;height:46px}.wave_option.detected{border-color:var(--mint)}
.signal_trace{animation:signal_flow 3s linear infinite}.signal_trace.fast{animation-duration:1.2s}.signal_trace.none{animation:none}
@keyframes signal_flow{to{transform:translateX(-120px)}}
.mobility{display:flex;align-items:center;margin-top:18px;padding:13px;border:1px solid #315a50;border-radius:7px;background:#163329;color:var(--mint);font-size:21px;font-weight:600;transition:color .65s,background .65s,border-color .65s}
.mobility .dot{transition:background .65s;flex-shrink:0}.mobility.immobilized{background:#4b202c;border-color:#d6657d;color:#ff9eae;animation:immobilized_glow 2.2s ease-in-out infinite}.mobility.immobilized .dot{background:#ff849b}
@keyframes immobilized_glow{0%,100%{box-shadow:0 0 0 0 #ff849b00}50%{box-shadow:0 0 0 4px #ff849b18}}
.preview_state{font-size:12px;margin-top:12px;background:transparent;border:1px dashed #3d5064;color:#99afc2;padding:8px 10px;width:100%;font-weight:400}.metric .robot_message{font-family:inherit;letter-spacing:0;font-size:16px;line-height:1.6;color:#d3e1ef;padding:14px;background:#0b1520;border:1px solid #2b3b4d;border-radius:7px}
@media(max-width:1250px){.workspace{grid-template-columns:minmax(0,1.5fr) minmax(300px,1fr)}.map_panel{grid-column:1}.control_panel{grid-column:1;grid-row:2}.telemetry{grid-column:2;grid-row:1 / span 2;display:flex}.control_panel .drive{grid-template-columns:1fr 150px}.control_panel .dpad{grid-template-columns:repeat(3,60px)}}
@media(max-width:760px){.workspace{grid-template-columns:minmax(0,1fr)}.map_panel{grid-column:1;grid-row:1}.control_panel{grid-column:1;grid-row:3}.telemetry{grid-column:1;grid-row:2}.control_panel .drive{grid-template-columns:minmax(0,1fr) 130px}.control_panel .dpad{grid-template-columns:repeat(3,48px)}}
@media(prefers-reduced-motion:reduce){.signal_trace,.mobility.immobilized{animation:none}.mobility,.mobility .dot{transition:none}}
main{padding-top:28px}.wave_option{cursor:default}.wave_option:hover{background:transparent}.wave_option.detected:hover{background:#17372f}

/* Wide field above a horizontal control deck, with telemetry alongside both. */
.workspace{grid-template-columns:minmax(0,3.2fr) minmax(290px,1fr);gap:20px;align-items:start}
.map_panel{grid-column:1;grid-row:1;padding:22px 26px}
.map_panel .panel_header{margin-bottom:16px;padding-bottom:16px}
.map_panel .field_map{margin:0 0 14px;max-height:320px}
.control_panel{grid-column:1;grid-row:2;padding:20px 24px;display:grid;grid-template-columns:minmax(0,1.4fr) minmax(0,1fr);column-gap:28px;align-items:start}
.control_panel>.panel_header{grid-column:1/-1;margin-bottom:16px;padding-bottom:14px}
.control_panel>.panel_header .caption{display:none}
.control_manual{grid-column:1;grid-row:2 / span 2;min-width:0}
.control_auto{grid-column:2;grid-row:2;margin-top:0;min-width:0;padding-left:24px;border-left:1px solid var(--line)}
.control_panel .drive{grid-template-columns:minmax(0,1fr) 130px;padding:12px 0;gap:16px}
.control_panel .dpad{grid-template-columns:repeat(3,60px);grid-template-rows:repeat(3,44px);gap:6px;margin-top:10px}
.control_panel .throttle{padding:10px}
.control_panel .throttle_rail,.control_panel .throttle input[type=range]{height:100px}
.control_panel .speed_value{font-size:25px;margin:5px 0 8px}
.control_panel .throttle_percent{margin-top:8px}
.control_panel .manipulator{padding:12px 0;border-bottom:0}
.control_panel>.stop_all{grid-column:2;grid-row:3;margin:14px 0 0 24px;width:calc(100% - 24px)}
.telemetry{grid-column:2;grid-row:1 / span 2;display:flex;position:sticky;top:28px}
@media(max-width:1100px){.workspace{grid-template-columns:minmax(0,2.2fr) minmax(270px,1fr)}.control_panel{display:block}.control_auto{padding:18px 0 0;border-left:0;border-top:1px solid var(--line);margin-top:14px}.control_panel>.stop_all{margin:14px 0 0;width:100%}.control_panel .drive{grid-template-columns:1fr 130px}}
@media(max-width:760px){.workspace{grid-template-columns:minmax(0,1fr)}.map_panel{grid-column:1;grid-row:1;padding:18px}.control_panel{grid-column:1;grid-row:2}.telemetry{grid-column:1;grid-row:3;position:static}.control_panel .dpad{grid-template-columns:repeat(3,48px)}.control_panel .drive{gap:8px;grid-template-columns:minmax(0,1fr) 115px}}
/* Keep steering and throttle together as one compact manual-control unit. */
.control_panel .drive{display:flex;justify-content:center;align-items:stretch;gap:22px;padding:18px 0 14px}
.control_panel .steering{flex:0 1 240px;padding:12px 16px;background:#0c1621;border:1px solid var(--line);border-radius:10px;display:flex;flex-direction:column;align-items:center;justify-content:center}
.control_panel .steering>.label{margin:0 0 10px;font-size:12px;letter-spacing:1.4px;text-transform:uppercase;color:#b5c6d6;font-weight:500}
.control_panel .dpad{grid-template-columns:repeat(3,56px);grid-template-rows:repeat(3,42px);gap:6px;margin:0}
.control_panel .dpad button{font-size:13px;border-radius:6px}
.control_panel .throttle{flex:0 0 120px;padding:12px 14px;display:flex;flex-direction:column;align-items:center;justify-content:center}
.control_panel .throttle label{font-size:12px;letter-spacing:1.4px}
.control_panel .speed_value{font-size:24px;margin:6px 0 8px}
.control_panel .throttle_rail,.control_panel .throttle input[type=range]{height:98px}
.control_panel .throttle_percent{font-size:11px;margin-top:9px;white-space:nowrap}
.control_panel .manipulator{margin-top:0;padding:12px 0 0}
@media(max-width:760px){.control_panel .drive{gap:12px}.control_panel .steering{padding:12px 8px;flex:1 1 auto}.control_panel .dpad{grid-template-columns:repeat(3,44px)}.control_panel .throttle{flex-basis:105px;padding:12px 8px}}
</style>
</head>
<body>

<main>
<!-- Surround the main controls with static field and robot telemetry.
     Status values are placeholders until the HTTP response supplies real readings. -->
<div class="workspace"><section class="panel map_panel" aria-labelledby="map_title">
<div class="panel_header"><div><h2 id="map_title">Field map</h2><p class="caption">Top-down view · Vive robot position</p></div></div>
<svg class="field_map" viewBox="65 80 1212 560" role="img" aria-labelledby="map_svg_title map_svg_desc">
<title id="map_svg_title">SportsBall field with robot location</title>
<desc id="map_svg_desc">Red side at left, blue side at right, ramps along the top. The mint marker shows the robot position.</desc>
<rect x="95" y="110" width="1152" height="480" fill="#223445" stroke="#526a80" stroke-width="1"/>
<rect x="227.0" y="110.0" width="300.0" height="156.0" fill="#2c455a" stroke="#526a80" stroke-width="1"/>
<rect x="815.0" y="110.0" width="300.0" height="156.0" fill="#2c455a" stroke="#526a80" stroke-width="1"/>
<rect x="527.0" y="110.0" width="288.0" height="156.0" fill="#38546a" stroke="#526a80" stroke-width="1"/>
<line x1="227.0" y1="264.0" x2="527.0" y2="264.0" stroke="#547084" stroke-width="3" stroke-dasharray=""/>
<line x1="227.0" y1="112.0" x2="527.0" y2="112.0" stroke="#547084" stroke-width="3" stroke-dasharray=""/>
<line x1="815.0" y1="264.0" x2="1115.0" y2="264.0" stroke="#547084" stroke-width="3" stroke-dasharray=""/>
<line x1="815.0" y1="112.0" x2="1115.0" y2="112.0" stroke="#547084" stroke-width="3" stroke-dasharray=""/>
<line x1="527.0" y1="112.0" x2="815.0" y2="112.0" stroke="#547084" stroke-width="3" stroke-dasharray=""/>
<line x1="571.0" y1="264.0" x2="771.0" y2="264.0" stroke="#547084" stroke-width="3" stroke-dasharray=""/>
<rect x="95.0" y="110" width="6.0" height="480" fill="#bd2738" stroke="#526a80" stroke-width="1"/>
<rect x="95.0" y="330.0" width="6.0" height="40" fill="#bd2738" stroke="white" stroke-width="2"/>
<rect x="101.0" y="310" width="80" height="200" fill="none" stroke="#bd2738" stroke-width="2"/>
<rect x="1241.0" y="110" width="6.0" height="480" fill="#79b8fa" stroke="#526a80" stroke-width="1"/>
<rect x="1241.0" y="330.0" width="6.0" height="40" fill="#79b8fa" stroke="white" stroke-width="2"/>
<rect x="1161.0" y="310" width="80" height="200" fill="none" stroke="#79b8fa" stroke-width="2"/>
<rect x="101.0" y="584.0" width="1140.0" height="6.0" fill="#547084" stroke="#526a80" stroke-width="1"/>
<rect x="101.0" y="110.0" width="1140.0" height="6.0" fill="#547084" stroke="#526a80" stroke-width="1"/>
<rect x="527.0" y="266.0" width="44.0" height="42.0" fill="#bd2738" stroke="#526a80" stroke-width="1"/>
<rect x="771.0" y="266.0" width="44.0" height="42.0" fill="#79b8fa" stroke="#526a80" stroke-width="1"/>
<line x1="671.0" y1="584.0" x2="671.0" y2="266.0" stroke="#827256" stroke-width="1" stroke-dasharray="6 4"/>
<circle cx="207" cy="430" r="12.0" fill="rgb(194,61,26)" stroke="#526a80"/>
<rect x="387.0" y="458.0" width="24" height="24" fill="rgb(15,122,115)" stroke="#526a80" stroke-width="1"/>
<rect x="931.0" y="458.0" width="24" height="24" fill="rgb(102,166,184)" stroke="#526a80" stroke-width="1"/>
<circle cx="1135" cy="430" r="12.0" fill="rgb(107,191,189)" stroke="#526a80"/>
<circle cx="671" cy="454" r="24.0" fill="#713d20" stroke="#41200b"/>
<rect x="567" y="406" width="16" height="16" fill="#7134a0" stroke="#482465" transform="rotate(0 575 414)"/>
<rect x="551" y="486" width="16" height="16" fill="#7134a0" stroke="#482465" transform="rotate(-35 559 494)"/>
<rect x="591" y="534" width="16" height="16" fill="#7134a0" stroke="#482465" transform="rotate(25 599 542)"/>
<rect x="647" y="542" width="16" height="16" fill="#7134a0" stroke="#482465" transform="rotate(-15 655 550)"/>
<rect x="711" y="526" width="16" height="16" fill="#7134a0" stroke="#482465" transform="rotate(0 719 534)"/>
<rect x="759" y="502" width="16" height="16" fill="#7134a0" stroke="#482465" transform="rotate(-20 767 510)"/>
<rect x="751" y="414" width="16" height="16" fill="#7134a0" stroke="#482465" transform="rotate(-35 759 422)"/>
<rect x="711" y="358" width="16" height="16" fill="#7134a0" stroke="#482465" transform="rotate(15 719 366)"/>
<rect x="655" y="334" width="16" height="16" fill="#7134a0" stroke="#482465" transform="rotate(-30 663 342)"/>
<rect x="599" y="350" width="16" height="16" fill="#7134a0" stroke="#482465" transform="rotate(0 607 358)"/>
<rect x="615" y="422" width="16" height="16" fill="#7134a0" stroke="#482465" transform="rotate(-10 623 430)"/>
<rect x="695" y="486" width="16" height="16" fill="#7134a0" stroke="#482465" transform="rotate(20 703 494)"/>
<!-- The origin marker is fixed at the lower-left corner of the field. -->
<g aria-label="Field origin, zero zero"><path d="M95 555 V590 H130" stroke="#e6f1fc" stroke-width="5" fill="none"/><circle cx="95" cy="590" r="7" fill="#e6f1fc"/><text x="140" y="572" fill="#e6f1fc" font-size="28" font-family="monospace">0,0</text></g>
<g id="robot_marker" transform="translate(485.55 375.83)"><circle r="40" fill="#68ecc4" opacity="0.16"/><circle r="21" fill="#68ecc4" stroke="white" stroke-width="5"/><circle r="3" fill="white"/>
<g id="robot_coordinate_label" transform="translate(0 -77)" pointer-events="none">
<rect x="-154" y="-24" width="308" height="48" rx="10" fill="#0b1520" fill-opacity="0.94" stroke="#68ecc4" stroke-width="2"/>
<text id="robot_coordinates" text-anchor="middle" dominant-baseline="central" fill="#e6fff6" font-size="28" font-family="ui-monospace, monospace">(1.24, 0.68) m</text>
</g></g>
<text x="95" y="625" font-size="24" fill="#fa8196">Red side · origin (0, 0)</text>
<text x="1247" y="625" text-anchor="end" font-size="24" fill="#79b8fa">Blue side</text>
</svg>
<div class="map_legend"><span class="robot_key" aria-hidden="true"></span>Robot position <span style="margin-left:auto">3.66 × 1.52 m</span></div>

</section><section class="panel control_panel" aria-labelledby="control_title">
<div class="panel_header"><div><h2 id="control_title">Control</h2><p class="caption">Drive, handle cubes, or start an autonomous routine.</p></div></div>
<div class="control_manual"><div class="panel_header"><div><h3 id="manual_title">Manual drive</h3><p class="caption">Drive and operate the cube mechanism.</p></div><span class="tag">Standby</span></div>
<div class="drive"><div class="steering"><div class="label">Drive direction</div><div class="dpad" aria-label="Drive direction"><button class="forward" aria-label="Drive forward">Fwd</button><button class="left" aria-label="Turn left">Left</button><button class="stop">Stop</button><button class="right" aria-label="Turn right">Right</button><button class="back" aria-label="Drive backward">Rev</button></div></div><div class="throttle"><label for="speed">Throttle</label><div class="speed_value"><output id="speed_value" for="speed">10</output> <span>RPM</span></div><div class="throttle_rail"><div class="throttle_scale" aria-hidden="true"><span>20</span><span>15</span><span>10</span><span>5</span><span>0</span></div><input id="speed" type="range" min="0" max="20" step="1" value="10" aria-orientation="vertical" aria-valuetext="10 RPM" aria-describedby="throttle_note"></div><div class="throttle_percent" id="throttle_note"><output id="throttle_percent" for="speed">50</output>% · speed setting</div></div></div>
<div class="manipulator"><span class="label">Cube mechanism</span><div><button>Acquire</button> <button>Release</button></div></div>
</div>
<div class="control_auto"><div class="panel_header"><div><h3 id="autonomous_title">Autonomous routine</h3><p class="caption">Select a routine for the robot to run.</p></div><span class="tag">Idle</span></div>
<label for="routine_select">Routine</label>
<select id="routine_select"><option>Navigate to Vive position</option><option>Follow the wall</option><option>Find and read beacon</option><option>Find and score a cube</option><option>Score in active goal</option></select>
<div class="routine"><h3 id="routine_title">Navigate to Vive position</h3><p>Move to a target position using Vive tracking. Route settings and progress will appear here.</p><div class="routine_footer"><span>Progress</span><span>Waiting to start</span></div></div>
<div class="actions"><button class="primary">Start routine</button><button>Cancel</button></div></div>
<button class="stop_all">Stop all</button>
</section><dl class="telemetry" aria-label="Robot status">
<div class="metric"><dt>Beacon Frequency</dt><dd><output id="beacon_value">662</output> <small id="beacon_unit">Hz</small></dd><div class="beacon_waves" aria-label="Beacon signal"><div class="wave_option " data-signal="none" aria-label="None beacon signal"><svg viewBox="0 0 120 44" aria-hidden="true"><path class="signal_trace none" d="M0,22.00 L1,22.00 L2,22.00 L3,22.00 L4,22.00 L5,22.00 L6,22.00 L7,22.00 L8,22.00 L9,22.00 L10,22.00 L11,22.00 L12,22.00 L13,22.00 L14,22.00 L15,22.00 L16,22.00 L17,22.00 L18,22.00 L19,22.00 L20,22.00 L21,22.00 L22,22.00 L23,22.00 L24,22.00 L25,22.00 L26,22.00 L27,22.00 L28,22.00 L29,22.00 L30,22.00 L31,22.00 L32,22.00 L33,22.00 L34,22.00 L35,22.00 L36,22.00 L37,22.00 L38,22.00 L39,22.00 L40,22.00 L41,22.00 L42,22.00 L43,22.00 L44,22.00 L45,22.00 L46,22.00 L47,22.00 L48,22.00 L49,22.00 L50,22.00 L51,22.00 L52,22.00 L53,22.00 L54,22.00 L55,22.00 L56,22.00 L57,22.00 L58,22.00 L59,22.00 L60,22.00 L61,22.00 L62,22.00 L63,22.00 L64,22.00 L65,22.00 L66,22.00 L67,22.00 L68,22.00 L69,22.00 L70,22.00 L71,22.00 L72,22.00 L73,22.00 L74,22.00 L75,22.00 L76,22.00 L77,22.00 L78,22.00 L79,22.00 L80,22.00 L81,22.00 L82,22.00 L83,22.00 L84,22.00 L85,22.00 L86,22.00 L87,22.00 L88,22.00 L89,22.00 L90,22.00 L91,22.00 L92,22.00 L93,22.00 L94,22.00 L95,22.00 L96,22.00 L97,22.00 L98,22.00 L99,22.00 L100,22.00 L101,22.00 L102,22.00 L103,22.00 L104,22.00 L105,22.00 L106,22.00 L107,22.00 L108,22.00 L109,22.00 L110,22.00 L111,22.00 L112,22.00 L113,22.00 L114,22.00 L115,22.00 L116,22.00 L117,22.00 L118,22.00 L119,22.00 L120,22.00 L121,22.00 L122,22.00 L123,22.00 L124,22.00 L125,22.00 L126,22.00 L127,22.00 L128,22.00 L129,22.00 L130,22.00 L131,22.00 L132,22.00 L133,22.00 L134,22.00 L135,22.00 L136,22.00 L137,22.00 L138,22.00 L139,22.00 L140,22.00 L141,22.00 L142,22.00 L143,22.00 L144,22.00 L145,22.00 L146,22.00 L147,22.00 L148,22.00 L149,22.00 L150,22.00 L151,22.00 L152,22.00 L153,22.00 L154,22.00 L155,22.00 L156,22.00 L157,22.00 L158,22.00 L159,22.00 L160,22.00 L161,22.00 L162,22.00 L163,22.00 L164,22.00 L165,22.00 L166,22.00 L167,22.00 L168,22.00 L169,22.00 L170,22.00 L171,22.00 L172,22.00 L173,22.00 L174,22.00 L175,22.00 L176,22.00 L177,22.00 L178,22.00 L179,22.00 L180,22.00 L181,22.00 L182,22.00 L183,22.00 L184,22.00 L185,22.00 L186,22.00 L187,22.00 L188,22.00 L189,22.00 L190,22.00 L191,22.00 L192,22.00 L193,22.00 L194,22.00 L195,22.00 L196,22.00 L197,22.00 L198,22.00 L199,22.00 L200,22.00 L201,22.00 L202,22.00 L203,22.00 L204,22.00 L205,22.00 L206,22.00 L207,22.00 L208,22.00 L209,22.00 L210,22.00 L211,22.00 L212,22.00 L213,22.00 L214,22.00 L215,22.00 L216,22.00 L217,22.00 L218,22.00 L219,22.00 L220,22.00 L221,22.00 L222,22.00 L223,22.00 L224,22.00 L225,22.00 L226,22.00 L227,22.00 L228,22.00 L229,22.00 L230,22.00 L231,22.00 L232,22.00 L233,22.00 L234,22.00 L235,22.00 L236,22.00 L237,22.00 L238,22.00 L239,22.00 L240,22.00" fill="none" stroke="currentColor" stroke-width="2.5"/></svg><span>None</span><small>No signal</small></div><div class="wave_option " data-signal="slow" aria-label="Slow beacon signal"><svg viewBox="0 0 120 44" aria-hidden="true"><path class="signal_trace slow" d="M0,22.00 L1,20.75 L2,19.51 L3,18.29 L4,17.12 L5,16.00 L6,14.95 L7,13.97 L8,13.08 L9,12.29 L10,11.61 L11,11.04 L12,10.59 L13,10.26 L14,10.07 L15,10.00 L16,10.07 L17,10.26 L18,10.59 L19,11.04 L20,11.61 L21,12.29 L22,13.08 L23,13.97 L24,14.95 L25,16.00 L26,17.12 L27,18.29 L28,19.51 L29,20.75 L30,22.00 L31,23.25 L32,24.49 L33,25.71 L34,26.88 L35,28.00 L36,29.05 L37,30.03 L38,30.92 L39,31.71 L40,32.39 L41,32.96 L42,33.41 L43,33.74 L44,33.93 L45,34.00 L46,33.93 L47,33.74 L48,33.41 L49,32.96 L50,32.39 L51,31.71 L52,30.92 L53,30.03 L54,29.05 L55,28.00 L56,26.88 L57,25.71 L58,24.49 L59,23.25 L60,22.00 L61,20.75 L62,19.51 L63,18.29 L64,17.12 L65,16.00 L66,14.95 L67,13.97 L68,13.08 L69,12.29 L70,11.61 L71,11.04 L72,10.59 L73,10.26 L74,10.07 L75,10.00 L76,10.07 L77,10.26 L78,10.59 L79,11.04 L80,11.61 L81,12.29 L82,13.08 L83,13.97 L84,14.95 L85,16.00 L86,17.12 L87,18.29 L88,19.51 L89,20.75 L90,22.00 L91,23.25 L92,24.49 L93,25.71 L94,26.88 L95,28.00 L96,29.05 L97,30.03 L98,30.92 L99,31.71 L100,32.39 L101,32.96 L102,33.41 L103,33.74 L104,33.93 L105,34.00 L106,33.93 L107,33.74 L108,33.41 L109,32.96 L110,32.39 L111,31.71 L112,30.92 L113,30.03 L114,29.05 L115,28.00 L116,26.88 L117,25.71 L118,24.49 L119,23.25 L120,22.00 L121,20.75 L122,19.51 L123,18.29 L124,17.12 L125,16.00 L126,14.95 L127,13.97 L128,13.08 L129,12.29 L130,11.61 L131,11.04 L132,10.59 L133,10.26 L134,10.07 L135,10.00 L136,10.07 L137,10.26 L138,10.59 L139,11.04 L140,11.61 L141,12.29 L142,13.08 L143,13.97 L144,14.95 L145,16.00 L146,17.12 L147,18.29 L148,19.51 L149,20.75 L150,22.00 L151,23.25 L152,24.49 L153,25.71 L154,26.88 L155,28.00 L156,29.05 L157,30.03 L158,30.92 L159,31.71 L160,32.39 L161,32.96 L162,33.41 L163,33.74 L164,33.93 L165,34.00 L166,33.93 L167,33.74 L168,33.41 L169,32.96 L170,32.39 L171,31.71 L172,30.92 L173,30.03 L174,29.05 L175,28.00 L176,26.88 L177,25.71 L178,24.49 L179,23.25 L180,22.00 L181,20.75 L182,19.51 L183,18.29 L184,17.12 L185,16.00 L186,14.95 L187,13.97 L188,13.08 L189,12.29 L190,11.61 L191,11.04 L192,10.59 L193,10.26 L194,10.07 L195,10.00 L196,10.07 L197,10.26 L198,10.59 L199,11.04 L200,11.61 L201,12.29 L202,13.08 L203,13.97 L204,14.95 L205,16.00 L206,17.12 L207,18.29 L208,19.51 L209,20.75 L210,22.00 L211,23.25 L212,24.49 L213,25.71 L214,26.88 L215,28.00 L216,29.05 L217,30.03 L218,30.92 L219,31.71 L220,32.39 L221,32.96 L222,33.41 L223,33.74 L224,33.93 L225,34.00 L226,33.93 L227,33.74 L228,33.41 L229,32.96 L230,32.39 L231,31.71 L232,30.92 L233,30.03 L234,29.05 L235,28.00 L236,26.88 L237,25.71 L238,24.49 L239,23.25 L240,22.00" fill="none" stroke="currentColor" stroke-width="2.5"/></svg><span>Slow</span><small>25 Hz</small></div><div class="wave_option detected" data-signal="fast" aria-label="Fast beacon signal"><svg viewBox="0 0 120 44" aria-hidden="true"><path class="signal_trace fast" d="M0,22.00 L1,18.29 L2,14.95 L3,12.29 L4,10.59 L5,10.00 L6,10.59 L7,12.29 L8,14.95 L9,18.29 L10,22.00 L11,25.71 L12,29.05 L13,31.71 L14,33.41 L15,34.00 L16,33.41 L17,31.71 L18,29.05 L19,25.71 L20,22.00 L21,18.29 L22,14.95 L23,12.29 L24,10.59 L25,10.00 L26,10.59 L27,12.29 L28,14.95 L29,18.29 L30,22.00 L31,25.71 L32,29.05 L33,31.71 L34,33.41 L35,34.00 L36,33.41 L37,31.71 L38,29.05 L39,25.71 L40,22.00 L41,18.29 L42,14.95 L43,12.29 L44,10.59 L45,10.00 L46,10.59 L47,12.29 L48,14.95 L49,18.29 L50,22.00 L51,25.71 L52,29.05 L53,31.71 L54,33.41 L55,34.00 L56,33.41 L57,31.71 L58,29.05 L59,25.71 L60,22.00 L61,18.29 L62,14.95 L63,12.29 L64,10.59 L65,10.00 L66,10.59 L67,12.29 L68,14.95 L69,18.29 L70,22.00 L71,25.71 L72,29.05 L73,31.71 L74,33.41 L75,34.00 L76,33.41 L77,31.71 L78,29.05 L79,25.71 L80,22.00 L81,18.29 L82,14.95 L83,12.29 L84,10.59 L85,10.00 L86,10.59 L87,12.29 L88,14.95 L89,18.29 L90,22.00 L91,25.71 L92,29.05 L93,31.71 L94,33.41 L95,34.00 L96,33.41 L97,31.71 L98,29.05 L99,25.71 L100,22.00 L101,18.29 L102,14.95 L103,12.29 L104,10.59 L105,10.00 L106,10.59 L107,12.29 L108,14.95 L109,18.29 L110,22.00 L111,25.71 L112,29.05 L113,31.71 L114,33.41 L115,34.00 L116,33.41 L117,31.71 L118,29.05 L119,25.71 L120,22.00 L121,18.29 L122,14.95 L123,12.29 L124,10.59 L125,10.00 L126,10.59 L127,12.29 L128,14.95 L129,18.29 L130,22.00 L131,25.71 L132,29.05 L133,31.71 L134,33.41 L135,34.00 L136,33.41 L137,31.71 L138,29.05 L139,25.71 L140,22.00 L141,18.29 L142,14.95 L143,12.29 L144,10.59 L145,10.00 L146,10.59 L147,12.29 L148,14.95 L149,18.29 L150,22.00 L151,25.71 L152,29.05 L153,31.71 L154,33.41 L155,34.00 L156,33.41 L157,31.71 L158,29.05 L159,25.71 L160,22.00 L161,18.29 L162,14.95 L163,12.29 L164,10.59 L165,10.00 L166,10.59 L167,12.29 L168,14.95 L169,18.29 L170,22.00 L171,25.71 L172,29.05 L173,31.71 L174,33.41 L175,34.00 L176,33.41 L177,31.71 L178,29.05 L179,25.71 L180,22.00 L181,18.29 L182,14.95 L183,12.29 L184,10.59 L185,10.00 L186,10.59 L187,12.29 L188,14.95 L189,18.29 L190,22.00 L191,25.71 L192,29.05 L193,31.71 L194,33.41 L195,34.00 L196,33.41 L197,31.71 L198,29.05 L199,25.71 L200,22.00 L201,18.29 L202,14.95 L203,12.29 L204,10.59 L205,10.00 L206,10.59 L207,12.29 L208,14.95 L209,18.29 L210,22.00 L211,25.71 L212,29.05 L213,31.71 L214,33.41 L215,34.00 L216,33.41 L217,31.71 L218,29.05 L219,25.71 L220,22.00 L221,18.29 L222,14.95 L223,12.29 L224,10.59 L225,10.00 L226,10.59 L227,12.29 L228,14.95 L229,18.29 L230,22.00 L231,25.71 L232,29.05 L233,31.71 L234,33.41 L235,34.00 L236,33.41 L237,31.71 L238,29.05 L239,25.71 L240,22.00" fill="none" stroke="currentColor" stroke-width="2.5"/></svg><span>Fast</span><small>662 Hz</small></div></div></div>
<div class="metric"><dt>Stamina</dt><dd>82 <small>/ 100 SP</small></dd><div class="stamina" aria-hidden="true"><span></span></div><div id="mobility" class="mobility" role="status"><span class="dot" aria-hidden="true"></span><span id="mobility_label">Mobile</span></div></div>
<div class="metric"><dt>Status</dt><dd class="robot_message" id="robot_message" role="status">Waiting for robot messages.</dd></div>
</dl></div>

</main>
<script>
// Render telemetry received from the robot. These functions only update the UI.
// The values used to initialize this layout are static until firmware is connected.
function showBeaconSignal(signal) {
    document.getElementById("beacon_value").textContent = {slow: "25", fast: "662", none: "—"}[signal];
    document.getElementById("beacon_unit").textContent = signal === "none" ? "No signal" : "Hz";
    document.querySelectorAll("[data-signal]").forEach(function(button) {
        const selected = button.dataset.signal === signal;
        button.classList.toggle("detected", selected);
        button.setAttribute("aria-label", button.dataset.signal + " beacon signal" + (selected ? ", active" : ""));
    });
}
function showMobility(immobilized) {
    document.getElementById("mobility").classList.toggle("immobilized", immobilized);
    document.getElementById("mobility_label").textContent = immobilized ? "Immobilized" : "Mobile";
}
// The Status area is reserved for robot text, separate from mobility and stamina.
function showRobotMessage(message) {
    document.getElementById("robot_message").textContent = message;
}

// The field plan uses 8 SVG units per inch, with its lower-left corner at (95, 590).
// Convert field coordinates in meters into inches, then into SVG coordinates.
// SVG Y increases downward, so subtract the robot's Y to move it up the map.
// These are field coordinates; raw Vive readings will need calibration into this frame.
function updateRobotPosition(xMeters, yMeters) {
    document.getElementById("robot_coordinates").textContent = "(" + xMeters.toFixed(2) + ", " + yMeters.toFixed(2) + ") m";
    const mapX = 95 + xMeters / 0.0254 * 8;
    const mapY = 590 - yMeters / 0.0254 * 8;
    // Keep the label inside the field near the left/right edges, and move it
    // below the marker near the upper edge so the coordinates stay readable.
    const labelX = Math.max(259, Math.min(1083, mapX)) - mapX;
    const labelY = mapY < 220 ? 77 : -77;
    document.getElementById("robot_coordinate_label").setAttribute("transform", "translate(" + labelX + " " + labelY + ")");
    document.getElementById("robot_marker").setAttribute("transform", "translate(" + mapX + " " + mapY + ")");
}
// Static example only; a later HTTP response can supply these two values.
updateRobotPosition(1.24, 0.68);

// Keep the speed label in step with the slider, just as in the Lab 4 page.
// Changing this value only changes the browser display; it does not set motor RPM.
const speedSlider = document.getElementById("speed");
speedSlider.oninput = function() {
    document.getElementById("speed_value").textContent = speedSlider.value;
    // The native vertical range works with touch, mouse, and keyboard arrows.
    // Share its value with the rail fill and text; no motor command is sent.
    const percent = Number(speedSlider.value) / Number(speedSlider.max) * 100;
    speedSlider.style.setProperty("--throttle-fill", percent + "%");
    speedSlider.setAttribute("aria-valuetext", speedSlider.value + " RPM");
    document.getElementById("throttle_percent").textContent = Math.round(percent);
};
// Routine selection updates the preview title. There is no task controller yet.
document.getElementById("routine_select").onchange = function() {
    document.getElementById("routine_title").textContent = this.value;
};
// Command handlers will be connected to robot firmware during implementation.
</script>
</body>
</html>
)HTML");
}

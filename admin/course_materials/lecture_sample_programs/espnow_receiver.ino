
#include <esp_now.h>
#include <WiFi.h>


void OnDataRecv(const esp_now_recv_info_t *mac_addr, const uint8_t *data, int data_len) {
  Serial.print(" Data: ");
  Serial.println( (char*)data); // assume data is ascii string
}

void setup() {
  // put your setup code here, to run once:

  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  Serial.print("ESPNOW Receiving MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESPNow Init Failed");
  
  }
  delay(100);
  esp_now_register_recv_cb(OnDataRecv);
}

void loop() {
  // put your main code here, to run repeatedly:

}

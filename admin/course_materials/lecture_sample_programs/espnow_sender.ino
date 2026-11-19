// MAC of the esp using as receiver is 68:67:25:B4:8F:40(found by programming receiver to print info)
#include <esp_now.h>
#include <WiFi.h>

esp_now_peer_info_t peer1 = {
  .peer_addr = {0x68, 0x67, 0x25, 0xB4, 0x8F, 0x40},
  .channel = 1,
  .encrypt = false,
};


void OnDataSent(const esp_now_send_info_t *tx_info, esp_now_send_status_t status) {
  if (status== ESP_NOW_SEND_SUCCESS) {
    Serial.println("Success!");

  } else{
    Serial.println("Fail");
  }
}

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  Serial.print("STA MAC: "); Serial.println(WiFi.macAddress());
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESPNow Init Failed"); while(1);
  
  }

  esp_now_register_send_cb(OnDataSent);
  if(esp_now_add_peer(&peer1) != ESP_OK) {
    Serial.println("Pair failed"); while (1);
  }
}

void loop() {
  // put your main code here, to run repeatedly:
  static int count;
  uint8_t message[200];
  sprintf((char*) message, "sender %d ", count ++);

  if (esp_now_send(peer1.peer_addr, message, sizeof(message))== ESP_OK) {
    Serial.printf("Sent '%s' to %x:%x:%x:%x:%x:%x \n",message, peer1.peer_addr[0],peer1.peer_addr[1],peer1.peer_addr[2],peer1.peer_addr[3],peer1.peer_addr[4],peer1.peer_addr[5]);
    
  } else{ 
    Serial.println("Send failed");
  }
  delay(100);
}

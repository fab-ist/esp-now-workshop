#include <WiFi.h>
#include <esp_now.h>

// MAC address of the receiver board
uint8_t receiverMAC[] = {0x48, 0x9D, 0x31, 0x5D, 0x65, 0xA0};
float target_velocity=0.005;
float rotational_velocity=0.001;
// Must be identical to the struct in the receiver sketch
typedef struct {

 float error;
} Message;

Message outgoing;

// Send callback (core 3.x/4.x signature)
void onSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Delivered" : "Failed");
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }
  esp_now_register_send_cb(onSent);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, receiverMAC, 6);
  peer.channel = 0;       // 0 = use current channel
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("Failed to add peer");
    return;
  }
  Serial.println("Sender ready");
}

void loop() {

  outgoing.error=rotational_velocity-target_velocity;

  esp_err_t result = esp_now_send(receiverMAC, (uint8_t *)&outgoing, sizeof(outgoing));
  if (result != ESP_OK) {
    Serial.println("Send error");
  }
  delay(2000);
}
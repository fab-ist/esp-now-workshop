#include <WiFi.h>
#include <esp_now.h>

// MAC address of the receiver board
uint8_t receiverMAC[] = {0x48, 0x9D, 0x31, 0x5D, 0x65, 0xA0};

// Must be identical to the struct in the receiver sketch
typedef struct {
  float rotational_velocity;  // measured (current) velocity
  float target_velocity;      // setpoint
} Message;

Message outgoing;

float target_velocity = 0.005;
float rotational_velocity = 0.001;  // TODO: replace with your real sensor/encoder reading

const unsigned long SEND_INTERVAL_MS = 50;  // PID needs fresh data; 2000 ms is far too slow
unsigned long lastSend = 0;

// Send callback (core 3.x/4.x signature)
void onSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  if (status != ESP_NOW_SEND_SUCCESS) Serial.println("Failed");
}

// Replace this with your actual velocity measurement
float readRotationalVelocity() {
  return rotational_velocity;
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
  unsigned long now = millis();
  if (now - lastSend < SEND_INTERVAL_MS) return;
  lastSend = now;

  outgoing.rotational_velocity = readRotationalVelocity();
  outgoing.target_velocity = target_velocity;

  esp_err_t result = esp_now_send(receiverMAC, (uint8_t *)&outgoing, sizeof(outgoing));
  if (result != ESP_OK) {
    Serial.println("Send error");
  }
}

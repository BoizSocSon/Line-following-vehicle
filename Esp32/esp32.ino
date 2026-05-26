#include <WiFi.h>
#include <WiFiUdp.h>

const char* ssid     = "HoangHien";
const char* password = "21092005";

const char* computer_ip = "";
const uint16_t udp_port = 41234;

#define RX_PIN 16
#define TX_PIN 17

WiFiUDP udp;

void setup() {
  Serial.begin(115200);
  uint32_t startTime = millis();
  while (!Serial && (millis() - startTime < 2000)) {
    delay(10);
  }

  Serial2.begin(115200, SERIAL_8N1, RX_PIN, TX_PIN);

  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    if (Serial) Serial.print(".");
  }
  
  if (Serial) {
    Serial.println("\nWiFi Connected!");
    Serial.print("ESP32 IP: ");
    Serial.println(WiFi.localIP());
  }
}

void loop() {
  if (Serial2.available()) {
    String data = Serial2.readStringUntil('\n');
    data.trim();

    String packet = "T:" + String(millis()) + "," + data;

    if (WiFi.status() == WL_CONNECTED) {
      udp.beginPacket(computer_ip, udp_port);
      udp.print(packet);
      udp.endPacket();
    }
  }
}
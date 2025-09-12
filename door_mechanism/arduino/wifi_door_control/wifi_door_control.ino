#include <WiFiS3.h>
#include <Servo.h>
#include "tron_constants.h"

// ===== WiFi Config =====
char ssid[] = "Antler";
char pass[] = "Antlerjapan";
int status = WL_IDLE_STATUS;

IPAddress local_IP(192, 168, 40, 50);
IPAddress gateway(192, 168, 40, 1);
IPAddress subnet(255, 255, 255, 0);
IPAddress dns(8, 8, 8, 8);

WiFiServer server(80);

// ===== Servo Objects =====
Servo lockServo;
Servo doorRServo;
Servo doorLServo;

// ===== Setup =====
void setup() {
  Serial.begin(115200);
  while (!Serial);

  // Attach servos
  lockServo.attach(LOCK_PIN);
  doorRServo.attach(DOOR_R_PIN);
  doorLServo.attach(DOOR_L_PIN);

  // Keep lock unlocked and doors closed from the start
  lockServo.writeMicroseconds(LOCK_UNLOCKED_US);
  doorRServo.writeMicroseconds(DOOR_R_CLOSED_US);
  doorLServo.writeMicroseconds(DOOR_L_CLOSED_US);

  // Connect to WiFi
  Serial.print("Connecting to: ");
  Serial.println(ssid);

  // Configure static IP
  WiFi.config(local_IP, gateway, subnet, dns);

  while (WiFi.begin(ssid, pass) != WL_CONNECTED) {
    Serial.print(".");
    delay(5000);
  }

  Serial.println("\nConnected to WiFi!");
  Serial.print("IP Address: ");
  Serial.println(WiFi.localIP());

  server.begin();
}

// ===== Loop =====
void loop() {
  WiFiClient client = server.available();
  if (!client) return;

  Serial.println("New client connected");
  String request = "";

  while (client.connected()) {
    if (client.available()) {
      char c = client.read();
      request += c;

      if (request.endsWith("\r\n\r\n")) {
        // Handle actions
        if (request.indexOf("GET /open") >= 0) {
          Serial.println(">>> ACTION: OPEN DOOR");
          doorRServo.writeMicroseconds(DOOR_R_OPEN_US);
          doorLServo.writeMicroseconds(DOOR_L_OPEN_US);
        } else if (request.indexOf("GET /close") >= 0) {
          Serial.println(">>> ACTION: CLOSE DOOR");
          doorRServo.writeMicroseconds(DOOR_R_CLOSED_US);
          doorLServo.writeMicroseconds(DOOR_L_CLOSED_US);
        }

        // Serve the same page every time (no redirect)
        client.print(
          "HTTP/1.1 200 OK\r\n"
          "Content-Type: text/html; charset=UTF-8\r\n"
          "Connection: close\r\n"
          "Cache-Control: no-cache, no-store, must-revalidate\r\n"
          "Pragma: no-cache\r\n"
          "Expires: 0\r\n\r\n"
          "<!DOCTYPE html><html><head>"
          "<meta name='viewport' content='width=device-width, initial-scale=1'>"
          "<style>"
          "body { font-family: sans-serif; text-align: center; margin-top: 50px; }"
          "button { width: 80%; padding: 40px; margin: 40px 0; font-size: 2em; border-radius: 15px; }"
          ".open { background: #4CAF50; color: white; }"
          ".close { background: #f44336; color: white; }"
          "</style></head><body>"
          "<h1>Door Control</h1>"
          "<a href='/open'><button class='open'>Open Door</button></a>"
          "<a href='/close'><button class='close'>Close Door</button></a>"
          "</body></html>"
        );
        client.flush();
        client.stop();
        delay(50);
      }
    }
  }

  delay(1);
  client.stop();
  Serial.println("Client disconnected");
}

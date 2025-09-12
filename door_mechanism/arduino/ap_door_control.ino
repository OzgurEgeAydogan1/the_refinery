// NOTE: THIS MOST LIKELY WILL NOT WORK

#include <WiFiS3.h>
#include <Servo.h>
#include <tron_constants.h>

// ===== AP Config =====
const char* apSSID = "TronArduino";
const char* apPassword = "tronarduino"; // minimum 8 chars

WiFiServer server(80);

// ===== Servo Pins =====
int lockPin = 3;
int doorRPin = 5; // Right
int doorLPin = 6; // Left

// ===== Servo Objects =====
Servo lockServo;
Servo doorRServo;
Servo doorLServo;

// ===== Helper function =====
int DS3225MG_270_degreesToMicroseconds(int angle_deg) {
  return map(angle_deg, 0, 250, 500, 2500);
}

// ===== Setup =====
void setup() {
  Serial.begin(115200);
  while (!Serial);

  // Attach servos
  lockServo.attach(lockPin);
  doorRServo.attach(doorRPin);
  doorLServo.attach(doorLPin);

  // Keep lock unlocked and doors closed from the start
  lockServo.writeMicroseconds(DS3225MG_270_degreesToMicroseconds(180));
  doorRServo.writeMicroseconds(DS3225MG_270_degreesToMicroseconds(90));
  doorLServo.writeMicroseconds(DS3225MG_270_degreesToMicroseconds(0));

  // Start AP
  Serial.print("Starting AP: ");
  Serial.println(apSSID);
  WiFi.beginAP(apSSID, apPassword);

  // Wait until AP is ready
  while (WiFi.status() != WL_AP_CONNECTED) {
    Serial.print(".");
    delay(1000);
  }

  Serial.println("\nAP started!");
  Serial.print("AP IP Address: ");
  Serial.println(WiFi.localIP());

  server.begin();
}

// ===== Loop =====
void loop() {
  WiFiClient client = server.available();
  if (!client) return;

  Serial.println("New client connected");

  // Read the first line of the HTTP request
  String request = client.readStringUntil('\r');
  client.readStringUntil('\n'); // consume the rest

  // Perform action based on URL
  if (request.indexOf("GET /open") >= 0) {
    Serial.println(">>> ACTION: OPEN DOOR");
    doorRServo.writeMicroseconds(DS3225MG_270_degreesToMicroseconds(0));
    doorLServo.writeMicroseconds(DS3225MG_270_degreesToMicroseconds(90));
  } else if (request.indexOf("GET /close") >= 0) {
    Serial.println(">>> ACTION: CLOSE DOOR");
    doorRServo.writeMicroseconds(DS3225MG_270_degreesToMicroseconds(90));
    doorLServo.writeMicroseconds(DS3225MG_270_degreesToMicroseconds(0));
  }

  // Serve the HTML page
  String html =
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
    "</body></html>";

  client.print(
    "HTTP/1.1 200 OK\r\n"
    "Content-Type: text/html; charset=UTF-8\r\n"
    "Connection: close\r\n"
    "Cache-Control: no-cache, no-store, must-revalidate\r\n"
    "Pragma: no-cache\r\n"
    "Expires: 0\r\n\r\n"
    + html
  );

  client.flush();
  client.stop();
  delay(50);
}

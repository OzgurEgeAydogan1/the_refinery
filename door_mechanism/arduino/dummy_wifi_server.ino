#include <WiFiS3.h>

char ssid[] = "Antler";     // your network SSID (name)
char pass[] = "Antlerjapan"; // your network password
int status = WL_IDLE_STATUS;

WiFiServer server(80);  // Create a server that listens on port 80

void setup() {
  Serial.begin(115200);
  while (!Serial);

  Serial.print("Connecting to WiFi: ");
  Serial.println(ssid);

  // Try connecting until it succeeds
  while (status != WL_CONNECTED) {
    status = WiFi.begin(ssid, pass);
    delay(5000);
  }

  Serial.println("Connected to WiFi!");
  Serial.print("IP Address: ");
  Serial.println(WiFi.localIP());

  server.begin();  // Start the server
}

void loop() {
  WiFiClient client = server.available();  // listen for incoming clients

  if (client) {
    Serial.println("New client connected");

    String request = "";
    while (client.connected()) {
      if (client.available()) {
        char c = client.read();
        request += c;

        // end of HTTP request
        if (request.endsWith("\r\n\r\n")) {
          // --- Handle actions ---
          if (request.indexOf("GET /open") >= 0) {
            Serial.println(">>> ACTION: OPEN DOOR");
          } else if (request.indexOf("GET /close") >= 0) {
            Serial.println(">>> ACTION: CLOSE DOOR");
          }

          // --- Build page ---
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

          // --- Send response ---
          client.print(
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: text/html; charset=UTF-8\r\n"
            "Connection: close\r\n"
            "Content-Length: " + String(html.length()) + "\r\n"
            "\r\n" + html
          );

          client.flush();
          break;
        }
      }
    }
    delay(1);       // give the client time to receive data
    client.stop();  // close connection
    Serial.println("Client disconnected");
  }
}

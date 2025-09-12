void setup() {
  Serial.begin(9600);
  while (!Serial) {
    ; // wait for serial port to connect (needed for some boards)
  }
  Serial.println("Arduino ready!");
}

void loop() {
  if (Serial.available()) {
    String message = Serial.readStringUntil('\n');  // read until newline
    message.trim();  // remove any \r or spaces
    if (message.length() > 0) {
      Serial.print("Echo: ");
      Serial.println(message);
    }
  }
}

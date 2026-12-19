
/*
  Joystick + HC-05 MASTER TRANSMITTER

  Arduino Nano connections:
  Joystick VRx -> A0
  Joystick VRy -> A1
  Joystick SW  -> D4
  Joystick VCC -> 5V
  Joystick GND -> GND

  HC-05 TXD -> D2
  HC-05 RXD <- D3 through voltage divider
  HC-05 VCC -> 5V (if supported by breakout board)
  HC-05 GND -> GND
*/

#include <SoftwareSerial.h>

SoftwareSerial BT(2, 3);  // RX, TX

const int JOY_X = A0;
const int JOY_Y = A1;
const int JOY_SW = 4;

// Joystick center values measured at startup
int centerX = 512;
int centerY = 512;

// Adjust this if your joystick is too sensitive
const int DEAD_ZONE = 150;

const unsigned long SEND_INTERVAL_MS = 350;

char lastCommand = '\0';
unsigned long lastSendTime = 0;

int previousButtonState = HIGH;

// Calibrate joystick center
void calibrateJoystick() {
  long sumX = 0;
  long sumY = 0;

  Serial.println("Keep joystick CENTERED...");
  delay(1000);

  for (int i = 0; i < 100; i++) {
    sumX += analogRead(JOY_X);
    sumY += analogRead(JOY_Y);
    delay(5);
  }

  centerX = sumX / 100;
  centerY = sumY / 100;

  Serial.print("Center X: ");
  Serial.println(centerX);

  Serial.print("Center Y: ");
  Serial.println(centerY);
}

// Determine joystick direction
char readJoystickCommand() {
  int x = analogRead(JOY_X);
  int y = analogRead(JOY_Y);

  int dx = x - centerX;
  int dy = y - centerY;

  // Forward/backward
  if (dy < -DEAD_ZONE) return 'F';
  if (dy > DEAD_ZONE)  return 'B';

  // Left/right
  if (dx < -DEAD_ZONE) return 'L';
  if (dx > DEAD_ZONE)  return 'R';

  // Joystick is centered
  return 'S';
}

// Send command over Bluetooth
void sendCommand(char command) {
  BT.println(command);

  Serial.print("Sent: ");
  Serial.println(command);

  lastCommand = command;
  lastSendTime = millis();
}

void setup() {
  pinMode(JOY_SW, INPUT_PULLUP);

  Serial.begin(9600);
  BT.begin(9600);

  calibrateJoystick();

  Serial.println("Bluetooth transmitter ready");

  sendCommand('S');
}

void loop() {
  char command = readJoystickCommand();

  // Send when the direction changes or periodically while held
  if (command != lastCommand ||
      millis() - lastSendTime >= SEND_INTERVAL_MS) {
    sendCommand(command);
  }

  // Send A once when the joystick button is pressed
  int buttonState = digitalRead(JOY_SW);

  if (previousButtonState == HIGH && buttonState == LOW) {
    sendCommand('A');
  }

  previousButtonState = buttonState;

  delay(50);
}

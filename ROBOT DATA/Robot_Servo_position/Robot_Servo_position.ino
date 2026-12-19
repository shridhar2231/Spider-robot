// Spider Robot - PCA9685 Servo Driver
// Arduino Nano + 12 Servo Motors

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// Create PCA9685 object
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

// Servo pulse limits
#define SERVOMIN 150
#define SERVOMAX 600

// Servo frequency
#define SERVO_FREQ 50

// Define servo channels for 4 legs
const int servo_channel[4][3] = {
  {0, 1, 2},
  {3, 4, 5},
  {6, 7, 8},
  {9, 10, 11}
};

// Function to set servo angle
void setServoAngle(int channel, int angle)
{
  angle = constrain(angle, 0, 180);

  int pulse = map(angle, 0, 180, SERVOMIN, SERVOMAX);

  pwm.setPWM(channel, 0, pulse);
}

void setup()
{
  Serial.begin(9600);

  // Initialize PCA9685
  pwm.begin();
  pwm.setPWMFreq(SERVO_FREQ);

  delay(500);

  // Initialize all 12 servos
  for (int i = 0; i < 4; i++)
  {
    for (int j = 0; j < 3; j++)
    {
      setServoAngle(servo_channel[i][j], 90);
      delay(20);
    }
  }

  Serial.println("All 12 Servos Set to 90 Degrees");
}

void loop()
{
  // Set all servos to 90 degrees
  for (int i = 0; i < 4; i++)
  {
    for (int j = 0; j < 3; j++)
    {
      setServoAngle(servo_channel[i][j], 90);
      delay(20);
    }
  }

  delay(1000);
}
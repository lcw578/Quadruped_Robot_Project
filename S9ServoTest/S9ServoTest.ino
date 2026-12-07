#include <Wire.h>

constexpr uint8_t servoBoardAddress = 0x2D;
constexpr uint8_t servoChannel = 9;

void setup() {
  Wire.begin();
  Wire.setWireTimeout(25000, true);
  Serial.begin(9600);
  Serial.println(F("S9: c = 90 deg, - = 85 deg, + = 95 deg"));
  Serial.println(F("p = check I2C without moving the servo"));
}

void probeServoBoard() {
  Serial.print(F("I2C idle SDA="));
  Serial.print(digitalRead(SDA));
  Serial.print(F(" SCL="));
  Serial.println(digitalRead(SCL));

  Wire.beginTransmission(servoBoardAddress);
  const uint8_t status = Wire.endTransmission();
  Serial.print(F("I2C 0x2D status = "));
  Serial.println(status);
}

void loop() {
  if (!Serial.available()) {
    return;
  }

  uint8_t angle;
  switch (Serial.read()) {
    case 'c':
      angle = 90;
      break;
    case '-':
      angle = 85;
      break;
    case '+':
      angle = 95;
      break;
    case 'p':
      probeServoBoard();
      return;
    default:
      return;
  }

  Wire.beginTransmission(servoBoardAddress);
  Wire.write(servoChannel);
  Wire.write(angle);
  const uint8_t status = Wire.endTransmission();

  Serial.print(F("I2C status = "));
  Serial.println(status);
}

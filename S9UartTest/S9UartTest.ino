#include <SoftwareSerial.h>

constexpr uint8_t driverRxPin = 8;  // UNO RX, wired to driver TXD.
constexpr uint8_t driverTxPin = 9;  // UNO TX, wired to driver RXD.
constexpr unsigned long baudRate = 9600;

SoftwareSerial driverSerial(driverRxPin, driverTxPin);

void printCommands() {
  Serial.println(F("S9 UART ready: c = 90 deg, - = 85 deg, + = 95 deg"));
}

void setup() {
  Serial.begin(baudRate);
  driverSerial.begin(baudRate);
  printCommands();
}

void loop() {
  if (!Serial.available()) {
    return;
  }

  const char* frame;
  switch (Serial.read()) {
    case 'c':
      frame = "$I090#";
      break;
    case '-':
      frame = "$I085#";
      break;
    case '+':
      frame = "$I095#";
      break;
    case '?':
      printCommands();
      return;
    default:
      return;
  }

  driverSerial.print(frame);
  Serial.print(F("UART TX "));
  Serial.println(frame);
}

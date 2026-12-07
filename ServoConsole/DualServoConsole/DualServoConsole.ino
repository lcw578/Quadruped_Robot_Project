#include <SoftwareSerial.h>
#include <stdio.h>

constexpr uint8_t driverRxPin = 8;
constexpr uint8_t driverTxPin = 9;
constexpr unsigned long usbBaud = 115200;
constexpr unsigned long driverBaud = 9600;
constexpr uint8_t channels[] = {9, 10, 11, 12, 13, 14, 1, 2, 3, 4, 5, 6};
constexpr uint8_t channelCount = sizeof(channels);
constexpr uint8_t batchLength = 1 + 2 * channelCount;

SoftwareSerial driverSerial(driverRxPin, driverTxPin);
char command[batchLength + 1];
uint8_t commandLength = 0;
bool overflowed = false;

void sendAngle(uint8_t channel, int angle) {
  // Yahboom UART frame: '$', channel letter, three angle digits, '#'.
  char frame[7];
  snprintf(frame, sizeof(frame), "$%c%03d#", '@' + channel, angle);
  driverSerial.print(frame);
}

int hexDigit(char value) {
  if (value >= '0' && value <= '9') return value - '0';
  if (value >= 'a' && value <= 'f') return value - 'a' + 10;
  return -1;
}

bool sendBatch() {
  if (commandLength != batchLength) return false;
  uint8_t angles[channelCount];
  // Validate the whole packet before forwarding any driver command. Zero skips a channel.
  for (uint8_t index = 0; index < channelCount; ++index) {
    const int high = hexDigit(command[1 + 2 * index]);
    const int low = hexDigit(command[2 + 2 * index]);
    if (high < 0 || low < 0) return false;
    const int angle = 16 * high + low;
    if (angle != 0 && (angle < 10 || angle > 160)) return false;
    angles[index] = angle;
  }
  for (uint8_t index = 0; index < channelCount; ++index) {
    if (angles[index] != 0) sendAngle(channels[index], angles[index]);
  }
  return true;
}

void acknowledge() {
  Serial.print(F("OK "));
  Serial.println(command);
}

void handleCommand() {
  if (strcmp(command, "?") == 0) {
    Serial.println(F("SERVO-CONSOLE 6"));
    return;
  }
  if (command[0] == '!') {
    if (sendBatch()) acknowledge();
    else Serial.println(F("ERR"));
    return;
  }

  int channel;
  long angle;
  char extra;
  if (sscanf(command, "%d %ld %c", &channel, &angle, &extra) != 2 ||
      channel < 1 || channel > 14 || channel == 7 || channel == 8 ||
      angle < 10 || angle > 160) {
    Serial.println(F("ERR"));
    return;
  }

  sendAngle(channel, static_cast<int>(angle));
  acknowledge();
}

void setup() {
  Serial.begin(usbBaud);
  driverSerial.begin(driverBaud);
  driverSerial.stopListening();
}

void loop() {
  while (Serial.available()) {
    const char incoming = Serial.read();
    if (incoming == '\n') {
      if (!overflowed && commandLength > 0) {
        command[commandLength] = '\0';
        handleCommand();
      }
      commandLength = 0;
      overflowed = false;
    } else if (incoming != '\r' && !overflowed) {
      if (commandLength < sizeof(command) - 1) {
        command[commandLength++] = incoming;
      } else {
        overflowed = true;
      }
    }
  }
}


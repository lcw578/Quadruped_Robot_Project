#include <Servo.h>
#include <math.h>
#include "trajectory.h"

// Each angle is relative to the STEP export used by quad_sim.kinematics.
struct JointCalibration {
  uint8_t pin;
  float referenceDeg;
  int referenceUs;
  int direction;
  float usPerDegree;
  int minUs;
  int maxUs;
};

// Enter measured values in q1, q2, q3 order before running.
// The pulse bounds must include only measured interference-free travel.
constexpr JointCalibration CAL[3] = {
    {5, 0.0f, 0, 0, 0.0f, 0, 0},
    {6, 0.0f, 0, 0, 0.0f, 0, 0},
    {7, 0.0f, 0, 0, 0.0f, 0, 0},
};
constexpr size_t FRAME_COUNT = sizeof(MODEL_ANGLES_DEG) / sizeof(MODEL_ANGLES_DEG[0]);
Servo motors[3];
int pulseUs[FRAME_COUNT][3];
unsigned long startedAt = 0;
size_t lastFrame = 0;
bool running = false;

bool preparePulses() {
  for (size_t joint = 0; joint < 3; ++joint) {
    const JointCalibration &c = CAL[joint];
    if ((c.direction != 1 && c.direction != -1) || !isfinite(c.referenceDeg) ||
        !isfinite(c.usPerDegree) || c.usPerDegree <= 0 ||
        c.minUs < MIN_PULSE_WIDTH || c.maxUs > MAX_PULSE_WIDTH ||
        c.minUs >= c.maxUs || c.referenceUs < c.minUs || c.referenceUs > c.maxUs) {
      Serial.print(F("Invalid or missing calibration for joint "));
      Serial.println(joint + 1);
      return false;
    }
    for (size_t frame = 0; frame < FRAME_COUNT; ++frame) {
      const float pulse = c.referenceUs + c.direction * c.usPerDegree *
                         (MODEL_ANGLES_DEG[frame][joint] - c.referenceDeg);
      if (pulse < c.minUs || pulse > c.maxUs) {
        Serial.print(F("Travel exceeded for joint "));
        Serial.print(joint + 1);
        Serial.print(F(" at frame "));
        Serial.println(frame);
        return false;
      }
      pulseUs[frame][joint] = (int)lroundf(pulse);
    }
  }
  return true;
}

void writeFrame(size_t frame) {
  for (size_t joint = 0; joint < 3; ++joint) {
    motors[joint].writeMicroseconds(pulseUs[frame][joint]);
  }
}

void stopMotion() {
  running = false;
  for (Servo &motor : motors) {
    motor.detach();
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("G: run one cycle from its first pose. X: release outputs."));
}

void loop() {
  while (Serial.available()) {
    const char command = Serial.read();
    if (command == 'X' || command == 'x') {
      stopMotion();
      Serial.println(F("Outputs released."));
    }
    if ((command == 'G' || command == 'g') && !running && preparePulses()) {
      writeFrame(0);
      for (size_t joint = 0; joint < 3; ++joint) {
        motors[joint].attach(CAL[joint].pin);
      }
      startedAt = millis();
      lastFrame = 0;
      running = true;
    }
  }
  if (!running) {
    return;
  }
  const unsigned long frame = (millis() - startedAt) / SAMPLE_MS;
  if (frame >= FRAME_COUNT) {
    writeFrame(0);
    running = false;
    Serial.println(F("Cycle complete; holding first pose. X releases outputs."));
  } else if (frame != lastFrame) {
    writeFrame(frame);
    lastFrame = frame;
  }
}


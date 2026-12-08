/**
 * SpotMicro: left-rear joint calibration photos
 *
 * Channels:
 *   0 = left-rear hip
 *   1 = left-rear thigh
 *   2 = left-rear knee
 *
 * Other servos hold calibrated home.
 *
 * Photo poses, BEFORE calibration offsets:
 *   A: hip 90, thigh 90,  knee 90
 *   B: hip 90, thigh 110, knee 90
 *   C: hip 90, thigh 110, knee 70
 *
 * Each pose holds for approximately 45 seconds.
 * No Serial Monitor input is required.
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

constexpr uint8_t kServoCount = 12;
constexpr uint8_t kThighChannel = 1;
constexpr uint8_t kKneeChannel = 2;

constexpr uint32_t kPhotoHoldMs = 45000;
constexpr uint16_t kMovementStepMs = 20;

constexpr int8_t kOffsets[kServoCount] = {
    -3,  7, -4,  // left rear
     3, -1,  3,  // right rear
    -3, -2, -2,  // front left
     2,  4,  7   // front right
};

Adafruit_PWMServoDriver pwm(0x40);

float currentThighDeg = 90.0F;
float currentKneeDeg = 90.0F;

void setServoAngle(uint8_t channel, float nominalAngleDeg) {
  if (channel >= kServoCount) {
    return;
  }

  nominalAngleDeg = constrain(nominalAngleDeg, 45.0F, 135.0F);

  const float calibratedAngleDeg = constrain(
      nominalAngleDeg + static_cast<float>(kOffsets[channel]),
      40.0F,
      140.0F
  );

  const float pulseUs =
      500.0F + calibratedAngleDeg * (2000.0F / 180.0F);

  pwm.writeMicroseconds(
      channel,
      static_cast<uint16_t>(lroundf(pulseUs))
  );
}

void moveLeftRear(float targetThighDeg, float targetKneeDeg) {
  const float startingThighDeg = currentThighDeg;
  const float startingKneeDeg = currentKneeDeg;

  // Two-second transition with a gentle start and stop.
  constexpr uint16_t kSteps = 100;

  digitalWrite(LED_BUILTIN, LOW);

  for (uint16_t step = 0; step <= kSteps; ++step) {
    const float t = static_cast<float>(step) / kSteps;
    const float s = t * t * (3.0F - 2.0F * t);

    setServoAngle(
        kThighChannel,
        startingThighDeg + s * (targetThighDeg - startingThighDeg)
    );

    setServoAngle(
        kKneeChannel,
        startingKneeDeg + s * (targetKneeDeg - startingKneeDeg)
    );

    delay(kMovementStepMs);
  }

  currentThighDeg = targetThighDeg;
  currentKneeDeg = targetKneeDeg;

  // Let the mechanism settle before indicating the photo pose.
  delay(1500);
}

void holdForPhoto(char label, uint8_t blinkCount) {
  Serial.println();
  Serial.print("PHOTO ");
  Serial.println(label);

  Serial.print("Nominal thigh: ");
  Serial.print(currentThighDeg, 1);
  Serial.print(" | Nominal knee: ");
  Serial.println(currentKneeDeg, 1);

  Serial.println("Take the photo now. Holding for 45 seconds.");

  const uint32_t startMs = millis();

  while (millis() - startMs < kPhotoHoldMs) {
    for (uint8_t blink = 0; blink < blinkCount; ++blink) {
      digitalWrite(LED_BUILTIN, HIGH);
      delay(180);
      digitalWrite(LED_BUILTIN, LOW);
      delay(180);
    }

    delay(1200);
  }
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  Serial.begin(115200);

  pwm.begin();
  pwm.setOscillatorFrequency(25000000);
  pwm.setPWMFreq(60);

  for (uint8_t channel = 0; channel < kServoCount; ++channel) {
    pwm.setPWM(channel, 0, 4096);
  }

  Serial.println("Photo calibration starts in five seconds.");
  delay(5000);

  // Establish calibrated home on every channel.
  for (uint8_t channel = 0; channel < kServoCount; ++channel) {
    setServoAngle(channel, 90.0F);
    delay(200);
  }

  delay(2000);

  // A: calibrated home.
  holdForPhoto('A', 1);

  // B: change only the thigh.
  moveLeftRear(110.0F, 90.0F);
  holdForPhoto('B', 2);

  // C: hold the thigh and change only the knee.
  moveLeftRear(110.0F, 70.0F);
  holdForPhoto('C', 3);

  // Return by reversing the two movements.
  moveLeftRear(110.0F, 90.0F);
  moveLeftRear(90.0F, 90.0F);

  digitalWrite(LED_BUILTIN, HIGH);
  Serial.println("Complete. Holding calibrated home.");
}

void loop() {
  // Hold the final pose indefinitely.
}

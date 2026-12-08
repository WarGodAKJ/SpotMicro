/**
 * SpotMicro: sequential servo test and IK reference pose
 *
 * Channels:
 *   0-2   left rear:   hip, thigh, knee
 *   3-5   right rear:  hip, thigh, knee
 *   6-8   front left:  hip, thigh, knee
 *   9-11  front right: hip, thigh, knee
 *
 * Behavior:
 *   Wait five seconds
 *   Center each servo
 *   Test channels 0 through 11 individually
 *   Hold calibrated home indefinitely
 *
 * Teensy onboard LED:
 *   OFF = test not finished
 *   ON  = test finished; reference pose ready
 *
 * Serial Monitor, if using verified USB service wiring: 115200 baud
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

constexpr uint8_t kPwmAddress = 0x40;
constexpr uint16_t kServoFrequencyHz = 60;
constexpr uint32_t kOscillatorFrequencyHz = 25000000;

constexpr int kServoMinPulseUs = 500;
constexpr int kServoMaxPulseUs = 2500;
constexpr int kServoAngleRangeDeg = 180;

constexpr uint8_t kServoCount = 12;

constexpr int kHomeAngleDeg = 90;
constexpr int kUpperTestAngleDeg = 102;
constexpr int kLowerTestAngleDeg = 78;

constexpr uint16_t kStepDelayMs = 35;
constexpr uint16_t kPositionHoldMs = 500;
constexpr uint16_t kBetweenServoDelayMs = 800;

constexpr int8_t kServoOffsets[kServoCount] = {
    -3,  7, -4,  // left rear
     3, -1,  3,  // right rear
    -3, -2, -2,  // front left
     2,  4,  7   // front right
};

const char* const kServoNames[kServoCount] = {
    "LEFT REAR HIP",
    "LEFT REAR THIGH",
    "LEFT REAR KNEE",

    "RIGHT REAR HIP",
    "RIGHT REAR THIGH",
    "RIGHT REAR KNEE",

    "FRONT LEFT HIP",
    "FRONT LEFT THIGH",
    "FRONT LEFT KNEE",

    "FRONT RIGHT HIP",
    "FRONT RIGHT THIGH",
    "FRONT RIGHT KNEE"
};

Adafruit_PWMServoDriver pwm(kPwmAddress);

void setServoAngle(uint8_t channel, int targetAngleDeg) {
  if (channel >= kServoCount) {
    return;
  }

  targetAngleDeg = constrain(targetAngleDeg, 45, 135);

  const int calibratedAngleDeg = constrain(
      targetAngleDeg + kServoOffsets[channel],
      40,
      140
  );

  const long pulseUs = map(
      calibratedAngleDeg,
      0,
      kServoAngleRangeDeg,
      kServoMinPulseUs,
      kServoMaxPulseUs
  );

  pwm.writeMicroseconds(channel, pulseUs);
}

void moveServoSmoothly(
    uint8_t channel,
    int startingAngleDeg,
    int endingAngleDeg
) {
  const int step =
      endingAngleDeg >= startingAngleDeg ? 1 : -1;

  int angle = startingAngleDeg;

  while (true) {
    setServoAngle(channel, angle);
    delay(kStepDelayMs);

    if (angle == endingAngleDeg) {
      break;
    }

    angle += step;
  }
}

void testServo(uint8_t channel) {
  Serial.println();
  Serial.print("Testing channel ");
  Serial.print(channel);
  Serial.print(": ");
  Serial.println(kServoNames[channel]);

  moveServoSmoothly(
      channel,
      kHomeAngleDeg,
      kUpperTestAngleDeg
  );
  delay(kPositionHoldMs);

  moveServoSmoothly(
      channel,
      kUpperTestAngleDeg,
      kLowerTestAngleDeg
  );
  delay(kPositionHoldMs);

  moveServoSmoothly(
      channel,
      kLowerTestAngleDeg,
      kHomeAngleDeg
  );
  delay(kBetweenServoDelayMs);
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  Serial.begin(115200);

  // No wait for Serial Monitor: standalone operation is supported.
  delay(1000);

  pwm.begin();
  pwm.setOscillatorFrequency(kOscillatorFrequencyHz);
  pwm.setPWMFreq(kServoFrequencyHz);

  // Explicitly turn off these outputs during the startup countdown.
  for (uint8_t channel = 0; channel < kServoCount; ++channel) {
    pwm.setPWM(channel, 0, 4096);
  }

  Serial.println("Movement begins in five seconds.");
  delay(5000);

  Serial.println("Centering each servo...");

  for (uint8_t channel = 0; channel < kServoCount; ++channel) {
    Serial.print("Centering: ");
    Serial.println(kServoNames[channel]);

    setServoAngle(channel, kHomeAngleDeg);
    delay(300);
  }

  delay(1000);

  for (uint8_t channel = 0; channel < kServoCount; ++channel) {
    testServo(channel);
  }

  // Explicitly establish the final reference pose.
  for (uint8_t channel = 0; channel < kServoCount; ++channel) {
    setServoAngle(channel, kHomeAngleDeg);
  }

  digitalWrite(LED_BUILTIN, HIGH);

  Serial.println();
  Serial.println("TEST COMPLETE: IK reference pose ready.");
  Serial.println("All channels hold nominal 90 degrees plus offsets.");
}

void loop() {
  // PCA9685 continues generating the holding pulses.
  // No further movement is commanded.
}

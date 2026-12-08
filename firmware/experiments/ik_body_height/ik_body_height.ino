/**
 * SpotMicro: standing body-height IK test
 *
 * Wiring:
 *   0-2   left rear:   hip, thigh, knee
 *   3-5   right rear:  hip, thigh, knee
 *   6-8   front left:  hip, thigh, knee
 *   9-11  front right: hip, thigh, knee
 *
 * Sequence:
 *   Wait five seconds
 *   Command the familiar crouch directly
 *   Hold for 30 seconds while the robot is positioned
 *   Lower body 5 mm -> return
 *   Raise body 5 mm -> return
 *   Repeat once
 *   Hold starting crouch
 *
 * No home-straightening sequence.
 * No forward motion.
 * No MPU or balance controller.
 * No Serial Monitor input required.
 *
 * LED:
 *   Slow blinking = 30-second positioning period
 *   Off           = height-test sequence
 *   Steady on     = complete
 *   Rapid blinking = software fault
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>

// -----------------------------------------------------------------------------
// Hardware and wiring
// -----------------------------------------------------------------------------

constexpr uint8_t kServoCount = 12;
constexpr uint8_t kLegCount = 4;

constexpr uint8_t kHipChannels[kLegCount] = {
    0, 3, 6, 9
};

constexpr uint8_t kThighChannels[kLegCount] = {
    1, 4, 7, 10
};

constexpr uint8_t kKneeChannels[kLegCount] = {
    2, 5, 8, 11
};

constexpr int8_t kSideSigns[kLegCount] = {
    1, -1, 1, -1
};

constexpr int8_t kOffsets[kServoCount] = {
    -3,  7, -4,
     3, -1,  3,
    -3, -2, -2,
     2,  4,  7
};

Adafruit_PWMServoDriver pwm(0x40);

// -----------------------------------------------------------------------------
// Geometry and provisional calibration
// -----------------------------------------------------------------------------

constexpr float kUpperLengthMm = 105.0F;
constexpr float kLowerLengthMm = 140.0F;

constexpr float kThighReferenceDeg = 0.0F;
constexpr float kKneeReferenceDeg = -10.0F;

constexpr float kThighDegreesPerCommand = 1.5F;
constexpr float kKneeDegreesPerCommand = 1.5F;

// -----------------------------------------------------------------------------
// Test settings
// -----------------------------------------------------------------------------

constexpr float kStartThighCommand = 115.0F;
constexpr float kStartKneeCommand = 65.0F;

constexpr float kBodyTravelMm = 5.0F;

constexpr uint16_t kStepMs = 20;
constexpr uint16_t kMovementSteps = 200; // About four seconds
constexpr uint16_t kHoldMs = 4000;

constexpr uint32_t kPlacementWaitMs = 30000;
constexpr uint8_t kRepetitions = 2;

constexpr float kMaximumCommandStep = 1.0F;

float currentCommonThigh = kStartThighCommand;
float currentCommonKnee = kStartKneeCommand;

// -----------------------------------------------------------------------------
// Fault handling
// -----------------------------------------------------------------------------

void haltTest(const char* reason) {
  Serial.println();
  Serial.print("HALTED: ");
  Serial.println(reason);
  Serial.println("Holding the last commanded pose.");

  while (true) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(150);
    digitalWrite(LED_BUILTIN, LOW);
    delay(150);
  }
}

// -----------------------------------------------------------------------------
// Servo commands and validation
// -----------------------------------------------------------------------------

float mirroredCommand(float commonCommand, uint8_t leg) {
  return 90.0F +
      static_cast<float>(kSideSigns[leg]) *
      (commonCommand - 90.0F);
}

bool validServoCommand(uint8_t channel, float nominalCommand) {
  if (channel >= kServoCount || !isfinite(nominalCommand)) {
    return false;
  }

  if (nominalCommand < 45.0F || nominalCommand > 135.0F) {
    return false;
  }

  const float calibrated =
      nominalCommand + static_cast<float>(kOffsets[channel]);

  return calibrated >= 40.0F && calibrated <= 140.0F;
}

bool validPose(float commonThigh, float commonKnee) {
  if (!isfinite(commonThigh) || !isfinite(commonKnee)) {
    return false;
  }

  if (commonThigh < 90.0F || commonThigh > 135.0F ||
      commonKnee < 45.0F || commonKnee > 90.0F) {
    return false;
  }

  for (uint8_t leg = 0; leg < kLegCount; ++leg) {
    if (!validServoCommand(kHipChannels[leg], 90.0F) ||
        !validServoCommand(
            kThighChannels[leg],
            mirroredCommand(commonThigh, leg)) ||
        !validServoCommand(
            kKneeChannels[leg],
            mirroredCommand(commonKnee, leg))) {
      return false;
    }
  }

  return true;
}

bool writeServo(uint8_t channel, float nominalCommand) {
  if (!validServoCommand(channel, nominalCommand)) {
    return false;
  }

  const float calibrated =
      nominalCommand + static_cast<float>(kOffsets[channel]);

  const float pulseUs =
      500.0F + calibrated * (2000.0F / 180.0F);

  pwm.writeMicroseconds(
      channel,
      static_cast<uint16_t>(lroundf(pulseUs))
  );

  return true;
}

bool commandAllLegs(float commonThigh, float commonKnee) {
  if (!validPose(commonThigh, commonKnee)) {
    return false;
  }

  for (uint8_t leg = 0; leg < kLegCount; ++leg) {
    writeServo(kHipChannels[leg], 90.0F);

    writeServo(
        kThighChannels[leg],
        mirroredCommand(commonThigh, leg)
    );

    writeServo(
        kKneeChannels[leg],
        mirroredCommand(commonKnee, leg)
    );
  }

  currentCommonThigh = commonThigh;
  currentCommonKnee = commonKnee;

  return true;
}

// -----------------------------------------------------------------------------
// Kinematics
// -----------------------------------------------------------------------------

void forwardKinematics(
    float commonThigh,
    float commonKnee,
    float &xMm,
    float &zMm
) {
  const float q1 =
      (
          kThighReferenceDeg +
          kThighDegreesPerCommand * (commonThigh - 90.0F)
      ) * DEG_TO_RAD;

  const float q2 =
      (
          kKneeReferenceDeg +
          kKneeDegreesPerCommand * (commonKnee - 90.0F)
      ) * DEG_TO_RAD;

  xMm =
      kUpperLengthMm * sinf(q1) +
      kLowerLengthMm * sinf(q1 + q2);

  zMm =
      kUpperLengthMm * cosf(q1) +
      kLowerLengthMm * cosf(q1 + q2);
}

bool inverseKinematics(
    float xMm,
    float zMm,
    float &commonThigh,
    float &commonKnee
) {
  if (!isfinite(xMm) || !isfinite(zMm)) {
    return false;
  }

  const float cosineKnee =
      (
          xMm * xMm + zMm * zMm -
          kUpperLengthMm * kUpperLengthMm -
          kLowerLengthMm * kLowerLengthMm
      ) /
      (2.0F * kUpperLengthMm * kLowerLengthMm);

  if (cosineKnee < -1.0F || cosineKnee > 1.0F) {
    return false;
  }

  const float q2 = -acosf(cosineKnee);

  const float q1 =
      atan2f(xMm, zMm) -
      atan2f(
          kLowerLengthMm * sinf(q2),
          kUpperLengthMm + kLowerLengthMm * cosf(q2)
      );

  commonThigh =
      90.0F +
      (q1 * RAD_TO_DEG - kThighReferenceDeg) /
          kThighDegreesPerCommand;

  commonKnee =
      90.0F +
      (q2 * RAD_TO_DEG - kKneeReferenceDeg) /
          kKneeDegreesPerCommand;

  return isfinite(commonThigh) && isfinite(commonKnee);
}

// -----------------------------------------------------------------------------
// Path validation
// -----------------------------------------------------------------------------

bool validHeightPath(float xMm, float startZ, float endZ) {
  for (uint16_t step = 0; step <= kMovementSteps; ++step) {
    const float t =
        static_cast<float>(step) / kMovementSteps;
    const float s = t * t * (3.0F - 2.0F * t);

    const float z = startZ + s * (endZ - startZ);

    float thigh;
    float knee;

    if (!inverseKinematics(xMm, z, thigh, knee) ||
        !validPose(thigh, knee)) {
      return false;
    }
  }

  return true;
}

// -----------------------------------------------------------------------------
// Height movement
// -----------------------------------------------------------------------------

void moveBodyHeight(
    const char* label,
    float xMm,
    float startZ,
    float endZ
) {
  Serial.println();
  Serial.println(label);

  for (uint16_t step = 0; step <= kMovementSteps; ++step) {
    const float t =
        static_cast<float>(step) / kMovementSteps;
    const float s = t * t * (3.0F - 2.0F * t);

    const float z = startZ + s * (endZ - startZ);

    float thigh;
    float knee;

    if (!inverseKinematics(xMm, z, thigh, knee)) {
      haltTest("Invalid height target.");
    }

    if (fabsf(thigh - currentCommonThigh) >
            kMaximumCommandStep ||
        fabsf(knee - currentCommonKnee) >
            kMaximumCommandStep) {
      haltTest("Unexpected joint-command jump.");
    }

    if (!commandAllLegs(thigh, knee)) {
      haltTest("Height movement exceeds joint limits.");
    }

    delay(kStepMs);
  }

  Serial.print("Common nominal thigh: ");
  Serial.print(currentCommonThigh, 2);
  Serial.print(" | knee: ");
  Serial.println(currentCommonKnee, 2);

  delay(kHoldMs);
}

void waitForPlacement() {
  Serial.println();
  Serial.println("Crouch established.");
  Serial.println("30-second positioning period.");
  Serial.println("Place robot on a level, nonslip surface.");
  Serial.println("Clear hands before the height test begins.");

  const uint32_t startMs = millis();

  while (millis() - startMs < kPlacementWaitMs) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(500);
    digitalWrite(LED_BUILTIN, LOW);
    delay(500);
  }
}

// -----------------------------------------------------------------------------
// Setup and automatic test
// -----------------------------------------------------------------------------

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

  float startX;
  float startZ;

  forwardKinematics(
      kStartThighCommand,
      kStartKneeCommand,
      startX,
      startZ
  );

  // With feet planted:
  // Smaller downward foot distance -> body lowers.
  // Larger downward foot distance  -> body rises.
  const float lowerBodyZ = startZ - kBodyTravelMm;
  const float raiseBodyZ = startZ + kBodyTravelMm;

  if (!validPose(kStartThighCommand, kStartKneeCommand) ||
      !validHeightPath(startX, startZ, lowerBodyZ) ||
      !validHeightPath(startX, lowerBodyZ, startZ) ||
      !validHeightPath(startX, startZ, raiseBodyZ) ||
      !validHeightPath(startX, raiseBodyZ, startZ)) {
    haltTest("Requested test exceeds model or command limits.");
  }

  Serial.println("Standing height test.");
  Serial.println("Support chassis. Crouch commanded in five seconds.");
  delay(5000);

  // No straight-home stage: directly establish the familiar crouch.
  // Actual initial joint positions are not measured, so this first
  // positioning movement cannot be guaranteed to be gradual.
  if (!commandAllLegs(
          kStartThighCommand,
          kStartKneeCommand)) {
    haltTest("Cannot command starting crouch.");
  }

  delay(2000);
  waitForPlacement();

  digitalWrite(LED_BUILTIN, LOW);

  for (uint8_t repetition = 0;
       repetition < kRepetitions;
       ++repetition) {
    Serial.println();
    Serial.print("CYCLE ");
    Serial.println(repetition + 1);

    moveBodyHeight(
        "LOWER BODY approximately 5 mm",
        startX, startZ, lowerBodyZ
    );

    moveBodyHeight(
        "RETURN TO STARTING HEIGHT",
        startX, lowerBodyZ, startZ
    );

    moveBodyHeight(
        "RAISE BODY approximately 5 mm",
        startX, startZ, raiseBodyZ
    );

    moveBodyHeight(
        "RETURN TO STARTING HEIGHT",
        startX, raiseBodyZ, startZ
    );
  }

  digitalWrite(LED_BUILTIN, HIGH);
  Serial.println("COMPLETE. Holding starting crouch.");
}

void loop() {
  // Run once and hold.
}

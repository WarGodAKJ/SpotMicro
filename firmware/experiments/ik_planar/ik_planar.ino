/**
 * SpotMicro: larger four-leg planar IK test
 *
 * Current wiring:
 *   0-2   left rear:   hip, thigh, knee
 *   3-5   right rear:  hip, thigh, knee
 *   6-8   front left:  hip, thigh, knee
 *   9-11  front right: hip, thigh, knee
 *
 * Sequence:
 *   Wait five seconds
 *   Center servos
 *   Enter bent starting pose
 *   All feet UP 25 mm -> return
 *   All feet FORWARD 50 mm -> return
 *   Repeat once
 *   Hold bent starting pose
 *
 * All hips remain centered.
 * No MPU or balance control is used.
 * No Serial Monitor command is required.
 *
 * Run with the chassis supported and every foot clear.
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>

// -----------------------------------------------------------------------------
// Hardware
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

// Leg order: left rear, right rear, front left, front right.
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

// Hip offset is unused because hips remain centered.

// -----------------------------------------------------------------------------
// Test settings
// -----------------------------------------------------------------------------

constexpr float kStartThighCommand = 115.0F;
constexpr float kStartKneeCommand = 65.0F;

constexpr float kFootLiftMm = 25.0F;
constexpr float kFootForwardMm = 50.0F;

constexpr uint16_t kStepMs = 20;
constexpr uint16_t kMovementSteps = 250; // About five seconds
constexpr uint16_t kHoldMs = 3000;
constexpr uint8_t kRepetitions = 2;

constexpr float kMaximumCommandStep = 1.0F;

float currentCommonThigh = 90.0F;
float currentCommonKnee = 90.0F;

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
// Command validation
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

// -----------------------------------------------------------------------------
// Servo output
// -----------------------------------------------------------------------------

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
  // Validate the complete pose before writing any new commands.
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
// Full-path validation
// -----------------------------------------------------------------------------

bool validPath(
    float startX,
    float startZ,
    float endX,
    float endZ
) {
  for (uint16_t step = 0; step <= kMovementSteps; ++step) {
    const float t =
        static_cast<float>(step) / kMovementSteps;
    const float s = t * t * (3.0F - 2.0F * t);

    const float x = startX + s * (endX - startX);
    const float z = startZ + s * (endZ - startZ);

    float thigh;
    float knee;

    if (!inverseKinematics(x, z, thigh, knee) ||
        !validPose(thigh, knee)) {
      return false;
    }
  }

  return true;
}

// -----------------------------------------------------------------------------
// Movement
// -----------------------------------------------------------------------------

void enterStartingPose() {
  Serial.println("Entering bent starting pose.");

  const float initialThigh = currentCommonThigh;
  const float initialKnee = currentCommonKnee;

  for (uint16_t step = 0; step <= kMovementSteps; ++step) {
    const float t =
        static_cast<float>(step) / kMovementSteps;
    const float s = t * t * (3.0F - 2.0F * t);

    const float thigh =
        initialThigh +
        s * (kStartThighCommand - initialThigh);

    const float knee =
        initialKnee +
        s * (kStartKneeCommand - initialKnee);

    if (!commandAllLegs(thigh, knee)) {
      haltTest("Starting pose exceeds limits.");
    }

    delay(kStepMs);
  }

  delay(4000);
}

void moveAllFeet(
    const char* label,
    float startX,
    float startZ,
    float endX,
    float endZ
) {
  Serial.println();
  Serial.println(label);

  for (uint16_t step = 0; step <= kMovementSteps; ++step) {
    const float t =
        static_cast<float>(step) / kMovementSteps;
    const float s = t * t * (3.0F - 2.0F * t);

    const float x = startX + s * (endX - startX);
    const float z = startZ + s * (endZ - startZ);

    float thigh;
    float knee;

    if (!inverseKinematics(x, z, thigh, knee)) {
      haltTest("Invalid IK target.");
    }

    if (fabsf(thigh - currentCommonThigh) >
            kMaximumCommandStep ||
        fabsf(knee - currentCommonKnee) >
            kMaximumCommandStep) {
      haltTest("Unexpected command jump.");
    }

    if (!commandAllLegs(thigh, knee)) {
      haltTest("Joint command exceeds limits.");
    }

    delay(kStepMs);
  }

  Serial.print("Common nominal thigh: ");
  Serial.print(currentCommonThigh, 2);
  Serial.print(" | knee: ");
  Serial.println(currentCommonKnee, 2);

  delay(kHoldMs);
}

// -----------------------------------------------------------------------------
// Setup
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

  // Check every requested path before enabling servo movement.
  if (!validPath(
          startX, startZ,
          startX, startZ - kFootLiftMm) ||
      !validPath(
          startX, startZ - kFootLiftMm,
          startX, startZ) ||
      !validPath(
          startX, startZ,
          startX - kFootForwardMm, startZ) ||
      !validPath(
          startX - kFootForwardMm, startZ,
          startX, startZ)) {
    haltTest("Requested travel exceeds existing limits.");
  }

  Serial.println("Path checks passed.");
  Serial.println("Movement starts in five seconds.");
  delay(5000);

  for (uint8_t channel = 0; channel < kServoCount; ++channel) {
    if (!writeServo(channel, 90.0F)) {
      haltTest("Invalid home command.");
    }
    delay(200);
  }

  currentCommonThigh = 90.0F;
  currentCommonKnee = 90.0F;

  delay(1000);
  enterStartingPose();

  for (uint8_t repetition = 0;
       repetition < kRepetitions;
       ++repetition) {
    Serial.println();
    Serial.print("CYCLE ");
    Serial.println(repetition + 1);

    moveAllFeet(
        "UP 25 mm",
        startX, startZ,
        startX, startZ - kFootLiftMm
    );

    moveAllFeet(
        "RETURN FROM UP",
        startX, startZ - kFootLiftMm,
        startX, startZ
    );

    moveAllFeet(
        "FORWARD 50 mm",
        startX, startZ,
        startX - kFootForwardMm, startZ
    );

    moveAllFeet(
        "RETURN FROM FORWARD",
        startX - kFootForwardMm, startZ,
        startX, startZ
    );
  }

  digitalWrite(LED_BUILTIN, HIGH);
  Serial.println("COMPLETE. Holding bent starting pose.");
}

void loop() {
  // Run once and hold.
}

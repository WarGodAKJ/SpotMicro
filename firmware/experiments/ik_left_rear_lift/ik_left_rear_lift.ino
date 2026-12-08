/**
 * SpotMicro: first left-rear foot lift
 *
 * Always performs the foot lift.
 * No enable flag or Serial Monitor command required.
 *
 * Wiring:
 *   0-2   left rear
 *   3-5   right rear
 *   6-8   front left
 *   9-11  front right
 *
 * Sequence:
 *   Establish crouch
 *   Wait 30 seconds for placement
 *   Shift body forward/right
 *   Lift LEFT-REAR foot 10 mm
 *   Hold for three seconds
 *   Lower foot
 *   Return body to neutral
 *
 * No MPU feedback or automatic fall recovery.
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>

// -----------------------------------------------------------------------------
// Settings
// -----------------------------------------------------------------------------

constexpr uint8_t kServoCount = 12;
constexpr uint8_t kLegCount = 4;

constexpr float kBodyForwardMm = 15.0F;
constexpr float kBodyRightMm = 15.0F;
constexpr float kFootLiftMm = 10.0F;

constexpr uint16_t kStepMs = 20;
constexpr uint16_t kMovementSteps = 150;
constexpr uint32_t kPlacementWaitMs = 30000;
constexpr float kMaximumCommandStep = 1.0F;

constexpr uint8_t kHipChannels[kLegCount] = {0, 3, 6, 9};
constexpr uint8_t kThighChannels[kLegCount] = {1, 4, 7, 10};
constexpr uint8_t kKneeChannels[kLegCount] = {2, 5, 8, 11};

constexpr int8_t kSideSigns[kLegCount] = {1, -1, 1, -1};
constexpr int8_t kHipOutSigns[kLegCount] = {-1, 1, -1, 1};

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
constexpr float kHipOffsetMm = 37.0F;

constexpr float kBodyLengthMm = 285.0F;
constexpr float kBodyWidthMm = 135.0F;

constexpr float kHipX[kLegCount] = {
    -kBodyLengthMm / 2, -kBodyLengthMm / 2,
     kBodyLengthMm / 2,  kBodyLengthMm / 2
};

constexpr float kHipY[kLegCount] = {
     kBodyWidthMm / 2, -kBodyWidthMm / 2,
     kBodyWidthMm / 2, -kBodyWidthMm / 2
};

constexpr float kThighReferenceDeg = 0.0F;
constexpr float kKneeReferenceDeg = -10.0F;

constexpr float kThighDegreesPerCommand = 1.5F;
constexpr float kKneeDegreesPerCommand = 1.5F;
constexpr float kHipDegreesPerCommand = 1.5F;

constexpr float kStartCommonThigh = 115.0F;
constexpr float kStartCommonKnee = 65.0F;

// Body/world axes: X forward, Y left, Z upward.
float footWorld[kLegCount][3];
float currentCommands[kServoCount] = {};

float currentBodyX = 0;
float currentBodyY = 0;
float currentLift = 0;

// -----------------------------------------------------------------------------
// Fault handling
// -----------------------------------------------------------------------------

void haltTest(const char* reason) {
  Serial.println();
  Serial.print("HALTED: ");
  Serial.println(reason);
  Serial.println("Holding last commanded outputs.");

  while (true) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(150);
    digitalWrite(LED_BUILTIN, LOW);
    delay(150);
  }
}

// -----------------------------------------------------------------------------
// Validation
// -----------------------------------------------------------------------------

bool validServoCommand(uint8_t channel, float command) {
  if (channel >= kServoCount || !isfinite(command)) return false;
  if (command < 45.0F || command > 135.0F) return false;

  const float calibrated = command + kOffsets[channel];
  return calibrated >= 40.0F && calibrated <= 140.0F;
}

bool validLegCommands(
    uint8_t leg, float hip, float thigh, float knee
) {
  if (leg >= kLegCount ||
      !isfinite(hip) || !isfinite(thigh) || !isfinite(knee)) {
    return false;
  }

  if (hip < 85.0F || hip > 95.0F) return false;

  const float commonThigh =
      90.0F + kSideSigns[leg] * (thigh - 90.0F);

  const float commonKnee =
      90.0F + kSideSigns[leg] * (knee - 90.0F);

  if (commonThigh < 90.0F || commonThigh > 135.0F ||
      commonKnee < 45.0F || commonKnee > 90.0F) {
    return false;
  }

  return validServoCommand(kHipChannels[leg], hip) &&
         validServoCommand(kThighChannels[leg], thigh) &&
         validServoCommand(kKneeChannels[leg], knee);
}

// -----------------------------------------------------------------------------
// Neutral foot positions
// -----------------------------------------------------------------------------

void initializeFootTargets() {
  const float q1 =
      (kThighReferenceDeg +
       kThighDegreesPerCommand * (kStartCommonThigh - 90.0F)) *
      DEG_TO_RAD;

  const float q2 =
      (kKneeReferenceDeg +
       kKneeDegreesPerCommand * (kStartCommonKnee - 90.0F)) *
      DEG_TO_RAD;

  const float rearward =
      kUpperLengthMm * sinf(q1) +
      kLowerLengthMm * sinf(q1 + q2);

  const float downward =
      kUpperLengthMm * cosf(q1) +
      kLowerLengthMm * cosf(q1 + q2);

  for (uint8_t leg = 0; leg < kLegCount; ++leg) {
    footWorld[leg][0] = kHipX[leg] - rearward;
    footWorld[leg][1] =
        kHipY[leg] + kSideSigns[leg] * kHipOffsetMm;
    footWorld[leg][2] = -downward;
  }
}

// -----------------------------------------------------------------------------
// Individual-leg IK
// Local axes: rearward, outward, downward.
// -----------------------------------------------------------------------------

bool solveLegIK(
    uint8_t leg,
    float x, float y, float z,
    float &hipCommand,
    float &thighCommand,
    float &kneeCommand
) {
  if (leg >= kLegCount ||
      !isfinite(x) || !isfinite(y) || !isfinite(z) ||
      z <= 0.0F) {
    return false;
  }

  const float downSquared =
      y * y + z * z - kHipOffsetMm * kHipOffsetMm;

  if (downSquared <= 0.0F) return false;

  const float down = sqrtf(downSquared);

  const float hipAngle =
      atan2f(y, z) - atan2f(kHipOffsetMm, down);

  const float cosineKnee =
      (x * x + down * down -
       kUpperLengthMm * kUpperLengthMm -
       kLowerLengthMm * kLowerLengthMm) /
      (2.0F * kUpperLengthMm * kLowerLengthMm);

  if (cosineKnee < -1.0F || cosineKnee > 1.0F) return false;

  const float kneeAngle = -acosf(cosineKnee);

  const float thighAngle =
      atan2f(x, down) -
      atan2f(
          kLowerLengthMm * sinf(kneeAngle),
          kUpperLengthMm + kLowerLengthMm * cosf(kneeAngle)
      );

  const float commonThigh =
      90.0F +
      (thighAngle * RAD_TO_DEG - kThighReferenceDeg) /
          kThighDegreesPerCommand;

  const float commonKnee =
      90.0F +
      (kneeAngle * RAD_TO_DEG - kKneeReferenceDeg) /
          kKneeDegreesPerCommand;

  hipCommand =
      90.0F + kHipOutSigns[leg] *
      hipAngle * RAD_TO_DEG / kHipDegreesPerCommand;

  thighCommand =
      90.0F + kSideSigns[leg] * (commonThigh - 90.0F);

  kneeCommand =
      90.0F + kSideSigns[leg] * (commonKnee - 90.0F);

  return validLegCommands(
      leg, hipCommand, thighCommand, kneeCommand
  );
}

// -----------------------------------------------------------------------------
// Complete pose
// -----------------------------------------------------------------------------

bool calculatePose(
    float bodyX,
    float bodyY,
    float liftMm,
    float commands[]
) {
  if (!isfinite(bodyX) || !isfinite(bodyY) ||
      !isfinite(liftMm) ||
      fabsf(bodyX) > 20.0F || fabsf(bodyY) > 20.0F ||
      liftMm < 0.0F || liftMm > 10.01F) {
    return false;
  }

  for (uint8_t leg = 0; leg < kLegCount; ++leg) {
    float worldZ = footWorld[leg][2];

    if (leg == 0) {
      worldZ += liftMm; // Left-rear foot only
    }

    const float localRearward =
        -(footWorld[leg][0] - bodyX - kHipX[leg]);

    const float localOutward =
        kSideSigns[leg] *
        (footWorld[leg][1] - bodyY - kHipY[leg]);

    const float localDownward = -worldZ;

    float hip, thigh, knee;

    if (!solveLegIK(
            leg,
            localRearward,
            localOutward,
            localDownward,
            hip, thigh, knee)) {
      return false;
    }

    commands[kHipChannels[leg]] = hip;
    commands[kThighChannels[leg]] = thigh;
    commands[kKneeChannels[leg]] = knee;
  }

  return true;
}

void writeCommandSet(const float commands[]) {
  for (uint8_t channel = 0; channel < kServoCount; ++channel) {
    if (!validServoCommand(channel, commands[channel])) {
      haltTest("Invalid command set.");
    }
  }

  for (uint8_t channel = 0; channel < kServoCount; ++channel) {
    const float calibrated = commands[channel] + kOffsets[channel];

    const float pulseUs =
        500.0F + calibrated * (2000.0F / 180.0F);

    pwm.writeMicroseconds(
        channel, static_cast<uint16_t>(lroundf(pulseUs))
    );

    currentCommands[channel] = commands[channel];
  }
}

// -----------------------------------------------------------------------------
// Path checking and movement
// -----------------------------------------------------------------------------

bool validPath(
    float startX, float startY, float startLift,
    float endX, float endY, float endLift
) {
  float commands[kServoCount];

  for (uint16_t step = 0; step <= kMovementSteps; ++step) {
    const float t =
        static_cast<float>(step) / kMovementSteps;
    const float s = t * t * (3.0F - 2.0F * t);

    if (!calculatePose(
            startX + s * (endX - startX),
            startY + s * (endY - startY),
            startLift + s * (endLift - startLift),
            commands)) {
      return false;
    }
  }

  return true;
}

void movePose(
    const char* label,
    float targetX,
    float targetY,
    float targetLift,
    uint16_t holdMs
) {
  Serial.println();
  Serial.println(label);

  const float startX = currentBodyX;
  const float startY = currentBodyY;
  const float startLift = currentLift;

  float commands[kServoCount];

  for (uint16_t step = 0; step <= kMovementSteps; ++step) {
    const float t =
        static_cast<float>(step) / kMovementSteps;
    const float s = t * t * (3.0F - 2.0F * t);

    if (!calculatePose(
            startX + s * (targetX - startX),
            startY + s * (targetY - startY),
            startLift + s * (targetLift - startLift),
            commands)) {
      haltTest("Invalid pose or command limit.");
    }

    for (uint8_t channel = 0; channel < kServoCount; ++channel) {
      if (fabsf(commands[channel] - currentCommands[channel]) >
          kMaximumCommandStep) {
        haltTest("Unexpected command jump.");
      }
    }

    writeCommandSet(commands);
    delay(kStepMs);
  }

  currentBodyX = targetX;
  currentBodyY = targetY;
  currentLift = targetLift;

  delay(holdMs);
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

  initializeFootTargets();

  const float forward = kBodyForwardMm;
  const float right = -kBodyRightMm;

  if (!validPath(0, 0, 0, forward, right, 0) ||
      !validPath(
          forward, right, 0,
          forward, right, kFootLiftMm) ||
      !validPath(
          forward, right, kFootLiftMm,
          forward, right, 0) ||
      !validPath(forward, right, 0, 0, 0, 0)) {
    haltTest("Planned path exceeds limits.");
  }

  float neutralCommands[kServoCount];

  if (!calculatePose(0, 0, 0, neutralCommands)) {
    haltTest("Invalid neutral pose.");
  }

  Serial.println("Support chassis. Crouch begins in five seconds.");
  delay(5000);

  // Actual initial joint positions are unknown.
  // This first positioning may be abrupt.
  writeCommandSet(neutralCommands);
  delay(2000);

  Serial.println("30-second positioning period.");

  const uint32_t placementStart = millis();

  while (millis() - placementStart < kPlacementWaitMs) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(500);
    digitalWrite(LED_BUILTIN, LOW);
    delay(500);
  }

  digitalWrite(LED_BUILTIN, LOW);

  movePose(
      "SHIFT BODY FORWARD AND RIGHT",
      forward, right, 0, 6000
  );

  movePose(
      "LIFT LEFT-REAR FOOT",
      forward, right, kFootLiftMm, 3000
  );

  movePose(
      "LOWER LEFT-REAR FOOT",
      forward, right, 0, 3000
  );

  movePose(
      "RETURN BODY TO NEUTRAL",
      0, 0, 0, 3000
  );

  digitalWrite(LED_BUILTIN, HIGH);
  Serial.println("COMPLETE. Holding neutral crouch.");
}

void loop() {
  // Run once and hold.
}

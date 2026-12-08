/**
 * SpotMicro: loaded body pitch/roll IK test
 *
 * Hip-axis spacing:
 *   Front to rear: 285 mm
 *   Left to right: 135 mm
 *
 * Legs:
 *   Upper: 105 mm
 *   Lower: 140 mm
 *   Lateral hip offset: 37 mm
 *
 * Wiring:
 *   0-2   left rear
 *   3-5   right rear
 *   6-8   front left
 *   9-11  front right
 *
 * Sequence:
 *   Wait five seconds
 *   Establish familiar crouch
 *   Wait 30 seconds for positioning
 *   Pitch +/-5 degrees
 *   Roll +/-5 degrees
 *   Combined pitch/roll +/-3 degrees
 *   Return to neutral between every pose
 *   Finish holding neutral
 *
 * No MPU feedback or disturbance rejection.
 * All angles are requested MODEL angles.
 *
 * LED:
 *   Slow blink = 30-second positioning period
 *   Off = pose sequence
 *   Steady on = completed
 *   Rapid blink = software halt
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

constexpr int8_t kSideSigns[kLegCount] = {
    1, -1, 1, -1
};

constexpr int8_t kHipOutSigns[kLegCount] = {
    -1, 1, -1, 1
};

constexpr int8_t kOffsets[kServoCount] = {
    -3,  7, -4,
     3, -1,  3,
    -3, -2, -2,
     2,  4,  7
};

Adafruit_PWMServoDriver pwm(0x40);

// -----------------------------------------------------------------------------
// Geometry
// Body axes: X forward, Y left, Z upward.
// -----------------------------------------------------------------------------

constexpr float kBodyLengthMm = 285.0F;
constexpr float kBodyWidthMm = 135.0F;

constexpr float kUpperLengthMm = 105.0F;
constexpr float kLowerLengthMm = 140.0F;
constexpr float kHipOffsetMm = 37.0F;

constexpr float kHipX[kLegCount] = {
    -kBodyLengthMm / 2.0F,
    -kBodyLengthMm / 2.0F,
     kBodyLengthMm / 2.0F,
     kBodyLengthMm / 2.0F
};

constexpr float kHipY[kLegCount] = {
     kBodyWidthMm / 2.0F,
    -kBodyWidthMm / 2.0F,
     kBodyWidthMm / 2.0F,
    -kBodyWidthMm / 2.0F
};

// -----------------------------------------------------------------------------
// Provisional calibration
// -----------------------------------------------------------------------------

constexpr float kThighReferenceDeg = 0.0F;
constexpr float kKneeReferenceDeg = -10.0F;

constexpr float kThighDegreesPerCommand = 1.5F;
constexpr float kKneeDegreesPerCommand = 1.5F;
constexpr float kHipDegreesPerCommand = 1.5F;

constexpr float kStartCommonThigh = 115.0F;
constexpr float kStartCommonKnee = 65.0F;

// -----------------------------------------------------------------------------
// Test sequence
// Positive pitch: front UP.
// Positive roll: left side UP.
// -----------------------------------------------------------------------------

constexpr uint8_t kPoseCount = 16;

constexpr float kPitchTargets[kPoseCount] = {
     5, 0,
    -5, 0,
     0, 0,
     0, 0,
     3, 0,
     3, 0,
    -3, 0,
    -3, 0
};

constexpr float kRollTargets[kPoseCount] = {
     0, 0,
     0, 0,
     5, 0,
    -5, 0,
     3, 0,
    -3, 0,
     3, 0,
    -3, 0
};

const char* const kPoseNames[kPoseCount] = {
    "FRONT UP 5 degrees",
    "NEUTRAL",

    "FRONT DOWN 5 degrees",
    "NEUTRAL",

    "LEFT SIDE UP 5 degrees",
    "NEUTRAL",

    "RIGHT SIDE UP 5 degrees",
    "NEUTRAL",

    "COMBINED: FRONT-LEFT CORNER HIGH",
    "NEUTRAL",

    "COMBINED: FRONT-RIGHT CORNER HIGH",
    "NEUTRAL",

    "COMBINED: REAR-LEFT CORNER HIGH",
    "NEUTRAL",

    "COMBINED: REAR-RIGHT CORNER HIGH",
    "NEUTRAL"
};

constexpr uint16_t kStepMs = 20;
constexpr uint16_t kMovementSteps = 200; // About four seconds
constexpr uint16_t kHoldMs = 4000;

constexpr uint32_t kPlacementWaitMs = 30000;
constexpr float kMaximumCommandStep = 1.0F;

float footWorld[kLegCount][3];
float currentCommands[kServoCount] = {};

float currentPitchDeg = 0.0F;
float currentRollDeg = 0.0F;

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
  if (channel >= kServoCount || !isfinite(command)) {
    return false;
  }

  if (command < 45.0F || command > 135.0F) {
    return false;
  }

  const float calibrated =
      command + static_cast<float>(kOffsets[channel]);

  return calibrated >= 40.0F && calibrated <= 140.0F;
}

bool validLegCommands(
    uint8_t leg,
    float hip,
    float thigh,
    float knee
) {
  if (leg >= kLegCount ||
      !isfinite(hip) ||
      !isfinite(thigh) ||
      !isfinite(knee)) {
    return false;
  }

  if (hip < 85.0F || hip > 95.0F) {
    return false;
  }

  const float side = static_cast<float>(kSideSigns[leg]);

  const float commonThigh =
      90.0F + side * (thigh - 90.0F);

  const float commonKnee =
      90.0F + side * (knee - 90.0F);

  if (commonThigh < 90.0F || commonThigh > 135.0F ||
      commonKnee < 45.0F || commonKnee > 90.0F) {
    return false;
  }

  return validServoCommand(kHipChannels[leg], hip) &&
         validServoCommand(kThighChannels[leg], thigh) &&
         validServoCommand(kKneeChannels[leg], knee);
}

// -----------------------------------------------------------------------------
// Reference foot positions at neutral crouch
// -----------------------------------------------------------------------------

void initializeFootTargets() {
  const float q1 =
      (
          kThighReferenceDeg +
          kThighDegreesPerCommand *
              (kStartCommonThigh - 90.0F)
      ) * DEG_TO_RAD;

  const float q2 =
      (
          kKneeReferenceDeg +
          kKneeDegreesPerCommand *
              (kStartCommonKnee - 90.0F)
      ) * DEG_TO_RAD;

  const float rearward =
      kUpperLengthMm * sinf(q1) +
      kLowerLengthMm * sinf(q1 + q2);

  const float downward =
      kUpperLengthMm * cosf(q1) +
      kLowerLengthMm * cosf(q1 + q2);

  for (uint8_t leg = 0; leg < kLegCount; ++leg) {
    footWorld[leg][0] = kHipX[leg] - rearward;

    footWorld[leg][1] =
        kHipY[leg] +
        static_cast<float>(kSideSigns[leg]) * kHipOffsetMm;

    footWorld[leg][2] = -downward;
  }
}

// -----------------------------------------------------------------------------
// Leg IK
// Local coordinates: rearward, outward, downward.
// -----------------------------------------------------------------------------

bool solveLegIK(
    uint8_t leg,
    float x,
    float y,
    float z,
    float &hipCommand,
    float &thighCommand,
    float &kneeCommand
) {
  if (leg >= kLegCount ||
      !isfinite(x) || !isfinite(y) || !isfinite(z) ||
      z <= 0.0F) {
    return false;
  }

  const float planarDownSquared =
      y * y + z * z - kHipOffsetMm * kHipOffsetMm;

  if (planarDownSquared <= 0.0F) {
    return false;
  }

  const float planarDown = sqrtf(planarDownSquared);

  const float hipAngle =
      atan2f(y, z) -
      atan2f(kHipOffsetMm, planarDown);

  const float cosineKnee =
      (
          x * x + planarDown * planarDown -
          kUpperLengthMm * kUpperLengthMm -
          kLowerLengthMm * kLowerLengthMm
      ) /
      (2.0F * kUpperLengthMm * kLowerLengthMm);

  if (cosineKnee < -1.0F || cosineKnee > 1.0F) {
    return false;
  }

  const float kneeAngle = -acosf(cosineKnee);

  const float thighAngle =
      atan2f(x, planarDown) -
      atan2f(
          kLowerLengthMm * sinf(kneeAngle),
          kUpperLengthMm +
              kLowerLengthMm * cosf(kneeAngle)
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
      90.0F +
      static_cast<float>(kHipOutSigns[leg]) *
      (hipAngle * RAD_TO_DEG) /
          kHipDegreesPerCommand;

  thighCommand =
      90.0F +
      static_cast<float>(kSideSigns[leg]) *
      (commonThigh - 90.0F);

  kneeCommand =
      90.0F +
      static_cast<float>(kSideSigns[leg]) *
      (commonKnee - 90.0F);

  return validLegCommands(
      leg, hipCommand, thighCommand, kneeCommand
  );
}

// -----------------------------------------------------------------------------
// Body rotation
// -----------------------------------------------------------------------------

bool calculateBodyPose(
    float pitchDeg,
    float rollDeg,
    float commands[]
) {
  if (!isfinite(pitchDeg) || !isfinite(rollDeg) ||
      fabsf(pitchDeg) > 5.0F ||
      fabsf(rollDeg) > 5.0F) {
    return false;
  }

  const float p = pitchDeg * DEG_TO_RAD;
  const float r = rollDeg * DEG_TO_RAD;

  const float cp = cosf(p);
  const float sp = sinf(p);
  const float cr = cosf(r);
  const float sr = sinf(r);

  for (uint8_t leg = 0; leg < kLegCount; ++leg) {
    const float X = footWorld[leg][0];
    const float Y = footWorld[leg][1];
    const float Z = footWorld[leg][2];

    // Inverse of the requested body rotation.
    const float bodyX =
        cp * X + sp * Z;

    const float bodyY =
        -sp * sr * X + cr * Y + cp * sr * Z;

    const float bodyZ =
        -sp * cr * X - sr * Y + cp * cr * Z;

    const float localRearward =
        -(bodyX - kHipX[leg]);

    const float localOutward =
        static_cast<float>(kSideSigns[leg]) *
        (bodyY - kHipY[leg]);

    const float localDownward = -bodyZ;

    float hip;
    float thigh;
    float knee;

    if (!solveLegIK(
            leg,
            localRearward,
            localOutward,
            localDownward,
            hip,
            thigh,
            knee)) {
      return false;
    }

    commands[kHipChannels[leg]] = hip;
    commands[kThighChannels[leg]] = thigh;
    commands[kKneeChannels[leg]] = knee;
  }

  return true;
}

// -----------------------------------------------------------------------------
// Output
// -----------------------------------------------------------------------------

void writeCommandSet(const float commands[]) {
  for (uint8_t channel = 0; channel < kServoCount; ++channel) {
    if (!validServoCommand(channel, commands[channel])) {
      haltTest("Invalid command set.");
    }
  }

  for (uint8_t channel = 0; channel < kServoCount; ++channel) {
    const float calibrated =
        commands[channel] +
        static_cast<float>(kOffsets[channel]);

    const float pulseUs =
        500.0F + calibrated * (2000.0F / 180.0F);

    pwm.writeMicroseconds(
        channel,
        static_cast<uint16_t>(lroundf(pulseUs))
    );

    currentCommands[channel] = commands[channel];
  }
}

// -----------------------------------------------------------------------------
// Path checking and movement
// -----------------------------------------------------------------------------

bool validBodyPath(
    float startPitch,
    float startRoll,
    float endPitch,
    float endRoll
) {
  float commands[kServoCount];

  for (uint16_t step = 0; step <= kMovementSteps; ++step) {
    const float t =
        static_cast<float>(step) / kMovementSteps;
    const float s = t * t * (3.0F - 2.0F * t);

    if (!calculateBodyPose(
            startPitch + s * (endPitch - startPitch),
            startRoll + s * (endRoll - startRoll),
            commands)) {
      return false;
    }
  }

  return true;
}

void moveBodyPose(
    const char* label,
    float targetPitch,
    float targetRoll
) {
  Serial.println();
  Serial.println(label);

  const float startPitch = currentPitchDeg;
  const float startRoll = currentRollDeg;

  float commands[kServoCount];

  for (uint16_t step = 0; step <= kMovementSteps; ++step) {
    const float t =
        static_cast<float>(step) / kMovementSteps;
    const float s = t * t * (3.0F - 2.0F * t);

    const float pitch =
        startPitch + s * (targetPitch - startPitch);

    const float roll =
        startRoll + s * (targetRoll - startRoll);

    if (!calculateBodyPose(pitch, roll, commands)) {
      haltTest("Requested pose exceeds limits.");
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

  currentPitchDeg = targetPitch;
  currentRollDeg = targetRoll;

  Serial.print("Requested pitch: ");
  Serial.print(currentPitchDeg, 1);
  Serial.print(" | roll: ");
  Serial.println(currentRollDeg, 1);

  delay(kHoldMs);
}

void waitForPlacement() {
  Serial.println();
  Serial.println("Neutral crouch established.");
  Serial.println("30-second positioning period.");
  Serial.println("Place robot on a flat nonslip surface.");
  Serial.println("Clear hands before slow blinking ends.");

  const uint32_t startMs = millis();

  while (millis() - startMs < kPlacementWaitMs) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(500);
    digitalWrite(LED_BUILTIN, LOW);
    delay(500);
  }
}

// -----------------------------------------------------------------------------
// Setup and automatic sequence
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

  float neutralCommands[kServoCount];

  if (!calculateBodyPose(0.0F, 0.0F, neutralCommands)) {
    haltTest("Invalid neutral pose.");
  }

  float previousPitch = 0.0F;
  float previousRoll = 0.0F;

  for (uint8_t pose = 0; pose < kPoseCount; ++pose) {
    if (!validBodyPath(
            previousPitch,
            previousRoll,
            kPitchTargets[pose],
            kRollTargets[pose])) {
      haltTest("Planned sequence exceeds existing limits.");
    }

    previousPitch = kPitchTargets[pose];
    previousRoll = kRollTargets[pose];
  }

  Serial.println("Loaded body-pose test.");
  Serial.println("Support chassis. Crouch starts in five seconds.");
  delay(5000);

  // Initial physical joint positions are unknown.
  // This first positioning may be abrupt: keep chassis supported.
  writeCommandSet(neutralCommands);

  currentPitchDeg = 0.0F;
  currentRollDeg = 0.0F;

  delay(2000);
  waitForPlacement();

  digitalWrite(LED_BUILTIN, LOW);

  for (uint8_t pose = 0; pose < kPoseCount; ++pose) {
    moveBodyPose(
        kPoseNames[pose],
        kPitchTargets[pose],
        kRollTargets[pose]
    );
  }

  digitalWrite(LED_BUILTIN, HIGH);
  Serial.println("COMPLETE. Holding neutral crouch.");
}

void loop() {
  // Run once and hold.
}

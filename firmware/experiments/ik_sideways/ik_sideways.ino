/**
 * SpotMicro: four-leg sideways IK direction test
 *
 * Tests ONE LEG AT A TIME.
 *
 * Channel order:
 *   0-2   left rear:   hip, thigh, knee
 *   3-5   right rear:  hip, thigh, knee
 *   6-8   front left:  hip, thigh, knee
 *   9-11  front right: hip, thigh, knee
 *
 * Each leg:
 *   OUTWARD 20 mm -> return
 *   INWARD 20 mm  -> return
 *
 * All other legs hold the starting crouch.
 * No MPU or balance controller.
 * No start command required.
 *
 * RUN WITH THE CHASSIS SUPPORTED AND ALL FEET CLEAR.
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>

// -----------------------------------------------------------------------------
// Wiring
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

const char* const kLegNames[kLegCount] = {
    "LEFT REAR",
    "RIGHT REAR",
    "FRONT LEFT",
    "FRONT RIGHT"
};

constexpr int8_t kOffsets[kServoCount] = {
    -3,  7, -4,
     3, -1,  3,
    -3, -2, -2,
     2,  4,  7
};

// Thigh/knee command mirroring:
// left side +1, right side -1.
constexpr int8_t kSideSigns[kLegCount] = {
    1, -1, 1, -1
};

/*
 * Hip command change for positive OUTWARD rotation.
 *
 * -1: decreasing servo command moves outward
 * +1: increasing servo command moves outward
 *
 * Left rear is based on your observation.
 * Other entries are provisional mirrored assumptions.
 *
 * If ONE leg's sideways direction is reversed, flip only
 * that leg's entry after powering off.
 */
constexpr int8_t kHipOutSigns[kLegCount] = {
    -1,  // left rear
     1,  // right rear
    -1,  // front left
     1   // front right
};

Adafruit_PWMServoDriver pwm(0x40);

// -----------------------------------------------------------------------------
// Geometry and provisional calibration
// -----------------------------------------------------------------------------

constexpr float kUpperLengthMm = 105.0F;
constexpr float kLowerLengthMm = 140.0F;
constexpr float kHipOffsetMm = 37.0F;

constexpr float kThighReferenceDeg = 0.0F;
constexpr float kKneeReferenceDeg = -10.0F;

constexpr float kThighDegreesPerCommand = 1.5F;
constexpr float kKneeDegreesPerCommand = 1.5F;
constexpr float kHipDegreesPerCommand = 1.5F;

// Assumes identical geometry on all legs and a purely lateral hip offset.

// -----------------------------------------------------------------------------
// Test settings
// -----------------------------------------------------------------------------

constexpr float kStartCommonThigh = 115.0F;
constexpr float kStartCommonKnee = 65.0F;

constexpr float kSidewaysTravelMm = 20.0F;

constexpr uint16_t kStepMs = 20;
constexpr uint16_t kMovementSteps = 100; // About two seconds
constexpr uint16_t kHoldMs = 2000;
constexpr float kMaximumCommandStep = 1.0F;

// Actual nominal commands, before offsets.
float currentHip[kLegCount] = {
    90.0F, 90.0F, 90.0F, 90.0F
};

float currentThigh[kLegCount] = {
    115.0F, 65.0F, 115.0F, 65.0F
};

float currentKnee[kLegCount] = {
    65.0F, 115.0F, 65.0F, 115.0F
};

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
// Servo validation and output
// -----------------------------------------------------------------------------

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

  // Convert back to the common left-side convention
  // to check the intended bending branch.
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

bool commandLeg(
    uint8_t leg,
    float hip,
    float thigh,
    float knee
) {
  // Validate the complete leg pose before writing anything.
  if (!validLegCommands(leg, hip, thigh, knee)) {
    return false;
  }

  writeServo(kHipChannels[leg], hip);
  writeServo(kThighChannels[leg], thigh);
  writeServo(kKneeChannels[leg], knee);

  currentHip[leg] = hip;
  currentThigh[leg] = thigh;
  currentKnee[leg] = knee;

  return true;
}

// -----------------------------------------------------------------------------
// Starting foot position
// -----------------------------------------------------------------------------

void calculateStartingFoot(float &x, float &y, float &z) {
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

  // Local coordinates for EACH leg:
  // x = rearward, y = outward, z = downward.
  x =
      kUpperLengthMm * sinf(q1) +
      kLowerLengthMm * sinf(q1 + q2);

  y = kHipOffsetMm;

  z =
      kUpperLengthMm * cosf(q1) +
      kLowerLengthMm * cosf(q1 + q2);
}

// -----------------------------------------------------------------------------
// Three-joint IK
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
// Preflight path check
// -----------------------------------------------------------------------------

bool validPath(
    uint8_t leg,
    float x,
    float z,
    float startY,
    float endY
) {
  for (uint16_t step = 0; step <= kMovementSteps; ++step) {
    const float t =
        static_cast<float>(step) / kMovementSteps;
    const float s = t * t * (3.0F - 2.0F * t);

    const float y = startY + s * (endY - startY);

    float hip;
    float thigh;
    float knee;

    if (!solveLegIK(leg, x, y, z, hip, thigh, knee)) {
      return false;
    }
  }

  return true;
}

// -----------------------------------------------------------------------------
// Movement
// -----------------------------------------------------------------------------

void identifyLeg(uint8_t leg) {
  Serial.println();
  Serial.println("--------------------------------");
  Serial.print("TESTING: ");
  Serial.println(kLegNames[leg]);

  // One flash = left rear, two = right rear,
  // three = front left, four = front right.
  for (uint8_t blink = 0; blink <= leg; ++blink) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(200);
    digitalWrite(LED_BUILTIN, LOW);
    delay(200);
  }

  delay(1000);
}

void moveLegSideways(
    uint8_t leg,
    const char* label,
    float x,
    float z,
    float startY,
    float endY
) {
  Serial.print(kLegNames[leg]);
  Serial.print(": ");
  Serial.println(label);

  for (uint16_t step = 0; step <= kMovementSteps; ++step) {
    const float t =
        static_cast<float>(step) / kMovementSteps;
    const float s = t * t * (3.0F - 2.0F * t);

    const float y = startY + s * (endY - startY);

    float hip;
    float thigh;
    float knee;

    if (!solveLegIK(leg, x, y, z, hip, thigh, knee)) {
      haltTest("Invalid IK target.");
    }

    if (fabsf(hip - currentHip[leg]) > kMaximumCommandStep ||
        fabsf(thigh - currentThigh[leg]) > kMaximumCommandStep ||
        fabsf(knee - currentKnee[leg]) > kMaximumCommandStep) {
      haltTest("Unexpected command jump.");
    }

    if (!commandLeg(leg, hip, thigh, knee)) {
      haltTest("Joint command exceeds test limits.");
    }

    delay(kStepMs);
  }

  Serial.print("Hip: ");
  Serial.print(currentHip[leg], 2);
  Serial.print(" | thigh: ");
  Serial.print(currentThigh[leg], 2);
  Serial.print(" | knee: ");
  Serial.println(currentKnee[leg], 2);

  delay(kHoldMs);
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
  float startY;
  float startZ;

  calculateStartingFoot(startX, startY, startZ);

  // Validate every leg and every requested path before movement.
  for (uint8_t leg = 0; leg < kLegCount; ++leg) {
    if (!validLegCommands(
            leg,
            currentHip[leg],
            currentThigh[leg],
            currentKnee[leg]) ||
        !validPath(
            leg, startX, startZ,
            startY, startY + kSidewaysTravelMm) ||
        !validPath(
            leg, startX, startZ,
            startY + kSidewaysTravelMm, startY) ||
        !validPath(
            leg, startX, startZ,
            startY, startY - kSidewaysTravelMm) ||
        !validPath(
            leg, startX, startZ,
            startY - kSidewaysTravelMm, startY)) {
      haltTest("Preflight check failed.");
    }
  }

  Serial.println("Four-leg sideways direction test.");
  Serial.println("Starting crouch in five seconds.");
  delay(5000);

  // Initial joint positions are not measured.
  // This initial positioning may move abruptly: keep chassis supported.
  for (uint8_t leg = 0; leg < kLegCount; ++leg) {
    if (!commandLeg(
            leg,
            currentHip[leg],
            currentThigh[leg],
            currentKnee[leg])) {
      haltTest("Cannot establish crouch.");
    }

    delay(150);
  }

  delay(3000);

  for (uint8_t leg = 0; leg < kLegCount; ++leg) {
    identifyLeg(leg);

    moveLegSideways(
        leg, "OUTWARD 20 mm",
        startX, startZ,
        startY, startY + kSidewaysTravelMm
    );

    moveLegSideways(
        leg, "RETURN FROM OUTWARD",
        startX, startZ,
        startY + kSidewaysTravelMm, startY
    );

    moveLegSideways(
        leg, "INWARD 20 mm",
        startX, startZ,
        startY, startY - kSidewaysTravelMm
    );

    moveLegSideways(
        leg, "RETURN FROM INWARD",
        startX, startZ,
        startY - kSidewaysTravelMm, startY
    );

    delay(2000);
  }

  digitalWrite(LED_BUILTIN, HIGH);

  Serial.println();
  Serial.println("COMPLETE. All legs hold starting crouch.");
}

void loop() {
  // Run once and hold.
}

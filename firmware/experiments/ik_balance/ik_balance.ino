/**
 * SpotMicro: IMU stabilization through body-pose IK
 *
 * Controller:
 *   MPU6050 -> gravity estimate -> pitch/roll PD
 *   -> limited body-pose correction -> four-leg IK -> servos
 *
 * Wiring:
 *   0-2   left rear:   hip, thigh, knee
 *   3-5   right rear:  hip, thigh, knee
 *   6-8   front left:  hip, thigh, knee
 *   9-11  front right: hip, thigh, knee
 *
 * MPU6050:
 *   Wire1, SDA 17, SCL 16, address 0x68
 *   Sensor +X rear, +Y right, +Z up
 *
 * Startup:
 *   Five-second delay
 *   Establish familiar crouch
 *   30-second positioning period
 *   Stationary IMU calibration
 *   Automatic stabilization
 *
 * No start command required.
 * Serial Monitor: 115200 baud, optional with verified service wiring.
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>

// -----------------------------------------------------------------------------
// Hardware
// -----------------------------------------------------------------------------

constexpr uint8_t kServoCount = 12;
constexpr uint8_t kLegCount = 4;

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
Adafruit_MPU6050 mpu;

// -----------------------------------------------------------------------------
// Geometry and provisional joint calibration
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

// -----------------------------------------------------------------------------
// Controller settings
// Output units: requested BODY-POSE degrees.
// These gains are not equivalent to the old servo-angle controller gains.
// -----------------------------------------------------------------------------

constexpr float kPitchKp = 1.2F;
constexpr float kPitchKd = 0.06F;

constexpr float kRollKp = 1.2F;
constexpr float kRollKd = 0.06F;

// Flip only the corresponding sign if its response reinforces the tilt.
constexpr float kPitchCorrectionSign = 1.0F;
constexpr float kRollCorrectionSign = 1.0F;

// Shared correction allowance:
// abs(pitch correction) + abs(roll correction) <= 5 degrees.
constexpr float kPoseBudgetDeg = 5.0F;

constexpr float kBodyPoseSlewDegPerSec = 6.0F;
constexpr float kAngleDeadbandDeg = 0.35F;
constexpr float kRateDeadbandDegPerSec = 0.8F;

// Stop updating the pose if tilt becomes excessive.
// This is a latched software halt, not fall recovery.
constexpr float kFaultTiltDeg = 20.0F;

// -----------------------------------------------------------------------------
// Filtering and timing
// -----------------------------------------------------------------------------

constexpr float kGravity = 9.80665F;

constexpr float kAccelFilterTauSec = 0.10F;
constexpr float kGravityCorrectionTauSec = 0.50F;
constexpr float kErrorFilterTauSec = 0.12F;
constexpr float kRateFilterTauSec = 0.08F;

constexpr uint32_t kControlPeriodUs = 20000; // 50 Hz
constexpr uint32_t kTelemetryPeriodMs = 200;

constexpr uint16_t kCalibrationSamples = 250;
constexpr uint32_t kPlacementWaitMs = 30000;

// -----------------------------------------------------------------------------
// State
// -----------------------------------------------------------------------------

float footWorld[kLegCount][3];

// Neutral IMU reference axes, expressed in sensor coordinates.
float referenceRear[3] = {1, 0, 0};
float referenceRight[3] = {0, 1, 0};
float referenceUp[3] = {0, 0, 1};

float gyroBias[3] = {};
float gravityEstimate[3] = {0, 0, 1};
float filteredAcceleration[3] = {0, 0, kGravity};

float filteredRearTiltDeg = 0;
float filteredRightTiltDeg = 0;
float filteredRearRateDegSec = 0;
float filteredRightRateDegSec = 0;

float currentBodyPitchDeg = 0;
float currentBodyRollDeg = 0;

uint32_t lastControlUs = 0;
uint32_t lastTelemetryMs = 0;

// -----------------------------------------------------------------------------
// Basic helpers
// -----------------------------------------------------------------------------

float clampFloat(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

float dot3(const float a[], const float b[]) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

bool normalize3(float v[]) {
  const float length = sqrtf(dot3(v, v));

  if (!isfinite(length) || length < 0.0001F) {
    return false;
  }

  for (uint8_t i = 0; i < 3; ++i) {
    v[i] /= length;
  }

  return true;
}

void haltController(const char* reason) {
  Serial.println();
  Serial.print("HALTED: ");
  Serial.println(reason);
  Serial.println("Holding last commanded pose. Restart to resume.");

  while (true) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(150);
    digitalWrite(LED_BUILTIN, LOW);
    delay(150);
  }
}

// -----------------------------------------------------------------------------
// Servo validation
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

  const float side = kSideSigns[leg];
  const float commonThigh = 90.0F + side * (thigh - 90.0F);
  const float commonKnee = 90.0F + side * (knee - 90.0F);

  if (commonThigh < 90.0F || commonThigh > 135.0F ||
      commonKnee < 45.0F || commonKnee > 90.0F) {
    return false;
  }

  return validServoCommand(kHipChannels[leg], hip) &&
         validServoCommand(kThighChannels[leg], thigh) &&
         validServoCommand(kKneeChannels[leg], knee);
}

// -----------------------------------------------------------------------------
// Neutral feet and leg IK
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
// Body-pose IK
//
// Body axes: X forward, Y left, Z upward.
// Positive pitch: front UP.
// Positive roll: left side UP.
// -----------------------------------------------------------------------------

bool calculateBodyPose(
    float pitchDeg, float rollDeg, float commands[]
) {
  if (!isfinite(pitchDeg) || !isfinite(rollDeg) ||
      fabsf(pitchDeg) > 5.01F || fabsf(rollDeg) > 5.01F) {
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

    const float bodyX = cp * X + sp * Z;
    const float bodyY =
        -sp * sr * X + cr * Y + cp * sr * Z;
    const float bodyZ =
        -sp * cr * X - sr * Y + cp * cr * Z;

    const float localX = -(bodyX - kHipX[leg]);
    const float localY =
        kSideSigns[leg] * (bodyY - kHipY[leg]);
    const float localZ = -bodyZ;

    float hip, thigh, knee;

    if (!solveLegIK(
            leg, localX, localY, localZ,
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
      haltController("Invalid servo command.");
    }
  }

  for (uint8_t channel = 0; channel < kServoCount; ++channel) {
    const float calibrated = commands[channel] + kOffsets[channel];
    const float pulseUs =
        500.0F + calibrated * (2000.0F / 180.0F);

    pwm.writeMicroseconds(
        channel, static_cast<uint16_t>(lroundf(pulseUs))
    );
  }
}

// -----------------------------------------------------------------------------
// IMU reading and reference calibration
// -----------------------------------------------------------------------------

bool readIMU(float acceleration[], float gyro[]) {
  sensors_event_t a, g, temperature;

  if (!mpu.getEvent(&a, &g, &temperature)) return false;

  acceleration[0] = a.acceleration.x;
  acceleration[1] = a.acceleration.y;
  acceleration[2] = a.acceleration.z;

  gyro[0] = g.gyro.x;
  gyro[1] = g.gyro.y;
  gyro[2] = g.gyro.z;

  for (uint8_t i = 0; i < 3; ++i) {
    if (!isfinite(acceleration[i]) || !isfinite(gyro[i])) {
      return false;
    }
  }

  const float magnitude = sqrtf(dot3(acceleration, acceleration));

  return magnitude > 0.2F * kGravity &&
         magnitude < 3.0F * kGravity;
}

void calibrateIMU() {
  Serial.println("Calibrating: keep robot and surface still.");

  float accelerationSum[3] = {};
  float gyroSum[3] = {};

  for (uint16_t sample = 0;
       sample < kCalibrationSamples;
       ++sample) {
    float a[3], g[3];

    if (!readIMU(a, g)) {
      haltController("Invalid IMU reading during calibration.");
    }

    for (uint8_t i = 0; i < 3; ++i) {
      accelerationSum[i] += a[i];
      gyroSum[i] += g[i];
    }

    delay(5);
  }

  for (uint8_t i = 0; i < 3; ++i) {
    filteredAcceleration[i] =
        accelerationSum[i] / kCalibrationSamples;
    gyroBias[i] = gyroSum[i] / kCalibrationSamples;

    referenceUp[i] = filteredAcceleration[i];
  }

  if (!normalize3(referenceUp)) {
    haltController("Invalid gravity reference.");
  }

  // Project sensor +X onto the neutral horizontal plane.
  // Sensor +X is installed pointing approximately rearward.
  referenceRear[0] = 1.0F - referenceUp[0] * referenceUp[0];
  referenceRear[1] = -referenceUp[0] * referenceUp[1];
  referenceRear[2] = -referenceUp[0] * referenceUp[2];

  if (!normalize3(referenceRear)) {
    haltController("Cannot establish rearward IMU reference.");
  }

  // right = up cross rear
  referenceRight[0] =
      referenceUp[1] * referenceRear[2] -
      referenceUp[2] * referenceRear[1];

  referenceRight[1] =
      referenceUp[2] * referenceRear[0] -
      referenceUp[0] * referenceRear[2];

  referenceRight[2] =
      referenceUp[0] * referenceRear[1] -
      referenceUp[1] * referenceRear[0];

  if (!normalize3(referenceRight)) {
    haltController("Cannot establish rightward IMU reference.");
  }

  for (uint8_t i = 0; i < 3; ++i) {
    gravityEstimate[i] = referenceUp[i];
  }

  Serial.println("Calibration complete.");
}

// -----------------------------------------------------------------------------
// Gravity-vector complementary filter
// -----------------------------------------------------------------------------

bool updateOrientation(
    const float acceleration[],
    const float gyro[],
    float dt,
    float &rearTiltDeg,
    float &rightTiltDeg,
    float &rearRateDegSec,
    float &rightRateDegSec,
    float &accelTrust
) {
  float w[3];

  for (uint8_t i = 0; i < 3; ++i) {
    w[i] = gyro[i] - gyroBias[i];
  }

  // A fixed world-up vector rotates opposite the sensor's rotation.
  const float gx = gravityEstimate[0];
  const float gy = gravityEstimate[1];
  const float gz = gravityEstimate[2];

  float predicted[3] = {
      gx + (-w[1] * gz + w[2] * gy) * dt,
      gy + (-w[2] * gx + w[0] * gz) * dt,
      gz + (-w[0] * gy + w[1] * gx) * dt
  };

  if (!normalize3(predicted)) return false;

  const float accelAlpha = dt / (kAccelFilterTauSec + dt);

  float accelDirection[3];

  for (uint8_t i = 0; i < 3; ++i) {
    filteredAcceleration[i] +=
        accelAlpha * (acceleration[i] - filteredAcceleration[i]);

    accelDirection[i] = filteredAcceleration[i];
  }

  if (!normalize3(accelDirection)) return false;

  const float magnitude =
      sqrtf(dot3(acceleration, acceleration));

  const float deviationG =
      fabsf(magnitude / kGravity - 1.0F);

  accelTrust =
      1.0F -
      clampFloat((deviationG - 0.05F) / 0.20F, 0.0F, 1.0F);

  const float correctionAlpha =
      accelTrust * dt / (kGravityCorrectionTauSec + dt);

  for (uint8_t i = 0; i < 3; ++i) {
    gravityEstimate[i] =
        predicted[i] +
        correctionAlpha * (accelDirection[i] - predicted[i]);
  }

  if (!normalize3(gravityEstimate)) return false;

  const float rearComponent =
      dot3(gravityEstimate, referenceRear);

  const float rightComponent =
      dot3(gravityEstimate, referenceRight);

  const float upComponent =
      dot3(gravityEstimate, referenceUp);

  rearTiltDeg =
      atan2f(
          rearComponent,
          sqrtf(rightComponent * rightComponent +
                upComponent * upComponent)
      ) * RAD_TO_DEG;

  rightTiltDeg =
      atan2f(rightComponent, upComponent) * RAD_TO_DEG;

  // Small-angle angular rates in the calibrated reference frame.
  rearRateDegSec = -dot3(w, referenceRight) * RAD_TO_DEG;
  rightRateDegSec = dot3(w, referenceRear) * RAD_TO_DEG;

  return isfinite(rearTiltDeg) && isfinite(rightTiltDeg) &&
         isfinite(rearRateDegSec) && isfinite(rightRateDegSec);
}

// -----------------------------------------------------------------------------
// Startup
// -----------------------------------------------------------------------------

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  Serial.begin(115200);

  if (!pwm.begin()) {
    haltController("PCA9685 not found.");
  }

  pwm.setOscillatorFrequency(25000000);
  pwm.setPWMFreq(60);
  Wire.setClock(400000);

  for (uint8_t channel = 0; channel < kServoCount; ++channel) {
    pwm.setPWM(channel, 0, 4096);
  }

  Wire1.setSDA(17);
  Wire1.setSCL(16);
  Wire1.begin();
  Wire1.setClock(400000);

  if (!mpu.begin(0x68, &Wire1)) {
    haltController("MPU6050 not found.");
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  initializeFootTargets();

  float commands[kServoCount];

  if (!calculateBodyPose(0, 0, commands)) {
    haltController("Invalid neutral pose.");
  }

  // Check a grid throughout the allowed correction envelope.
  for (int p = -10; p <= 10; ++p) {
    for (int r = -10; r <= 10; ++r) {
      if (abs(p) + abs(r) > 10) continue;

      if (!calculateBodyPose(p * 0.5F, r * 0.5F, commands)) {
        haltController("Correction envelope exceeds IK limits.");
      }
    }
  }

  if (!calculateBodyPose(0, 0, commands)) {
    haltController("Cannot restore neutral calculation.");
  }

  Serial.println("IK automatic stabilization.");
  Serial.println("Support chassis. Crouch starts in five seconds.");
  delay(5000);

  // Actual initial joint positions are not measured.
  writeCommandSet(commands);
  delay(2000);

  Serial.println("30 seconds to position robot on level surface.");

  const uint32_t placementStart = millis();

  while (millis() - placementStart < kPlacementWaitMs) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(500);
    digitalWrite(LED_BUILTIN, LOW);
    delay(500);
  }

  digitalWrite(LED_BUILTIN, HIGH);
  Serial.println("Keep still. Calibration begins.");
  delay(2000);

  calibrateIMU();

  currentBodyPitchDeg = 0;
  currentBodyRollDeg = 0;

  lastControlUs = micros();
  lastTelemetryMs = millis();

  Serial.println("STABILIZATION ACTIVE.");
}

// -----------------------------------------------------------------------------
// Main control loop
// -----------------------------------------------------------------------------

void loop() {
  const uint32_t nowUs = micros();
  const uint32_t elapsedUs = nowUs - lastControlUs;

  if (elapsedUs < kControlPeriodUs) return;

  lastControlUs = nowUs;

  const float dt = elapsedUs * 0.000001F;

  if (dt <= 0.0F || dt > 0.10F) {
    haltController("Control-loop timing interruption.");
  }

  float acceleration[3], gyro[3];

  if (!readIMU(acceleration, gyro)) {
    haltController("Invalid IMU data.");
  }

  float rearTilt, rightTilt;
  float rearRate, rightRate;
  float accelTrust;

  if (!updateOrientation(
          acceleration, gyro, dt,
          rearTilt, rightTilt,
          rearRate, rightRate,
          accelTrust)) {
    haltController("Orientation estimate failed.");
  }

  if (fabsf(rearTilt) > kFaultTiltDeg ||
      fabsf(rightTilt) > kFaultTiltDeg) {
    haltController("Excessive body tilt.");
  }

  const float errorAlpha = dt / (kErrorFilterTauSec + dt);
  const float rateAlpha = dt / (kRateFilterTauSec + dt);

  filteredRearTiltDeg +=
      errorAlpha * (rearTilt - filteredRearTiltDeg);

  filteredRightTiltDeg +=
      errorAlpha * (rightTilt - filteredRightTiltDeg);

  filteredRearRateDegSec +=
      rateAlpha * (rearRate - filteredRearRateDegSec);

  filteredRightRateDegSec +=
      rateAlpha * (rightRate - filteredRightRateDegSec);

  float pitchError = filteredRearTiltDeg;
  float rollError = filteredRightTiltDeg;

  float pitchRate = filteredRearRateDegSec;
  float rollRate = filteredRightRateDegSec;

  if (fabsf(pitchError) < kAngleDeadbandDeg) pitchError = 0;
  if (fabsf(rollError) < kAngleDeadbandDeg) rollError = 0;

  if (fabsf(pitchRate) < kRateDeadbandDegPerSec) pitchRate = 0;
  if (fabsf(rollRate) < kRateDeadbandDegPerSec) rollRate = 0;

  // Rear-high tilt requires a front-up corrective pose.
  // Right-high tilt requires a left-up corrective pose.
  float desiredPitch =
      kPitchCorrectionSign *
      (kPitchKp * pitchError + kPitchKd * pitchRate);

  float desiredRoll =
      kRollCorrectionSign *
      (kRollKp * rollError + kRollKd * rollRate);

  // Shared diagonal allowance.
  const float totalCorrection =
      fabsf(desiredPitch) + fabsf(desiredRoll);

  if (totalCorrection > kPoseBudgetDeg) {
    const float scale = kPoseBudgetDeg / totalCorrection;
    desiredPitch *= scale;
    desiredRoll *= scale;
  }

  // Follow a straight line toward the requested pose.
  // This preserves the shared correction envelope.
  const float pitchChange = desiredPitch - currentBodyPitchDeg;
  const float rollChange = desiredRoll - currentBodyRollDeg;

  const float largestChange =
      fmaxf(fabsf(pitchChange), fabsf(rollChange));

  const float maximumChange = kBodyPoseSlewDegPerSec * dt;

  float fraction = 1.0F;

  if (largestChange > maximumChange) {
    fraction = maximumChange / largestChange;
  }

  const float nextPitch =
      currentBodyPitchDeg + fraction * pitchChange;

  const float nextRoll =
      currentBodyRollDeg + fraction * rollChange;

  float commands[kServoCount];

  if (!calculateBodyPose(nextPitch, nextRoll, commands)) {
    haltController("Corrective pose exceeds IK limits.");
  }

  writeCommandSet(commands);

  currentBodyPitchDeg = nextPitch;
  currentBodyRollDeg = nextRoll;

  if (millis() - lastTelemetryMs >= kTelemetryPeriodMs) {
    lastTelemetryMs = millis();

    Serial.print("RearHigh:");
    Serial.print(rearTilt, 2);

    Serial.print(" RightHigh:");
    Serial.print(rightTilt, 2);

    Serial.print(" PitchCorrection:");
    Serial.print(currentBodyPitchDeg, 2);

    Serial.print(" RollCorrection:");
    Serial.print(currentBodyRollDeg, 2);

    Serial.print(" AccelTrust:");
    Serial.println(accelTrust, 2);
  }
}

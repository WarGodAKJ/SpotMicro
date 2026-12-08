/**
 * SpotMicro: slow crawl proof of concept
 *
 * One cycle:
 *   LEFT REAR -> FRONT LEFT -> RIGHT REAR -> FRONT RIGHT
 *
 * Each step:
 *   Shift body away from selected leg
 *   Lift foot 20 mm
 *   Move foot forward 20 mm
 *   Lower foot
 *   Recenter body
 *
 * Nominal net advance after one cycle: 20 mm.
 *
 * Existing servo limits are preserved.
 * Small IMU balance assist is included.
 * Excessive tilt latches a halt, holding the last outputs.
 *
 * IMPORTANT:
 *   No foot-contact or actual joint-position feedback.
 *   Model assumes center of mass near the chassis center.
 *   First verify suspended, then use a catch support.
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>

// -----------------------------------------------------------------------------
// Hardware
// -----------------------------------------------------------------------------

constexpr uint8_t N = 12;
constexpr uint8_t LEGS = 4;

constexpr uint8_t HIP[LEGS]   = {0, 3, 6, 9};
constexpr uint8_t THIGH[LEGS] = {1, 4, 7, 10};
constexpr uint8_t KNEE[LEGS]  = {2, 5, 8, 11};

constexpr int8_t SIDE[LEGS] = {1, -1, 1, -1};
constexpr int8_t HIP_OUT[LEGS] = {-1, 1, -1, 1};

constexpr int8_t OFFSETS[N] = {
    -3,  7, -4,
     3, -1,  3,
    -3, -2, -2,
     2,  4,  7
};

const char* const LEG_NAMES[LEGS] = {
    "LEFT REAR", "RIGHT REAR", "FRONT LEFT", "FRONT RIGHT"
};

constexpr uint8_t STEP_ORDER[LEGS] = {0, 2, 1, 3};

Adafruit_PWMServoDriver pwm(0x40);
Adafruit_MPU6050 mpu;

// -----------------------------------------------------------------------------
// Geometry and provisional calibration
// -----------------------------------------------------------------------------

constexpr float UPPER = 105.0F;
constexpr float LOWER = 140.0F;
constexpr float HIP_OFFSET = 37.0F;

constexpr float HIP_X[LEGS] = {
    -142.5F, -142.5F, 142.5F, 142.5F
};

constexpr float HIP_Y[LEGS] = {
     67.5F, -67.5F, 67.5F, -67.5F
};

constexpr float THIGH_ZERO = 0.0F;
constexpr float KNEE_ZERO = -10.0F;

constexpr float THIGH_SCALE = 1.5F;
constexpr float KNEE_SCALE = 1.5F;
constexpr float HIP_SCALE = 1.5F;

// -----------------------------------------------------------------------------
// Gait settings
// -----------------------------------------------------------------------------

constexpr float STANDING_HEIGHT = 220.0F;
constexpr float STEP_LENGTH = 20.0F;
constexpr float FOOT_CLEARANCE = 20.0F;

constexpr float BODY_SHIFT_X = 35.0F;
constexpr float BODY_SHIFT_Y = 25.0F;

constexpr uint16_t TICK_MS = 20;

constexpr uint16_t SHIFT_MS = 2500;
constexpr uint16_t LIFT_MS = 1000;
constexpr uint16_t SWING_MS = 1300;
constexpr uint16_t LOWER_MS = 1000;
constexpr uint16_t RECENTER_MS = 1500;

constexpr uint32_t PLACEMENT_MS = 30000;

constexpr float MAX_COMMAND_STEP = 1.0F;
constexpr float MIN_MODEL_SUPPORT_MARGIN = 20.0F;

// These are estimates, not measured center-of-mass coordinates.
constexpr float ESTIMATED_COM_FORWARD = 0.0F;
constexpr float ESTIMATED_COM_LEFT = 0.0F;

// -----------------------------------------------------------------------------
// IMU settings
// -----------------------------------------------------------------------------

constexpr bool USE_BALANCE_ASSIST = true;

// Small assist only. This cannot solve an invalid support condition.
constexpr float BALANCE_KP = 0.6F;
constexpr float BALANCE_KD = 0.03F;
constexpr float MAX_BALANCE_DEG = 1.0F;
constexpr float BALANCE_SLEW_DEG_SEC = 3.0F;

constexpr float MAX_TILT_DEG = 12.0F;
constexpr float GRAVITY = 9.80665F;

// -----------------------------------------------------------------------------
// State
//
// World/body axes: X forward, Y left, Z upward.
// -----------------------------------------------------------------------------

float feet[LEGS][3];
float bodyX = 0.0F;
float bodyY = 0.0F;
float progressX = 0.0F;

float lastCommands[N] = {};
bool haveCommands = false;

float referenceUp[3] = {0, 0, 1};
float referenceRear[3] = {1, 0, 0};
float referenceRight[3] = {0, 1, 0};

float gravityEstimate[3] = {0, 0, 1};
float gyroBias[3] = {};

float filteredRearTilt = 0;
float filteredRightTilt = 0;
float filteredRearRate = 0;
float filteredRightRate = 0;

float assistPitch = 0;
float assistRoll = 0;

bool imuReady = false;
uint8_t excessiveTiltSamples = 0;
uint32_t lastIMUUs = 0;

// -----------------------------------------------------------------------------
// Helpers
// -----------------------------------------------------------------------------

float clampValue(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

float dot3(const float a[], const float b[]) {
  return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

bool normalize3(float v[]) {
  const float length = sqrtf(dot3(v, v));
  if (!isfinite(length) || length < 0.0001F) return false;

  for (uint8_t i = 0; i < 3; ++i) v[i] /= length;
  return true;
}

void haltRobot(const char* reason) {
  Serial.println();
  Serial.print("HALTED: ");
  Serial.println(reason);
  Serial.println("Holding outputs. Restart required.");

  while (true) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(150);
    digitalWrite(LED_BUILTIN, LOW);
    delay(150);
  }
}

void resetGaitState() {
  bodyX = 0;
  bodyY = 0;
  progressX = 0;
  haveCommands = false;

  for (uint8_t leg = 0; leg < LEGS; ++leg) {
    feet[leg][0] = HIP_X[leg];
    feet[leg][1] = HIP_Y[leg] + SIDE[leg] * HIP_OFFSET;
    feet[leg][2] = -STANDING_HEIGHT;
  }
}

// -----------------------------------------------------------------------------
// Joint validation and IK
// -----------------------------------------------------------------------------

bool validServo(uint8_t channel, float command) {
  if (channel >= N || !isfinite(command)) return false;
  if (command < 45.0F || command > 135.0F) return false;

  const float calibrated = command + OFFSETS[channel];
  return calibrated >= 40.0F && calibrated <= 140.0F;
}

bool solveLeg(
    uint8_t leg,
    float x, float y, float z,
    float &hip, float &thigh, float &knee
) {
  if (!isfinite(x) || !isfinite(y) || !isfinite(z) || z <= 0) {
    return false;
  }

  const float downSquared =
      y*y + z*z - HIP_OFFSET*HIP_OFFSET;

  if (downSquared <= 0) return false;

  const float down = sqrtf(downSquared);
  const float h = atan2f(y, z) - atan2f(HIP_OFFSET, down);

  const float cosineKnee =
      (x*x + down*down - UPPER*UPPER - LOWER*LOWER) /
      (2.0F * UPPER * LOWER);

  if (cosineKnee < -1 || cosineKnee > 1) return false;

  const float q2 = -acosf(cosineKnee);

  const float q1 =
      atan2f(x, down) -
      atan2f(LOWER*sinf(q2), UPPER + LOWER*cosf(q2));

  const float commonThigh =
      90.0F + (q1*RAD_TO_DEG - THIGH_ZERO) / THIGH_SCALE;

  const float commonKnee =
      90.0F + (q2*RAD_TO_DEG - KNEE_ZERO) / KNEE_SCALE;

  hip = 90.0F + HIP_OUT[leg] * h*RAD_TO_DEG / HIP_SCALE;
  thigh = 90.0F + SIDE[leg] * (commonThigh - 90.0F);
  knee = 90.0F + SIDE[leg] * (commonKnee - 90.0F);

  if (hip < 85 || hip > 95 ||
      commonThigh < 90 || commonThigh > 135 ||
      commonKnee < 45 || commonKnee > 90) {
    return false;
  }

  return validServo(HIP[leg], hip) &&
         validServo(THIGH[leg], thigh) &&
         validServo(KNEE[leg], knee);
}

bool buildCommands(float pitchDeg, float rollDeg, float commands[]) {
  const float p = pitchDeg * DEG_TO_RAD;
  const float r = rollDeg * DEG_TO_RAD;

  const float cp = cosf(p), sp = sinf(p);
  const float cr = cosf(r), sr = sinf(r);

  for (uint8_t leg = 0; leg < LEGS; ++leg) {
    const float X = feet[leg][0] - bodyX;
    const float Y = feet[leg][1] - bodyY;
    const float Z = feet[leg][2];

    const float bx = cp*X + sp*Z;
    const float by = -sp*sr*X + cr*Y + cp*sr*Z;
    const float bz = -sp*cr*X - sr*Y + cp*cr*Z;

    const float localRear = -(bx - HIP_X[leg]);
    const float localOut = SIDE[leg] * (by - HIP_Y[leg]);
    const float localDown = -bz;

    float h, t, k;

    if (!solveLeg(leg, localRear, localOut, localDown, h, t, k)) {
      return false;
    }

    commands[HIP[leg]] = h;
    commands[THIGH[leg]] = t;
    commands[KNEE[leg]] = k;
  }

  return true;
}

bool commandCurrentState(bool dryRun) {
  float commands[N];
  bool valid = false;

  // Reduce balance assist if it would exceed the existing workspace.
  // The nominal gait must remain valid even with zero assist.
  const float scales[4] = {1.0F, 0.5F, 0.25F, 0.0F};

  for (uint8_t attempt = 0; attempt < 4; ++attempt) {
    const float scale = dryRun ? 0.0F : scales[attempt];

    if (buildCommands(
            assistPitch * scale,
            assistRoll * scale,
            commands)) {
      valid = true;
      break;
    }
  }

  if (!valid) return false;

  for (uint8_t channel = 0; channel < N; ++channel) {
    if (!validServo(channel, commands[channel])) return false;

    if (haveCommands &&
        fabsf(commands[channel] - lastCommands[channel]) >
            MAX_COMMAND_STEP) {
      return false;
    }
  }

  for (uint8_t channel = 0; channel < N; ++channel) {
    if (!dryRun) {
      const float calibrated = commands[channel] + OFFSETS[channel];
      const float pulse =
          500.0F + calibrated * (2000.0F / 180.0F);

      pwm.writeMicroseconds(
          channel, static_cast<uint16_t>(lroundf(pulse))
      );
    }

    lastCommands[channel] = commands[channel];
  }

  haveCommands = true;
  return true;
}

// -----------------------------------------------------------------------------
// IMU
// -----------------------------------------------------------------------------

bool readIMU(float a[], float w[]) {
  sensors_event_t acceleration, gyro, temperature;

  if (!mpu.getEvent(&acceleration, &gyro, &temperature)) {
    return false;
  }

  a[0] = acceleration.acceleration.x;
  a[1] = acceleration.acceleration.y;
  a[2] = acceleration.acceleration.z;

  w[0] = gyro.gyro.x;
  w[1] = gyro.gyro.y;
  w[2] = gyro.gyro.z;

  for (uint8_t i = 0; i < 3; ++i) {
    if (!isfinite(a[i]) || !isfinite(w[i])) return false;
  }

  const float magnitude = sqrtf(dot3(a, a));
  return magnitude > 0.2F*GRAVITY &&
         magnitude < 3.0F*GRAVITY;
}

void calibrateIMU() {
  Serial.println("Keep still: calibrating IMU.");

  float sumA[3] = {};
  float sumW[3] = {};

  constexpr uint16_t samples = 250;

  for (uint16_t n = 0; n < samples; ++n) {
    float a[3], w[3];
    if (!readIMU(a, w)) haltRobot("IMU calibration failed.");

    for (uint8_t i = 0; i < 3; ++i) {
      sumA[i] += a[i];
      sumW[i] += w[i];
    }

    delay(5);
  }

  for (uint8_t i = 0; i < 3; ++i) {
    referenceUp[i] = sumA[i] / samples;
    gyroBias[i] = sumW[i] / samples;
  }

  if (!normalize3(referenceUp)) haltRobot("Invalid gravity reference.");

  referenceRear[0] = 1.0F - referenceUp[0]*referenceUp[0];
  referenceRear[1] = -referenceUp[0]*referenceUp[1];
  referenceRear[2] = -referenceUp[0]*referenceUp[2];

  if (!normalize3(referenceRear)) haltRobot("Invalid rear reference.");

  referenceRight[0] =
      referenceUp[1]*referenceRear[2] -
      referenceUp[2]*referenceRear[1];

  referenceRight[1] =
      referenceUp[2]*referenceRear[0] -
      referenceUp[0]*referenceRear[2];

  referenceRight[2] =
      referenceUp[0]*referenceRear[1] -
      referenceUp[1]*referenceRear[0];

  if (!normalize3(referenceRight)) haltRobot("Invalid right reference.");

  for (uint8_t i = 0; i < 3; ++i) {
    gravityEstimate[i] = referenceUp[i];
  }

  assistPitch = 0;
  assistRoll = 0;
  excessiveTiltSamples = 0;
  lastIMUUs = micros();
  imuReady = true;
}

void serviceIMU() {
  if (!imuReady) return;

  const uint32_t now = micros();
  const uint32_t elapsed = now - lastIMUUs;

  if (elapsed < 20000) return;

  lastIMUUs = now;
  const float dt = elapsed * 0.000001F;

  if (dt > 0.15F) haltRobot("IMU timing interruption.");

  float a[3], w[3];

  if (!readIMU(a, w)) haltRobot("Invalid IMU reading.");

  for (uint8_t i = 0; i < 3; ++i) w[i] -= gyroBias[i];

  const float gx = gravityEstimate[0];
  const float gy = gravityEstimate[1];
  const float gz = gravityEstimate[2];

  float predicted[3] = {
      gx + (-w[1]*gz + w[2]*gy)*dt,
      gy + (-w[2]*gx + w[0]*gz)*dt,
      gz + (-w[0]*gy + w[1]*gx)*dt
  };

  if (!normalize3(predicted)) haltRobot("Gravity prediction failed.");

  const float magnitude = sqrtf(dot3(a, a));
  const float deviation = fabsf(magnitude / GRAVITY - 1.0F);

  const float trust =
      1.0F - clampValue((deviation - 0.05F)/0.20F, 0, 1);

  if (!normalize3(a)) haltRobot("Invalid acceleration vector.");

  const float alpha = trust * dt / (0.5F + dt);

  for (uint8_t i = 0; i < 3; ++i) {
    gravityEstimate[i] =
        predicted[i] + alpha*(a[i] - predicted[i]);
  }

  if (!normalize3(gravityEstimate)) haltRobot("Gravity update failed.");

  const float alignment =
      clampValue(dot3(gravityEstimate, referenceUp), -1, 1);

  const float totalTilt = acosf(alignment) * RAD_TO_DEG;

  if (totalTilt > MAX_TILT_DEG) {
    if (++excessiveTiltSamples >= 3) {
      haltRobot("Excessive tilt. Support the robot.");
    }
  } else {
    excessiveTiltSamples = 0;
  }

  const float rear = dot3(gravityEstimate, referenceRear);
  const float right = dot3(gravityEstimate, referenceRight);
  const float up = dot3(gravityEstimate, referenceUp);

  const float rearTilt =
      atan2f(rear, sqrtf(right*right + up*up)) * RAD_TO_DEG;

  const float rightTilt =
      atan2f(right, up) * RAD_TO_DEG;

  const float rearRate = -dot3(w, referenceRight) * RAD_TO_DEG;
  const float rightRate = dot3(w, referenceRear) * RAD_TO_DEG;

  const float ea = dt / (0.12F + dt);
  const float ra = dt / (0.08F + dt);

  filteredRearTilt += ea*(rearTilt - filteredRearTilt);
  filteredRightTilt += ea*(rightTilt - filteredRightTilt);
  filteredRearRate += ra*(rearRate - filteredRearRate);
  filteredRightRate += ra*(rightRate - filteredRightRate);

  float desiredPitch = 0;
  float desiredRoll = 0;

  if (USE_BALANCE_ASSIST) {
    const float pe =
        fabsf(filteredRearTilt) < 0.35F ? 0 : filteredRearTilt;
    const float re =
        fabsf(filteredRightTilt) < 0.35F ? 0 : filteredRightTilt;

    const float pr =
        fabsf(filteredRearRate) < 0.8F ? 0 : filteredRearRate;
    const float rr =
        fabsf(filteredRightRate) < 0.8F ? 0 : filteredRightRate;

    desiredPitch = BALANCE_KP*pe + BALANCE_KD*pr;
    desiredRoll = BALANCE_KP*re + BALANCE_KD*rr;

    const float total = fabsf(desiredPitch) + fabsf(desiredRoll);

    if (total > MAX_BALANCE_DEG) {
      desiredPitch *= MAX_BALANCE_DEG / total;
      desiredRoll *= MAX_BALANCE_DEG / total;
    }
  }

  const float dp = desiredPitch - assistPitch;
  const float dr = desiredRoll - assistRoll;
  const float largest = fmaxf(fabsf(dp), fabsf(dr));
  const float maxChange = BALANCE_SLEW_DEG_SEC * dt;

  const float fraction =
      largest > maxChange ? maxChange / largest : 1.0F;

  assistPitch += fraction * dp;
  assistRoll += fraction * dr;
}

// -----------------------------------------------------------------------------
// Motion execution
// -----------------------------------------------------------------------------

void holdState(uint32_t durationMs, bool dryRun) {
  if (dryRun) return;

  const uint32_t start = millis();

  while (millis() - start < durationMs) {
    serviceIMU();

    if (!commandCurrentState(false)) {
      haltRobot("Cannot hold current gait state.");
    }

    delay(TICK_MS);
  }
}

bool moveState(
    const char* label,
    float endBodyX,
    float endBodyY,
    int movingLeg,
    float endFootX,
    float endFootY,
    float endFootZ,
    uint16_t durationMs,
    bool dryRun
) {
  if (!dryRun) {
    Serial.println();
    Serial.println(label);
  }

  const float startBodyX = bodyX;
  const float startBodyY = bodyY;

  float startFoot[3] = {};

  if (movingLeg >= 0) {
    for (uint8_t i = 0; i < 3; ++i) {
      startFoot[i] = feet[movingLeg][i];
    }
  }

  const uint16_t steps =
      durationMs / TICK_MS > 0 ? durationMs / TICK_MS : 1;

  for (uint16_t n = 0; n <= steps; ++n) {
    const float t = static_cast<float>(n) / steps;
    const float s = t*t*(3.0F - 2.0F*t);

    bodyX = startBodyX + s*(endBodyX - startBodyX);
    bodyY = startBodyY + s*(endBodyY - startBodyY);

    if (movingLeg >= 0) {
      feet[movingLeg][0] =
          startFoot[0] + s*(endFootX - startFoot[0]);
      feet[movingLeg][1] =
          startFoot[1] + s*(endFootY - startFoot[1]);
      feet[movingLeg][2] =
          startFoot[2] + s*(endFootZ - startFoot[2]);
    }

    if (!dryRun) serviceIMU();

    if (!commandCurrentState(dryRun)) return false;

    if (!dryRun) delay(TICK_MS);
  }

  return true;
}

// -----------------------------------------------------------------------------
// Model support-triangle check
//
// Uses an ASSUMED center of mass near the body center.
// This does not measure real loading or prove physical stability.
// -----------------------------------------------------------------------------

float modelSupportMargin(uint8_t excludedLeg) {
  float vertices[3][2];
  uint8_t count = 0;

  for (uint8_t leg = 0; leg < LEGS; ++leg) {
    if (leg == excludedLeg) continue;

    vertices[count][0] = feet[leg][0];
    vertices[count][1] = feet[leg][1];
    ++count;
  }

  float area = 0;

  for (uint8_t i = 0; i < 3; ++i) {
    const uint8_t j = (i + 1) % 3;
    area += vertices[i][0]*vertices[j][1] -
            vertices[j][0]*vertices[i][1];
  }

  const float orientation = area >= 0 ? 1.0F : -1.0F;
  const float px = bodyX + ESTIMATED_COM_FORWARD;
  const float py = bodyY + ESTIMATED_COM_LEFT;

  float margin = 100000.0F;

  for (uint8_t i = 0; i < 3; ++i) {
    const uint8_t j = (i + 1) % 3;

    const float dx = vertices[j][0] - vertices[i][0];
    const float dy = vertices[j][1] - vertices[i][1];
    const float length = sqrtf(dx*dx + dy*dy);

    if (length < 0.001F) return -100000.0F;

    const float distance =
        orientation *
        (dx*(py - vertices[i][1]) -
         dy*(px - vertices[i][0])) / length;

    if (distance < margin) margin = distance;
  }

  return margin;
}

// -----------------------------------------------------------------------------
// One crawl cycle
// -----------------------------------------------------------------------------

bool runCrawlCycle(bool dryRun) {
  for (uint8_t order = 0; order < LEGS; ++order) {
    const uint8_t leg = STEP_ORDER[order];

    if (!dryRun) {
      Serial.println();
      Serial.print("STEP: ");
      Serial.println(LEG_NAMES[leg]);
    }

    const bool rearLeg = leg < 2;

    const float shiftedX =
        progressX + (rearLeg ? BODY_SHIFT_X : -BODY_SHIFT_X);

    const float shiftedY =
        -SIDE[leg] * BODY_SHIFT_Y;

    if (!moveState(
            "SHIFT WEIGHT",
            shiftedX, shiftedY,
            -1, 0, 0, 0,
            SHIFT_MS, dryRun)) return false;

    holdState(500, dryRun);

    if (modelSupportMargin(leg) < MIN_MODEL_SUPPORT_MARGIN) {
      return false;
    }

    const float oldX = feet[leg][0];
    const float oldY = feet[leg][1];

    if (!moveState(
            "LIFT FOOT",
            shiftedX, shiftedY,
            leg, oldX, oldY,
            -STANDING_HEIGHT + FOOT_CLEARANCE,
            LIFT_MS, dryRun)) return false;

    holdState(400, dryRun);

    if (!moveState(
            "SWING FOOT FORWARD",
            shiftedX, shiftedY,
            leg, oldX + STEP_LENGTH, oldY,
            -STANDING_HEIGHT + FOOT_CLEARANCE,
            SWING_MS, dryRun)) return false;

    if (!moveState(
            "LOWER FOOT",
            shiftedX, shiftedY,
            leg, oldX + STEP_LENGTH, oldY,
            -STANDING_HEIGHT,
            LOWER_MS, dryRun)) return false;

    holdState(500, dryRun);

    progressX += STEP_LENGTH / 4.0F;

    if (!moveState(
            "RECENTER BODY",
            progressX, 0,
            -1, 0, 0, 0,
            RECENTER_MS, dryRun)) return false;

    holdState(400, dryRun);
  }

  return true;
}

// -----------------------------------------------------------------------------
// Startup
// -----------------------------------------------------------------------------

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  Serial.begin(115200);

  if (!pwm.begin()) haltRobot("PCA9685 not found.");

  pwm.setOscillatorFrequency(25000000);
  pwm.setPWMFreq(60);
  Wire.setClock(400000);

  for (uint8_t channel = 0; channel < N; ++channel) {
    pwm.setPWM(channel, 0, 4096);
  }

  Wire1.setSDA(17);
  Wire1.setSCL(16);
  Wire1.begin();
  Wire1.setClock(400000);

  if (!mpu.begin(0x68, &Wire1)) haltRobot("MPU6050 not found.");

  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  // Simulate the nominal cycle without moving servos.
  resetGaitState();

  if (!commandCurrentState(true) || !runCrawlCycle(true)) {
    haltRobot("Nominal gait preflight failed.");
  }

  resetGaitState();

  Serial.println("Slow crawl proof of concept.");
  Serial.println("Support chassis. Starting stance in five seconds.");
  delay(5000);

  // Initial physical joint positions are not measured.
  // This first positioning may be abrupt.
  if (!commandCurrentState(false)) {
    haltRobot("Cannot establish starting stance.");
  }

  delay(2000);

  Serial.println("30 seconds to position robot.");

  const uint32_t placementStart = millis();

  while (millis() - placementStart < PLACEMENT_MS) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(500);
    digitalWrite(LED_BUILTIN, LOW);
    delay(500);
  }

  digitalWrite(LED_BUILTIN, HIGH);
  delay(1500);
  calibrateIMU();

  holdState(1500, false);
  digitalWrite(LED_BUILTIN, LOW);

  Serial.println("CRAWL STARTING.");

  if (!runCrawlCycle(false)) {
    haltRobot("Gait command or support-model limit.");
  }

  digitalWrite(LED_BUILTIN, HIGH);
  Serial.println("ONE CYCLE COMPLETE. Holding stance.");
}

void loop() {
  // Continue the small balance assist, but take no further steps.
  holdState(20, false);
}

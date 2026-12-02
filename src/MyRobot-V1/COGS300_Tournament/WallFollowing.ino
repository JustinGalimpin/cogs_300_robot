/* COGS 300 Tournament - WallFollowing.ino
 * Simple reactive left-wall following based on Lab 05.
 * Keep shared motors, sensors and tournament transitions unchanged.
 */
extern float frontDistance, leftDistance;
extern unsigned long lastSensorTime;
extern const int frontTrigPin, frontEchoPin, leftTrigPin, leftEchoPin;
void setMotors(int leftSpeed, int rightSpeed);
void readIRSensors();
float measureDistance(int trigPin, int echoPin);

const float targetWallDistance = 10.0;
const float distanceTolerance = 1.0;
const float Kp = 3.0;
const int maxCorrection = 25;
const float maxWallFollowDistance = 16.0;
const int wallBaseSpeed = 90;
const int wallMinimumDriveSpeed = 60;
const float frontStopDistance = 14.0;
const float frontClearDistance = 18.0;
const float frontEmergencyDistance = 5.0;
const float leftEmergencyDistance = 6.0;
const float frontRecoveryClearance = 10.0;
const float leftRecoveryClearance = 9.0;
const int wallTurnSpeed = 85;
const int outsideLeftSpeed = 55, outsideRightSpeed = 90;
const int wallReverseSpeed = 90;
const int wallSideEscapeSpeed = 75;
const unsigned long wallRecoveryLimit = 700;
const unsigned long wallSensorInterval = 60, wallSonarGap = 30;
// Retain the tournament-specific entrance movement.
const unsigned long wallEntranceTurnTime = 800, wallEntranceSettleTime = 100;
const int wallEntranceTurnSpeed = 85;
const float wallEntranceClearance = 35.0;
const int wallEntranceReverseSpeed = 90;
const unsigned long wallEntranceReverseStep = 100;
const unsigned long wallEntranceReverseLimit = 800;

bool wallTurningRight = false, wallReversing = false;
float wallRawFront = -1, wallRawLeft = -1;
float wallPreviousFront = -1, wallPreviousLeft = -1;
enum WallRecovery { RECOVERY_NONE, RECOVERY_FRONT, RECOVERY_LEFT };
WallRecovery wallRecovery = RECOVERY_NONE;
unsigned long wallRecoveryStart = 0;
bool wallRecoveryLimited = false;

// Backup watchdog: only intervene when nearby readings stop changing.
const unsigned long wallStallTime = 1500;
const float wallStallTolerance = 1.5;
const float wallStallFrontRange = 25.0;
const float wallStallLeftRange = 8.0;
const int wallBackupSpeed = 100;
const unsigned long wallBackupTime = 300;
const int wallBackupTurnSpeed = 85;
const unsigned long wallBackupTurnTime = 100;
const unsigned long wallBackupTurnIncrement = 60;
const int wallBackupMaxAttempts = 3;
const unsigned long wallBackupResetTime = 4000;
bool wallStallTracking = false, wallBackupLocked = false;
unsigned long wallStallStart = 0, wallBackupStart = 0, wallProgressStart = 0;
float wallStallFront = -1, wallStallLeft = -1;
int wallBackupPhase = 0, wallBackupAttempts = 0;
bool wallProgressTracking = false;


// ==========================================
// TOURNAMENT MAZE EXIT DETECTION
// ==========================================
// Exit tape is mandatory. Never transition on open sonar readings alone.
extern bool leftOnLine, centerOnLine, rightOnLine;
const float mazeExitFrontDistance = 50.0;
const unsigned long mazeExitMinimumStageTime = 5000;
const unsigned long mazeEntranceTapeClearTime = 1500;
const unsigned long mazeExitConfirmationTime = 50;
const unsigned long mazeExitIRInterval = 10;
const unsigned long mazeExitCrossClearTime = 100;
const unsigned long mazeExitCrossTimeout = 2000;
// Extra forward travel after the tape has been cleared.
const unsigned long mazeExitEntryAdvanceTime = 400;
const unsigned long mazeExitFrontMaxAge = 350;
const int mazeExitMinimumTapeReadings = 3;
const int mazeExitCrossSpeed = 80;
const bool mazeExitAllowNoEcho = true;
bool mazeWallSeen = false, mazeExitArmed = false;
bool mazeExitPending = false, mazeExitReady = false;
bool mazeDarkTracking = false, mazeCrossing = false;
bool mazeCrossDark = false, mazeFrontFresh = false;
unsigned long mazeStageStart, mazeDarkStart, mazeExitStart;
unsigned long mazeLastIR, mazeLastFront, mazeCrossStart, mazeCrossDarkStart;
int mazeTapeReadings = 0;

void resetMazeExitWindow() {
  mazeExitPending = false;
  mazeTapeReadings = 0;
  mazeCrossing = false;
  mazeCrossDark = false;
}

bool mazeExitOpenReading(float distance, float threshold) {
  return distance >= threshold || (mazeExitAllowNoEcho && distance < 0);
}

// Fresh sonar evidence is recorded only after a normal navigation cycle.
void updateMazeExit(bool wasTurningOrReversing) {
  if (wallRawLeft > 0 &&
      wallRawLeft <= maxWallFollowDistance) mazeWallSeen = true;
  mazeLastFront = millis();
  mazeFrontFresh = !wasTurningOrReversing && !wallTurningRight &&
      !wallReversing && mazeExitOpenReading(wallRawFront, mazeExitFrontDistance) &&
      mazeExitOpenReading(frontDistance, mazeExitFrontDistance);
}

// Poll IR independently of the slower sonar cycle, including its inter-ping gap.
// Return true when exit confirmation/crossing owns the motors.
bool serviceMazeExit() {
  if (mazeExitReady) return true;
  unsigned long now = millis();
  if (now - mazeLastIR < mazeExitIRInterval) return mazeExitPending || mazeCrossing;
  mazeLastIR = now;
  readIRSensors();
  bool tape = leftOnLine || centerOnLine || rightOnLine;
  if (!mazeExitArmed) {
    if (tape) mazeDarkTracking = false;
    else if (!mazeDarkTracking) { mazeDarkTracking = true; mazeDarkStart = now; }
    if (mazeWallSeen && mazeDarkTracking && !wallTurningRight && !wallReversing &&
        now - mazeStageStart >= mazeExitMinimumStageTime &&
        now - mazeDarkStart >= mazeEntranceTapeClearTime) {
      mazeExitArmed = true;
      Serial.println(F("Maze exit detection armed"));
    }
    return false;
  }
  if (wallTurningRight || wallReversing) { resetMazeExitWindow(); return false; }
  if (mazeCrossing) {
    // Refresh front sonar while crossing; abort on a nearby obstacle.
    if (now - mazeLastFront >= 70) {
      float d = measureDistance(frontTrigPin, frontEchoPin);
      mazeLastFront = millis();
      // During entry, stop advancing if a nearby obstacle appears.
      if (!(d >= 20.0f || (mazeExitAllowNoEcho && d < 0))) {
        setMotors(0, 0); resetMazeExitWindow(); mazeFrontFresh = false; return false;
      }
    }
    if (!tape) {
      if (!mazeCrossDark) {
        mazeCrossDark = true; mazeCrossDarkStart = now;
        Serial.println(F("Exit tape cleared: advancing into arena"));
      }
      if (now - mazeCrossDarkStart >= mazeExitCrossClearTime + mazeExitEntryAdvanceTime) {
        setMotors(0, 0); mazeExitReady = true;
        Serial.println(F("Maze exit confirmed")); return true;
      }
    } else mazeCrossDark = false;
    if (now - mazeCrossStart >= mazeExitCrossTimeout) {
      setMotors(0, 0); resetMazeExitWindow(); mazeFrontFresh = false;
      Serial.println(F("Exit crossing timeout: resuming wall following")); return false;
    }
    setMotors(mazeExitCrossSpeed, mazeExitCrossSpeed); return true;
  }
  if (!tape || !mazeFrontFresh || now - mazeLastFront > mazeExitFrontMaxAge) {
    resetMazeExitWindow(); return false;
  }
  if (!mazeExitPending) {
    mazeExitPending = true; mazeExitStart = now; mazeTapeReadings = 0;
    Serial.println(F("Possible maze exit: confirming tape"));
  }
  setMotors(0, 0);
  ++mazeTapeReadings;
  if (now - mazeExitStart >= mazeExitConfirmationTime &&
      mazeTapeReadings >= mazeExitMinimumTapeReadings) {
    // Verify the front again while stationary before crossing.
    float d = measureDistance(frontTrigPin, frontEchoPin);
    mazeLastFront = millis();
    if (!mazeExitOpenReading(d, mazeExitFrontDistance)) {
      resetMazeExitWindow(); mazeFrontFresh = false; return false;
    }
    mazeCrossing = true; mazeExitPending = false; mazeCrossDark = false;
    mazeCrossStart = millis();
    setMotors(mazeExitCrossSpeed, mazeExitCrossSpeed);
    Serial.println(F("Exit tape confirmed: crossing"));
  }
  return true;
}

bool mazeExitConfirmed() { return mazeExitReady; }

void initializeWallFollowing() {
  mazeWallSeen = false;
  mazeExitArmed = mazeExitReady = mazeDarkTracking = mazeFrontFresh = false;
  mazeLastIR = millis() - mazeExitIRInterval;
  wallTurningRight = wallReversing = false;
  wallRecovery = RECOVERY_NONE;
  wallPreviousFront = wallPreviousLeft = -1;
  wallRecoveryLimited = false;
  wallStallTracking = wallBackupLocked = wallProgressTracking = false;
  wallBackupPhase = wallBackupAttempts = 0;
  resetMazeExitWindow();
  setMotors(0,0);
  // Check clearance while stationary. Reverse in short bursts only if needed.
  // Limit total reverse motion because there is no rear sensor.
  delay(wallEntranceSettleTime);
  float entranceFront = measureDistance(frontTrigPin, frontEchoPin);
  unsigned long reverseMotion = 0;
  while (entranceFront > 0 && entranceFront < wallEntranceClearance &&
         reverseMotion < wallEntranceReverseLimit) {
    Serial.print(F("Entrance: backing up, front cm: "));
    Serial.println(entranceFront);
    setMotors(-wallEntranceReverseSpeed, -wallEntranceReverseSpeed);
    delay(wallEntranceReverseStep);
    reverseMotion += wallEntranceReverseStep;
    setMotors(0,0);
    delay(wallEntranceSettleTime);
    entranceFront = measureDistance(frontTrigPin, frontEchoPin);
  }
  // If clearance cannot be confirmed, skip the blind timed turn.
  // Normal navigation will reassess the front and handle recovery.
  bool entranceClear = entranceFront >= wallEntranceClearance;
  if (!entranceClear) Serial.println(F("Entrance clearance unconfirmed: using reactive navigation"));
  else Serial.println(F("Entrance clearance confirmed"));
  // Preserve the existing one-time entrance turn when clearance is confirmed.
  if (entranceClear && wallEntranceTurnTime > 0) {
    setMotors(wallEntranceTurnSpeed, -wallEntranceTurnSpeed);
    delay(wallEntranceTurnTime);
    setMotors(0,0);
    delay(wallEntranceSettleTime);
  }
  mazeStageStart = millis();
  lastSensorTime = millis() - wallSensorInterval;
}
// P-controller: too far from the left wall -> steer left; too close -> right.
void driveAlongWall() {
  float error = leftDistance - targetWallDistance;
  if (abs(error) <= distanceTolerance) error = 0;
  int correction = constrain((int)(Kp * error), -maxCorrection, maxCorrection);
  setMotors(max(wallMinimumDriveSpeed, wallBaseSpeed - correction),
            max(wallMinimumDriveSpeed, wallBaseSpeed + correction));
}

void updateWallNavigation() {
  // A missing echo after a close reading is treated as possibly point blank.
  // Remember the last valid measurement across missing echoes.
  bool frontClose = frontDistance >= 0 ? frontDistance <= frontEmergencyDistance :
      (wallPreviousFront >= 0 && wallPreviousFront <= frontRecoveryClearance);
  bool leftClose = leftDistance >= 0 ? leftDistance <= leftEmergencyDistance :
      (wallPreviousLeft >= 0 && wallPreviousLeft <= leftRecoveryClearance);
  if (frontDistance >= 0) wallPreviousFront = frontDistance;
  if (leftDistance >= 0) wallPreviousLeft = leftDistance;

  // Once recovery begins, continue until a valid safe reading is obtained.
  // A front emergency always overrides side recovery.
  WallRecovery wanted = wallRecovery;
  if (frontClose) wanted = RECOVERY_FRONT;
  else if (wanted == RECOVERY_FRONT && frontDistance >= frontRecoveryClearance)
    wanted = RECOVERY_NONE;
  if (wanted == RECOVERY_LEFT && leftDistance >= leftRecoveryClearance)
    wanted = RECOVERY_NONE;
  if (wanted == RECOVERY_NONE && leftClose) wanted = RECOVERY_LEFT;
  if (wanted != wallRecovery) {
    wallRecovery = wanted;
    wallRecoveryStart = millis();
    wallRecoveryLimited = false;
  }
  wallReversing = wallRecovery != RECOVERY_NONE;
  if (wallReversing) {
    wallTurningRight = false;
    mazeFrontFresh = false;
    resetMazeExitWindow();
    // No rear sensor: stop rather than reverse indefinitely on an invalid echo.
    if (millis() - wallRecoveryStart >= wallRecoveryLimit) wallRecoveryLimited = true;
    if (wallRecoveryLimited) {
      setMotors(0, 0);
      Serial.println(F("Recovery limit: waiting for valid clearance"));
    } else if (wallRecovery == RECOVERY_FRONT) {
      setMotors(-wallReverseSpeed, -wallReverseSpeed);
      Serial.println(F("Front too close: reversing"));
    } else {
      // Differential drive cannot move sideways. Turn away from the left wall
      // using only the left wheel, rather than reversing along the wall.
      setMotors(wallSideEscapeSpeed, 0);
      Serial.println(F("Left too close: steering right"));
    }
    return;
  }

  // Inside corner: turn right until the front clears.
  if ((frontDistance >= 0 && frontDistance <= frontStopDistance) ||
      (wallTurningRight && frontDistance >= 0 && frontDistance < frontClearDistance)) {
    wallTurningRight = true;
    mazeFrontFresh = false;
    resetMazeExitWindow();
    setMotors(wallTurnSpeed, -wallTurnSpeed);
    Serial.println(F("Front wall: turning right"));
    return;
  }
  wallTurningRight = false;

  // Outside corner: curve left immediately. A single valid side reading
  // restores proportional wall following, with no timed turn to finish.
  if (leftDistance <= 0 || leftDistance > maxWallFollowDistance) {
    setMotors(outsideLeftSpeed, outsideRightSpeed);
    Serial.println(F("Left wall lost: curving left"));
  } else {
    driveAlongWall();
    Serial.println(F("Following left wall"));
  }
}

// Compare readings to an anchor, not just the immediately previous sample.
// A stable side distance alone during straight travel is not a stall.
bool wallStallDetected() {
  bool near = (frontDistance >= 0 && frontDistance <= wallStallFrontRange) ||
              (leftDistance >= 0 && leftDistance <= wallStallLeftRange);
  bool changed = (frontDistance >= 0) != (wallStallFront >= 0) ||
                 (leftDistance >= 0) != (wallStallLeft >= 0) ||
                 (frontDistance >= 0 && abs(frontDistance-wallStallFront)>wallStallTolerance) ||
                 (leftDistance >= 0 && abs(leftDistance-wallStallLeft)>wallStallTolerance);
  if (!near) { wallStallTracking = false; return false; }
  if (!wallStallTracking || changed) {
    wallStallTracking = true;
    wallStallStart = millis();
    wallStallFront = frontDistance;
    wallStallLeft = leftDistance;
  }
  return millis()-wallStallStart >= wallStallTime;
}

void beginWallBackup() {
  wallStallTracking = wallProgressTracking = false;
  wallTurningRight = false;
  wallReversing = true;
  wallRecovery = RECOVERY_NONE;
  wallRecoveryLimited = false;
  mazeFrontFresh = false;
  resetMazeExitWindow();
  if (wallBackupAttempts >= wallBackupMaxAttempts) {
    wallBackupLocked = true;
    setMotors(0,0);
    Serial.println(F("Backup limit reached: reposition robot and reset"));
    return;
  }
  ++wallBackupAttempts;
  wallBackupPhase = 1;
  wallBackupStart = millis();
  setMotors(-wallBackupSpeed,-wallBackupSpeed);
  Serial.println(F("Stall backup: reversing"));
}

// Nonblocking, bounded backup; normal navigation resumes after fresh readings.
bool serviceWallBackup() {
  if (wallBackupLocked) { setMotors(0,0); return true; }
  if (wallBackupPhase == 0) return false;
  unsigned long elapsed = millis()-wallBackupStart;
  if (wallBackupPhase == 1 && elapsed >= wallBackupTime) {
    wallBackupPhase = 2;
    wallBackupStart = millis();
    setMotors(wallBackupTurnSpeed,-wallBackupTurnSpeed);
    Serial.println(F("Stall backup: turning right"));
  } else if (wallBackupPhase == 2 && elapsed >= wallBackupTurnTime +
             (wallBackupAttempts-1)*wallBackupTurnIncrement) {
    setMotors(0,0);
    wallBackupPhase = 0;
    wallReversing = false;
    lastSensorTime = millis()-wallSensorInterval;
    Serial.println(F("Stall backup complete: reassessing"));
  }
  return true;
}

void runWallFollowingCycle() {
  if (serviceWallBackup()) return;
  // Enforce the blind-motion limit even between sonar updates.
  if (wallReversing && millis() - wallRecoveryStart >= wallRecoveryLimit) {
    setMotors(0, 0);
    wallRecoveryLimited = true;
  }
  if (serviceMazeExit()) { wallStallTracking = wallProgressTracking = false; return; }
  if (millis() - lastSensorTime < wallSensorInterval) return;
  bool wasTurningOrReversing = wallTurningRight || wallReversing;
  wallRawFront = measureDistance(frontTrigPin, frontEchoPin);
  if (!mazeExitOpenReading(wallRawFront, mazeExitFrontDistance) ||
      (wallRawFront < 0 && wallPreviousFront >= 0 && wallPreviousFront <= frontRecoveryClearance))
    mazeFrontFresh = false;
  unsigned long gap = millis();
  while (millis() - gap < wallSonarGap) {
    if (serviceMazeExit()) { wallStallTracking = wallProgressTracking = false; return; }
    delay(1);
  }
  wallRawLeft = measureDistance(leftTrigPin, leftEchoPin);
  frontDistance = wallRawFront;
  leftDistance = wallRawLeft;
  // Do not allow an ambiguous close-range echo loss to authorize exit crossing.
  bool ambiguousFront = frontDistance < 0 && wallPreviousFront >= 0 &&
                        wallPreviousFront <= frontRecoveryClearance;
  bool ambiguousLeft = leftDistance < 0 && wallPreviousLeft >= 0 &&
                       wallPreviousLeft <= leftRecoveryClearance;
  bool tooClose = ambiguousFront || ambiguousLeft ||
      (frontDistance >= 0 && frontDistance <= frontEmergencyDistance) ||
      (leftDistance >= 0 && leftDistance <= leftEmergencyDistance);
  updateMazeExit(wasTurningOrReversing || tooClose);
  if (!tooClose && serviceMazeExit()) {
    wallStallTracking = wallProgressTracking = false;
    return;
  }
  updateWallNavigation();
  // Existing clearance recovery gets first priority. If it times out,
  // try the bounded backup instead of waiting indefinitely.
  if (wallRecoveryLimited || (!wallReversing && wallStallDetected())) {
    beginWallBackup();
  } else if (wallReversing) {
    wallStallTracking = wallProgressTracking = false;
  } else if (!wallTurningRight && leftDistance > wallStallLeftRange &&
             leftDistance <= maxWallFollowDistance &&
             (frontDistance >= wallStallFrontRange || frontDistance < 0)) {
    // Reset attempts after sustained normal wall following (not odometry).
    if (!wallProgressTracking) {
      wallProgressTracking = true;
      wallProgressStart = millis();
    }
    if (millis()-wallProgressStart >= wallBackupResetTime) wallBackupAttempts = 0;
  } else wallProgressTracking = false;
  Serial.print(F("Front: ")); Serial.print(frontDistance);
  Serial.print(F(" | Left: ")); Serial.println(leftDistance);
  lastSensorTime = millis();
}

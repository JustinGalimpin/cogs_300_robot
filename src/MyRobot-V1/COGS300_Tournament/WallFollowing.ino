/* COGS 300 Tournament - WallFollowing.ino
 * Reactive left-wall following. No route counting; short stuck recovery.
 * Front obstacle takes priority; otherwise follow or seek the left wall.
 */
const float targetWallDistance = 11.5;
const float distanceTolerance = 1.0;
const float Kp = 3.0;
const int maxCorrection = 25;
const float maxWallFollowDistance = 16.0;
// wallBaseSpeed = 95
const int wallBaseSpeed = 65;
// Minimum positive PWM during normal steering; tune for motor stalling.
const int wallMinimumDriveSpeed = 60;
// const float frontStopDistance = 15.0;
// const float frontStopDistance = 20.0;
const float frontStopDistance = 12.0;
const float frontClearDistance = 20.0;
const float frontEmergencyDistance = 5.0;
// const int wallTurnSpeed = 85;
const int wallTurnSpeed = 85;
const int requiredFrontBlockedReadings = 2;
const int requiredClearReadings = 2;
// Time from first missing left echo before confirming an outside turn.
const unsigned long wallLostConfirmationTime = 30;
bool wallLostPending = false;
unsigned long wallLostStart = 0;
const int requiredReacquireReadings = 2;
// const int outsideLeftSpeed = 55, outsideRightSpeed = 80;
const int outsideLeftSpeed = 55, outsideRightSpeed = 85;
const unsigned long wallSensorInterval = 60, wallSonarGap = 20;
const unsigned long wallEntranceTurnTime = 800, wallEntranceSettleTime = 100;
const int wallEntranceTurnSpeed = 85;
// Entrance-only clearance preparation (before the initial right turn).
const float wallEntranceClearance = 35.0;
const int wallEntranceReverseSpeed = 90;
const unsigned long wallEntranceReverseStep = 100;
const unsigned long wallEntranceReverseLimit = 1000;
const int wallReverseSpeed = 120;
const unsigned long wallReverseDuration = 450;
// Detect nearly unchanged nearby sonar readings while motors are commanded.
const unsigned long wallStuckTime = 1500;
const float wallStuckTolerance = 2.5;
// Persistent close clearance or prolonged turning also triggers recovery.
const float wallStuckSideRange = 7.0;
const unsigned long wallCloseStuckTime = 1800;
const unsigned long wallSearchStuckTime = 3500;
bool wallCloseTracking = false, wallSearchTracking = false;
unsigned long wallCloseStart = 0, wallSearchStart = 0;
const float wallStuckFrontRange = 35.0;
const int wallRecoveryTurnSpeed = 85;
const unsigned long wallRecoveryTurnTime = 180;
const unsigned long wallRecoveryTurnIncrement = 80;
const unsigned long wallRecoveryTurnMaximum = 500;
const unsigned long wallRecoveryResetTime = 5000;
unsigned long wallNextRecoveryTurn = wallRecoveryTurnTime;
unsigned long wallActiveRecoveryTurn = wallRecoveryTurnTime;
unsigned long wallRecoveryProgressStart = 0;
bool wallRecoveryProgressTracking = false;
const unsigned long wallRecoverySettleTime = 60;
enum WallLabState { WALL_FOLLOW, WALL_RIGHT, WALL_OUTSIDE_LEFT, WALL_REVERSE,
                    WALL_RECOVERY_RIGHT, WALL_RECOVERY_SETTLE };
WallLabState wallState = WALL_FOLLOW;
bool wallTurningRight = false, wallReversing = false;
float wallRawFront = -1, wallRawLeft = -1;
unsigned long wallStateStart = 0;
int wallBlockedCount = 0;
int wallClearCount = 0, wallFoundCount = 0;
void wallSetState(WallLabState state);
bool wallMotionCommanded = false, wallStuckTracking = false;
unsigned long wallStuckStart = 0;
float wallStuckFront = -1, wallStuckLeft = -1;

void wallDrive(int left, int right) {
  // Reset escalation only after sustained normal forward commands,
  // not during a turn, pause, or the recovery itself.
  if (wallState == WALL_FOLLOW && left > 0 && right > 0 &&
      leftDistance > 0 && leftDistance <= maxWallFollowDistance &&
      (frontDistance < 0 || frontDistance >= frontClearDistance)) {
    if (!wallRecoveryProgressTracking) {
      wallRecoveryProgressTracking = true;
      wallRecoveryProgressStart = millis();
    }
    if (millis()-wallRecoveryProgressStart >= wallRecoveryResetTime &&
        wallNextRecoveryTurn != wallRecoveryTurnTime) {
      wallNextRecoveryTurn = wallRecoveryTurnTime;
      Serial.println(F("Recovery escalation reset"));
    }
  } else wallRecoveryProgressTracking = false;
  wallMotionCommanded = left != 0 || right != 0;
  if (!wallMotionCommanded) wallStuckTracking = false;
  setMotors(left, right);
}

bool wallStuckDetected() {
  // A persistent close obstacle matters even if the other sonar has no echo.
  bool frontClose = frontDistance > 0 && frontDistance <= frontStopDistance;
  bool sideClose = leftDistance > 0 && leftDistance <= wallStuckSideRange;
  if (frontClose || sideClose) {
    if (!wallCloseTracking) { wallCloseTracking = true; wallCloseStart = millis(); }
    if (millis()-wallCloseStart >= wallCloseStuckTime) {
      Serial.println(F("Recovery trigger: persistent close obstacle"));
      return true;
    }
  } else wallCloseTracking = false;

  // Bound prolonged corner searches, including pauses to confirm echoes.
  if (wallState == WALL_RIGHT || wallState == WALL_OUTSIDE_LEFT) {
    if (!wallSearchTracking) { wallSearchTracking = true; wallSearchStart = millis(); }
    if (millis()-wallSearchStart >= wallSearchStuckTime) {
      Serial.println(F("Recovery trigger: prolonged turn/search"));
      return true;
    }
  } else wallSearchTracking = false;

  // Compare available echoes, allowing a missing echo on either sensor.
  bool frontValid = frontDistance > 0;
  bool leftValid = leftDistance > 0;
  bool nearby = (frontValid && frontDistance <= wallStuckFrontRange) || sideClose;
  if (!wallMotionCommanded || !nearby) {
    wallStuckTracking = false;
    return false;
  }
  bool changed = (frontValid != (wallStuckFront > 0)) ||
                 (leftValid != (wallStuckLeft > 0)) ||
                 (frontValid && abs(frontDistance-wallStuckFront)>wallStuckTolerance) ||
                 (leftValid && abs(leftDistance-wallStuckLeft)>wallStuckTolerance);
  if (!wallStuckTracking || changed) {
    wallStuckTracking = true;
    wallStuckStart = millis();
    wallStuckFront = frontDistance;
    wallStuckLeft = leftDistance;
  }
  return millis()-wallStuckStart >= wallStuckTime;
}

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

void wallSetState(WallLabState state) {
  wallState = state;
  wallRecoveryProgressTracking = false;
  wallTurningRight = state == WALL_RIGHT;
  wallReversing = state == WALL_REVERSE || state == WALL_RECOVERY_RIGHT ||
                  state == WALL_RECOVERY_SETTLE;
  wallStuckTracking = false;
  wallMotionCommanded = false;
  wallStateStart = millis();
  wallBlockedCount = wallClearCount = wallFoundCount = 0;
  wallLostPending = false;
  mazeFrontFresh = false;
  resetMazeExitWindow();
}
void initializeWallFollowing() {
  wallCloseTracking = wallSearchTracking = false;
  wallNextRecoveryTurn = wallActiveRecoveryTurn = wallRecoveryTurnTime;
  wallRecoveryProgressTracking = false;
  mazeWallSeen = false;
  mazeExitArmed = mazeExitReady = mazeDarkTracking = mazeFrontFresh = false;
  mazeLastIR = millis() - mazeExitIRInterval;
  wallSetState(WALL_FOLLOW);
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
void beginWallReverse() {
  wallCloseTracking = wallSearchTracking = false;
  // Keep the next attempt stronger until normal navigation resumes.
  wallActiveRecoveryTurn = wallNextRecoveryTurn;
  wallNextRecoveryTurn += wallRecoveryTurnIncrement;
  if (wallNextRecoveryTurn > wallRecoveryTurnMaximum)
    wallNextRecoveryTurn = wallRecoveryTurnMaximum;
  wallSetState(WALL_REVERSE);
  setMotors(-wallReverseSpeed,-wallReverseSpeed);
  Serial.println(F("Emergency reverse"));
  Serial.print(F("Recovery right turn ms: "));
  Serial.println(wallActiveRecoveryTurn);
}
void beginWallRight() {
  wallSetState(WALL_RIGHT);
  wallDrive(wallTurnSpeed,-wallTurnSpeed);
  Serial.println(F("Front wall: turning right"));
}
// Apply proportional steering immediately, including after a confirmed turn.
void driveAlongWall() {
  float error = leftDistance-targetWallDistance;
  if (abs(error)<=distanceTolerance) error=0;
  int correction=constrain((int)(Kp*error),-maxCorrection,maxCorrection);
  int left = wallBaseSpeed-correction;
  int right = wallBaseSpeed+correction;
  if (left < wallMinimumDriveSpeed) left = wallMinimumDriveSpeed;
  if (right < wallMinimumDriveSpeed) right = wallMinimumDriveSpeed;
  wallDrive(left,right);
}

void updateWallNavigation() {
  bool leftPresent = leftDistance > 0 && leftDistance <= maxWallFollowDistance;
  // Front obstacles override all normal steering and left searches.
  if (frontDistance >= 0 && frontDistance <= frontEmergencyDistance) {
    beginWallReverse(); return;
  }
  if (!wallTurningRight && frontDistance >= 0 && frontDistance <= frontStopDistance) {
    wallLostPending = false;
    // Pause on the first close reading; turn only if confirmed.
    wallDrive(0,0);
    if (++wallBlockedCount >= requiredFrontBlockedReadings) {
      beginWallRight();
    } else {
      Serial.println(F("Possible front wall: confirming"));
    }
    return;
  }
  wallBlockedCount = 0;
  if (wallTurningRight) {
    if (frontDistance < 0 || frontDistance >= frontClearDistance) {
      // Stop rotating on the first clear reading. Creep only with a valid
      // clear echo; a missing echo alone does not justify forward creep.
      if (++wallClearCount >= requiredClearReadings) {
        wallSetState(WALL_FOLLOW);
        Serial.println(F("Right turn complete"));
        if (frontDistance >= frontClearDistance) {
          if (leftPresent) driveAlongWall();
          else wallDrive(wallMinimumDriveSpeed,wallMinimumDriveSpeed);
        } else wallDrive(0,0);
        return;
      }
      if (frontDistance >= frontClearDistance)
        wallDrive(wallMinimumDriveSpeed,wallMinimumDriveSpeed);
      else wallDrive(0,0);
    } else {
      wallClearCount = 0;
      wallDrive(wallTurnSpeed,-wallTurnSpeed);
    }
    return;
  }
  if (wallState == WALL_OUTSIDE_LEFT) {
    if (leftPresent) {
      // Stop curving left, but keep moving while confirming the side wall.
      if (++wallFoundCount >= requiredReacquireReadings) {
        wallSetState(WALL_FOLLOW);
        Serial.println(F("Left wall reacquired"));
        driveAlongWall();
      } else if (frontDistance > frontStopDistance) {
        wallDrive(wallMinimumDriveSpeed,wallMinimumDriveSpeed);
      } else wallDrive(0,0);
    } else {
      wallFoundCount = 0;
      wallDrive(outsideLeftSpeed,outsideRightSpeed);
    }
    return;
  }
  if (!leftPresent) {
    // Keep moving slowly until a fresh reading confirms the missing wall.
    if (!wallLostPending) {
      wallLostPending = true;
      wallLostStart = millis();
    }
    if (millis()-wallLostStart >= wallLostConfirmationTime) {
      wallSetState(WALL_OUTSIDE_LEFT);
      wallDrive(outsideLeftSpeed,outsideRightSpeed);
      Serial.println(F("Left wall lost: curving left"));
    } else {
      wallDrive(wallMinimumDriveSpeed,wallMinimumDriveSpeed);
    }
    return;
  }
  wallLostPending = false;
  driveAlongWall();
}
void runWallFollowingCycle() {
  // Recovery owns the motors; exit detection cannot interrupt it.
  if (wallState == WALL_REVERSE) {
    if (millis()-wallStateStart < wallReverseDuration) return;
    setMotors(0,0);
    wallSetState(WALL_RECOVERY_RIGHT);
    setMotors(wallRecoveryTurnSpeed,-wallRecoveryTurnSpeed);
    Serial.println(F("Recovery: brief right rotation"));
    return;
  }
  if (wallState == WALL_RECOVERY_RIGHT) {
    if (millis()-wallStateStart < wallActiveRecoveryTurn) return;
    setMotors(0,0);
    wallSetState(WALL_RECOVERY_SETTLE);
    return;
  }
  if (wallState == WALL_RECOVERY_SETTLE) {
    if (millis()-wallStateStart < wallRecoverySettleTime) return;
    wallSetState(WALL_FOLLOW);
    lastSensorTime=millis()-wallSensorInterval;
    Serial.println(F("Recovery complete: reassessing walls"));
  }
  if (serviceMazeExit()) { wallLostPending=false; wallStuckTracking=false; wallMotionCommanded=false; wallRecoveryProgressTracking=false; wallCloseTracking=false; wallSearchTracking=false; return; }
  // While confirming a lost wall, schedule a fresh full sonar cycle sooner.
  // Keep the inter-sonar gap and front-obstacle priority unchanged.
  unsigned long sampleInterval = wallSensorInterval;
  if (wallLostPending && wallLostConfirmationTime < sampleInterval)
    sampleInterval = wallLostConfirmationTime;
  if (millis()-lastSensorTime < sampleInterval) return;
  bool wasTurningOrReversing=wallTurningRight||wallReversing;
  wallRawFront=measureDistance(frontTrigPin,frontEchoPin);
  if (!mazeExitOpenReading(wallRawFront, mazeExitFrontDistance)) mazeFrontFresh=false;
  unsigned long gap=millis();
  while (millis()-gap<wallSonarGap) {
    if (serviceMazeExit()) { wallLostPending=false; wallStuckTracking=false; wallMotionCommanded=false; wallRecoveryProgressTracking=false; wallCloseTracking=false; wallSearchTracking=false; return; }
    delay(1);
  }
  wallRawLeft=measureDistance(leftTrigPin,leftEchoPin);
  frontDistance=wallRawFront; leftDistance=wallRawLeft;
  // Check exit before a missing side wall initiates an outside turn.
  updateMazeExit(wasTurningOrReversing);
  if (serviceMazeExit()) { wallLostPending=false; wallStuckTracking=false; wallMotionCommanded=false; wallRecoveryProgressTracking=false; wallCloseTracking=false; wallSearchTracking=false; return; }
  if (wallStuckDetected()) {
    Serial.println(F("Stuck: initiating recovery"));
    beginWallReverse();
  } else {
    updateWallNavigation();
  }
  if (wallTurningRight||wallReversing) mazeFrontFresh=false;
  Serial.print(F("Front: ")); Serial.print(frontDistance);
  Serial.print(F(" | Left: ")); Serial.print(leftDistance);
  Serial.print(F(" | State: "));
  switch(wallState) {
    case WALL_FOLLOW: Serial.println(F("FOLLOW_WALL")); break;
    case WALL_RIGHT: Serial.println(F("TURN_RIGHT")); break;
    case WALL_OUTSIDE_LEFT: Serial.println(F("TURN_LEFT_OUTSIDE")); break;
    case WALL_REVERSE: Serial.println(F("REVERSE")); break;
    case WALL_RECOVERY_RIGHT: Serial.println(F("RECOVERY_RIGHT")); break;
    case WALL_RECOVERY_SETTLE: Serial.println(F("RECOVERY_SETTLE")); break;
  }
  lastSensorTime=millis();
}

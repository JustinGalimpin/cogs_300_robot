/* COGS 300 - Lab 07 line following, tournament integration.
 * Original steering and recovery preserved.
 * Shared Motors.ino and Sensors.ino provide hardware functions.
 */
extern bool leftOnLine, centerOnLine, rightOnLine;
void setMotors(int leftSpeed, int rightSpeed);
void readIRSensors();

// ==========================================
// MOTOR SPEED CONFIGURATION
// ==========================================

// Normal forward speed.
// Preserved from our working Lab 7 code.
// const int lineBaseSpeed = 100;
const int lineBaseSpeed = 100;

// Strong steering correction.
//
// Previously:
// lineTurnSpeed = 85
// lineSlowSpeed = 50
//
// Increasing the difference between wheel
// speeds allows the robot to turn more sharply.
const int lineTurnSpeed = 85;
const int lineSlowSpeed = 50;

// Gentle steering correction.
//
// Previously:
// lineSlightFastSpeed = 90
// lineSlightSlowSpeed = 80
//
// These values provide a moderate correction
// when the center and one side sensor detect
// the white tape simultaneously.
const int lineSlightFastSpeed = 90;
const int lineSlightSlowSpeed = 80;

// Rotation speed during line recovery.
// Preserved from our previous implementation.
// 75
const int lineSearchSpeed = 75;

// ==========================================
// LINE RECOVERY CONFIGURATION
// ==========================================

// Track the last known direction of the tape.
//
// -1 = Tape last detected toward the left
//  0 = No known direction
//  1 = Tape last detected toward the right
int lastDirection = 0;

// Track whether the robot has lost the tape.
bool lineLost = false;

// ==========================================
// LINE RECOVERY
// ==========================================

/*
 * Called when all three IR sensors
 * lose the white tape.
 *
 * Previously, the robot continued moving
 * forward for 100 milliseconds before
 * attempting recovery.
 *
 * This could cause the robot to overshoot
 * sharp corners.
 *
 * NEW BEHAVIOUR:
 * Immediately rotate toward the last
 * known direction of the tape.
 */

void recoverLine() {

  // Record that the tape has been lost.
  if (!lineLost) {
    lineLost = true;
    Serial.println("Line lost! Searching...");
  }

  // CASE 1: Tape was last detected
  // toward the left.
  if (lastDirection == -1) {

    // Rotate in place toward the left.
    setMotors(-lineSearchSpeed, lineSearchSpeed);
  }

  // CASE 2: Tape was last detected
  // toward the right.
  else if (lastDirection == 1) {

    // Rotate in place toward the right.
    setMotors(lineSearchSpeed, -lineSearchSpeed);
  }

  // CASE 3: No previous direction
  // has been established.
  else {

    // Stop rather than searching blindly.
    setMotors(0, 0);
  }
}

// ==========================================
// LINE-FOLLOWING CONTROLLER
// ==========================================

/*
 * Uses the three IR sensors to determine
 * how the robot should move.
 *
 * Sensor patterns:
 *
 * L C R
 * -----
 * 0 1 0 = Forward
 * 1 0 0 = Strong left
 * 0 0 1 = Strong right
 * 1 1 0 = Slight left
 * 0 1 1 = Slight right
 * 1 1 1 = Forward
 * 1 0 1 = Stop (ambiguous)
 * 0 0 0 = Recover lost line
 *
 * 1 indicates white tape detected.
 */

void updateLineFollowing() {

  // Read the latest IR sensor values.
  readIRSensors();

  // ======================================
  // CASE 1: NO WHITE TAPE DETECTED
  // ======================================

  if (!leftOnLine &&
      !centerOnLine &&
      !rightOnLine) {

    // Immediately attempt recovery.
    recoverLine();
    return;
  }

  // At least one sensor detects tape.
  // Reset the line-loss state.
  lineLost = false;

  // ======================================
  // CASE 2: CENTER SENSOR ONLY
  // ======================================

  if (!leftOnLine &&
      centerOnLine &&
      !rightOnLine) {

    // Robot is centered over the tape.
    setMotors(lineBaseSpeed, lineBaseSpeed);

    // Preserve the previous direction
    // for potential future recovery.
  }

  // ======================================
  // CASE 3: LEFT SENSOR ONLY
  // ======================================

  else if (leftOnLine &&
           !centerOnLine &&
           !rightOnLine) {

    // Strong left correction.
    //
    // Left wheel moves slower than
    // right wheel, turning robot left.
    setMotors(lineSlowSpeed, lineTurnSpeed);

    // Remember tape was toward the left.
    lastDirection = -1;
  }

  // ======================================
  // CASE 4: RIGHT SENSOR ONLY
  // ======================================

  else if (!leftOnLine &&
           !centerOnLine &&
           rightOnLine) {

    // Strong right correction.
    setMotors(lineTurnSpeed, lineSlowSpeed);

    // Remember tape was toward the right.
    lastDirection = 1;
  }

  // ======================================
  // CASE 5: LEFT + CENTER SENSORS
  // ======================================

  else if (leftOnLine &&
           centerOnLine &&
           !rightOnLine) {

    // Gentle left correction.
    setMotors(lineSlightSlowSpeed, lineSlightFastSpeed);

    lastDirection = -1;
  }

  // ======================================
  // CASE 6: CENTER + RIGHT SENSORS
  // ======================================

  else if (!leftOnLine &&
           centerOnLine &&
           rightOnLine) {

    // Gentle right correction.
    setMotors(lineSlightFastSpeed, lineSlightSlowSpeed);

    lastDirection = 1;
  }

  // ======================================
  // CASE 7: ALL THREE SENSORS
  // ======================================

  else if (leftOnLine &&
           centerOnLine &&
           rightOnLine) {

    // All sensors detect white tape.
    //
    // Continue forward for now.
    setMotors(lineBaseSpeed, lineBaseSpeed);
  }

  // ======================================
  // CASE 8: LEFT + RIGHT ONLY
  // ======================================

  else {

    // Ambiguous detection pattern.
    //
    // Stop to avoid unpredictable
    // steering behaviour.
    setMotors(0, 0);
  }
}

// ==========================================
// SERIAL MONITOR OUTPUT
// ==========================================

void printLineSensorReadings() {

  Serial.print("IR [L C R]: ");

  Serial.print(leftOnLine);
  Serial.print(" ");

  Serial.print(centerOnLine);
  Serial.print(" ");

  Serial.print(rightOnLine);

  Serial.print(" | Last direction: ");
  Serial.print(lastDirection);

  Serial.print(" | Line lost: ");
  Serial.println(lineLost);
}


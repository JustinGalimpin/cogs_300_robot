/* COGS 300 - Tournament controller: automatic, one-way transitions.
 * Keep all six tabs in the same Arduino sketch.
 */
enum TournamentStage { LINE_FOLLOWING, WALL_FOLLOWING, OBJECT_DETECTION, FINISHED };
TournamentStage currentStage = LINE_FOLLOWING;
TournamentStage previousStage = FINISHED;

// Line exit confirmation. A nearby front wall must accompany sustained line loss.
const float mazeEntranceDistance = 20.0;
const unsigned long lineExitConfirmationTime = 500;
const unsigned long lineExitPingInterval = 70;
const int lineExitMinimumReadings = 3;
extern bool leftOnLine, centerOnLine, rightOnLine;
extern const int frontTrigPin, frontEchoPin;
bool tournamentLineSeen = false;
bool lineExitPending = false;
// Shared functions implemented in the other Arduino tabs.
void setMotors(int leftSpeed, int rightSpeed);
void readIRSensors();
void initializeMotors();
void initializeSensors();
void centerFrontServo();
float measureDistance(int trigPin, int echoPin);
void updateLineFollowing();
void printLineSensorReadings();
void initializeWallFollowing();
void runWallFollowingCycle();
bool mazeExitConfirmed();
void initializeObjectDetection();
void updateObjectDetection();
bool objectDetectionComplete();
unsigned long lineExitStart = 0, lineExitLastPing = 0;
int lineExitReadings = 0;

void resetLineExit() {
  lineExitPending = false;
  lineExitReadings = 0;
  lineExitLastPing = millis() - lineExitPingInterval;
}

void initializeTournamentStage() {
  setMotors(0, 0);
  switch (currentStage) {
    case LINE_FOLLOWING:
      Serial.println(F("Stage: LINE FOLLOWING"));
      tournamentLineSeen = false;
      resetLineExit();
      // Front sensor must face forward for the entrance check.
      centerFrontServo();
      break;
    case WALL_FOLLOWING:
      Serial.println(F("Stage: WALL FOLLOWING"));
      centerFrontServo();
      initializeWallFollowing();
      break;
    case OBJECT_DETECTION:
      Serial.println(F("Stage: OBJECT DETECTION"));
      initializeObjectDetection();
      break;
    case FINISHED:
      Serial.println(F("Stage: FINISHED"));
      break;
  }
  previousStage = currentStage;
}

void changeTournamentStage(TournamentStage newStage) {
  if (currentStage == newStage) return;
  setMotors(0, 0);
  currentStage = newStage;
  initializeTournamentStage();
}

// Return true while holding still to verify a possible entrance, or after switching.
// Otherwise let the original line controller recover normally.
bool checkLineExit() {
  readIRSensors();
  if (leftOnLine || centerOnLine || rightOnLine) {
    tournamentLineSeen = true;
    resetLineExit();
    return false;
  }
  if (!tournamentLineSeen) return false;
  if (millis() - lineExitLastPing >= lineExitPingInterval) {
    lineExitLastPing = millis();
    float distance = measureDistance(frontTrigPin, frontEchoPin);
    readIRSensors();
    if (leftOnLine || centerOnLine || rightOnLine) {
      resetLineExit();
      return false;
    }
    if (distance > 0 && distance <= mazeEntranceDistance) {
      if (!lineExitPending) {
        lineExitPending = true;
        lineExitStart = millis();
        Serial.println(F("Possible maze entrance: confirming"));
      }
      ++lineExitReadings;
      setMotors(0, 0);
      if (millis() - lineExitStart >= lineExitConfirmationTime &&
          lineExitReadings >= lineExitMinimumReadings) {
        Serial.println(F("Maze entrance confirmed"));
        changeTournamentStage(WALL_FOLLOWING);
        return true;
      }
    } else {
      resetLineExit();
      // Keep the ping spacing even after a failed confirmation.
      lineExitLastPing = millis();
    }
  }
  if (lineExitPending) setMotors(0, 0);
  return lineExitPending;
}

void setup() {
  initializeMotors();
  initializeSensors();
  Serial.begin(9600);
  setMotors(0, 0);
  Serial.println(F("COGS 300 TOURNAMENT ROBOT"));
  initializeTournamentStage();
}

void loop() {
  if (currentStage != previousStage) initializeTournamentStage();
  switch (currentStage) {
    case LINE_FOLLOWING: {
      if (checkLineExit()) break;
      updateLineFollowing();
      static unsigned long lastLinePrintTime = 0;
      if (millis() - lastLinePrintTime >= 200) {
        printLineSensorReadings();
        lastLinePrintTime = millis();
      }
      delay(10);
      break;
    }
    case WALL_FOLLOWING:
      runWallFollowingCycle();
      if (mazeExitConfirmed()) changeTournamentStage(OBJECT_DETECTION);
      break;
    case OBJECT_DETECTION:
      updateObjectDetection();
      if (objectDetectionComplete()) changeTournamentStage(FINISHED);
      delay(10);
      break;
    case FINISHED:
      setMotors(0, 0);
      break;
  }
}
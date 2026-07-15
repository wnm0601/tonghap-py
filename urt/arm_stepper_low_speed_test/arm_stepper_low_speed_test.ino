/*
  Two-axis pulse-jog and continuous-run test for a dedicated robot-arm Arduino.

  This sketch never moves a motor at boot. It accepts relative pulse jogs and
  controlled continuous runs so rotation can be checked before STEPS_PER_REV
  and joint gearing are known. Upload it only to the arm Arduino.

  Serial protocol (115200 baud, newline terminated):
    J <axis> <pulses>  : jog axis 1 or 2 by -20000..20000 input pulses
    R <axis> <pps>     : run axis continuously; sign selects direction
    T <axis> <pps> <s> : run for s seconds, then decelerate; sign selects direction
    V <pps>            : set speed for both axes, 50..4000 pulses/s
    V <axis> <pps>     : set speed for one axis
    A <pps2>           : set acceleration for both axes
    A <axis> <pps2>    : set acceleration for one axis
    P                  : print commanded pulse positions and settings
    Z                  : set commanded positions to zero while stopped
    S                  : acceleration-based stop for all axes
    X                  : immediately stop pulse generation (not power cut)

  STEP/DIR pins:
    M1 STEP=2, DIR=3
    M2 STEP=4, DIR=5

  Electrical warning:
    The STEP polarity below follows the existing common-anode design. Confirm
    the ST-NK1748E input-voltage and wiring table before connecting signals.
    Motor power must come from its specified external supply, never Arduino 5V.
*/

#include <AccelStepper.h>

const uint8_t AXIS_COUNT = 2;
const float DEFAULT_SPEED_PPS = 500.0f;
const float DEFAULT_ACCEL_PPS2 = 500.0f;
const float MIN_SPEED_PPS = 50.0f;
const float MAX_SPEED_PPS = 4000.0f;
const float MIN_ACCEL_PPS2 = 50.0f;
const float MAX_ACCEL_PPS2 = 4000.0f;
// AVR Arduino builds parse integer serial pulse rates reliably without scanf float support.
const long MAX_JOG_PULSES = 20000;
const long CONTINUOUS_SEGMENT_PULSES = 100000000L;
const long MAX_TIMED_RUN_SECONDS = 600;
const unsigned long ARM_TIMEOUT_MS = 3000UL;

AccelStepper motor1(AccelStepper::DRIVER, 2, 3);
AccelStepper motor2(AccelStepper::DRIVER, 4, 5);
AccelStepper* motors[AXIS_COUNT] = {&motor1, &motor2};

float speedPps[AXIS_COUNT] = {DEFAULT_SPEED_PPS, DEFAULT_SPEED_PPS};
float accelPps2[AXIS_COUNT] = {DEFAULT_ACCEL_PPS2, DEFAULT_ACCEL_PPS2};
bool continuousActive[AXIS_COUNT] = {false, false};
bool timedActive[AXIS_COUNT] = {false, false};
unsigned long timedStopAtMs[AXIS_COUNT] = {0, 0};
int8_t continuousDirection[AXIS_COUNT] = {0, 0};
char inputBuffer[64];
uint8_t inputLength = 0;
bool jogArmed = false;
unsigned long armedAtMs = 0;

bool anyMotorRunning() {
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    if (motors[i]->isRunning()) {
      return true;
    }
  }
  return false;
}

void applyMotionLimits() {
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    motors[i]->setMaxSpeed(speedPps[i]);
    motors[i]->setAcceleration(accelPps2[i]);
  }
}

void clearRunModes() {
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    continuousActive[i] = false;
    timedActive[i] = false;
    timedStopAtMs[i] = 0;
    continuousDirection[i] = 0;
  }
}

void immediateStop() {
  jogArmed = false;
  clearRunModes();
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    motors[i]->setCurrentPosition(motors[i]->currentPosition());
  }
}

void deceleratedStop() {
  jogArmed = false;
  clearRunModes();
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    motors[i]->stop();
  }
}

void beginTimedDeceleration(uint8_t index) {
  timedActive[index] = false;
  timedStopAtMs[index] = 0;
  continuousActive[index] = false;
  continuousDirection[index] = 0;
  motors[index]->stop();
  Serial.print("OK TIMED_STOP_DECEL AXIS=");
  Serial.println(index + 1);
}

void serviceMotors() {
  const unsigned long now = millis();
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    if (timedActive[i] && (long)(now - timedStopAtMs[i]) >= 0) {
      beginTimedDeceleration(i);
    }

    motors[i]->run();
    if (continuousActive[i] && !motors[i]->isRunning()) {
      motors[i]->setCurrentPosition(0);
      motors[i]->move(CONTINUOUS_SEGMENT_PULSES * continuousDirection[i]);
    }
  }
}

void printStatus() {
  Serial.print("POS M1=");
  Serial.print(motor1.currentPosition());
  Serial.print(" M2=");
  Serial.print(motor2.currentPosition());
  Serial.print(" BUSY=");
  Serial.print(anyMotorRunning() ? 1 : 0);
  Serial.print(" CONT_M1=");
  Serial.print(continuousDirection[0]);
  Serial.print(" CONT_M2=");
  Serial.print(continuousDirection[1]);
  Serial.print(" TIMED_M1=");
  Serial.print(timedActive[0] ? 1 : 0);
  Serial.print(" TIMED_M2=");
  Serial.print(timedActive[1] ? 1 : 0);
  Serial.print(" M1_SPEED_PPS=");
  Serial.print(speedPps[0], 2);
  Serial.print(" M2_SPEED_PPS=");
  Serial.print(speedPps[1], 2);
  Serial.print(" M1_ACCEL_PPS2=");
  Serial.print(accelPps2[0], 2);
  Serial.print(" M2_ACCEL_PPS2=");
  Serial.print(accelPps2[1], 2);
  Serial.print(" ARMED=");
  Serial.println(jogArmed ? 1 : 0);
}

bool jogArmIsValid() {
  if (!jogArmed || millis() - armedAtMs > ARM_TIMEOUT_MS) {
    jogArmed = false;
    return false;
  }
  return true;
}

void handleLine(char* line) {
  while (*line == ' ' || *line == '\t') {
    ++line;
  }
  if (*line == 0) {
    return;
  }

  char command = *line;
  if (command >= 'a' && command <= 'z') {
    command = command - 'a' + 'A';
  }

  if (command == 'G') {
    if (anyMotorRunning()) {
      Serial.println("ERR BUSY");
      return;
    }
    jogArmed = true;
    armedAtMs = millis();
    Serial.println("OK ARMED_ONE_JOG_3S");
    return;
  }

  if (command == 'P') {
    printStatus();
    return;
  }

  if (command == 'S') {
    deceleratedStop();
    Serial.println("OK STOP DECEL");
    return;
  }

  if (command == 'X') {
    immediateStop();
    Serial.println("OK STOP IMMEDIATE SOFTWARE_ONLY");
    return;
  }

  if (command == 'Z') {
    jogArmed = false;
    if (anyMotorRunning()) {
      Serial.println("ERR BUSY");
      return;
    }
    for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
      motors[i]->setCurrentPosition(0);
    }
    Serial.println("OK ZERO");
    return;
  }

  if (command == 'V') {
    int axis = 0;
    long requested = 0;
    const int fields = sscanf(line + 1, "%d %ld", &axis, &requested);
    if (fields == 1) {
      if (sscanf(line + 1, "%ld", &requested) != 1) {
        Serial.println("ERR SPEED_FORMAT_USE_V_PPS_OR_V_AXIS_PPS");
        return;
      }
      axis = 0;
    } else if (fields != 2 || axis < 1 || axis > AXIS_COUNT) {
      Serial.println("ERR SPEED_FORMAT_USE_V_PPS_OR_V_AXIS_PPS");
      return;
    }
    if (requested < MIN_SPEED_PPS || requested > MAX_SPEED_PPS) {
      Serial.println("ERR SPEED_RANGE_50_TO_4000_PPS");
      return;
    }
    if (anyMotorRunning()) {
      Serial.println("ERR BUSY");
      return;
    }
    if (axis == 0) {
      for (uint8_t i = 0; i < AXIS_COUNT; ++i) speedPps[i] = requested;
    } else {
      speedPps[axis - 1] = requested;
    }
    applyMotionLimits();
    Serial.print("OK SPEED_PPS M1=");
    Serial.print(speedPps[0], 2);
    Serial.print(" M2=");
    Serial.println(speedPps[1], 2);
    return;
  }

  if (command == 'A') {
    int axis = 0;
    long requested = 0;
    const int fields = sscanf(line + 1, "%d %ld", &axis, &requested);
    if (fields == 1) {
      if (sscanf(line + 1, "%ld", &requested) != 1) {
        Serial.println("ERR ACCEL_FORMAT_USE_A_PPS2_OR_A_AXIS_PPS2");
        return;
      }
      axis = 0;
    } else if (fields != 2 || axis < 1 || axis > AXIS_COUNT) {
      Serial.println("ERR ACCEL_FORMAT_USE_A_PPS2_OR_A_AXIS_PPS2");
      return;
    }
    if (requested < MIN_ACCEL_PPS2 || requested > MAX_ACCEL_PPS2) {
      Serial.println("ERR ACCEL_RANGE_50_TO_4000_PPS2");
      return;
    }
    if (anyMotorRunning()) {
      Serial.println("ERR BUSY");
      return;
    }
    if (axis == 0) {
      for (uint8_t i = 0; i < AXIS_COUNT; ++i) accelPps2[i] = requested;
    } else {
      accelPps2[axis - 1] = requested;
    }
    applyMotionLimits();
    Serial.print("OK ACCEL_PPS2 M1=");
    Serial.print(accelPps2[0], 2);
    Serial.print(" M2=");
    Serial.println(accelPps2[1], 2);
    return;
  }

  if (command == 'R') {
    int axis = 0;
    long requested = 0;
    if (sscanf(line + 1, "%d %ld", &axis, &requested) != 2 ||
        axis < 1 || axis > AXIS_COUNT) {
      Serial.println("ERR R_FORMAT_USE_R_AXIS_SIGNED_PPS");
      return;
    }
    const long requestedAbs = requested < 0 ? -requested : requested;
    if (requested == 0 || requestedAbs < MIN_SPEED_PPS ||
        requestedAbs > MAX_SPEED_PPS) {
      Serial.println("ERR R_RANGE_SIGNED_50_TO_4000_PPS");
      return;
    }
    if (anyMotorRunning()) {
      Serial.println("ERR BUSY_SEND_S_AND_WAIT");
      return;
    }
    const uint8_t index = axis - 1;
    speedPps[index] = requestedAbs;
    applyMotionLimits();
    timedActive[index] = false;
    timedStopAtMs[index] = 0;
    continuousDirection[index] = requested > 0 ? 1 : -1;
    continuousActive[index] = true;
    jogArmed = false;
    motors[index]->move(CONTINUOUS_SEGMENT_PULSES * continuousDirection[index]);
    Serial.print("OK RUN_CONTINUOUS AXIS=");
    Serial.print(axis);
    Serial.print(" PPS=");
    Serial.println(requested);
    return;
  }

  if (command == 'T') {
    int axis = 0;
    long requested = 0;
    long seconds = 0;
    if (sscanf(line + 1, "%d %ld %ld", &axis, &requested, &seconds) != 3 ||
        axis < 1 || axis > AXIS_COUNT) {
      Serial.println("ERR T_FORMAT_USE_T_AXIS_SIGNED_PPS_SECONDS");
      return;
    }
    const long requestedAbs = requested < 0 ? -requested : requested;
    if (requested == 0 || requestedAbs < MIN_SPEED_PPS ||
        requestedAbs > MAX_SPEED_PPS) {
      Serial.println("ERR T_SPEED_RANGE_SIGNED_50_TO_4000_PPS");
      return;
    }
    if (seconds < 1 || seconds > MAX_TIMED_RUN_SECONDS) {
      Serial.println("ERR T_TIME_RANGE_1_TO_600_SECONDS");
      return;
    }
    if (anyMotorRunning()) {
      Serial.println("ERR BUSY_SEND_S_AND_WAIT");
      return;
    }
    const uint8_t index = axis - 1;
    speedPps[index] = requestedAbs;
    applyMotionLimits();
    continuousDirection[index] = requested > 0 ? 1 : -1;
    continuousActive[index] = true;
    timedActive[index] = true;
    timedStopAtMs[index] = millis() + ((unsigned long)seconds * 1000UL);
    jogArmed = false;
    motors[index]->move(CONTINUOUS_SEGMENT_PULSES * continuousDirection[index]);
    Serial.print("OK RUN_TIMED AXIS=");
    Serial.print(axis);
    Serial.print(" PPS=");
    Serial.print(requested);
    Serial.print(" SECONDS=");
    Serial.println(seconds);
    return;
  }

  if (command == 'J') {
    int axis = 0;
    long pulses = 0;
    if (sscanf(line + 1, "%d %ld", &axis, &pulses) != 2 ||
        axis < 1 || axis > AXIS_COUNT) {
      Serial.println("ERR J_FORMAT_USE_J_AXIS_PULSES");
      return;
    }
    if (pulses == 0 || pulses < -MAX_JOG_PULSES || pulses > MAX_JOG_PULSES) {
      Serial.println("ERR JOG_RANGE_MINUS20000_TO_20000_PULSES");
      return;
    }
    if (anyMotorRunning()) {
      Serial.println("ERR BUSY");
      return;
    }
    if (!jogArmIsValid()) {
      Serial.println("ERR NOT_ARMED_SEND_G_THEN_J_WITHIN_3S");
      return;
    }
    jogArmed = false;
    motors[axis - 1]->move(pulses);
    Serial.print("OK J AXIS=");
    Serial.print(axis);
    Serial.print(" PULSES=");
    Serial.println(pulses);
    return;
  }

  Serial.println("ERR UNKNOWN_COMMAND");
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < AXIS_COUNT; ++i) {
    motors[i]->setPinsInverted(false, true, false);
    motors[i]->setMinPulseWidth(20);
  }
  applyMotionLimits();
  Serial.println("READY ARM_JOG_RUN_TIMED_DURATION AXES=2 SPEED=50..4000 JOG=1..20000");
  Serial.println("SAFETY G_BEFORE_J R_UNTIL_S_OR_X T_DURATION_THEN_DECEL ONE_AXIS_ONLY NO_BOOT_MOTION");
  printStatus();
}

void loop() {
  while (Serial.available() > 0) {
    const char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (inputLength > 0) {
        inputBuffer[inputLength] = 0;
        handleLine(inputBuffer);
        inputLength = 0;
      }
    } else if (inputLength < sizeof(inputBuffer) - 1) {
      inputBuffer[inputLength++] = ch;
    } else {
      inputLength = 0;
      Serial.println("ERR LINE_TOO_LONG");
    }
  }

  serviceMotors();
}

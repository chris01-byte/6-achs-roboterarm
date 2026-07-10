#include <Arduino.h>
#include <AccelStepper.h>
#include "config.h"

// ============================================================
// Roboterarm 6-Achsen Firmware - Teensy 4.1
// Motor: ESS17-04 Closed-Loop Schrittmotor
// Features:
//   - G-Code-Protokoll über USB Serial
//   - ALM-Pin Überwachung (Einklemmschutz)
//   - ±150° Gelenkgrenzen (Kabelschutz)
//   - Synchrone Mehrachsen-Bewegung
// ============================================================

AccelStepper steppers[NUM_AXES];
bool isHomed[NUM_AXES] = {false};
bool isMoving = false;
bool alarmActive = false;
char cmdBuffer[CMD_BUFFER_SIZE];
uint8_t cmdIndex = 0;

// Aktuelle Position in Grad
float currentAngle[NUM_AXES] = {0};

// Alarm-Tracking
unsigned long lastAlarmCheck = 0;
unsigned long alarmStartTime[NUM_AXES] = {0};
bool alarmState[NUM_AXES] = {false};

// ============================================================
// Motor-Setup
// ============================================================

void enableMotors() {
    for (int i = 0; i < NUM_AXES; i++) {
        digitalWrite(AXIS_CONFIG[i].enablePin, LOW); // LOW = Motor aktiv (MF)
    }
}

void disableMotors() {
    for (int i = 0; i < NUM_AXES; i++) {
        digitalWrite(AXIS_CONFIG[i].enablePin, HIGH); // HIGH = Motor frei
    }
}

void setupMotors() {
    for (int i = 0; i < NUM_AXES; i++) {
        steppers[i] = AccelStepper(AccelStepper::DRIVER,
                                    AXIS_CONFIG[i].pulsePin,
                                    AXIS_CONFIG[i].dirPin);
        steppers[i].setMaxSpeed(AXIS_CONFIG[i].maxSpeed);
        steppers[i].setAcceleration(AXIS_CONFIG[i].acceleration);

        // Enable-Pin (MF) als Output
        pinMode(AXIS_CONFIG[i].enablePin, OUTPUT);
        digitalWrite(AXIS_CONFIG[i].enablePin, HIGH); // Anfangs deaktiviert

        // Alarm-Pin als Input (ALM+ gibt HIGH bei Alarm)
        pinMode(AXIS_CONFIG[i].alarmPin, INPUT_PULLDOWN);

        // Homing-Endschalter als Input mit Pullup
        pinMode(AXIS_CONFIG[i].homeSwitchPin, INPUT_PULLUP);
    }
}

// ============================================================
// ALARM / EINKLEMMSCHUTZ
// Der ESS17-04 gibt auf ALM+ ein Signal wenn:
// - Motor blockiert/überlastet ist
// - Positions-Abweichung zu groß (Schrittverlust)
// -> Sofortiger Stopp aller Achsen!
// ============================================================

void emergencyStop(const char* reason) {
    for (int i = 0; i < NUM_AXES; i++) {
        steppers[i].stop();
        steppers[i].setCurrentPosition(steppers[i].currentPosition());
    }
    isMoving = false;
    alarmActive = true;

    Serial.print("ALARM:");
    Serial.println(reason);
}

void checkAlarms() {
    if (!ENABLE_ALARM_PROTECTION) return;

    unsigned long now = millis();
    if (now - lastAlarmCheck < ALARM_CHECK_INTERVAL_MS) return;
    lastAlarmCheck = now;

    for (int i = 0; i < NUM_AXES; i++) {
        bool currentAlm = digitalRead(AXIS_CONFIG[i].alarmPin) == HIGH;

        if (currentAlm && !alarmState[i]) {
            alarmStartTime[i] = now;
            alarmState[i] = true;
        } else if (currentAlm && alarmState[i]) {
            if (now - alarmStartTime[i] >= ALARM_DEBOUNCE_MS) {
                char msg[32];
                snprintf(msg, sizeof(msg), "OVERCURRENT_A%d", i);
                emergencyStop(msg);
                return;
            }
        } else {
            alarmState[i] = false;
        }
    }
}

void resetAlarm() {
    alarmActive = false;
    for (int i = 0; i < NUM_AXES; i++) {
        alarmState[i] = false;
    }
    Serial.println("OK:ALARM_RESET");
}

// ============================================================
// HOMING
// ============================================================

bool homeAxis(int axis) {
    if (axis < 0 || axis >= NUM_AXES) return false;
    if (alarmActive) {
        Serial.println("ERR:ALARM_ACTIVE");
        return false;
    }

    Serial.print("HOMING:");
    Serial.println(axis);

    digitalWrite(AXIS_CONFIG[axis].enablePin, LOW);
    delay(10);

    steppers[axis].setMaxSpeed(AXIS_CONFIG[axis].homeSpeed);

    int dir = AXIS_CONFIG[axis].homeDir;
    steppers[axis].move(dir * 200000);

    while (digitalRead(AXIS_CONFIG[axis].homeSwitchPin) == HIGH) {
        steppers[axis].run();
        checkAlarms();
        if (alarmActive) return false;
    }

    steppers[axis].stop();
    steppers[axis].setCurrentPosition(0);
    steppers[axis].move(-dir * 400);
    while (steppers[axis].distanceToGo() != 0) {
        steppers[axis].run();
    }
    delay(100);

    steppers[axis].setMaxSpeed(AXIS_CONFIG[axis].homeSpeed / 4);
    steppers[axis].move(dir * 50000);
    while (digitalRead(AXIS_CONFIG[axis].homeSwitchPin) == HIGH) {
        steppers[axis].run();
        checkAlarms();
        if (alarmActive) return false;
    }
    steppers[axis].stop();
    steppers[axis].setCurrentPosition(0);

    steppers[axis].setMaxSpeed(AXIS_CONFIG[axis].maxSpeed);

    currentAngle[axis] = 0;
    isHomed[axis] = true;

    Serial.print("HOMED:");
    Serial.println(axis);
    return true;
}

void homeAll() {
    enableMotors();
    delay(50);
    for (int i = 0; i < NUM_AXES; i++) {
        if (!homeAxis(i)) {
            Serial.print("ERR:HOME_FAILED:");
            Serial.println(i);
            return;
        }
    }
    Serial.println("OK:HOMED_ALL");
}

// ============================================================
// BEWEGUNG
// ============================================================

void moveMultiAxis(float angles[NUM_AXES], bool mask[NUM_AXES]) {
    if (alarmActive) {
        Serial.println("ERR:ALARM_ACTIVE");
        return;
    }

    for (int i = 0; i < NUM_AXES; i++) {
        if (mask[i] && !isHomed[i]) {
            Serial.print("ERR:NOT_HOMED:");
            Serial.println(i);
            return;
        }
    }

    float maxTime = 0;
    long targets[NUM_AXES];

    for (int i = 0; i < NUM_AXES; i++) {
        if (!mask[i]) continue;

        if (angles[i] < AXIS_CONFIG[i].minAngle ||
            angles[i] > AXIS_CONFIG[i].maxAngle) {
            Serial.print("ERR:LIMIT:");
            Serial.print(i);
            Serial.print(":");
            Serial.print(angles[i]);
            Serial.print(" [");
            Serial.print(AXIS_CONFIG[i].minAngle);
            Serial.print(",");
            Serial.print(AXIS_CONFIG[i].maxAngle);
            Serial.println("]");
            return;
        }

        targets[i] = (long)(angles[i] * AXIS_CONFIG[i].stepsPerDegree);
        long dist = abs(targets[i] - steppers[i].currentPosition());
        float time = (float)dist / AXIS_CONFIG[i].maxSpeed;
        if (time > maxTime) maxTime = time;
    }

    for (int i = 0; i < NUM_AXES; i++) {
        if (!mask[i]) continue;
        long dist = abs(targets[i] - steppers[i].currentPosition());
        float speed = (maxTime > 0) ? (float)dist / maxTime : AXIS_CONFIG[i].maxSpeed;
        if (speed > AXIS_CONFIG[i].maxSpeed) speed = AXIS_CONFIG[i].maxSpeed;
        if (speed < 1) speed = 1;
        steppers[i].setMaxSpeed(speed);
        steppers[i].moveTo(targets[i]);
        currentAngle[i] = angles[i];
    }
    isMoving = true;
    Serial.println("OK:MOVING");
}

// ============================================================
// BEFEHLSVERARBEITUNG
// ============================================================

void processCommand(const char* cmd) {
    if (strncmp(cmd, "G28", 3) == 0) {
        if (strlen(cmd) > 4 && cmd[4] == 'A') {
            int axis = cmd[5] - '0';
            enableMotors();
            homeAxis(axis);
        } else {
            homeAll();
        }
    }
    else if (strncmp(cmd, "G1", 2) == 0) {
        float angles[NUM_AXES];
        bool mask[NUM_AXES] = {false};

        for (int i = 0; i < NUM_AXES; i++) {
            angles[i] = currentAngle[i];
        }

        const char* p = cmd + 2;
        while (*p) {
            if (*p == 'A') {
                int axis = *(p + 1) - '0';
                p += 3;
                float val = atof(p);
                if (axis >= 0 && axis < NUM_AXES) {
                    angles[axis] = val;
                    mask[axis] = true;
                }
                while (*p && *p != ' ') p++;
            } else {
                p++;
            }
        }
        moveMultiAxis(angles, mask);
    }
    else if (strncmp(cmd, "M114", 4) == 0) {
        Serial.print("POS:");
        for (int i = 0; i < NUM_AXES; i++) {
            Serial.print("A");
            Serial.print(i);
            Serial.print(":");
            Serial.print(currentAngle[i], 2);
            if (i < NUM_AXES - 1) Serial.print(" ");
        }
        Serial.println();
    }
    else if (strncmp(cmd, "M119", 4) == 0) {
        Serial.print("ENDSTOPS:");
        for (int i = 0; i < NUM_AXES; i++) {
            Serial.print(digitalRead(AXIS_CONFIG[i].homeSwitchPin) == LOW ? "1" : "0");
        }
        Serial.println();
    }
    else if (strncmp(cmd, "M120", 4) == 0) {
        Serial.print("ALARMS:");
        for (int i = 0; i < NUM_AXES; i++) {
            Serial.print(digitalRead(AXIS_CONFIG[i].alarmPin) == HIGH ? "1" : "0");
        }
        Serial.print(" ACTIVE:");
        Serial.println(alarmActive ? "1" : "0");
    }
    else if (strncmp(cmd, "M999", 4) == 0) {
        resetAlarm();
    }
    else if (strncmp(cmd, "M17", 3) == 0) {
        enableMotors();
        Serial.println("OK:MOTORS_ON");
    }
    else if (strncmp(cmd, "M18", 3) == 0) {
        disableMotors();
        Serial.println("OK:MOTORS_OFF");
    }
    else if (strncmp(cmd, "M0", 2) == 0) {
        emergencyStop("USER_STOP");
    }
    else if (cmd[0] == '?') {
        Serial.print("STATUS:");
        if (alarmActive) Serial.println("ALARM");
        else if (isMoving) Serial.println("MOVING");
        else Serial.println("IDLE");
    }
    else {
        Serial.print("ERR:UNKNOWN_CMD:");
        Serial.println(cmd);
    }
}

// ============================================================
// MAIN
// ============================================================

void setup() {
    Serial.begin(SERIAL_BAUD);
    while (!Serial && millis() < 3000);

    setupMotors();

    Serial.println("READY:ROBOTERARM_6AXIS_ESS17");
    Serial.println("INFO:ALARM_PROTECTION=ON");
    Serial.println("INFO:JOINT_LIMIT=+-150deg");
}

void loop() {
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n' || c == '\r') {
            if (cmdIndex > 0) {
                cmdBuffer[cmdIndex] = '\0';
                processCommand(cmdBuffer);
                cmdIndex = 0;
            }
        } else if (cmdIndex < CMD_BUFFER_SIZE - 1) {
            cmdBuffer[cmdIndex++] = c;
        }
    }

    // ALARM-Überwachung (höchste Priorität!)
    checkAlarms();

    // Stepper aktualisieren
    if (!alarmActive) {
        bool anyMoving = false;
        for (int i = 0; i < NUM_AXES; i++) {
            if (steppers[i].distanceToGo() != 0) {
                steppers[i].run();
                anyMoving = true;
            }
        }

        if (isMoving && !anyMoving) {
            isMoving = false;
            for (int i = 0; i < NUM_AXES; i++) {
                steppers[i].setMaxSpeed(AXIS_CONFIG[i].maxSpeed);
            }
            Serial.println("OK:DONE");
        }
    }
}

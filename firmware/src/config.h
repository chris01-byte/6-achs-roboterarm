#pragma once

// ============================================================
// Roboterarm 6-Achsen Konfiguration - Teensy 4.1
// Motor: ESS17-04 (Nema 17, 0.48Nm, Closed Loop, 1000PPR)
// ============================================================

#define NUM_AXES 6

// ESS17-04 Anschlüsse:
// PU+/PU- = Pulse (Step)  -> Rot/Gelb
// DR+/DR- = Direction      -> Blau/Schwarz
// MF+/MF- = Motor Free    -> Braun/Grün (LOW = Motor aktiv, HIGH = frei)
// ALM+/ALM- = Alarm       -> Weiß/Grau (Überlast-Signal!)

struct AxisConfig {
    uint8_t pulsePin;       // PU+ Signal (Teensy -> PU+, GND -> PU-)
    uint8_t dirPin;         // DR+ Signal (Teensy -> DR+, GND -> DR-)
    uint8_t enablePin;      // MF+ Signal (LOW = aktiv)
    uint8_t alarmPin;       // ALM+ Eingang (HIGH = Alarm/Überlast!)
    uint8_t homeSwitchPin;  // Homing-Endschalter
    float stepsPerDegree;   // Schritte pro Grad (abhängig von Microstepping)
    float maxSpeed;         // Steps/s
    float acceleration;     // Steps/s²
    float homeSpeed;        // Steps/s (langsam für Homing)
    int8_t homeDir;         // Homing-Richtung: 1 oder -1
    float minAngle;         // Minimaler Winkel in Grad
    float maxAngle;         // Maximaler Winkel in Grad
};

// ============================================================
// GELENKGRENZEN-KONZEPT:
// Jedes Gelenk darf maximal 300° Gesamtbereich haben (±150°)
// um Kabelverdrehung zu verhindern.
// Homing-Position = 0° (Mitte des Bereichs)
// Anpassbar pro Achse falls nötig.
// ============================================================

// Microstepping: ESS17-04 Standard = 1600 Steps/Rev (einstellbar per DIP)
// 1600 steps / 360° = 4.444 steps/°
#define STEPS_PER_REV 1600
#define STEPS_PER_DEGREE (STEPS_PER_REV / 360.0f)  // ~4.444

// Pin-Belegung (ANPASSEN AN DEINE VERKABELUNG!)
constexpr AxisConfig AXIS_CONFIG[NUM_AXES] = {
    // pulsePin, dirPin, enablePin, alarmPin, homePin, steps/°, maxSpeed, accel, homeSpeed, homeDir, minAngle, maxAngle
    {  2,  3, 23, 33, 24, STEPS_PER_DEGREE, 6000, 3000, 800, -1, -150, 150 },  // Achse 0 (Basis)
    {  4,  5, 22, 34, 25, STEPS_PER_DEGREE, 5000, 2500, 600, -1, -150, 150 },  // Achse 1 (Schulter)
    {  6,  7, 21, 35, 26, STEPS_PER_DEGREE, 5000, 2500, 600, -1, -150, 150 },  // Achse 2 (Ellbogen)
    {  8,  9, 20, 36, 27, STEPS_PER_DEGREE, 8000, 4000, 1000, -1, -150, 150 }, // Achse 3 (Handgelenk Rot)
    { 10, 11, 19, 37, 28, STEPS_PER_DEGREE, 8000, 4000, 1000, -1, -150, 150 }, // Achse 4 (Handgelenk Neig)
    { 12, 14, 18, 38, 29, STEPS_PER_DEGREE, 10000, 5000, 1200, -1, -150, 150 },// Achse 5 (Flansch)
};

// Serielle Kommunikation
#define SERIAL_BAUD 115200
#define CMD_BUFFER_SIZE 256

// Sicherheits-Einstellungen
#define ALARM_CHECK_INTERVAL_MS 5      // Wie oft ALM-Pins geprüft werden
#define ALARM_DEBOUNCE_MS 20           // Entprellung für Alarm-Signal
#define ENABLE_ALARM_PROTECTION true   // Einklemmschutz aktiv

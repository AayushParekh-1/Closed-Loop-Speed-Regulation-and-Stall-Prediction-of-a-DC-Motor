#include <Arduino.h>
#include <math.h>

// =================================================
// CLOSED LOOP DC MOTOR SPEED CONTROL WITH STALL
// Arduino UNO R3 + L298N + A3144 + ACS712 5A
// Step-Based PWM Control (NO PID)
// =================================================


// ---------- PIN CONFIGURATION ----------

const byte HALL_PIN = 2;

const byte ENA_PIN = 5;
const byte IN1_PIN = 7;
const byte IN2_PIN = 8;

const byte RUN_LED = 9;
const byte FAULT_LED = 10;
const byte BUZZER_PIN = 11;

const byte ACS712_PIN = A0;


// ---------- MOTOR CONFIGURATION ----------

const float TARGET_RPM = 90.0;
const float PULSES_PER_REV = 2.0;

const int START_PWM = 100;
const int MIN_PWM = 0;
const int MAX_PWM = 255;


// ---------- CLOSED LOOP SETTINGS ----------

const int PWM_STEP = 3;
const float RPM_TOLERANCE = 2.0;


// ---------- HALL SENSOR SETTINGS ----------

const unsigned long PULSE_TIMEOUT_MS = 2500UL;


// ---------- ACS712 SETTINGS ----------

// ACS712 5A sensitivity = 185 mV/A

const float ACS712_SENSITIVITY = 0.185;

// Provisional threshold based on 1A motor rating.
// Verify against actual running current before testing.

const float STALL_CURRENT_LIMIT = 1.2;

const int CURRENT_SAMPLES = 50;


// ---------- STALL DETECTION SETTINGS ----------

const float STALL_RPM_THRESHOLD = 5.0;

const unsigned long STALL_CONFIRM_MS = 500;

const unsigned long STARTUP_GRACE_MS = 3000;


// ---------- TIMING ----------

const unsigned long CURRENT_INTERVAL_MS = 100;

const unsigned long PRINT_INTERVAL_MS = 500;


// =================================================
// GLOBAL VARIABLES
// =================================================

// Hall sensor interrupt variables

volatile unsigned long lastPulseTime = 0;
volatile unsigned long pulseInterval = 0;
volatile unsigned long pulseSequence = 0;


// Motor variables

int motorPWM = START_PWM;

bool motorRunning = false;
bool faultActive = false;

float measuredRPM = 0.0;
float motorCurrent = 0.0;


// ACS712 calibration

float currentOffsetVoltage = 2.5;


// Timing variables

unsigned long motorStartTime = 0;
unsigned long lastCurrentTime = 0;
unsigned long lastPrintTime = 0;

unsigned long processedSequence = 0;
unsigned long stallStartTime = 0;


// =================================================
// HALL SENSOR INTERRUPT
// =================================================

void hallISR() {

    unsigned long now = micros();

    if (lastPulseTime != 0) {

        pulseInterval = now - lastPulseTime;

        pulseSequence++;
    }

    lastPulseTime = now;
}


// =================================================
// ACS712 CALIBRATION
// Motor must remain OFF
// =================================================

void calibrateACS712() {

    analogWrite(ENA_PIN, 0);

    unsigned long total = 0;

    Serial.println("ACS712 calibration started...");
    Serial.println("Motor is OFF.");

    for (int i = 0; i < 500; i++) {

        total += analogRead(ACS712_PIN);

        delay(2);
    }

    float averageADC = total / 500.0;

    currentOffsetVoltage =
        averageADC * (5.0 / 1023.0);

    Serial.print("Current sensor offset: ");

    Serial.print(currentOffsetVoltage, 3);

    Serial.println(" V");

    Serial.println("Calibration completed.");
}


// =================================================
// ACS712 CURRENT MEASUREMENT
// =================================================


float readMotorCurrent() {

    long totalADC = 0;

    for (int i = 0; i < 200; i++) {

        totalADC += analogRead(ACS712_PIN);

        delayMicroseconds(100);
    }

    float averageADC = totalADC / 200.0;

    float voltage = averageADC * (5.0 / 1023.0);

    float current =
        (voltage - currentOffsetVoltage)
        / ACS712_SENSITIVITY;

    return fabs(current);
}



// =================================================
// RPM CALCULATION
// =================================================

float calculateRPM(unsigned long interval) {

    if (interval == 0) {

        return 0.0;
    }

    return 60000000.0 /
        ((float)interval * PULSES_PER_REV);
}


// =================================================
// MOTOR START
// =================================================

void startMotor() {

    if (faultActive) {

        Serial.println("FAULT ACTIVE. Reset Arduino.");

        return;
    }

    noInterrupts();

    lastPulseTime = 0;
    pulseInterval = 0;
    pulseSequence = 0;

    interrupts();

    processedSequence = 0;

    motorPWM = START_PWM;

    measuredRPM = 0.0;

    stallStartTime = 0;

    motorStartTime = millis();

    motorRunning = true;

    digitalWrite(RUN_LED, LOW);
    digitalWrite(FAULT_LED, LOW);
    digitalWrite(BUZZER_PIN, LOW);

    analogWrite(ENA_PIN, motorPWM);

    Serial.println("Motor started.");
}


// =================================================
// MOTOR STOP
// =================================================

void stopMotor() {

    motorRunning = false;

    motorPWM = 0;

    analogWrite(ENA_PIN, 0);

    digitalWrite(RUN_LED, LOW);

    Serial.println("Motor stopped.");
}


// =================================================
// CLOSED LOOP PWM CONTROLLER
// =================================================

void updateMotorPWM(float rpm) {

    float error = TARGET_RPM - rpm;

    if (error > RPM_TOLERANCE) {

        motorPWM += PWM_STEP;
    }

    else if (error < -RPM_TOLERANCE) {

        motorPWM -= PWM_STEP;
    }

    motorPWM = constrain(
        motorPWM,
        MIN_PWM,
        MAX_PWM
    );

    analogWrite(ENA_PIN, motorPWM);
}


// =================================================
// FAULT HANDLING
// =================================================

void triggerFault(const char* message) {

    stopMotor();

    faultActive = true;

    digitalWrite(FAULT_LED, HIGH);

    digitalWrite(BUZZER_PIN, HIGH);

    Serial.println();
    Serial.println("================================");

    Serial.println("          MOTOR FAULT");

    Serial.println("================================");

    Serial.println(message);

    Serial.println("Motor automatically stopped.");

    Serial.println("Reset Arduino after inspection.");

    Serial.println("================================");
}


// =================================================
// SERIAL COMMANDS
// =================================================

void handleSerialCommands() {

    if (!Serial.available()) {

        return;
    }

    char command = Serial.read();

    switch (command) {

        case 's':
        case 'S':

            stopMotor();

            break;


        case 'r':
        case 'R':

            if (!motorRunning && !faultActive) {

                startMotor();
            }

            break;


        case '+':

            Serial.println(
                "Target RPM is fixed at 60."
            );

            break;


        case '-':

            Serial.println(
                "Target RPM is fixed at 60."
            );

            break;
    }
}


// =================================================
// SETUP
// =================================================

void setup() {

    Serial.begin(9600);


    // Pin configuration

    pinMode(HALL_PIN, INPUT_PULLUP);

    pinMode(ENA_PIN, OUTPUT);

    pinMode(IN1_PIN, OUTPUT);

    pinMode(IN2_PIN, OUTPUT);

    pinMode(RUN_LED, OUTPUT);

    pinMode(FAULT_LED, OUTPUT);

    pinMode(BUZZER_PIN, OUTPUT);

    pinMode(ACS712_PIN, INPUT);


    // Initial output states

    digitalWrite(IN1_PIN, HIGH);

    digitalWrite(IN2_PIN, LOW);

    digitalWrite(RUN_LED, LOW);

    digitalWrite(FAULT_LED, LOW);

    digitalWrite(BUZZER_PIN, LOW);

    analogWrite(ENA_PIN, 0);


    // Hall sensor interrupt

    attachInterrupt(
        digitalPinToInterrupt(HALL_PIN),
        hallISR,
        FALLING
    );


    Serial.println();
    Serial.println("================================");

    Serial.println("DC MOTOR SPEED CONTROL SYSTEM");

    Serial.println("================================");

    Serial.println("Controller: CLOSED LOOP");

    Serial.println("Method: Step-Based PWM");

    Serial.println("Target RPM: 60");

    Serial.println("Stall Detection: ENABLED");

    Serial.println("ACS712: 5A");


    // Calibrate current sensor before starting

    calibrateACS712();


    Serial.println();

    Serial.println("Starting motor...");

    startMotor();


    Serial.println();

    Serial.println("SERIAL COMMANDS:");

    Serial.println("S = Stop motor");

    Serial.println("R = Restart motor");

    Serial.println("================================");
}


// =================================================
// MAIN LOOP
// =================================================

void loop() {

    handleSerialCommands();


    if (!motorRunning) {

        return;
    }


    // ---------- READ INTERRUPT VARIABLES ----------

    unsigned long intervalCopy;

    unsigned long pulseTimeCopy;

    unsigned long sequenceCopy;


    noInterrupts();

    intervalCopy = pulseInterval;

    pulseTimeCopy = lastPulseTime;

    sequenceCopy = pulseSequence;

    interrupts();


    unsigned long nowMicros = micros();

    unsigned long nowMillis = millis();


    // ==============================================
    // ACS712 CURRENT MEASUREMENT
    // ==============================================

    if (nowMillis - lastCurrentTime >=
        CURRENT_INTERVAL_MS) {

        lastCurrentTime = nowMillis;

        motorCurrent = readMotorCurrent();
    }


    // ==============================================
    // HALL SENSOR FEEDBACK
    // ==============================================

    bool pulseReceived = pulseTimeCopy != 0;

    bool sensorTimeout;

    if (pulseReceived) {

        sensorTimeout =
            (unsigned long)(nowMicros - pulseTimeCopy)
            > PULSE_TIMEOUT_MS * 1000UL;
    }

    else {

        sensorTimeout =
            (nowMillis - motorStartTime)
            > PULSE_TIMEOUT_MS;
    }


    // ==============================================
    // RPM CALCULATION
    // ==============================================

    if (pulseReceived &&
        !sensorTimeout &&
        sequenceCopy != processedSequence &&
        intervalCopy > 0) {

        processedSequence = sequenceCopy;

        measuredRPM = calculateRPM(intervalCopy);


        // CLOSED LOOP PWM CONTROL

        updateMotorPWM(measuredRPM);
    }


    if (sensorTimeout) {

        measuredRPM = 0.0;
    }


    // ==============================================
    // STALL DETECTION
    // ==============================================

    bool startupFinished =
        nowMillis - motorStartTime
        >= STARTUP_GRACE_MS;


    bool lowRPM =
        measuredRPM < STALL_RPM_THRESHOLD;


    bool highCurrent =
        motorCurrent >= STALL_CURRENT_LIMIT;


    bool possibleStall =
        sensorTimeout &&
        lowRPM &&
        highCurrent;


    if (startupFinished && possibleStall) {

        if (stallStartTime == 0) {

            stallStartTime = nowMillis;
        }


        if (nowMillis - stallStartTime
            >= STALL_CONFIRM_MS) {

            triggerFault(
                "STALL DETECTED: HIGH CURRENT + LOW RPM"
            );

            return;
        }
    }

    else {

        stallStartTime = 0;
    }


    // ==============================================
    // HALL SENSOR FAILURE
    // ==============================================

    if (startupFinished &&
        sensorTimeout &&
        !highCurrent) {

        triggerFault(
            "HALL SENSOR FAILURE: NO PULSES"
        );

        return;
    }


    // ==============================================
    // RUNNING LED
    // ==============================================

    bool sensorHealthy =
        pulseReceived && !sensorTimeout;

    digitalWrite(
        RUN_LED,
        sensorHealthy ? HIGH : LOW
    );


    // ==============================================
    // SERIAL MONITOR OUTPUT
    // ==============================================

    if (nowMillis - lastPrintTime >=
        PRINT_INTERVAL_MS) {

        lastPrintTime = nowMillis;


        Serial.print("Target RPM: ");

        Serial.print(TARGET_RPM);


        Serial.print(" | Actual RPM: ");

        Serial.print(measuredRPM);


        Serial.print(" | PWM: ");

        Serial.print(motorPWM);


        Serial.print(" | Current: ");

        Serial.print(motorCurrent, 2);

        Serial.print(" A");


        Serial.print(" | Sensor: ");

        Serial.print(sensorTimeout ? "TIMEOUT" : "OK");


        Serial.print(" | Mode: CLOSED LOOP");


        Serial.println();
    }
}
#include <Arduino.h>
#include <IRremote.hpp>
#include <AFMotor.h>

AF_DCMotor leftMotor(3);
AF_DCMotor rightMotor(4);

// -------------------------
// Line following sensors
// -------------------------
#define LEFT_SENSOR A0
#define RIGHT_SENSOR A5
#define DEBUG_LINE_FOLLOWER false
#if DEBUG_LINE_FOLLOWER
    #define SENSOR_INTERNAL_MS 1000L
#else
    #define SENSOR_INTERNAL_MS 10L
#endif
long lastExecution = 0L;
constexpr long MAXIMUM_SPEED = 150L;
constexpr int BASE_SPEED = 150;
constexpr float KP = 0.1f;
constexpr double MAXIMUM_SIGNAL_VALUE = 1024.0;

void setupLineFollower() {
    pinMode(LEFT_SENSOR, INPUT);
    pinMode(RIGHT_SENSOR, INPUT);
}

void loopLineFollower() {
    auto now = millis();
    if (lastExecution != 0 && ((now - lastExecution) < SENSOR_INTERNAL_MS)) {
        return;
    }

    auto leftSensorValue = (long)analogRead(LEFT_SENSOR);
    auto rightSensorValue = (long)analogRead(RIGHT_SENSOR);
    if (DEBUG_LINE_FOLLOWER) {
        Serial.print("Left sensor value: ");
        Serial.print(leftSensorValue);
        Serial.print(", Right sensor value: ");
        Serial.println(rightSensorValue);
    }

    // Findings:
    // - high value means black
    // - low value means white
    // - 1023 is the maximum value on Arduino Uno
    //
    // Assume that the background is white and the track is black.
    // Extreme cases:
    // - leftSensorValue = 0, rightSensorValue = 1023 -> turn left
    // - leftSensorValue = 1023, rightSensorValue = 0 -> turn right
    //
    // Normal case:
    // - leftSensorValue = 1023, rightSensorValue = 1023 -> go straight

    long error = leftSensorValue - rightSensorValue;
    int correction = round(KP * error);

    uint8_t leftSpeed = constrain(BASE_SPEED - correction, 0, 255);
    uint8_t rightSpeed = constrain(BASE_SPEED + correction, 0, 255);

    if (DEBUG_LINE_FOLLOWER) {
        Serial.print("Correction: ");
        Serial.println(correction);
        Serial.print("Left speed: ");
        Serial.print(leftSpeed);
        Serial.print(", Right speed: ");
        Serial.println(rightSpeed);
        Serial.println("");
    }

    leftMotor.setSpeed(leftSpeed);
    rightMotor.setSpeed(rightSpeed);

    lastExecution = now;
}

// -------------------------
// Infrared manual handling
// -------------------------
#define IR_RECEIVE_PIN 2
#define COMMAND_0 0x19
#define COMMAND_OK 0x1C
#define IS_IR_ACTIVE true

void setupManualInfraredRemote() {
    IrReceiver.begin(IR_RECEIVE_PIN, USE_DEFAULT_FEEDBACK_LED_PIN, DISABLE_LED_FEEDBACK);

    Serial.print("Ready to receive IR signals of protocols: ");
    printActiveIRProtocols(&Serial);
    Serial.print("at pin ");
    Serial.println(IR_RECEIVE_PIN);

    leftMotor.setSpeed(MAXIMUM_SPEED);
    leftMotor.run(FORWARD);

    rightMotor.setSpeed(MAXIMUM_SPEED);
    rightMotor.run(FORWARD);
}

void loopManualInfraredRemote() {
    if (!IrReceiver.decode()) {
        return;
    }

    if (IrReceiver.decodedIRData.protocol == UNKNOWN) {
        Serial.println("Received noise of an unknown (or not yet enabled) protocol");
        IrReceiver.printIRResultRawFormatted(&Serial, true);

        IrReceiver.resume();
        return;
    }

    IrReceiver.resume();
    IrReceiver.printIRResultShort(&Serial);
    IrReceiver.printIRSendUsage(&Serial);

    auto command = IrReceiver.decodedIRData.command;
    if (command == COMMAND_0) {
        leftMotor.setSpeed(0);
        rightMotor.setSpeed(0);
    } else if (command == COMMAND_OK) {
        leftMotor.run(MAXIMUM_SPEED);
        rightMotor.run(MAXIMUM_SPEED);
    }
}

void setup() {
    Serial.begin(115200);

    if (IS_IR_ACTIVE) {
        setupManualInfraredRemote();
    }
    setupLineFollower();
}

void loop() {
    if (IS_IR_ACTIVE) {
        loopManualInfraredRemote();
    }
    loopLineFollower();
}

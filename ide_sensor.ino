#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Arduino.h>
#include <cmath>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <AccelStepper.h>
#include <HTTPClient.h>

// --- WiFi Configurations ---
const char* ssid = "customer";
const char* password = "cus140268";
IPAddress static_ip_motor(192, 168, 81, 227);
IPAddress gateway_motor(192, 168, 81, 222);
IPAddress subnet_motor(255, 255, 255, 0);
// --- MQTT Configurations ---
const char* mqtt_server_motor = "192.168.81.236";
const int mqtt_port_motor = 1883;
const char* mqtt_user_motor = "";
const char* mqtt_pass_motor = "";
const char* mqtt_client_id_motor = "ESP32_Device_01";
const char* MQTT_COMMAND_TO_MOTOR_TOPIC = "esp32/commands_to_motor";
const char* MQTT_MOTOR_STATUS_TOPIC = "esp32/motor_status";
const char* MQTT_QC_DATA_RAW_TOPIC = "esp32/qc_data_raw";
const char* MQTT_CONNECTION_STATUS_TOPIC = "esp32/connection_status";
const char* DATABASE_API_URL = "http://192.168.81.236:8000/api/receive-sensor-data/";

WiFiClient espClientMotor;
PubSubClient clientMotor(espClientMotor);
// --- Pin Definitions ---
const int SENSOR_PIN = 17;

// --- เปลี่ยนแปลง PIN สำหรับไฟทาวเวอร์ ---
const int RED_LIGHT_PIN = 16;
const int GREEN_LIGHT_PIN = 15;
const int YELLOW_LIGHT_PIN = 2;

const int GREEN_BUTTON_PIN = 18;
const int YELLOW_BUTTON_PIN = 19;
const int RED_BUTTON_PIN = 23;

// --- Button Debounce Variables ---
unsigned long lastGreenButtonPressTime = 0;
unsigned long lastYellowButtonPressTime = 0;
bool greenButtonPressedFlag = false;
bool yellowButtonPressedFlag = false;
const unsigned long DEBOUNCE_DELAY = 50;
// --- Motor Pin Definitions ---
#define PUL1_PIN 25
#define DIR1_PIN 26
#define ENA1_PIN 27
#define PUL2_PIN 14
#define DIR2_PIN 12
#define ENA2_PIN 13
#define PUL3_PIN 32
#define DIR3_PIN 33
#define ENA3_PIN 4

AccelStepper stepper1(AccelStepper::DRIVER, PUL1_PIN, DIR1_PIN);
AccelStepper stepper2(AccelStepper::DRIVER, PUL2_PIN, DIR2_PIN);
AccelStepper stepper3(AccelStepper::DRIVER, PUL3_PIN, DIR3_PIN);

// --- LCD Setup ---
LiquidCrystal_I2C lcd(0x27, 16, 2);
// --- Timing for Frequency Measurement ---
volatile unsigned long lastPulseTime = 0;
volatile unsigned long pulseInterval = 0;
float currentFrequency = 0.0;
float filteredAverageFrequencyForQC = 0.0;
// NEW: ตัวแปรสำหรับเก็บค่าเฉลี่ยของความถี่ที่อยู่นอกช่วง
float failedAverageFrequency = 0.0;
float lastFailedPositionCm = 0.0;
float lastFailedFrequencyHz = 0.0;
const unsigned long MIN_PULSE_INTERVAL_US = 100000;
const unsigned long MAX_PULSE_INTERVAL_US = 2000000;
const float MAX_VALID_FREQUENCY = 1000.0;
bool isSensorAttached = false;

// --- LCD update timing ---
unsigned long lastDisplayUpdate = 0;
const unsigned long DISPLAY_UPDATE_INTERVAL = 500;

// --- Motor Control Variables ---
bool runMotor = false;
int currentMotor1Position = 0;
int currentMotor2Position = 0;
int currentMotor3Position = 0;

const float PULSES_PER_CM_M1 = 447.00;
const float STEPS_PER_DEGREE_M2 = 88.88;
const float STEPS_PER_DEGREE_M3 = 88.88;
unsigned long motorStateStartTime = 0;
// --- Durations for each phase ---
const unsigned long TOTAL_PAUSE_DURATION = 3500;
const unsigned long DELAY_BEFORE_SENSING = 500;
const unsigned long SENSING_AND_CALCULATE_DURATION = 2500;
const unsigned long DELAY_AFTER_SENSING = TOTAL_PAUSE_DURATION - DELAY_BEFORE_SENSING - SENSING_AND_CALCULATE_DURATION;
// --- Motor Sequence Management ---
struct MotorStep {
    int step_num;
    float distance_cm_m1;
    float target_angle_m2;
    float target_angle_m3;
    float target_frequency_hz;
};
const int MAX_MOTOR_STEPS = 20;
MotorStep motorSteps[MAX_MOTOR_STEPS];
int numMotorSteps = 0;
int motorSequenceStep = 0;
int interruptedMotorSequenceStep = 0;
float globalMaxHomingDistance = 0.0;
float dailyProductionTargetFreq = 0.0;
String sensorModelName = "default";
// --- Motor and Sensor Control State ---
enum MotorSensorState {
    IDLE,
    WAITING_FOR_BUTTON,
    MOVING,
    PAUSING_AND_SENSING,
    RED_STOPPED_WAITING_CHOICE,
};
MotorSensorState motorControlState = IDLE;

// --- Variables for Quality Check (QC) ---
float targetFrequencyHz;
bool qualityCheckFailed = false;
const float QC_ABSOLUTE_TOLERANCE_HZ = 0.30;

// --- Variables to store frequencies for averaging ---
const int MAX_COLLECTED_FREQUENCIES = 100;
float collectedFrequencies[MAX_COLLECTED_FREQUENCIES];
int collectedFreqCount = 0;
unsigned long lastFreqCollectionTime = 0;
const unsigned long FREQ_COLLECTION_INTERVAL_MS = 25;
// Variables for controlling Serial Monitor output
float previousDisplayedFreq = -1.0;
int previousDisplayedPos_M1 = -1;
int previousDisplayedPos_M2 = -1;
int previousDisplayedPos_M3 = -1;
MotorSensorState previousDisplayedState = IDLE;
bool hasPrintedTargetFreqInfo = false;
bool hasPrintedQC_FAILED_info = false;
float previousQCAverage = -1.0;
bool previousQCPassedStatus = false;

volatile bool forceStopMotors = false;

// --- Function Prototypes ---
void moveMotor1To(int targetPosition_M1);
bool moveMotors2And3To(int targetAngle_M2, int targetAngle_M3);
void IRAM_ATTR onPulse();
void IRAM_ATTR redButtonISR();
void controlQCFailLED(bool qcFails);
void resetMeasurementFlags();
void sortArray(float arr[], int n);
void setup_wifi_motor();
void reconnect_motor();
void mqtt_callback_motor(char* topic, byte* payload, unsigned int length);
bool parseStepsData(String stepsDataString);
void publish_motor_status();
void mqtt_on_connect(int rc);
void publishFinalResult(bool result);
void postMeasurementDataToDjango();

// --- แก้ไขฟังก์ชันควบคุมไฟทาวเวอร์ ---
// ฟังก์ชันนี้จะควบคุมเฉพาะไฟเขียวและเหลืองเท่านั้น
void controlTowerLight(bool green, bool yellow) {
    if (green) {
        digitalWrite(GREEN_LIGHT_PIN, LOW); // LOW = ON
    } else {
        digitalWrite(GREEN_LIGHT_PIN, HIGH); // HIGH = OFF
    }
    
    if (yellow) {
        digitalWrite(YELLOW_LIGHT_PIN, LOW); // LOW = ON
    } else {
        digitalWrite(YELLOW_LIGHT_PIN, HIGH); // HIGH = OFF
    }
}
// --- WiFi and MQTT related functions ---
void setup_wifi_motor() {
    delay(10);
    Serial.println();
    Serial.print("Connecting to ");
    Serial.println(ssid);
if (!WiFi.config(static_ip_motor, gateway_motor, subnet_motor)) {
        Serial.println("STA Failed to configure");
}

    WiFi.begin(ssid, password);
    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
}

    Serial.println("");
    Serial.println("WiFi connected");
    Serial.println("IP address: ");
    Serial.println(WiFi.localIP());
}

void mqtt_on_connect(int rc) {
    if (rc == 0) {
        Serial.println("MQTT Connected Successfully!");
StaticJsonDocument<256> statusDoc;
        statusDoc["device_id"] = mqtt_client_id_motor;
        statusDoc["status"] = "connected";
        statusDoc["timestamp"] = millis();
        statusDoc["ip_address"] = WiFi.localIP().toString();
        String statusOutput;
        serializeJson(statusDoc, statusOutput);
        clientMotor.publish(MQTT_CONNECTION_STATUS_TOPIC, statusOutput.c_str());
} else {
        Serial.print("MQTT connection failed, rc=");
        Serial.println(rc);
}
}

void mqtt_callback_motor(char* topic, byte* payload, unsigned int length) {
    Serial.print("Message arrived [");
    Serial.print(topic);
    Serial.print("] ");
char message[length + 1];
    for (int i = 0; i < length; i++) {
        message[i] = (char)payload[i];
}
    message[length] = '\0';
    Serial.println(message);
    StaticJsonDocument<1024> doc;
    DeserializationError error = deserializeJson(doc, message);
if (error) {
        Serial.print(F("deserializeJson() failed: "));
        Serial.println(error.f_str());
        return;
}

    const char* command = doc["command"];
    String received_device_id = doc["device_id"] | "unknown";
if (strcmp(command, "SET_MOTOR_SEQUENCE") == 0) {
        if (received_device_id == mqtt_client_id_motor) {
            globalMaxHomingDistance = doc["max_dist"];
dailyProductionTargetFreq = doc["target_freq"];
            String steps_data_str = doc["steps_data"].as<String>();

            Serial.print("Received SET_MOTOR_SEQUENCE command for this device ("); Serial.print(received_device_id); Serial.println(").");
Serial.print("        Max Homing Distance: "); Serial.print(globalMaxHomingDistance); Serial.println(" cm");
Serial.print("        Daily Target Freq: "); Serial.print(dailyProductionTargetFreq, 2);
            Serial.println(" Hz");
Serial.print("        Steps Data String: "); Serial.println(steps_data_str);
if (parseStepsData(steps_data_str)) {
                Serial.print("        Parsed ");
Serial.print(numMotorSteps);
                Serial.println(" motor steps.");
                for (int i = 0; i < numMotorSteps; i++) {
                    Serial.print("        Step ");
Serial.print(motorSteps[i].step_num);
                    Serial.print(": M1_Dist="); Serial.print(motorSteps[i].distance_cm_m1, 1);
                    Serial.print(", M2_Angle="); Serial.print(motorSteps[i].target_angle_m2, 1);
                    Serial.print(", M3_Angle="); Serial.print(motorSteps[i].target_angle_m3, 1);
                    Serial.print(", Target Freq="); Serial.print(motorSteps[i].target_frequency_hz, 2); Serial.println("Hz");
}

                runMotor = true;
Serial.println("Received Motor Sequence. Setting M1 to 140cm, M2/M3 to 90 degrees and waiting for button press.");
                moveMotor1To(140);
                moveMotors2And3To(90, 90);
motorControlState = WAITING_FOR_BUTTON;

                resetMeasurementFlags();
                controlQCFailLED(false);
                controlTowerLight(false, false); // ปิดไฟทั้งหมด
                
                StaticJsonDocument<256> ackDoc;
                ackDoc["command"] = "START_SESSION_SUCCESS";
                ackDoc["device_id"] = mqtt_client_id_motor;
                String ackOutput;
                serializeJson(ackDoc, ackOutput);
                clientMotor.publish(MQTT_COMMAND_TO_MOTOR_TOPIC, ackOutput.c_str());
} else {
                Serial.println("Failed to parse steps data. Motor sequence not started.");
runMotor = false;
                motorControlState = IDLE;
            }
        }
    } else if (strcmp(command, "STOP_MOTOR") == 0) {
        if (received_device_id == mqtt_client_id_motor) {
            Serial.println("Received explicit STOP_MOTOR command from Server. Halting motor sequence and restarting ESP32.");
// NEW: Removed delay(1000) and forceStopMotors = true; as they should be in the loop().
            ESP.restart();
} else {
            Serial.print("Received STOP_MOTOR for device ");
            Serial.print(received_device_id);
Serial.println(", but this is device ");
            Serial.println(mqtt_client_id_motor);
        }
    }
}

void reconnect_motor() {
    if (!clientMotor.connected()) {
        static unsigned long lastReconnectAttempt = 0;
if (millis() - lastReconnectAttempt > 5000) {
            lastReconnectAttempt = millis();
Serial.print("Attempting MQTT connection...");

            lcd.clear();
            lcd.setCursor(0, 0);
            lcd.print("Connecting MQTT");

            if (clientMotor.connect(mqtt_client_id_motor, mqtt_user_motor, mqtt_pass_motor)) {
                Serial.println("connected");
mqtt_on_connect(0);
                clientMotor.subscribe(MQTT_COMMAND_TO_MOTOR_TOPIC);
                Serial.print("Subscribed to: "); Serial.println(MQTT_COMMAND_TO_MOTOR_TOPIC);

                lcd.clear();

            } else {
                Serial.print("failed, rc=");
Serial.print(clientMotor.state());
                Serial.println(" try again in 5 seconds");

                lcd.clear();
                lcd.setCursor(0, 0);
                lcd.print("MQTT Failed");
                lcd.setCursor(0, 1);
                lcd.print("Retrying in 5s");
                delay(5000);
}
        }
    }
}

void moveMotor1To(int targetPosition_M1) {
    currentMotor1Position = (int)(stepper1.currentPosition() / PULSES_PER_CM_M1);
if (targetPosition_M1 == currentMotor1Position) {
        Serial.println("Motor 1 already at target position. Skipping movement.");
stepper1.disableOutputs();
        return;
    }

    long targetSteps = (long)(targetPosition_M1 * PULSES_PER_CM_M1);
    Serial.print("Moving M1 from ");
    Serial.print(currentMotor1Position);
    Serial.print("cm to ");
Serial.print(targetPosition_M1);
    Serial.print("cm (Target steps: ");
    Serial.print(targetSteps);
    Serial.println(")");
    stepper1.enableOutputs();
    stepper1.moveTo(targetSteps);
while (stepper1.distanceToGo() != 0) {
        if (forceStopMotors) {
            Serial.println("Motor 1 movement interrupted by forceStopMotors.");
stepper1.stop();
            stepper1.disableOutputs();
            return;
        }
        stepper1.run();
        yield();
    }

    currentMotor1Position = targetPosition_M1;
stepper1.disableOutputs();
}

bool moveMotors2And3To(int targetAngle_M2, int targetAngle_M3) {
    currentMotor2Position = (int)(stepper2.currentPosition() / STEPS_PER_DEGREE_M2);
    currentMotor3Position = (int)(stepper3.currentPosition() / STEPS_PER_DEGREE_M3);
bool m2_moved = false;
    bool m3_moved = false;
    bool m2_at_target = (targetAngle_M2 == currentMotor2Position);
    bool m3_at_target = (targetAngle_M3 == currentMotor3Position);
if (!m2_at_target) {
        long targetSteps_M2 = (long)(targetAngle_M2 * STEPS_PER_DEGREE_M2);
        stepper2.enableOutputs();
        stepper2.moveTo(targetSteps_M2);
m2_moved = true;
        Serial.print("Moving M2 from "); Serial.print(currentMotor2Position); Serial.print("deg to "); Serial.print(targetAngle_M2); Serial.print("deg (Target steps: "); Serial.print(targetSteps_M2); Serial.println(")");
} else {
        Serial.println("M2 already at target angle. Skipping movement.");
}

    if (!m3_at_target) {
        long targetSteps_M3 = (long)(targetAngle_M3 * STEPS_PER_DEGREE_M3);
stepper3.enableOutputs();
        stepper3.moveTo(targetSteps_M3);
        m3_moved = true;
        Serial.print("Moving M3 from ");
        Serial.print(currentMotor3Position); Serial.print("deg to "); Serial.print(targetAngle_M3); Serial.print("deg (Target steps: "); Serial.print(targetSteps_M3); Serial.println(")");
} else {
        Serial.println("M3 already at target angle. Skipping movement.");
}

    while ((m2_moved && stepper2.distanceToGo() != 0) || (m3_moved && stepper3.distanceToGo() != 0)) {
        if (forceStopMotors) {
            Serial.println("Motors 2 and 3 movement interrupted by forceStopMotors.");
stepper2.stop();
            stepper3.stop();
            stepper2.disableOutputs();
            stepper3.disableOutputs();
            return false;
        }
        if (m2_moved) stepper2.run();
        if (m3_moved) stepper3.run();
yield();
    }

    if (m2_moved) currentMotor2Position = targetAngle_M2;
    if (m3_moved) currentMotor3Position = targetAngle_M3;
if (currentMotor2Position != 0) {
        stepper2.disableOutputs();
} else {
        stepper2.enableOutputs();
}

    if (currentMotor3Position != 0) {
        stepper3.disableOutputs();
} else {
        stepper3.enableOutputs();
}

    Serial.print("M2 and M3 movements completed. Current positions: M2=");
    Serial.print(currentMotor2Position);
    Serial.print("deg, M3=");
    Serial.print(currentMotor3Position);
    Serial.println("deg.");

    return true;
}


void IRAM_ATTR onPulse() {
    unsigned long now = micros();
if (lastPulseTime != 0) {
        unsigned long measuredInterval = now - lastPulseTime;
if (measuredInterval >= MIN_PULSE_INTERVAL_US && measuredInterval <= MAX_PULSE_INTERVAL_US) {
            pulseInterval = measuredInterval;
}
    }
    lastPulseTime = now;
}

void IRAM_ATTR redButtonISR() {
    forceStopMotors = true;
}

void controlQCFailLED(bool qcFails) {
    qualityCheckFailed = qcFails;
}

void resetMeasurementFlags() {
    currentFrequency = 0.0;
    pulseInterval = 0;
    lastPulseTime = 0;
    collectedFreqCount = 0;
hasPrintedTargetFreqInfo = false;
    hasPrintedQC_FAILED_info = false;
    previousQCAverage = -1.0;
    previousQCPassedStatus = false;
    Serial.println("INFO: Measurement flags reset.");
}

void sortArray(float arr[], int n) {
    for (int i = 0; i < n - 1; i++) {
        for (int j = 0; j < n - i - 1; j++) {
            if (arr[j] > arr[j + 1]) {
                float temp = arr[j];
arr[j] = arr[j + 1];
                arr[j + 1] = temp;
}
        }
    }
}

bool parseStepsData(String stepsDataString) {
    Serial.print("DEBUG_PARSE: parseStepsData received string: ");
Serial.println(stepsDataString);
    numMotorSteps = 0;
    Serial.print("DEBUG_PARSE: numMotorSteps reset to: ");
    Serial.println(numMotorSteps);

    int startIndex = 0;
    int endIndex = 0;
int debug_loop_count = 0;

    while (true) {
        debug_loop_count++;
        Serial.print("DEBUG_PARSE: Loop #"); Serial.print(debug_loop_count);
Serial.print(", startIndex: "); Serial.print(startIndex);
        endIndex = stepsDataString.indexOf(',', startIndex);
        String segment;
if (endIndex == -1) {
            segment = stepsDataString.substring(startIndex);
Serial.print(", endIndex: -1 (Last segment), Segment: '"); Serial.print(segment); Serial.println("'");
        } else {
            segment = stepsDataString.substring(startIndex, endIndex);
Serial.print(", endIndex: "); Serial.print(endIndex);
            Serial.print(", Segment: '"); Serial.print(segment); Serial.println("'");
}

        segment.trim();
if (segment.length() > 0) {
            int firstColon = segment.indexOf(':');
int secondColon = segment.indexOf(':', firstColon + 1);
            if (firstColon != -1 && secondColon != -1) {
                if (numMotorSteps >= MAX_MOTOR_STEPS) {
                    Serial.println("ERROR: MAX_MOTOR_STEPS exceeded! Truncating steps.");
break;
                }
                motorSteps[numMotorSteps].step_num = segment.substring(0, firstColon).toInt();
motorSteps[numMotorSteps].distance_cm_m1 = segment.substring(firstColon + 1, secondColon).toFloat();
                motorSteps[numMotorSteps].target_angle_m2 = 90.0;
                motorSteps[numMotorSteps].target_angle_m3 = 90.0;
                motorSteps[numMotorSteps].target_frequency_hz = segment.substring(secondColon + 1).toFloat();
                numMotorSteps++;
Serial.print("DEBUG_PARSE: Parsed a step. numMotorSteps now: ");
                Serial.println(numMotorSteps);
            } else {
                Serial.println("ERROR_PARSE: Invalid step data format: Expected 'step:m1_dist:target_freq', got: " + segment);
}
        } else {
            Serial.println("DEBUG_PARSE: Empty segment (ignored).");
}

        if (endIndex == -1) {
            break;
}
        startIndex = endIndex + 1;
if (startIndex >= stepsDataString.length() && endIndex != -1) {
            Serial.println("DEBUG_PARSE: Reached end of string, but endIndex was not -1 (trailing comma or empty segment after last comma).");
break;
        }
    }
    Serial.print("DEBUG_PARSE: parseStepsData finished. Final numMotorSteps: ");
    Serial.println(numMotorSteps);
    return true;
}


// --- Setup ---
void setup() {
    Serial.begin(115200);

    setup_wifi_motor();
    clientMotor.setServer(mqtt_server_motor, mqtt_port_motor);
    clientMotor.setCallback(mqtt_callback_motor);
    lcd.init();
    lcd.backlight();
    lcd.setCursor(0, 0); lcd.print("System Initializing...");
delay(1000);
    lcd.clear();
    pinMode(SENSOR_PIN, INPUT_PULLUP);
    isSensorAttached = false;

    // --- แก้ไข pinMode สำหรับไฟทาวเวอร์ ---
    pinMode(RED_LIGHT_PIN, OUTPUT);
    pinMode(GREEN_LIGHT_PIN, OUTPUT);
    pinMode(YELLOW_LIGHT_PIN, OUTPUT);
    // ปิดไฟทั้งหมดตอนเริ่มต้น
    digitalWrite(RED_LIGHT_PIN, HIGH);
    digitalWrite(GREEN_LIGHT_PIN, HIGH);
    digitalWrite(YELLOW_LIGHT_PIN, HIGH);
    
    pinMode(GREEN_BUTTON_PIN, INPUT_PULLUP);
    pinMode(YELLOW_BUTTON_PIN, INPUT_PULLUP);
    pinMode(RED_BUTTON_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(RED_BUTTON_PIN), redButtonISR, FALLING);
stepper1.setEnablePin(ENA1_PIN);
    stepper1.setPinsInverted(true, false, true);
    stepper1.setMaxSpeed(23000);
    stepper1.setAcceleration(12000);
    stepper1.disableOutputs();

    stepper2.setMaxSpeed(13000);
    stepper2.setAcceleration(10000);
    stepper2.setEnablePin(ENA2_PIN);
    stepper2.setPinsInverted(false, false, true);

    stepper3.setMaxSpeed(13000);
    stepper3.setAcceleration(10000);
    stepper3.setEnablePin(ENA3_PIN);
    stepper3.setPinsInverted(true, false, true);
Serial.println("System Ready. Waiting for commands from server.");
    Serial.print("PULSES_PER_CM_M1: ");
    Serial.println(PULSES_PER_CM_M1, 2);
    Serial.print("STEPS_PER_DEGREE_M2: ");
    Serial.println(STEPS_PER_DEGREE_M2, 2);
    Serial.print("STEPS_PER_DEGREE_M3: ");
    Serial.println(STEPS_PER_DEGREE_M3, 2);
currentMotor1Position = 0;
    currentMotor2Position = 90;
    currentMotor3Position = 90;
    stepper1.setCurrentPosition((long)(currentMotor1Position * PULSES_PER_CM_M1));
    stepper2.setCurrentPosition((long)(currentMotor2Position * STEPS_PER_DEGREE_M2));
    stepper3.setCurrentPosition((long)(currentMotor3Position * STEPS_PER_DEGREE_M3));
    stepper2.disableOutputs();
    stepper3.disableOutputs();
Serial.print("Initial motor positions set to: M1=");
    Serial.print(currentMotor1Position); Serial.print("cm, M2=");
    Serial.print(currentMotor2Position); Serial.print("deg, M3=");
    Serial.print(currentMotor3Position); Serial.println("deg. M2/M3 unlocked.");

    motorControlState = IDLE;
    controlQCFailLED(false);
resetMeasurementFlags();

    previousDisplayedFreq = -1.0;
    previousDisplayedPos_M1 = -1;
    previousDisplayedPos_M2 = -1;
    previousDisplayedPos_M3 = -1;
    previousDisplayedState = IDLE;
    hasPrintedTargetFreqInfo = false;
hasPrintedQC_FAILED_info = false;
    previousQCAverage = -1.0;
    previousQCPassedStatus = false;
}

void loop() {
    reconnect_motor();
    clientMotor.loop();

    bool shouldUpdateSerial = false;

    if (forceStopMotors) {
        if (motorControlState != RED_STOPPED_WAITING_CHOICE) {
            Serial.println("Force stop detected. Halting operations.");
            interruptedMotorSequenceStep = motorSequenceStep;
            motorControlState = RED_STOPPED_WAITING_CHOICE;
            stepper1.disableOutputs();
            stepper2.stop();
            stepper2.disableOutputs();
            stepper3.stop();
            stepper3.disableOutputs();
            if (isSensorAttached) {
                detachInterrupt(digitalPinToInterrupt(SENSOR_PIN));
                isSensorAttached = false;
            }
            controlQCFailLED(false);
            resetMeasurementFlags();
        }
    }

    int currentGreenButtonReading = digitalRead(GREEN_BUTTON_PIN);
    if (currentGreenButtonReading == LOW && !greenButtonPressedFlag && (millis() - lastGreenButtonPressTime > DEBOUNCE_DELAY)) {
        greenButtonPressedFlag = true;
        lastGreenButtonPressTime = millis();
        if (motorControlState == WAITING_FOR_BUTTON) {
            Serial.println("Green Button Pressed (Debounced) in WAITING_FOR_BUTTON state. Initiating pre-sequence movements.");
            controlQCFailLED(false);
            resetMeasurementFlags();
            controlTowerLight(false, true); // เปิดไฟเหลือง, ปิดเขียว
            Serial.println("Pre-sequence: Moving M2/M3 simultaneously to 0 deg.");
            moveMotors2And3To(0, 0);
            if (forceStopMotors) { forceStopMotors = false; return;}
            Serial.println("Pre-sequence: Moving M1 to 0 cm.");
            moveMotor1To(0);
            if (forceStopMotors) { forceStopMotors = false; return;}
            Serial.println("Pre-sequence: Moving M1 back to 140 cm.");
            moveMotor1To(140);
            if (forceStopMotors) { forceStopMotors = false; return;}
            Serial.println("Pre-sequence: Moving M2/M3 simultaneously back to 90 deg.");
            moveMotors2And3To(90, 90);
            if (forceStopMotors) { forceStopMotors = false; return;}
            Serial.println("Pre-sequence complete. Starting main motor sequence from step 0.");
            motorSequenceStep = 0;
            if (numMotorSteps > 0) {
                moveMotor1To((int)motorSteps[motorSequenceStep].distance_cm_m1);
                if (forceStopMotors) { forceStopMotors = false; return;}
                moveMotors2And3To((int)motorSteps[motorSequenceStep].target_angle_m2,
                                  (int)motorSteps[motorSequenceStep].target_angle_m3);
                if (forceStopMotors) { forceStopMotors = false; return;}
                motorStateStartTime = millis();
                motorControlState = PAUSING_AND_SENSING;
            } else {
                Serial.println("No steps defined. Motor will remain idle.");
                runMotor = false;
                motorControlState = IDLE;
                controlTowerLight(false, false); // ปิดไฟเหลืองเมื่อไม่มีงาน
            }
        } else if (motorControlState == RED_STOPPED_WAITING_CHOICE) {
            Serial.println("Green Button Pressed (Debounced) in RED_STOPPED_WAITING_CHOICE state. Resuming sequence.");
            forceStopMotors = false;
            motorSequenceStep = interruptedMotorSequenceStep;
            if (motorSequenceStep < numMotorSteps) {
                Serial.print("Resuming from Step ");
                Serial.println(motorSteps[motorSequenceStep].step_num);
                moveMotor1To((int)motorSteps[motorSequenceStep].distance_cm_m1);
                if (forceStopMotors) { forceStopMotors = false; return;}
                moveMotors2And3To((int)motorSteps[motorSequenceStep].target_angle_m2,
                                  (int)motorSteps[motorSequenceStep].target_angle_m3);
                if (forceStopMotors) { forceStopMotors = false; return;}
                motorStateStartTime = millis();
                motorControlState = PAUSING_AND_SENSING;
            } else {
                Serial.println("Cannot resume: interrupted step is beyond defined steps. Returning to WAITING_FOR_BUTTON.");
                motorControlState = WAITING_FOR_BUTTON;
                stepper1.disableOutputs();
                stepper2.disableOutputs();
                stepper3.disableOutputs();
            }
            controlQCFailLED(false);
            resetMeasurementFlags();
        } else {
            Serial.print("Green Button Pressed (Debounced) but not in WAITING_FOR_BUTTON or RED_STOPPED_WAITING_CHOICE state. Current state: ");
            Serial.println(motorControlState);
        }
    } else if (currentGreenButtonReading == HIGH) {
        greenButtonPressedFlag = false;
    }

    int currentYellowButtonReading = digitalRead(YELLOW_BUTTON_PIN);
    if (currentYellowButtonReading == LOW && !yellowButtonPressedFlag && (millis() - lastYellowButtonPressTime > DEBOUNCE_DELAY)) {
        yellowButtonPressedFlag = true;
        lastYellowButtonPressTime = millis();
        if (motorControlState == RED_STOPPED_WAITING_CHOICE) {
            Serial.println("Yellow Button Pressed (Debounced) in RED_STOPPED_WAITING_CHOICE state. Resetting motors to home.");
            forceStopMotors = false;
            moveMotor1To(140);
            if (forceStopMotors) { forceStopMotors = false; return;}
            moveMotors2And3To(90, 90);
            if (forceStopMotors) { forceStopMotors = false; return;}
            motorControlState = WAITING_FOR_BUTTON;
            runMotor = true;
            controlQCFailLED(false);
            controlTowerLight(false, false); // ปิดไฟเหลืองเมื่อกลับสู่สถานะรอ
            resetMeasurementFlags();
        } else {
            Serial.print("Yellow Button Pressed (Debounced) but not in RED_STOPPED_WAITING_CHOICE state. Current state: ");
            Serial.println(motorControlState);
        }
    } else if (currentYellowButtonReading == HIGH) {
        yellowButtonPressedFlag = false;
    }

    if (!forceStopMotors && motorControlState != RED_STOPPED_WAITING_CHOICE) {
        stepper1.run();
        stepper2.run();
        stepper3.run();
    }

    unsigned long currentElapsedTime = millis() - motorStateStartTime;
    if (runMotor && motorControlState != RED_STOPPED_WAITING_CHOICE && !forceStopMotors) {
        switch (motorControlState) {
            case WAITING_FOR_BUTTON:
                break;
            case PAUSING_AND_SENSING:
                if (currentElapsedTime < DELAY_BEFORE_SENSING) {
                    if (isSensorAttached) {
                        Serial.println("Detaching interrupt (should not be attached in phase 1).");
                        detachInterrupt(digitalPinToInterrupt(SENSOR_PIN));
                        isSensorAttached = false;
                    }
                    resetMeasurementFlags();
                    if (motorSequenceStep < numMotorSteps) {
                        targetFrequencyHz = motorSteps[motorSequenceStep].target_frequency_hz;
                        if (!hasPrintedTargetFreqInfo) {
                            Serial.print("Target Frequency set to ");
                            Serial.print(targetFrequencyHz, 2);
                            Serial.print(" Hz (Step "); Serial.print(motorSteps[motorSequenceStep].step_num);
                            Serial.print(", Pos M1:"); Serial.print(motorSteps[motorSequenceStep].distance_cm_m1, 1);
                            Serial.print("cm, M2:"); Serial.print(currentMotor2Position);
                            Serial.print("deg, M3:"); Serial.print(currentMotor3Position);
                            Serial.println("deg).");
                            hasPrintedTargetFreqInfo = true;
                        }
                    } else {
                        targetFrequencyHz = 0.0;
                        if (!hasPrintedTargetFreqInfo) {
                            Serial.println("Warning: motorSequenceStep outside defined steps! Target Freq set to 0.0 Hz.");
                            hasPrintedTargetFreqInfo = true;
                        }
                    }
                }
                else if (currentElapsedTime >= DELAY_BEFORE_SENSING &&
                         currentElapsedTime < (DELAY_BEFORE_SENSING + SENSING_AND_CALCULATE_DURATION)) {
                    if (!isSensorAttached) {
                        Serial.print("Attaching interrupt for sensing at millis: ");
                        Serial.print(millis()); Serial.print(", micros: "); Serial.println(micros());
                        attachInterrupt(digitalPinToInterrupt(SENSOR_PIN), onPulse, RISING);
                        isSensorAttached = true;
                        pulseInterval = 0;
                        lastPulseTime = 0;
                    }

                    noInterrupts();
                    unsigned long intervalCopy = pulseInterval;
                    interrupts();
                    if (intervalCopy > 0) {
                        currentFrequency = (1000000.0 / (float)intervalCopy);
                    } else {
                        currentFrequency = 0.0;
                    }

                    if (currentFrequency > 0.01 && collectedFreqCount < MAX_COLLECTED_FREQUENCIES) {
                        if (millis() - lastFreqCollectionTime >= FREQ_COLLECTION_INTERVAL_MS) {
                            collectedFrequencies[collectedFreqCount] = currentFrequency;
                            collectedFreqCount++;
                            lastFreqCollectionTime = millis();
                        }
                    }
                }
                else if (currentElapsedTime >= (DELAY_BEFORE_SENSING + SENSING_AND_CALCULATE_DURATION) &&
                         currentElapsedTime < TOTAL_PAUSE_DURATION) {
                    if (isSensorAttached) {
                        Serial.println("Detaching interrupt after sensing.");
                        detachInterrupt(digitalPinToInterrupt(SENSOR_PIN));
                        isSensorAttached = false;
                    }

                    Serial.print("INFO: Collected Frequencies (");
                    Serial.print(collectedFreqCount);
                    Serial.println(" samples):");
                    for(int i = 0; i < collectedFreqCount; i++) {
                        Serial.print(collectedFrequencies[i], 2);
                        Serial.print(" Hz, ");
                    }
                    Serial.println();

                    int count_in_range = 0;
                    int count_out_range = 0;
                    float sum_in_range = 0.0;
                    float sum_out_range = 0.0;

                    bool qcPassedFinal = false;
                    bool isTimeout = (collectedFreqCount == 0);

                    if (targetFrequencyHz == 0.0) {
                        qcPassedFinal = isTimeout;
                        if (qcPassedFinal) {
                            filteredAverageFrequencyForQC = 0.0;
                            Serial.println("Quality Check: PASSED! (Target Freq is 0, No pulses detected)");
                        } else {
                            for(int i=0; i<collectedFreqCount; i++) {
                                sum_out_range += collectedFrequencies[i];
                            }
                            failedAverageFrequency = sum_out_range / collectedFreqCount;
                            Serial.println("Quality Check: FAILED! (Target Freq is 0, but pulses were detected)");
                        }
                    } else {
                        float lower_bound = targetFrequencyHz - QC_ABSOLUTE_TOLERANCE_HZ;
                        float upper_bound = targetFrequencyHz + QC_ABSOLUTE_TOLERANCE_HZ;
                        if (lower_bound < 0) lower_bound = 0;
                        for (int i = 0; i < collectedFreqCount; i++) {
                            if (collectedFrequencies[i] >= lower_bound && collectedFrequencies[i] <= upper_bound) {
                                count_in_range++;
                                sum_in_range += collectedFrequencies[i];
                            } else {
                                count_out_range++;
                                sum_out_range += collectedFrequencies[i];
                            }
                        }
                        if(count_in_range > 0) {
                            filteredAverageFrequencyForQC = sum_in_range / count_in_range;
                        } else {
                            filteredAverageFrequencyForQC = 0.0;
                        }
                        if (count_out_range > 0) {
                            failedAverageFrequency = sum_out_range / count_out_range;
                        } else {
                            failedAverageFrequency = 0.0;
                        }
                        qcPassedFinal = (count_in_range > count_out_range);
                        if (qcPassedFinal) {
                            Serial.println("Quality Check: PASSED! (Count In Range > Count Out of Range)");
                        } else {
                            Serial.println("Quality Check: FAILED! (Count In Range <= Count Out of Range)");
                        }
                        if (isTimeout) {
                            qcPassedFinal = false;
                            Serial.println("WARNING: Timeout - No valid frequency pulses detected.");
                        }
                    }

                    controlQCFailLED(!qcPassedFinal);
                    
                    // --- โค้ดที่เพิ่มใหม่เพื่อสรุปผลบน Serial Monitor ---
                    Serial.println("\n-------------------------------------------");
                    Serial.print("สรุปผล QC (ชิ้นงานที่ ");
                    Serial.print(motorSequenceStep + 1);
                    Serial.println("):");
                    Serial.print("  - ตำแหน่ง: ");
                    Serial.print(currentMotor1Position);
                    Serial.println(" cm");
                    Serial.print("  - ความถี่เป้าหมาย: ");
                    Serial.print(targetFrequencyHz, 2);
                    Serial.println(" Hz");
                    Serial.print("  - ความถี่ที่วัดได้ (เฉลี่ย): ");
                    Serial.print(filteredAverageFrequencyForQC, 2);
                    Serial.println(" Hz");
                    if (qcPassedFinal) {
                        Serial.println("  - ผลลัพธ์: ✅ PASSED");
                    } else {
                        Serial.print("  - ผลลัพธ์: ❌ FAILED (ความถี่ที่วัดได้นอกช่วงที่ยอมรับ)");
                        if (isTimeout) {
                          Serial.println(" - ไม่พบพัลส์!");
                        } else {
                          Serial.print(" - ค่าเฉลี่ยที่วัดได้: ");
                          Serial.print(failedAverageFrequency, 2);
                          Serial.println(" Hz");
                        }
                    }
                    Serial.println("-------------------------------------------\n");
                    // --- จบโค้ดที่เพิ่มใหม่ ---

                    StaticJsonDocument<512> qcDoc;
                    qcDoc["device_id"] = mqtt_client_id_motor;
                    qcDoc["type"] = "qc_data_raw";
                    qcDoc["qc_passed"] = qcPassedFinal;
                    qcDoc["target_frequency"] = targetFrequencyHz;
                    qcDoc["measured_freq_in_range"] = filteredAverageFrequencyForQC;
                    qcDoc["measured_freq_out_range"] = failedAverageFrequency;
                    qcDoc["failed_pos_cm"] = currentMotor1Position;
                    qcDoc["m2_pos"] = currentMotor2Position;
                    qcDoc["m3_pos"] = currentMotor3Position;
                    qcDoc["timeout"] = isTimeout;
                    qcDoc["count_in_range"] = count_in_range;
                    qcDoc["count_out_range"] = count_out_range;
                    JsonArray freqArray = qcDoc.createNestedArray("collected_frequencies");
                    for (int i = 0; i < collectedFreqCount; i++) {
                        freqArray.add(collectedFrequencies[i]);
                    }
                    qcDoc["sensor_model_name"] = sensorModelName;
                    qcDoc["current_step"] = motorSequenceStep + 1;
                    String qcOutput;
                    serializeJson(qcDoc, qcOutput);
                    clientMotor.publish(MQTT_QC_DATA_RAW_TOPIC, qcOutput.c_str());
                    Serial.print("Published QC result to MQTT: ");
                    Serial.println(qcOutput);

                    if (!qcPassedFinal) {
                        lastFailedPositionCm = currentMotor1Position;
                        lastFailedFrequencyHz = failedAverageFrequency;
                        Serial.println("Frequency check FAILED! Returning to home position (140cm, 90deg, 90deg) and waiting for button.");
                        
                        StaticJsonDocument<256> finalDoc;
                        finalDoc["device_id"] = mqtt_client_id_motor;
                        finalDoc["command"] = "SEQUENCE_FINISHED";
                        finalDoc["qc_passed"] = false;
                        finalDoc["total_steps"] = numMotorSteps;
                        finalDoc["failed_pos_cm"] = lastFailedPositionCm;
                        finalDoc["measured_freq_at_fail"] = lastFailedFrequencyHz;
                        finalDoc["target_frequency"] = targetFrequencyHz;
                        
                        String finalOutput;
                        serializeJson(finalDoc, finalOutput);
                        clientMotor.publish(MQTT_QC_DATA_RAW_TOPIC, finalOutput.c_str());
                        Serial.println("Published final FAILED SEQUENCE_FINISHED message to MQTT.");
                        
                        moveMotor1To(140);
                        if (forceStopMotors) { forceStopMotors = false; return;}
                        moveMotors2And3To(90, 90);
                        if (forceStopMotors) { forceStopMotors = false; return;}
                        motorControlState = WAITING_FOR_BUTTON;
                        resetMeasurementFlags();
                        controlQCFailLED(true);
                        runMotor = true;
                        controlTowerLight(false, false); // ปิดไฟเขียวและเหลือง
                        return;
                    }
                }
                else if (currentElapsedTime >= TOTAL_PAUSE_DURATION) {
                    Serial.println("Total pause duration complete. Moving to next position.");
                    if (isSensorAttached) {
                        detachInterrupt(digitalPinToInterrupt(SENSOR_PIN));
                        isSensorAttached = false;
                    }
                    motorSequenceStep++;
                    if (motorSequenceStep >= numMotorSteps) {
                        Serial.println("All steps completed. Returning all motors to default home positions and waiting for button.");
                        
                        StaticJsonDocument<256> finalDoc;
                        finalDoc["device_id"] = mqtt_client_id_motor;
                        finalDoc["command"] = "SEQUENCE_FINISHED";
                        finalDoc["qc_passed"] = true;
                        finalDoc["total_steps"] = numMotorSteps;
                        finalDoc["target_frequency"] = targetFrequencyHz;
                        finalDoc["measured_freq_at_fail"] = filteredAverageFrequencyForQC; // Assuming this is the overall average if all passed
                        String finalOutput;
                        serializeJson(finalDoc, finalOutput);
                        clientMotor.publish(MQTT_QC_DATA_RAW_TOPIC, finalOutput.c_str());
                        Serial.println("Published final PASSED SEQUENCE_FINISHED message to MQTT.");

                        moveMotor1To(140);
                        if (forceStopMotors) { forceStopMotors = false; return;}
                        moveMotors2And3To(90, 90);
                        if (forceStopMotors) { forceStopMotors = false; return;}
                        motorControlState = WAITING_FOR_BUTTON;
                        resetMeasurementFlags();
                        controlQCFailLED(false);
                        runMotor = true;
                        controlTowerLight(true, false); // เปิดไฟเขียว
                        return;
                    }
                    if (numMotorSteps > 0) {
                        moveMotor1To((int)motorSteps[motorSequenceStep].distance_cm_m1);
                        if (forceStopMotors) { forceStopMotors = false; return;}
                        moveMotors2And3To((int)motorSteps[motorSequenceStep].target_angle_m2,
                                          (int)motorSteps[motorSequenceStep].target_angle_m3);
                        if (forceStopMotors) { forceStopMotors = false; return;}
                    } else {
                        Serial.println("No steps defined. Cannot move to next position.");
                        runMotor = false;
                        motorControlState = IDLE;
                        stepper1.disableOutputs();
                        stepper2.disableOutputs();
                        stepper3.disableOutputs();
                        return;
                    }
                    motorStateStartTime = millis();
                    motorControlState = PAUSING_AND_SENSING;
                    controlTowerLight(false, true); // เปิดไฟเหลืองระหว่างทำงาน
                }
                break;
        }
    }

    if (millis() - lastDisplayUpdate >= DISPLAY_UPDATE_INTERVAL) {
        lcd.setCursor(0, 0);
        if (motorControlState == WAITING_FOR_BUTTON) {
            if (qualityCheckFailed) {
                lcd.print("QC FAILED!      ");
                lcd.setCursor(0, 1);
                char line2_buffer[17];
                snprintf(line2_buffer, sizeof(line2_buffer), "At %dcm %.2fHz", (int)lastFailedPositionCm, lastFailedFrequencyHz);
                lcd.print(line2_buffer);
            } else {
                lcd.print("PRESS START BTN ");
                lcd.setCursor(0, 1);
                lcd.print("                ");
            }
        } else if (motorControlState == RED_STOPPED_WAITING_CHOICE) {
            lcd.print("RED STOPPED!    ");
            lcd.setCursor(0, 1);
            lcd.print("                ");
        } else {
            lcd.print("Freq:");
            lcd.print(filteredAverageFrequencyForQC, 2);
            lcd.print(" Hz      ");
            lcd.setCursor(0, 1);
            lcd.print("M1:");
            lcd.print(currentMotor1Position);
            lcd.print("cm M2/3:");
            lcd.print(currentMotor2Position);
            lcd.print("deg");
        }

        bool shouldUpdateSerial = false;
        if ((qualityCheckFailed && (abs(lastFailedFrequencyHz - previousDisplayedFreq) > 0.01 || (int)lastFailedPositionCm != previousDisplayedPos_M1 || motorControlState != previousDisplayedState || !hasPrintedQC_FAILED_info)) ||
            (!qualityCheckFailed && (abs(filteredAverageFrequencyForQC - previousDisplayedFreq) > 0.01 || currentMotor1Position != previousDisplayedPos_M1 || currentMotor2Position != previousDisplayedPos_M2 || currentMotor3Position != previousDisplayedPos_M3 || motorControlState != previousDisplayedState || hasPrintedQC_FAILED_info))
           )
        {
            shouldUpdateSerial = true;
        }

        if (shouldUpdateSerial) {
            float freqToPrint = filteredAverageFrequencyForQC;
            int m1PosToPrint = currentMotor1Position;
            if (qualityCheckFailed) {
                freqToPrint = lastFailedFrequencyHz;
                m1PosToPrint = (int)lastFailedPositionCm;
                Serial.print("Freq = ");
                Serial.print(freqToPrint, 2);
                Serial.print(" Hz, Pos = M1:");
                Serial.print(m1PosToPrint);
                Serial.print("cm, M2:"); Serial.print(currentMotor2Position);
                Serial.print("deg, M3:"); Serial.print(currentMotor3Position);
                Serial.print("deg, State = ");
                Serial.print(motorControlState);
                Serial.println(", QC FAILED!");
                hasPrintedQC_FAILED_info = true;
            } else {
                Serial.print("Freq = ");
                Serial.print(freqToPrint, 2);
                Serial.print(" Hz, Pos = M1:");
                Serial.print(m1PosToPrint);
                Serial.print("cm, M2:"); Serial.print(currentMotor2Position);
                Serial.print("deg, M3:"); Serial.print(currentMotor3Position);
                Serial.print("deg, State = ");
                Serial.print(motorControlState);
                Serial.println();
                hasPrintedQC_FAILED_info = false;
            }
            previousDisplayedFreq = freqToPrint;
            previousDisplayedPos_M1 = m1PosToPrint;
            previousDisplayedPos_M2 = currentMotor2Position;
            previousDisplayedPos_M3 = currentMotor3Position;
            previousDisplayedState = motorControlState;
        }

        StaticJsonDocument<256> statusDoc;
        statusDoc["device_id"] = mqtt_client_id_motor;
        statusDoc["type"] = "motor_status";
        statusDoc["motor_state"] = (int)motorControlState;
        if (qualityCheckFailed) {
            statusDoc["m1_pos_cm"] = (int)lastFailedPositionCm;
            statusDoc["m2_pos"] = currentMotor2Position;
            statusDoc["m3_pos"] = currentMotor3Position;
            statusDoc["current_freq"] = lastFailedFrequencyHz;
        } else {
            statusDoc["m1_pos_cm"] = currentMotor1Position;
            statusDoc["m2_pos"] = currentMotor2Position;
            statusDoc["m3_pos"] = currentMotor3Position;
            statusDoc["current_freq"] = filteredAverageFrequencyForQC;
        }

        statusDoc["target_freq_for_step"] = targetFrequencyHz;
        statusDoc["quality_check_failed"] = qualityCheckFailed;
        statusDoc["daily_target"] = dailyProductionTargetFreq;
        statusDoc["current_step"] = motorSequenceStep;
        statusDoc["sensor_model_name"] = sensorModelName;
        String statusOutput;
        serializeJson(statusDoc, statusOutput);
        clientMotor.publish(MQTT_MOTOR_STATUS_TOPIC, statusOutput.c_str());
        lastDisplayUpdate = millis();
    }

    if (qualityCheckFailed) {
        static unsigned long lastToggleTime_QC = 0;
        const unsigned long blinkInterval_QC_Fail = 200;
        if (millis() - lastToggleTime_QC >= blinkInterval_QC_Fail) {
            lastToggleTime_QC = millis(); 
            digitalWrite(RED_LIGHT_PIN, !digitalRead(RED_LIGHT_PIN));
        }
    } else {
        digitalWrite(RED_LIGHT_PIN, HIGH);
    }
}
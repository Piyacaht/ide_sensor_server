#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <WebServer.h>
#include <cmath>
#include <HTTPClient.h>

const char* DATABASE_API_URL = "http://192.168.81.236:8000/api/receive-sensor-data/";
const char* DJANGO_START_SESSION_API = "http://192.168.81.236:8000/start_session/";
const char* ssid = "customer";
const char* password = "cus140268";
IPAddress static_ip(192, 168, 81, 226);
IPAddress gateway(192, 168, 81, 222);
IPAddress subnet(255, 255, 255, 0);

//  MQTT Configurations 
const char* mqtt_server = "192.168.81.236";
const int mqtt_port = 1883;
const char* mqtt_user = "";
const char* mqtt_pass = "";
const char* mqtt_client_id = "ESP32_Server_Controller";

const char* MQTT_COMMAND_TO_MOTOR_TOPIC = "esp32/commands_to_motor";
const char* MQTT_MOTOR_STATUS_TOPIC = "esp32/motor_status";
const char* MQTT_QC_DATA_RAW_TOPIC = "esp32/qc_data_raw";

WiFiClient espClient;
PubSubClient client(espClient);

WebServer server(80);
float prev_m1_pos_cm = -1.0;
float prev_current_freq = -1.0;
bool prev_quality_check_failed = false;
String prev_motor_state = "UNKNOWN";

bool overall_qc_failed = false;
int total_steps_in_sequence = 0;
float last_failed_pos_cm_overall = 0.0;

String current_session_id_from_django = "";
// เปลี่ยนเป็น String
int current_session_id = -1;

String motor_device_id_global = "";
String sensor_model_name_global = "";
float target_value_global = 0.0;


int user_id_global = -1;
int invoice_sensor_id_global = -1;

float latest_measured_freq = 0.0;
float latest_target_freq = 0.0;
float latest_failed_pos_cm = 0.0;
String latest_sensor_model_name = "N/A";

void setup_wifi();
void reconnect_mqtt();
void mqtt_callback(char* topic, byte* payload, unsigned int length);
void handlesetDistance();
void handleStopMotor();

void setup_wifi() {
    delay(10);
Serial.println("\nConnecting to WiFi...");
    if (!WiFi.config(static_ip, gateway, subnet)) {
        Serial.println("STA Failed to configure Static IP");
}
    WiFi.begin(ssid, password);
    int retries = 0;
while (WiFi.status() != WL_CONNECTED && retries < 20) {
        delay(500); Serial.print(".");
        retries++;
}
    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("\nWiFi connected");
Serial.print("IP address: "); Serial.println(WiFi.localIP());
    } else {
        Serial.println("\nFailed to connect to WiFi. Please check credentials and try again.");
}
}

void reconnect_mqtt() {
    while (!client.connected()) {
        Serial.print("Attempting MQTT connection...");
if (client.connect(mqtt_client_id, mqtt_user, mqtt_pass)) {
            Serial.println("connected");
            client.subscribe(MQTT_COMMAND_TO_MOTOR_TOPIC);
            client.subscribe(MQTT_QC_DATA_RAW_TOPIC);
Serial.print("Subscribed to: ");
            Serial.println(MQTT_COMMAND_TO_MOTOR_TOPIC);
            
            // NEW: เพิ่มการ Subscribe สำหรับ Topic QC Data
            client.subscribe(MQTT_QC_DATA_RAW_TOPIC);
client.subscribe(MQTT_MOTOR_STATUS_TOPIC);
            Serial.print("Subscribed to: ");
            Serial.println(MQTT_QC_DATA_RAW_TOPIC);

        } else {
            Serial.print("failed, rc=");
Serial.print(client.state());
            Serial.println(" try again in 5 seconds");
            delay(5000);
        }
    }
}

void handlesetDistance() {
  // ตรวจสอบว่าพารามิเตอร์ที่จำเป็นทั้งหมดถูกส่งมาหรือไม่
  // เพิ่ม "sensor_model_name" ในเงื่อนไข
  if (server.hasArg("device_id") && server.hasArg("max_dist") && server.hasArg("target_freq") && server.hasArg("steps_data") && server.hasArg("sensor_model_name")) {
    String device_id = server.arg("device_id");
float max_dist = server.arg("max_dist").toFloat();
    float target_freq = server.arg("target_freq").toFloat();
    String steps_data = server.arg("steps_data");
// ดึงค่า sensor_model_name ที่ส่งมาจากหน้าเว็บ
    String sensor_model_name = server.arg("sensor_model_name");
    sensor_model_name_global = sensor_model_name;
// เนื่องจากเพิ่มข้อมูล payload จึงควรเพิ่มขนาดของ StaticJsonDocument เป็น 512
    StaticJsonDocument<512> doc; 
    doc["command"] = "SET_MOTOR_SEQUENCE";
    doc["device_id"] = device_id;
doc["max_dist"] = max_dist;
    doc["target_freq"] = target_freq;
    doc["steps_data"] = steps_data;
    // เพิ่มบรรทัดนี้เพื่อใส่ชื่อรุ่นเซ็นเซอร์ลงใน payload
    doc["sensor_model_name"] = sensor_model_name;
String session_id = server.arg("session_id");
    current_session_id_from_django = session_id;

    String jsonOutput;
    serializeJson(doc, jsonOutput);
    client.publish(MQTT_COMMAND_TO_MOTOR_TOPIC, jsonOutput.c_str());

    Serial.print("Published to MQTT: ");
    Serial.println(jsonOutput);
server.send(200, "text/plain", "Command SET_MOTOR_SEQUENCE sent.");
  } else {
    // ถ้าพารามิเตอร์ไม่ครบ ให้แจ้งข้อผิดพลาด
    server.send(400, "text/plain", "Invalid arguments. Missing one or more required parameters.");
}
}

void handleStopMotor() {
    Serial.println("Received stopMotor command");
    if (server.hasArg("device_id")) {
        String device_id = server.arg("device_id");
StaticJsonDocument<256> doc;
        doc["command"] = "STOP_MOTOR";
        doc["device_id"] = device_id;
        String jsonOutput;
        serializeJson(doc, jsonOutput);
        client.publish(MQTT_COMMAND_TO_MOTOR_TOPIC, jsonOutput.c_str());
        Serial.print("Published to MQTT: ");
        Serial.println(jsonOutput);
server.send(200, "text/plain", "Command STOP_MOTOR sent.");
    } else {
        server.send(400, "text/plain", "Missing device_id argument");
}
}

void mqtt_callback(char* topic, byte* payload, unsigned int length) {
    // Convert byte array payload to String
    String message = "";
for (int i = 0; i < length; i++) {
        message += (char)payload[i];
}
    
    // Deserialize JSON payload
    StaticJsonDocument<1024> doc;
DeserializationError error = deserializeJson(doc, message);
    if (error) {
        Serial.print(F("deserializeJson() failed: "));
        Serial.println(error.f_str());
        return;
}

    String motor_device_id = doc["device_id"] | "unknown";
    String received_command = doc["command"] | "";
if (String(topic) == MQTT_COMMAND_TO_MOTOR_TOPIC) {
        if (received_command == "SET_MOTOR_SEQUENCE") {
            overall_qc_failed = false;
last_failed_pos_cm_overall = 0.0;
            String steps_data_str = doc["steps_data"].as<String>();
            total_steps_in_sequence = 0;
for (int i = 0; i < steps_data_str.length(); i++) {
                if (steps_data_str.charAt(i) == ',') {
                    total_steps_in_sequence++;
}
            }
            total_steps_in_sequence++;
Serial.print("New sequence command received. Total steps to check: ");
            Serial.println(total_steps_in_sequence);
}
        
    } else if (String(topic) == MQTT_MOTOR_STATUS_TOPIC) {
        String motor_state = doc["motor_state"] |
"N/A";
        float m1_pos_cm = doc["m1_pos_cm"] | 0.0;
        float current_freq = doc["current_freq"] | 0.0;
        bool quality_check_failed = doc["quality_check_failed"] | false;
int current_step = doc["current_step"] | -1;
        
        // Check for significant changes before printing
        if (abs(m1_pos_cm - prev_m1_pos_cm) > 1.0 || 
            abs(current_freq - prev_current_freq) > 0.05 || 
            quality_check_failed != prev_quality_check_failed || 
            motor_state != prev_motor_state) {
            
            
Serial.print("Motor Status from ");
            Serial.print(motor_device_id); Serial.print(": ");
            Serial.print("State: "); Serial.print(motor_state);
            Serial.print(", M1 Pos: "); Serial.print(m1_pos_cm, 2);
Serial.print(" cm, Current Freq: "); Serial.print(current_freq, 2);
            Serial.print(", QC Failed: "); Serial.println(quality_check_failed ? "YES" : "NO");
// Update previous state variables
            prev_m1_pos_cm = m1_pos_cm;
prev_current_freq = current_freq;
            prev_quality_check_failed = quality_check_failed;
            prev_motor_state = motor_state;
        }
        
    } else if (String(topic) == MQTT_QC_DATA_RAW_TOPIC) {
        
        // --- Debug code added by user ---
        Serial.println("\n--- START RAW JSON PAYLOAD ---");
Serial.println(message);
        Serial.println("--- END RAW JSON PAYLOAD ---");
        // -------------------------------
        
        String motor_device_id_qc = doc["device_id"] |"unknown";
        // Get values from the received JSON Payload
        float measured_freq_in_range = doc.containsKey("measured_freq_in_range") ? doc["measured_freq_in_range"].as<float>() : 0.0;
        float measured_freq_out_range = doc.containsKey("measured_freq_out_range") ? doc["measured_freq_out_range"].as<float>() : 0.0;
        latest_target_freq = doc.containsKey("target_frequency") ? doc["target_frequency"].as<float>() : 0.0;

        float failed_pos_cm = doc["failed_pos_cm"] | 0.0;
        bool is_timeout = doc["timeout"] | false;
        bool qc_passed_local = doc["qc_passed"] | false;
// --- Debug code for retrieved values ---
        Serial.print("Debug: motor_device_id_qc = ");
        Serial.println(motor_device_id_qc);
Serial.print("Debug: measured_freq_in_range = ");
        Serial.println(measured_freq_in_range);
        Serial.print("Debug: measured_freq_out_range = ");
        Serial.println(measured_freq_out_range);
        Serial.print("Debug: target_freq_from_motor = ");
        Serial.println(latest_target_freq);
// ใช้ตัวแปร global ที่แก้ไขแล้ว
        Serial.print("Debug: failed_pos_cm = ");
        Serial.println(failed_pos_cm);
        Serial.print("Debug: is_timeout = ");
Serial.println(is_timeout ? "true" : "false");
        Serial.print("Debug: qc_passed_local = ");
        Serial.println(qc_passed_local ? "true" : "false");
        Serial.print("Debug: sensor_model_name_from_esp32 = ");
        Serial.println(sensor_model_name_global);
// ------------------------------------
        
        if (!qc_passed_local) {
            overall_qc_failed = true;
last_failed_pos_cm_overall = failed_pos_cm;
        }
        
        // Send data to external database (Django)
        if (current_session_id_from_django != "") { 
            
            WiFiClient client_for_http_2;
HTTPClient http_2;
            http_2.begin(client_for_http_2, DATABASE_API_URL);
            http_2.addHeader("Content-Type", "application/json");

            StaticJsonDocument<1024> dbPayload;
            dbPayload["session_id"] = current_session_id_from_django;
            dbPayload["device_id"] = motor_device_id_qc;
// แก้ไข: ใช้ตัวแปร global 'latest_target_freq'
            dbPayload["target_frequency"] = latest_target_freq;
dbPayload["is_timeout"] = is_timeout;
            dbPayload["qc_passed_local"] = qc_passed_local;
            dbPayload["sensor_model_name"] = sensor_model_name_global;

            if (qc_passed_local) {
                dbPayload["position_cm"] = 0.0;
dbPayload["measured_frequency"] = measured_freq_in_range;
            } else {
                dbPayload["position_cm"] = failed_pos_cm;
dbPayload["measured_frequency"] = measured_freq_out_range;
            }
            
            String requestBody;
serializeJson(dbPayload, requestBody);
            Serial.print("Sending final measurement data to Django: ");
            Serial.println(requestBody);
            http_2.POST(requestBody);
            http_2.end();
} else {
            Serial.println("Warning: Cannot save data, session ID from Django is missing.");
}
    }
}

void setup() {
    Serial.begin(115200);
    Serial.println("--- ESP32 SERVER UNIT (Web Control to MQTT) ---");
Serial.println("Initializing setup...");
    setup_wifi();
    client.setServer(mqtt_server, mqtt_port);
    client.setCallback(mqtt_callback);
    server.on("/setDistance", HTTP_GET, handlesetDistance);
    server.on("/stopMotor", HTTP_GET, handleStopMotor);
    server.begin();
    Serial.println("HTTP server started");
Serial.println("Server Unit Ready. Waiting for commands from web.");

    current_session_id_from_django = "";
}

void loop() {
    if (!client.connected()) {
        reconnect_mqtt();
}
    client.loop();
    server.handleClient();
}
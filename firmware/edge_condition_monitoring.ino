//Lakshman Shrestha
/* Includes ---------------------------------------------------------------- */
#include <EDGE-INTELLIGENT_CONDITION_MONITORING_SYSTEM_TinyML__inferencing.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <PZEM004Tv30.h>
#include <arduinoFFT.h>

// =========================================================================
// 1. HARDWARE & BUZZER POLARITY CONFIGURATION
// =========================================================================
#define BUZZER_PIN 5  
#define BUZZER_ON  LOW   
#define BUZZER_OFF HIGH 

#define LED_GREEN_NORMAL 13
#define LED_RED_MILD 14
#define LED_RED_HEAVY 27

// =========================================================================
// 2. MOTOR SAFETY THRESHOLDS
// =========================================================================
const float THRESHOLD_CURRENT_A = 1.65; // Max current threshold for flatline alarm

// =========================================================================
// 3. NETWORK & IOT CONFIGURATION
// =========================================================================
const char* ssid = "xxxxx";
const char* password = "xxxxx";

const char* mqtt_server = "xxx";
const char* mqtt_client_id = "xxx";
const char* mqtt_username = "xxxx";
const char* mqtt_password = "xxxxx";
const char* publish_topic = "xxxxxx";

WiFiClient espClient;
PubSubClient client(espClient);

unsigned long lastUploadTime = 0;
const unsigned long UPLOAD_INTERVAL_MS = 15000; 

// =========================================================================
// 4. SENSOR & AI BUFFER CONFIGURATION
// =========================================================================
#define ONE_WIRE_BUS 4 
Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified(12345);
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature tempSensor(&oneWire);

HardwareSerial PZEM_UART(2);

const uint16_t FFT_SAMPLES = 256;          
const double SAMPLING_FREQ = 800.0;        
unsigned int sampling_period_us;           

double vReal[FFT_SAMPLES];
double vImag[FFT_SAMPLES];
ArduinoFFT<double> FFT = ArduinoFFT<double>(vReal, vImag, FFT_SAMPLES, SAMPLING_FREQ);

float features[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];

// =========================================================================
// HELPER FUNCTIONS
// =========================================================================

// UART Multiplexer with inter-frame delay for reliable Current + Power polling
float readPhase(int rxPin, int txPin, float &power_W) {
    PZEM_UART.end(); 
    delay(10);
    PZEM004Tv30 pzem(PZEM_UART, rxPin, txPin); 
    delay(40); 
    
    float current_Amps = pzem.current();
    delay(25); 
    float active_Power = pzem.power();
    
    // Fallback: If power register times out, estimate from 230V * Current * 0.8 PF
    if (isnan(active_Power) && !isnan(current_Amps) && current_Amps > 0.1) {
        power_W = 230.0 * current_Amps * 0.80;
    } else {
        power_W = isnan(active_Power) ? 0.00 : active_Power;
    }
    
    return isnan(current_Amps) ? 0.00 : current_Amps;
}

float clampToScale(float value, float min_val, float max_val) {
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
}

int raw_feature_get_data(size_t offset, size_t length, float *out_ptr) {
    memcpy(out_ptr, features + offset, length * sizeof(float));
    return 0;
}

void beepWiFiConnected() {
  for(int i=0; i<3; i++) { 
    digitalWrite(BUZZER_PIN, BUZZER_ON); delay(100); 
    digitalWrite(BUZZER_PIN, BUZZER_OFF); delay(100); 
  }
}

void beepWiFiDisconnected() {
  for(int i=0; i<2; i++) { 
    digitalWrite(BUZZER_PIN, BUZZER_ON); delay(800); 
    digitalWrite(BUZZER_PIN, BUZZER_OFF); delay(400); 
  }
}

void beepMildOperation() {
  digitalWrite(BUZZER_PIN, BUZZER_ON); delay(300); 
  digitalWrite(BUZZER_PIN, BUZZER_OFF);
}

void beepHeavyOperation() {
  for(int i=0; i<4; i++) { 
    digitalWrite(BUZZER_PIN, BUZZER_ON); delay(50); 
    digitalWrite(BUZZER_PIN, BUZZER_OFF); delay(50); 
  }
}

void reconnect() {
  while (!client.connected()) {
    if (WiFi.status() != WL_CONNECTED) {
       Serial.println("WiFi Lost. Reconnecting...");
       beepWiFiDisconnected();
       WiFi.begin(ssid, password);
       delay(5000); 
       continue; 
    }
    Serial.print("Attempting MQTT connection...");
    if (client.connect(mqtt_client_id, mqtt_username, mqtt_password)) {
      Serial.println("connected");
    } else {
      Serial.print("failed, rc=");
      Serial.print(client.state());
      delay(5000);
    }
  }
}

// =========================================================================
// SETUP
// =========================================================================
void setup() {
    Serial.begin(115200);
    
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, BUZZER_OFF);

    pinMode(LED_GREEN_NORMAL, OUTPUT);
    pinMode(LED_RED_MILD, OUTPUT);
    pinMode(LED_RED_HEAVY, OUTPUT);
    digitalWrite(LED_GREEN_NORMAL, LOW);
    digitalWrite(LED_RED_MILD, LOW);
    digitalWrite(LED_RED_HEAVY, LOW);
    
    Wire.begin(21, 22);
    accel.begin();
    accel.setRange(ADXL345_RANGE_16_G);        
    accel.setDataRate(ADXL345_DATARATE_800_HZ); 
    sampling_period_us = round(1000000.0 / SAMPLING_FREQ);
    
    tempSensor.begin();
    tempSensor.setResolution(12);
    tempSensor.setWaitForConversion(false); 

    Serial.println("Connecting to Eexman...");
    WiFi.begin(ssid, password);
    while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
    Serial.println("\nWiFi connected!");
    beepWiFiConnected();

    client.setServer(mqtt_server, 1883);
    client.setBufferSize(512); 

    for(int i = 0; i < EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE; i++) {
        features[i] = 0.0;
    }
}

// =========================================================================
// MAIN LOOP
// =========================================================================
void loop() {
    if (!client.connected()) { reconnect(); }
    client.loop();

    // ---------------------------------------------------------------------
    // 1. SENSOR DATA ACQUISITION
    // ---------------------------------------------------------------------
    tempSensor.requestTemperatures();
    float temp_C = tempSensor.getTempCByIndex(0);
    
    float pwrL1_W = 0.0, pwrL2_W = 0.0, pwrL3_W = 0.0;
    float currL1_A = readPhase(16, 17, pwrL1_W);
    float currL2_A = readPhase(25, 26, pwrL2_W);
    float currL3_A = readPhase(32, 33, pwrL3_W);
    
    float total_power_W = pwrL1_W + pwrL2_W + pwrL3_W;

    // Dual Vibration Calculation:
    // 1) tinyml_vibRMS_ms2 matches the EXACT formula used during dataset collection
    // 2) true_vibRMS_ms2 uses AC coupling for accurate velocity (mm/s) on the dashboard
    float sumSq_tinyml = 0.0;
    double rawZ[FFT_SAMPLES];
    unsigned long microseconds;
    
    for (int i = 0; i < FFT_SAMPLES; i++) {
      microseconds = micros(); 
      sensors_event_t event;
      accel.getEvent(&event);
      
      float az_g = (event.acceleration.z / SENSORS_GRAVITY_STANDARD) - 1.0; 
      sumSq_tinyml += (az_g * az_g);
      
      rawZ[i] = event.acceleration.z;
      vReal[i] = az_g; 
      vImag[i] = 0.0;
      while (micros() - microseconds < sampling_period_us) { }
    }
    
    float rms_g_tinyml = sqrt(sumSq_tinyml / FFT_SAMPLES);
    float tinyml_vibRMS_ms2 = rms_g_tinyml * SENSORS_GRAVITY_STANDARD;

    float sum_accel = 0.0;
    for (int i = 0; i < FFT_SAMPLES; i++) sum_accel += rawZ[i];
    float mean_accel = sum_accel / FFT_SAMPLES;

    float sumSq_true = 0.0;
    for (int i = 0; i < FFT_SAMPLES; i++) {
        float ac_z = rawZ[i] - mean_accel;
        sumSq_true += (ac_z * ac_z);
    }
    float true_vibRMS_ms2 = sqrt(sumSq_true / FFT_SAMPLES);

    FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
    FFT.compute(FFTDirection::Forward);
    FFT.complexToMagnitude();
    float dominantFreq_Hz = FFT.majorPeak();

    float vibVelocity_mms = 0.0;
    if (dominantFreq_Hz >= 5.0) { 
        vibVelocity_mms = (true_vibRMS_ms2 * 1000.0) / (2.0 * PI * dominantFreq_Hz);
    }

    // ---------------------------------------------------------------------
    // 2. DETERMINISTIC MATH SCALES
    // ---------------------------------------------------------------------
    float s_temp = 1.0 + ((temp_C - 40.0) / (95.0 - 40.0)) * 9.0;
    s_temp = clampToScale(s_temp, 1.0, 10.0);

    float s_vib = 1.0 + ((vibVelocity_mms - 5.0) / (25.0 - 5.0)) * 9.0;
    if (vibVelocity_mms < 5.0) s_vib = 1.0;
    s_vib = clampToScale(s_vib, 1.0, 10.0);

    float max_I = max(currL1_A, max(currL2_A, currL3_A));
    float s_current = 1.0;
    if (max_I <= 1.6) {
        s_current = 1.0 + (max_I / 1.6) * 3.0; 
    } else {
        s_current = 4.0 + ((max_I - 1.6) / (1.65 - 1.6)) * 6.0; 
    }
    s_current = clampToScale(s_current, 1.0, 10.0);

    float avg_amps = (currL1_A + currL2_A + currL3_A) / 3.0;
    float s_unb = 1.0;
    float unb_pct = 0.0;
    if (avg_amps > 0.1) { 
        float max_dev = max(abs(currL1_A - avg_amps), max(abs(currL2_A - avg_amps), abs(currL3_A - avg_amps)));
        unb_pct = (max_dev / avg_amps) * 100.0;
        
        s_unb = 1.0 + ((unb_pct - 6.0) / (20.0 - 6.0)) * 9.0;
        if (unb_pct < 6.0) s_unb = 1.0;
    }
    s_unb = clampToScale(s_unb, 1.0, 10.0);

    // ---------------------------------------------------------------------
    // 3. EDGE IMPULSE TINYML INFERENCE
    // ---------------------------------------------------------------------
    int num_features = 6;
    for (int i = 0; i < EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - num_features; i++) {
        features[i] = features[i + num_features];
    }
    
    int last_index = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - num_features;
    features[last_index + 0] = currL1_A;
    features[last_index + 1] = currL2_A;
    features[last_index + 2] = currL3_A;
    features[last_index + 3] = temp_C;
    features[last_index + 4] = tinyml_vibRMS_ms2; 
    features[last_index + 5] = dominantFreq_Hz;

    signal_t features_signal;
    features_signal.total_length = sizeof(features) / sizeof(features[0]);
    features_signal.get_data = &raw_feature_get_data;

    ei_impulse_result_t result = { 0 };
    EI_IMPULSE_ERROR res = run_classifier(&features_signal, &result, false);
    float tinyml_score = clampToScale((res == EI_IMPULSE_OK) ? result.classification[0].value : 1.0, 1.0, 10.0);

    // ---------------------------------------------------------------------
    // 4. COMPOSITE ENGINE & SAFETY INTERLOCK
    // ---------------------------------------------------------------------
    float composite_index = max(s_temp, max(s_vib, max(s_current, s_unb)));
    
    String hw_status = "";
    String stress_status = "";

    digitalWrite(LED_GREEN_NORMAL, LOW);
    digitalWrite(LED_RED_MILD, LOW);
    digitalWrite(LED_RED_HEAVY, LOW);

    // Machine Offline Catch
    if (avg_amps < 0.1) {
        hw_status = "OFF";
        stress_status = "INACTIVE";
        
        s_temp = 0.0; s_vib = 0.0; s_current = 0.0; 
        s_unb = 0.0; tinyml_score = 0.0; composite_index = 0.0;
        total_power_W = 0.0;

        digitalWrite(LED_GREEN_NORMAL, HIGH); 
        digitalWrite(BUZZER_PIN, BUZZER_OFF); 
    } 
    // CRITICAL OVER-CURRENT FLATLINE TONE (> 1.65A on any phase)
    else if (max_I > THRESHOLD_CURRENT_A) {
        hw_status = "OVER_CURRENT";
        stress_status = "CRITICAL";
        composite_index = 10.0;
        
        digitalWrite(LED_RED_HEAVY, HIGH);
        // Latches buzzer ON continuously (flatline tone) while max_I > 1.65A
        digitalWrite(BUZZER_PIN, BUZZER_ON); 
        Serial.println("CRITICAL FAULT: MAX CURRENT > 1.65A (FLATLINE ALARM)");
    }
    // Normal / Active Running Logic
    else {
        // Ensure flatline buzzer is turned off before evaluating normal/pulsed states
        digitalWrite(BUZZER_PIN, BUZZER_OFF);

        if (s_temp >= 9.0) hw_status = "OVER_TEMP";
        else if (s_vib >= 9.0) hw_status = "HIGH_VIBRATION";
        else hw_status = "RUNNING";

        if (composite_index >= 9.0) {
            stress_status = "CRITICAL";
            digitalWrite(LED_RED_HEAVY, HIGH);
            beepHeavyOperation(); 
        } 
        else if (avg_amps >= 1.30) {
            stress_status = "HEAVY_LOAD";
            digitalWrite(LED_RED_HEAVY, HIGH);
            beepHeavyOperation(); 
        } 
        else if (avg_amps > 1.08 && avg_amps < 1.30) {
            stress_status = "MILD_LOAD";
            digitalWrite(LED_RED_MILD, HIGH);
            beepMildOperation(); 
        } 
        else {
            stress_status = "NORMAL";
            digitalWrite(LED_GREEN_NORMAL, HIGH);
        }
    }

    String status_msg = "HW:" + hw_status + "_|_STRESS:" + stress_status;

    // ---------------------------------------------------------------------
    // 5. MQTT THINGSPEAK UPLOAD 
    // ---------------------------------------------------------------------
    unsigned long currentMillis = millis();
    if (currentMillis - lastUploadTime >= UPLOAD_INTERVAL_MS) {
        lastUploadTime = currentMillis;

        if (client.connected()) {
            String payload = "field1=" + String(currL1_A, 2) +
                             "&field2=" + String(currL2_A, 2) +
                             "&field3=" + String(currL3_A, 2) +
                             "&field4=" + String(total_power_W, 2) +
                             "&field5=" + String(temp_C, 2) +
                             "&field6=" + String(vibVelocity_mms, 2) +
                             "&field7=" + String(tinyml_score, 2) +
                             "&field8=" + String(composite_index, 2) +
                             "&status=" + status_msg +
                             "&key=A3V4SLQ02G1Y57IQ";

            if (client.publish(publish_topic, payload.c_str())) {
                Serial.printf("Published | Max I: %.2fA | Power: %.1fW | TinyML: %.2f | Stress: %.2f | %s\n", 
                              max_I, total_power_W, tinyml_score, composite_index, status_msg.c_str());
            } else {
                Serial.println("MQTT Publish: Failed");
            }
        }
    }
}
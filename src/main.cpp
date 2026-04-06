#include <Arduino.h>
#include "BluetoothSerial.h"
#include "esp32-hal.h"
#include <QMC5883LCompass.h>
#include <Wire.h>

QMC5883LCompass compass;
BluetoothSerial SerialBT;

// Pins
const byte STEP_L = 14; const byte DIR_L = 12;
const byte STEP_R = 27; const byte DIR_R = 26;
const byte EN = 13; const byte RELAY_PIN = 25;

// --- MOTOR VARIABLES ---
volatile long Zspeed[2] = {0, 0};      
volatile long currentSpeed[2] = {0, 0}; 
volatile long activeAccel[2] = {35, 35}; 
volatile bool Zdir[2] = {true, true};
long stepAccumulator[2] = {0, 0};

// --- TUNED PARAMETERS ---
const long BASE_ACCEL = 35; 
const long BASE_DECCEL = 67; 
unsigned long lastBtCmdMs = 0;
const unsigned long BT_TIMEOUT = 600; 

// --- COMPASS VARIABLES ---
bool compassEnabled = false;
float compassGain = 0.0;
float targetHeading = -1.0;
float currentCompassHeading = 0.0;
unsigned long lastCompassSentMs = 0;
hw_timer_t *Timer0_Cfg = NULL;

TaskHandle_t CompassTask;
portMUX_TYPE compassMux = portMUX_INITIALIZER_UNLOCKED;
volatile float sharedHeading = 0.0; // Accessed by both cores
const int TRIG_PIN = 5; // Example pins - check your board!
const int ECHO_PIN = 18;
volatile int sharedDistance = 999; // Distance in cm

// ISR for Pulse Generation and Ramping
void IRAM_ATTR Timer0_ISR() {
  for (int i = 0; i < 2; i++) {
    long diff = Zspeed[i] - currentSpeed[i];

    if (diff != 0) {
        if (diff > 0) {
            currentSpeed[i] += activeAccel[i];
            if (currentSpeed[i] > Zspeed[i]) currentSpeed[i] = Zspeed[i];
        } 
        else {
            currentSpeed[i] -= BASE_DECCEL; 
            if (currentSpeed[i] < Zspeed[i]) currentSpeed[i] = Zspeed[i];
            if (currentSpeed[i] < 0) currentSpeed[i] = 0;
        }
    }

    if (currentSpeed[i] > 10) {
      digitalWrite(i == 0 ? DIR_L : DIR_R, Zdir[i] ? HIGH : LOW);
      stepAccumulator[i] += currentSpeed[i];
      if (stepAccumulator[i] >= 1000000L) {
        stepAccumulator[i] -= 1000000L;
        int pin = (i == 0) ? STEP_L : STEP_R;
        digitalWrite(pin, HIGH);
        ets_delay_us(2); 
        digitalWrite(pin, LOW);
      }
    } else {
      currentSpeed[i] = 0;
      stepAccumulator[i] = 0;
    }
  }
}

// Function to get the current heading from the sensor
float readCompass() {
  compass.read();
  int azimuth = compass.getAzimuth(); // Returns 0-359 degrees
  return (float)azimuth;
}

void CompassLoop(void * pvParameters) {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  for(;;) {
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
    
    // pulseIn returns microseconds. (ms / 58 = cm)
    long duration = pulseIn(ECHO_PIN, HIGH, 30000); // 30ms timeout
    int dist = (duration == 0) ? 999 : (int)(duration / 58);

    // --- 2. SENSE HEADING (Compass) ---
    compass.read();
    float h = (float)compass.getAzimuth();
    if (h < 0) h += 360;

    // 2. Safely update the shared variable
    portENTER_CRITICAL(&compassMux);
    sharedHeading = h;
    sharedDistance = dist; // Update the new distance variable
    portEXIT_CRITICAL(&compassMux);
    // 3. Wait 125ms so we don't starve the core
    vTaskDelay(125 / portTICK_PERIOD_MS); 
  }
}

void setup() {
  // Serial.begin(115200);
  SerialBT.begin("ESP32_Mower");
  Wire.begin();
  pinMode(STEP_L, OUTPUT); pinMode(DIR_L, OUTPUT);
  pinMode(STEP_R, OUTPUT); pinMode(DIR_R, OUTPUT);
  pinMode(EN, OUTPUT); pinMode(RELAY_PIN, OUTPUT);
  
  digitalWrite(EN, LOW); 
  digitalWrite(RELAY_PIN, LOW); // Default state

  compass.init();
  xTaskCreatePinnedToCore(
    CompassLoop,    /* Function to implement the task */
    "CompassTask",  /* Name of the task */
    10000,          /* Stack size in words */
    NULL,           /* Task input parameter */
    1,              /* Priority of the task */
    &CompassTask,   /* Task handle */
    0);             /* Core 0 */

  Timer0_Cfg = timerBegin(0, 80, true);
  timerAttachInterrupt(Timer0_Cfg, &Timer0_ISR, true);
  timerAlarmWrite(Timer0_Cfg, 100, true); 
  timerAlarmEnable(Timer0_Cfg);
}

void loop() {
  // Update compass heading every loop
  portENTER_CRITICAL(&compassMux);
    currentCompassHeading = sharedHeading;
    portEXIT_CRITICAL(&compassMux);

  if (SerialBT.available()) {
    String line = SerialBT.readStringUntil('\n');
    line.trim();
    if (line.startsWith("m")) {
      int firstComma = line.indexOf(',');
      int secondComma = line.indexOf(',', firstComma + 1);
      
      if (firstComma > 0 && secondComma > 0) {
        // 1. Get raw values from Bluetooth
        long L_raw = line.substring(firstComma + 1, secondComma).toInt();
        long R_raw = line.substring(secondComma + 1).toInt();

        // 2. COMPASS CORRECTION (Modify the raw numbers)
        if (compassEnabled && digitalRead(RELAY_PIN) == HIGH && L_raw == R_raw && L_raw != 0) {
          if (targetHeading == -1.0) {
              targetHeading = currentCompassHeading; 
          }

          float error = targetHeading - currentCompassHeading;
          if (error > 180) error -= 360;
          if (error < -180) error += 360;

          // Correction math (Higher gain = more aggressive steering)
          long adjustment = (long)(error * compassGain * 100); 
          L_raw += adjustment;
          R_raw -= adjustment;
        } else {
          targetHeading = -1.0; // Reset lock
        }

        // 3. CONVERT TO TARGET VALUES (Using manual absolute logic)
        long targetVal[2];
        targetVal[0] = (L_raw >= 0 ? L_raw : -L_raw) * 10000;
        targetVal[1] = (R_raw >= 0 ? R_raw : -R_raw) * 10000;
        
        bool targetDir[2] = { L_raw >= 0, R_raw >= 0 };

        // 4. SYNC ACCELERATION CALCULATION
        long diffL = (targetVal[0] > currentSpeed[0]) ? (targetVal[0] - currentSpeed[0]) : (currentSpeed[0] - targetVal[0]);
        long diffR = (targetVal[1] > currentSpeed[1]) ? (targetVal[1] - currentSpeed[1]) : (currentSpeed[1] - targetVal[1]);
        long maxDiff = (diffL > diffR) ? diffL : diffR;

        for(int i=0; i<2; i++) {
          long speedDiff = (targetVal[i] > currentSpeed[i]) ? (targetVal[i] - currentSpeed[i]) : (currentSpeed[i] - targetVal[i]);
          
          if (speedDiff > 100 && maxDiff > 100) {
            long currentDiff = (i == 0) ? diffL : diffR;
            activeAccel[i] = (BASE_ACCEL * currentDiff) / maxDiff;
            if (activeAccel[i] < 5) activeAccel[i] = 5; 
          } else {
            activeAccel[i] = BASE_ACCEL;
          }
      
          // Direction Protection
          if (targetDir[i] != Zdir[i] && currentSpeed[i] > 5000) {
              Zspeed[i] = 0; 
          } else {
              Zdir[i] = targetDir[i];
              Zspeed[i] = targetVal[i];
          }
        }
        lastBtCmdMs = millis(); 
      }
    } 
    else if (line.startsWith("re")) {
      int firstComma = line.indexOf(',');
      int secondComma = line.indexOf(',', firstComma + 1);
  
      if (firstComma > 0 && secondComma > 0) {
          String enabledStr = line.substring(firstComma + 1, secondComma);
          String gainStr = line.substring(secondComma + 1);
  
          compassEnabled = (enabledStr.toInt() == 1);
          compassGain = gainStr.toFloat();
      }
  
      digitalWrite(RELAY_PIN, !digitalRead(RELAY_PIN));

      // Send feedback to Android so tvStatus updates
    bool isNowOn = (digitalRead(RELAY_PIN) == HIGH);
    SerialBT.print("re");
    SerialBT.println(isNowOn ? "1" : "0");
      lastBtCmdMs = millis();
      
    }
  }
  if (millis() - lastCompassSentMs > 300) { 
    if (SerialBT.hasClient()) { 
        // Send Heading
        SerialBT.print("hd");
        SerialBT.println((int)currentCompassHeading);

        // Send Distance
        SerialBT.print("ds");
        SerialBT.println(sharedDistance);

        // Send Relay Status
        SerialBT.print("re");
        SerialBT.println(digitalRead(RELAY_PIN) == HIGH ? "1" : "0");
    }
    lastCompassSentMs = millis();
}
  // Safety Timeout
  if (millis() - lastBtCmdMs > BT_TIMEOUT) {
    Zspeed[0] = 0; Zspeed[1] = 0;
  }
}

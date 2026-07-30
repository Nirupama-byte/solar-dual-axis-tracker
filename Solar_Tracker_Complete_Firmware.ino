/*
 * ======================================================================
 * SMART DUAL-AXIS SOLAR TRACKER FIRMWARE
 * ESP32 DevKit | Smooth Servo Movement | Real-Time Data Logging
 * ======================================================================
 * 
 * University of Jaffna | Electrical & Electronic Engineering | E/22 Batch
 * Project: Embedded Systems Coursework
 * Location: Negombo, Western Province, Sri Lanka
 * 
 * HARDWARE:
 * - ESP32 DevKit (DOIT variant)
 * - 3S Li-ion (11.1V) + BMS + Buck converter (5V / 3.3V)
 * - BME280 (temp/humidity/pressure) @ I2C 0x76
 * - INA219 (voltage/current) @ I2C 0x40
 * - 4× LDR with voltage divider (new pins: D34, D35, D32, D33)
 * - 2× SG90 micro servos (azimuth + elevation)
 * - DS18B20 temperature probe (optional)
 * - SD card module (HSPI)
 * 
 * ======================================================================
 */

#include <Wire.h>
#include <Adafruit_BME280.h>
#include <Adafruit_INA219.h>
#include <ESP32Servo.h>
#include <FS.h>
#include <SD.h>
#include <SPI.h>
#include <OneWire.h>
#include <DallasTemperature.h>

// =====================================================================
// PIN CONFIGURATION (NEW LDR PINS)
// =====================================================================

// LDR Pins (ADC Inputs) — UPDATED
#define LDR1_PIN GPIO_NUM_34    // ADC1_CH6 (top-left)
#define LDR2_PIN GPIO_NUM_35    // ADC1_CH7 (top-right)
#define LDR3_PIN GPIO_NUM_32    // ADC1_CH4 (bottom-left)
#define LDR4_PIN GPIO_NUM_33    // ADC1_CH5 (bottom-right)

// Servo Pins (PWM)
#define AZIMUTH_SERVO_PIN 13    // Horizontal pan
#define ELEVATION_SERVO_PIN 14  // Vertical tilt

// I2C Pins (BME280, INA219)
#define I2C_SDA 21
#define I2C_SCL 22

// DS18B20 Temperature Probe (1-Wire)
#define DS18B20_PIN 4

// SD Card Pins (HSPI)
#define SD_CS 5

// =====================================================================
// TRACKING ALGORITHM PARAMETERS
// =====================================================================

#define LDR_THRESHOLD 80        // Sensitivity (adjust 60-120)
#define SERVO_SPEED 1           // 1°/update = smooth
#define SERVO_UPDATE_INTERVAL 150  // 150ms between servo updates
#define SERVO_DEADBAND 1        // ±1° hold zone (prevent jitter)
#define RAMP_ENABLED 1          // Smooth acceleration on/off
#define RAMP_DELAY_MS 500       // 500ms before movement starts
#define RAMP_INCREMENT 0.25     // Gradual speed increase

// Mechanical Limits
#define AZIMUTH_MIN 0           // Left limit
#define AZIMUTH_MAX 180         // Right limit
#define ELEVATION_MIN 10        // Lowest safe angle (prevent ground hit)
#define ELEVATION_MAX 90        // Highest angle

// Data Logging Interval
#define LOG_INTERVAL_MS 5000    // Log every 5 seconds

// =====================================================================
// SENSOR OBJECTS
// =====================================================================

Adafruit_BME280 bme;           // Temperature, humidity, pressure
Adafruit_INA219 ina219;        // Voltage, current measurement
Servo azimuth_servo;           // Horizontal servo
Servo elevation_servo;         // Vertical servo
OneWire oneWire(DS18B20_PIN);  // 1-Wire for temperature probe
DallasTemperature ds18b20(&oneWire);  // DS18B20 interface

// =====================================================================
// GLOBAL VARIABLES - LDR READINGS
// =====================================================================

uint16_t ldr1_raw = 0, ldr2_raw = 0, ldr3_raw = 0, ldr4_raw = 0;
uint8_t  ldr1 = 0, ldr2 = 0, ldr3 = 0, ldr4 = 0;  // Normalized 0-255

// =====================================================================
// GLOBAL VARIABLES - SERVO CONTROL
// =====================================================================

float current_azimuth = 90.0;      // Current azimuth angle (0-180)
float current_elevation = 45.0;    // Current elevation angle (10-90)
float target_azimuth = 90.0;       // Target azimuth
float target_elevation = 45.0;     // Target elevation
float servo_speed = SERVO_SPEED;   // Current servo speed
unsigned long last_servo_update = 0;

// Smooth movement ramp variables
bool ramp_active = false;
unsigned long ramp_start_time = 0;
float ramp_multiplier = 0.0;

// =====================================================================
// GLOBAL VARIABLES - SENSOR READINGS
// =====================================================================

float bme_temp = 0.0;
float bme_humidity = 0.0;
float bme_pressure = 0.0;
float panel_temp = 0.0;           // DS18B20
float bus_voltage = 0.0;
float shunt_voltage = 0.0;
float current_ma = 0.0;
float power_mw = 0.0;

// =====================================================================
// GLOBAL VARIABLES - DATA LOGGING
// =====================================================================

unsigned long last_log_time = 0;
int log_count = 0;
File logFile;

// =====================================================================
// SETUP FUNCTION
// =====================================================================

void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n\n");
  Serial.println("╔════════════════════════════════════════════════╗");
  Serial.println("║  SMART DUAL-AXIS SOLAR TRACKER FIRMWARE v2.0   ║");
  Serial.println("║  University of Jaffna | Negombo, Sri Lanka     ║");
  Serial.println("╚════════════════════════════════════════════════╝");
  Serial.println();
  
  // ═══════════════════════════════════════════════════════════════
  // 1. Initialize I2C Bus
  // ═══════════════════════════════════════════════════════════════
  
  Serial.print("→ Initializing I2C bus (SDA=21, SCL=22)... ");
  Wire.begin(I2C_SDA, I2C_SCL);
  delay(100);
  Serial.println("✓");
  
  // ═══════════════════════════════════════════════════════════════
  // 2. Initialize BME280 (Temperature, Humidity, Pressure)
  // ═══════════════════════════════════════════════════════════════
  
  Serial.print("→ Initializing BME280 (0x76)... ");
  if (bme.begin(0x76, &Wire)) {
    Serial.println("✓");
    Serial.println("  ├─ Temperature sensor: OK");
    Serial.println("  ├─ Humidity sensor: OK");
    Serial.println("  └─ Pressure sensor: OK");
  } else {
    Serial.println("✗ FAILED — Check I2C address");
  }
  delay(100);
  
  // ═══════════════════════════════════════════════════════════════
  // 3. Initialize INA219 (Voltage & Current)
  // ═══════════════════════════════════════════════════════════════
  
  Serial.print("→ Initializing INA219 (0x40)... ");
  if (ina219.begin(&Wire)) {
    Serial.println("✓");
    Serial.println("  ├─ Voltage measurement: OK");
    Serial.println("  ├─ Current measurement: OK");
    Serial.println("  └─ Power calculation: OK");
  } else {
    Serial.println("✗ FAILED — Check I2C address");
  }
  delay(100);
  
  // ═══════════════════════════════════════════════════════════════
  // 4. Initialize ADC for LDR Pins
  // ═══════════════════════════════════════════════════════════════
  
  Serial.print("→ Initializing ADC (12-bit resolution)... ");
  analogReadResolution(12);  // 12-bit = 0-4095
  pinMode(LDR1_PIN, INPUT);
  pinMode(LDR2_PIN, INPUT);
  pinMode(LDR3_PIN, INPUT);
  pinMode(LDR4_PIN, INPUT);
  Serial.println("✓");
  Serial.println("  ├─ LDR #1 (D34): OK");
  Serial.println("  ├─ LDR #2 (D35): OK");
  Serial.println("  ├─ LDR #3 (D32): OK");
  Serial.println("  └─ LDR #4 (D33): OK");
  delay(100);
  
  // ═══════════════════════════════════════════════════════════════
  // 5. Initialize Servo PWM
  // ═══════════════════════════════════════════════════════════════
  
  Serial.print("→ Initializing servo PWM channels... ");
  // Channel 0: Azimuth (50Hz, 16-bit)
  ledcSetup(0, 50, 16);
  ledcAttachPin(AZIMUTH_SERVO_PIN, 0);
  
  // Channel 1: Elevation (50Hz, 16-bit)
  ledcSetup(1, 50, 16);
  ledcAttachPin(ELEVATION_SERVO_PIN, 1);
  
  Serial.println("✓");
  Serial.println("  ├─ Azimuth servo (D13, Ch0): OK");
  Serial.println("  └─ Elevation servo (D14, Ch1): OK");
  delay(100);
  
  // Initialize servos to 90° (center)
  setServoAngle(0, 90.0);  // Azimuth center
  setServoAngle(1, 90.0);  // Elevation center
  delay(500);
  
  // ═══════════════════════════════════════════════════════════════
  // 6. Initialize DS18B20 Temperature Probe
  // ═══════════════════════════════════════════════════════════════
  
  Serial.print("→ Initializing DS18B20 temperature probe (D4)... ");
  ds18b20.begin();
  if (ds18b20.getDeviceCount() > 0) {
    Serial.println("✓");
    ds18b20.setResolution(12);
  } else {
    Serial.println("⚠ Not detected (optional)");
  }
  delay(100);
  
  // ═══════════════════════════════════════════════════════════════
  // 7. Initialize SD Card
  // ═══════════════════════════════════════════════════════════════
  
  Serial.print("→ Initializing SD card (CS=D5)... ");
  if (SD.begin(SD_CS, SPI, 25000000)) {
    Serial.println("✓");
    
    // Create or open log file
    String filename = "/tracker_log_" + String(millis() / 1000) + ".csv";
    logFile = SD.open(filename, FILE_WRITE);
    
    if (logFile) {
      // Write CSV header
      logFile.println("Timestamp(ms),Azimuth(°),Elevation(°),LDR1,LDR2,LDR3,LDR4,Temp(°C),Humidity(%),Pressure(hPa),PanelTemp(°C),Voltage(V),Current(mA),Power(mW)");
      logFile.flush();
      Serial.println("  └─ Log file created: " + filename);
    } else {
      Serial.println("  ✗ Could not create log file");
    }
  } else {
    Serial.println("✗ FAILED — Check wiring");
  }
  delay(100);
  
  // ═══════════════════════════════════════════════════════════════
  // 8. Print Configuration Summary
  // ═══════════════════════════════════════════════════════════════
  
  Serial.println();
  Serial.println("╔════════════════════════════════════════════════╗");
  Serial.println("║            CONFIGURATION SUMMARY               ║");
  Serial.println("╠════════════════════════════════════════════════╣");
  Serial.printf("║ LDR Threshold:       %3d                        ║\n", LDR_THRESHOLD);
  Serial.printf("║ Servo Speed:         %3.1f°/update              ║\n", SERVO_SPEED);
  Serial.printf("║ Servo Interval:      %d ms                     ║\n", SERVO_UPDATE_INTERVAL);
  Serial.printf("║ Servo Deadband:      ±%d°                       ║\n", SERVO_DEADBAND);
  Serial.printf("║ Azimuth Range:       %d°–%d°                   ║\n", AZIMUTH_MIN, AZIMUTH_MAX);
  Serial.printf("║ Elevation Range:     %d°–%d°                   ║\n", ELEVATION_MIN, ELEVATION_MAX);
  Serial.println("╚════════════════════════════════════════════════╝");
  Serial.println();
  
  Serial.println("★ Ready to track! Monitor sun position...\n");
  
  last_servo_update = millis();
  last_log_time = millis();
}

// =====================================================================
// MAIN LOOP
// =====================================================================

void loop() {
  unsigned long now = millis();
  
  // ─────────────────────────────────────────────────────────────
  // 1. Read all sensors
  // ─────────────────────────────────────────────────────────────
  
  readLDRs();           // Read light sensors
  readBME280();         // Temperature, humidity, pressure
  readINA219();         // Voltage, current
  readDS18B20();        // Panel temperature
  
  // ─────────────────────────────────────────────────────────────
  // 2. Update servo positions (based on LDR readings)
  // ─────────────────────────────────────────────────────────────
  
  if (now - last_servo_update >= SERVO_UPDATE_INTERVAL) {
    updateTracking();         // Calculate new target angles
    updateSmoothServoMovement();  // Apply smooth acceleration
    last_servo_update = now;
  }
  
  // ─────────────────────────────────────────────────────────────
  // 3. Log data to SD card (every LOG_INTERVAL_MS)
  // ─────────────────────────────────────────────────────────────
  
  if (now - last_log_time >= LOG_INTERVAL_MS) {
    logDataToSD();
    last_log_time = now;
  }
  
  delay(10);  // Small delay to prevent watchdog issues
}

// =====================================================================
// LDR READING FUNCTIONS
// =====================================================================

void readLDRs() {
  // Read raw 12-bit ADC values (0-4095)
  ldr1_raw = analogRead(LDR1_PIN);
  ldr2_raw = analogRead(LDR2_PIN);
  ldr3_raw = analogRead(LDR3_PIN);
  ldr4_raw = analogRead(LDR4_PIN);
  
  // Normalize to 0-255 for easier comparison
  ldr1 = map(ldr1_raw, 0, 4095, 0, 255);
  ldr2 = map(ldr2_raw, 0, 4095, 0, 255);
  ldr3 = map(ldr3_raw, 0, 4095, 0, 255);
  ldr4 = map(ldr4_raw, 0, 4095, 0, 255);
}

// =====================================================================
// TRACKING ALGORITHM
// =====================================================================

void updateTracking() {
  // Calculate average light levels for each axis
  // HORIZONTAL (AZIMUTH): Left vs Right
  uint8_t left_avg = (ldr1 + ldr3) / 2;    // Top-left + Bottom-left
  uint8_t right_avg = (ldr2 + ldr4) / 2;   // Top-right + Bottom-right
  int azimuth_diff = right_avg - left_avg;
  
  // VERTICAL (ELEVATION): Top vs Bottom
  uint8_t top_avg = (ldr1 + ldr2) / 2;     // Top-left + Top-right
  uint8_t bottom_avg = (ldr3 + ldr4) / 2;  // Bottom-left + Bottom-right
  int elevation_diff = bottom_avg - top_avg;
  
  // ───────────────────────────────────────────────────────────
  // Update AZIMUTH (horizontal pan)
  // ───────────────────────────────────────────────────────────
  
  if (abs(azimuth_diff) > LDR_THRESHOLD) {
    // Sun is off-center horizontally
    if (azimuth_diff > 0) {
      // Sun more to the RIGHT → pan right
      if (target_azimuth < AZIMUTH_MAX) {
        target_azimuth += SERVO_SPEED;
      }
    } else {
      // Sun more to the LEFT → pan left
      if (target_azimuth > AZIMUTH_MIN) {
        target_azimuth -= SERVO_SPEED;
      }
    }
  }
  
  // ───────────────────────────────────────────────────────────
  // Update ELEVATION (vertical tilt)
  // ───────────────────────────────────────────────────────────
  
  if (abs(elevation_diff) > LDR_THRESHOLD) {
    // Sun is off-center vertically
    if (elevation_diff > 0) {
      // Sun more at BOTTOM → tilt down (increase elevation)
      if (target_elevation < ELEVATION_MAX) {
        target_elevation += SERVO_SPEED;
      }
    } else {
      // Sun more at TOP → tilt up (decrease elevation)
      if (target_elevation > ELEVATION_MIN) {
        target_elevation -= SERVO_SPEED;
      }
    }
  }
}

// =====================================================================
// SMOOTH SERVO MOVEMENT (RAMP CONTROL)
// =====================================================================

void updateSmoothServoMovement() {
  unsigned long now = millis();
  
  // Check if movement is needed
  float az_error = abs(target_azimuth - current_azimuth);
  float el_error = abs(target_elevation - current_elevation);
  
  if (az_error < SERVO_DEADBAND && el_error < SERVO_DEADBAND) {
    // No movement needed — servos are centered
    ramp_active = false;
    ramp_multiplier = 0.0;
    return;
  }
  
  // Start ramp if not already active
  if (!ramp_active) {
    ramp_active = true;
    ramp_start_time = now;
    ramp_multiplier = 0.0;
  }
  
  // Calculate ramp progression (0.0 to 1.0)
  unsigned long elapsed = now - ramp_start_time;
  if (elapsed < RAMP_DELAY_MS) {
    ramp_multiplier = 0.0;  // Hold at 0 during delay
  } else {
    // Gradually increase multiplier
    float ramp_progress = (float)(elapsed - RAMP_DELAY_MS) / 1000.0;
    ramp_multiplier = fmin(1.0, ramp_progress * RAMP_INCREMENT);
  }
  
  // Apply smoothed servo updates
  float effective_speed = SERVO_SPEED * ramp_multiplier;
  
  // Move azimuth servo toward target
  if (current_azimuth < target_azimuth - SERVO_DEADBAND) {
    current_azimuth += effective_speed;
    if (current_azimuth > target_azimuth) current_azimuth = target_azimuth;
  } else if (current_azimuth > target_azimuth + SERVO_DEADBAND) {
    current_azimuth -= effective_speed;
    if (current_azimuth < target_azimuth) current_azimuth = target_azimuth;
  }
  
  // Move elevation servo toward target
  if (current_elevation < target_elevation - SERVO_DEADBAND) {
    current_elevation += effective_speed;
    if (current_elevation > target_elevation) current_elevation = target_elevation;
  } else if (current_elevation > target_elevation + SERVO_DEADBAND) {
    current_elevation -= effective_speed;
    if (current_elevation < target_elevation) current_elevation = target_elevation;
  }
  
  // Write to servo hardware
  setServoAngle(0, current_azimuth);      // Azimuth
  setServoAngle(1, current_elevation);    // Elevation
}

// =====================================================================
// SERVO CONTROL HELPER
// =====================================================================

void setServoAngle(uint8_t channel, float angle) {
  // Convert angle (0-180°) to PWM pulse width (1000-2000 microseconds)
  // SG90 servo: 1000µs = 0°, 2000µs = 180°
  // PWM frequency is 50Hz (20ms period)
  // With 16-bit resolution (0-65535): pulse_width = (µs / 20000) * 65536
  
  float pulse_us = map(angle, 0, 180, 1000, 2000);
  uint32_t pwm_value = (pulse_us / 20000.0) * 65536;
  
  ledcWrite(channel, pwm_value);
}

// =====================================================================
// SENSOR READING FUNCTIONS
// =====================================================================

void readBME280() {
  bme_temp = bme.readTemperature();
  bme_humidity = bme.readHumidity();
  bme_pressure = bme.readPressure() / 100.0;  // Convert to hPa
}

void readINA219() {
  bus_voltage = ina219.getBusVoltage_V();
  shunt_voltage = ina219.getShuntVoltage_mV();
  current_ma = ina219.getCurrent_mA();
  power_mw = ina219.getPower_mW();
}

void readDS18B20() {
  if (ds18b20.getDeviceCount() > 0) {
    ds18b20.requestTemperatures();
    panel_temp = ds18b20.getTempCByIndex(0);
  }
}

// =====================================================================
// DATA LOGGING TO SD CARD
// =====================================================================

void logDataToSD() {
  if (!logFile) return;
  
  log_count++;
  unsigned long now = millis();
  
  // Format: Timestamp, Azimuth, Elevation, LDR1-4, Temp, Humidity, Pressure, PanelTemp, Voltage, Current, Power
  char logBuffer[256];
  snprintf(logBuffer, sizeof(logBuffer),
    "%lu,%6.2f,%6.2f,%3d,%3d,%3d,%3d,%5.2f,%5.1f,%7.2f,%5.2f,%5.2f,%5.1f,%6.1f",
    now,
    current_azimuth, current_elevation,
    ldr1, ldr2, ldr3, ldr4,
    bme_temp, bme_humidity, bme_pressure,
    panel_temp,
    bus_voltage, current_ma, power_mw
  );
  
  logFile.println(logBuffer);
  logFile.flush();
  
  // Print every 10th log entry to Serial (to reduce clutter)
  if (log_count % 10 == 0) {
    Serial.print(".");  // Progress indicator
  }
  if (log_count % 100 == 0) {
    Serial.println();  // New line every 100 logs
    Serial.printf("  [%d logs written | Az: %.1f° | El: %.1f° | LDR: %d,%d,%d,%d]\n",
      log_count, current_azimuth, current_elevation, ldr1, ldr2, ldr3, ldr4);
  }
}

// =====================================================================
// SERIAL DEBUGGING (Call from Serial Monitor)
// =====================================================================

void printStatus() {
  Serial.println("\n╔═══ REAL-TIME STATUS ═══╗");
  Serial.printf("Time: %lu ms\n", millis());
  Serial.println();
  
  Serial.println("─ LDR Readings (0-255):");
  Serial.printf("  LDR1 (TL): %3d | LDR2 (TR): %3d\n", ldr1, ldr2);
  Serial.printf("  LDR3 (BL): %3d | LDR4 (BR): %3d\n", ldr3, ldr4);
  Serial.printf("  Left avg: %3d | Right avg: %3d | Diff: %d\n", 
    (ldr1+ldr3)/2, (ldr2+ldr4)/2, (ldr2+ldr4)/2 - (ldr1+ldr3)/2);
  Serial.printf("  Top avg: %3d | Bottom avg: %3d | Diff: %d\n",
    (ldr1+ldr2)/2, (ldr3+ldr4)/2, (ldr3+ldr4)/2 - (ldr1+ldr2)/2);
  Serial.println();
  
  Serial.println("─ Servo Positions:");
  Serial.printf("  Azimuth:   %.2f° (target: %.2f°)\n", current_azimuth, target_azimuth);
  Serial.printf("  Elevation: %.2f° (target: %.2f°)\n", current_elevation, target_elevation);
  Serial.printf("  Ramp multiplier: %.2f\n", ramp_multiplier);
  Serial.println();
  
  Serial.println("─ Environmental Sensors:");
  Serial.printf("  Temperature: %.2f °C\n", bme_temp);
  Serial.printf("  Humidity: %.1f %%\n", bme_humidity);
  Serial.printf("  Pressure: %.2f hPa\n", bme_pressure);
  Serial.printf("  Panel Temp: %.2f °C\n", panel_temp);
  Serial.println();
  
  Serial.println("─ Power Measurements:");
  Serial.printf("  Bus Voltage: %.3f V\n", bus_voltage);
  Serial.printf("  Shunt Voltage: %.3f mV\n", shunt_voltage);
  Serial.printf("  Current: %.2f mA\n", current_ma);
  Serial.printf("  Power: %.2f mW (%.4f W)\n", power_mw, power_mw/1000);
  Serial.println();
  
  Serial.printf("─ Log File: %d entries written to SD card\n", log_count);
  Serial.println("╚════════════════════════╝\n");
}

// =====================================================================
// END OF FIRMWARE
// =====================================================================

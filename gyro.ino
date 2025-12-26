#include "AS5600.h"
#include <Wire.h>
#include <PID_v1.h>

// --- AS5600 (Motor A, precession about y-axis) ---
const int PIN_SCL = D1;   // GPIO5
const int PIN_SDA = D2;   // GPIO4

// --- Reset Button ---
const int PIN_BUTTON = D3; // GPIO0 (active LOW)

// --- Motor A (direction only, EN tied to 3.3V) ---
const int IN1_A = D4;     // GPIO2 (must be HIGH at boot, add pull-up)
const int IN2_A = D5;     // GPIO14

// --- Motor B (flywheel spin, speed control only) ---
const int EN_B  = D6;     // GPIO12 (PWM)

// --- Optical Encoder (frame rotation about z-axis) ---
const int ENCODER_A = D7; // GPIO13 (interrupt)
const int ENCODER_B = D0; // GPIO16 (read-only)

// --- Encoder variables ---
volatile long frameTicks = 0;

// Conversion constants
const int ENCODER_PPR = 600;                // pulses per channel
const int ENCODER_RES = ENCODER_PPR * 4;    // quadrature decoding
const double TICKS_TO_DEG = 360.0 / ENCODER_RES;

AS5600 as5600;

// --- PID Variables (for Motor A control) ---
double Setpoint, Input, Output;
double Kp = 0.6, Ki = 1.0, Kd = 0.01; 
PID myPID(&Input, &Output, &Setpoint, Kp, Ki, Kd, REVERSE);

#ifndef AS5600_RAW_TO_DEGREES
#define AS5600_RAW_TO_DEGREES (360.0/4096.0)
#endif

uint32_t lastPrint = 0;

void IRAM_ATTR handleEncoderA() {
  // Quadrature decoding: check phase of B (GPIO16 read-only)
  if (digitalRead(ENCODER_A) == digitalRead(ENCODER_B)) frameTicks++;
  else frameTicks--;
}

void setup() {
  Serial.begin(115200);
  Serial.println("Gyroscopic Demo Starting...");

  // I2C init
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000L); 

  // Motor pins
  pinMode(IN1_A, OUTPUT);
  pinMode(IN2_A, OUTPUT);
  pinMode(EN_B, OUTPUT);

  // Reset button
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  // Encoder pins
  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), handleEncoderA, CHANGE);

  // AS5600 init
  if (as5600.begin(5)) {
    Serial.println("AS5600 Ready (Motor A precession)");
  } else {
    Serial.println("AS5600 init failed!");
  }
  as5600.resetCumulativePosition(); 

  // PID init
  Setpoint = 0.0;
  myPID.SetOutputLimits(-1023, 1023); 
  myPID.SetMode(AUTOMATIC);
  myPID.SetSampleTime(20); 
  
  Serial.println("Enter target precession angle in Serial Monitor...");
}

void loop() {
  // 1. READ SERIAL INPUT FOR SETPOINT
  if (Serial.available() > 0) {
    String inputStr = Serial.readStringUntil('\n');
    double newTarget = inputStr.toDouble();
    if (inputStr.length() > 0) {
      Setpoint = newTarget;
      Serial.print(">>> New Precession Target Set to: ");
      Serial.println(Setpoint);
    }
  }

  // 2. Update Input from AS5600 (Motor A angle)
  long rawPos = as5600.getCumulativePosition();
  Input = rawPos * AS5600_RAW_TO_DEGREES;

  // 3. Compute PID
  myPID.Compute();

  // 4. Drive Motor A (direction only)
  if (Output > 0) {
    digitalWrite(IN1_A, HIGH);
    digitalWrite(IN2_A, LOW);
  } else if (Output < 0) {
    digitalWrite(IN1_A, LOW);
    digitalWrite(IN2_A, HIGH);
  } else {
    digitalWrite(IN1_A, LOW);
    digitalWrite(IN2_A, LOW);
  }

  // 5. Drive Motor B (flywheel spin speed)
  int pwmVal = abs((int)Output);
  analogWrite(EN_B, pwmVal);

  // 6. Reset logic with onboard button
  if (digitalRead(PIN_BUTTON) == LOW) {
    as5600.resetCumulativePosition();  // zero precession angle
    frameTicks = 0;                    // zero frame rotation
    Setpoint = 0;                      
    Serial.println(">>> Precession & Frame reset to zero");
    delay(200); // debounce
  }

  // 7. Debug output
  if (millis() - lastPrint > 200) { 
    lastPrint = millis();

    long ticks;
    noInterrupts();
    ticks = frameTicks;
    interrupts();

    double frameDeg = ticks * TICKS_TO_DEG;

    Serial.printf("Target Precession: %.1f deg | Motor A (AS5600): %.1f deg | Frame (Optical): %.2f deg | PWM Flywheel: %d\n",
                  Setpoint, Input, frameDeg, pwmVal);
  }
}

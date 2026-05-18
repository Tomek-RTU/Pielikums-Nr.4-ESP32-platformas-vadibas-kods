#include <Arduino.h>
#include <Ps3Controller.h>

#define HOVER_SERIAL_BAUD   115200
#define START_FRAME         0xABCD
#define TIME_SEND           50
#define TIME_PRINT          1000 

// 1. Hoverborda pini (Serial2) - Priekšējais
#define HB1_TX_PIN 27
#define HB1_RX_PIN 26

// 2. Hoverborda pini (Serial1) - Aizmugurējais
#define HB2_TX_PIN 17
#define HB2_RX_PIN 16

#define LED_PIN 2 

// Pinu definīcijas optopāriem (Barošanas atslēgšana)
#define PIN_HB1_PWR 33 // Priekšējā ass (Q1)
#define PIN_HB2_PWR 32 // Aizmugurējā ass (Q2)

#define MAX_STEER_CMD 80  
#define ACCEL_STEP 2  // Lēzens paātrinājums un inerciāla ripošana
#define BRAKE_STEP 12 // Ātra bremzēšana ar džoistiku (dodot pretējā virzienā)

// Riepu diametru attiecība (24.5cm priekšā / 26.0cm aizmugurē)
#define REAR_WHEEL_RATIO 0.9423

// Ātruma limiti pārnesumiem
const int GEAR_1_MAX = 50;  // ~0.5 m/s
const int GEAR_2_MAX = 150; // ~1.5 m/s
const int GEAR_3_MAX = 250; // ~2.5 m/s

typedef struct{
   uint16_t start;
   int16_t  steer;
   int16_t  speed;
   uint16_t checksum;
} __attribute__((packed)) SerialCommand;

typedef struct{
   uint16_t start;
   int16_t  cmd1;
   int16_t  cmd2;
   int16_t  speedR_meas;
   int16_t  speedL_meas;
   int16_t  batVoltage;
   int16_t  boardTemp;
   uint16_t cmdLed;
   uint16_t checksum;
} __attribute__((packed)) SerialFeedback;

struct Hoverboard {
    HardwareSerial* port;
    uint8_t idx = 0;
    uint16_t bufStartFrame = 0;
    byte *p = nullptr;
    byte incomingBytePrev = 0;
    SerialFeedback Feedback;
    SerialFeedback NewFeedback;
    bool is_connected = false;
};

Hoverboard hb1;
Hoverboard hb2;

unsigned long lastTimeSend = 0;
unsigned long lastTimePrint = 0;
unsigned long lastTimeLed = 0; 
bool led_is_on = false;

// Stāvokļu mašīnas mainīgie (volatile drošībai)
volatile bool hb1_power_on = false;        
volatile bool hb2_power_on = false;        
volatile int current_gear = 1;             
volatile bool rear_parking_brake = false;  

volatile int requested_rumble = 0; 
int rumble_target_count = 0;
int rumble_current_count = 0;
bool rumble_active = false;
volatile unsigned long rumble_timer = 0;
bool rumble_state = false;

// Globāli mainīgie
int targetSpeed = 0;
int targetSteer = 0;
volatile int currentSpeed = 0; 
int currentSteer = 0;
bool stick_was_in_deadzone = true;

void handleRumble(unsigned long currentMillis) {
    if (requested_rumble > 0) {
        rumble_target_count = requested_rumble;
        requested_rumble = 0;
        rumble_current_count = 0;
        rumble_active = true;
        rumble_state = true;
        Ps3.setRumble(100.0);
        rumble_timer = currentMillis;
    }
    if (!rumble_active) return;
    if (rumble_state) {
        if (currentMillis - rumble_timer >= 150) { 
            Ps3.setRumble(0.0);
            rumble_state = false;
            rumble_timer = currentMillis;
            rumble_current_count++;
            if (rumble_current_count >= rumble_target_count) rumble_active = false;
        }
    } else {
        if (currentMillis - rumble_timer >= 150) { 
            Ps3.setRumble(100.0);
            rumble_state = true;
            rumble_timer = currentMillis;
        }
    }
}

void notify() {
    // L2 Bremze - vibrācija nospiežot
    if (Ps3.event.button_down.l2) {
        requested_rumble = 1;
    }

    // TRIANGLE: HB1 ON/OFF
    if (Ps3.event.button_down.triangle) {
        if (currentSpeed != 0) requested_rumble = 3;
        else {
            hb1_power_on = !hb1_power_on;
            digitalWrite(PIN_HB1_PWR, hb1_power_on ? HIGH : LOW);
            requested_rumble = hb1_power_on ? 1 : 2;
        }
    }

    // CROSS: HB2 ON/OFF
    if (Ps3.event.button_down.cross) {
        if (currentSpeed != 0) requested_rumble = 3;
        else {
            hb2_power_on = !hb2_power_on;
            digitalWrite(PIN_HB2_PWR, hb2_power_on ? HIGH : LOW);
            requested_rumble = hb2_power_on ? 1 : 2;
        }
    }

    // CIRCLE: Stāvbremze
    if (Ps3.event.button_down.circle) {
        if (currentSpeed != 0) requested_rumble = 3;
        else {
            rear_parking_brake = !rear_parking_brake;
            requested_rumble = rear_parking_brake ? 1 : 2;
        }
    }

    // GEARS
    if (Ps3.event.button_down.r1) { if (current_gear < 3) { current_gear++; requested_rumble = 1; } }
    if (Ps3.event.button_down.r2) { if (current_gear > 1) { current_gear--; requested_rumble = 1; } }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT); 
  pinMode(PIN_HB1_PWR, OUTPUT);
  pinMode(PIN_HB2_PWR, OUTPUT);
  digitalWrite(PIN_HB1_PWR, LOW);
  digitalWrite(PIN_HB2_PWR, LOW);
  hb1.port = &Serial2;
  hb2.port = &Serial1;
  hb1.port->begin(HOVER_SERIAL_BAUD, SERIAL_8N1, HB1_RX_PIN, HB1_TX_PIN);
  hb2.port->begin(HOVER_SERIAL_BAUD, SERIAL_8N1, HB2_RX_PIN, HB2_TX_PIN);
  Ps3.attach(notify);
  Ps3.begin("00:4b:12:34:e4:2c"); 
}

void SendToHB(Hoverboard* hb, int16_t uSteer, int16_t uSpeed) {
  SerialCommand cmd;
  cmd.start    = (uint16_t)START_FRAME;
  cmd.steer    = (int16_t)uSteer;
  cmd.speed    = (int16_t)uSpeed;
  cmd.checksum = (uint16_t)(cmd.start ^ cmd.steer ^ cmd.speed);
  hb->port->write((uint8_t *) &cmd, sizeof(cmd)); 
}

void ProcessReceive(Hoverboard* hb) {
    while (hb->port->available()) {
        byte incomingByte = hb->port->read();
        hb->bufStartFrame = ((uint16_t)(incomingByte) << 8) | hb->incomingBytePrev;
        if (hb->bufStartFrame == START_FRAME) {
            hb->p = (byte *)&hb->NewFeedback;
            *hb->p++ = hb->incomingBytePrev;
            *hb->p++ = incomingByte;
            hb->idx = 2;  
        } else if (hb->idx >= 2 && hb->idx < sizeof(SerialFeedback) && hb->p != nullptr) {
            *hb->p++ = incomingByte; 
            hb->idx++;
        } 
        if (hb->idx == sizeof(SerialFeedback)) {
            uint16_t checksum = (uint16_t)(hb->NewFeedback.start ^ hb->NewFeedback.cmd1 ^ hb->NewFeedback.cmd2 ^ hb->NewFeedback.speedR_meas ^ hb->NewFeedback.speedL_meas ^ hb->NewFeedback.batVoltage ^ hb->NewFeedback.boardTemp ^ hb->NewFeedback.cmdLed);
            if (hb->NewFeedback.start == START_FRAME && checksum == hb->NewFeedback.checksum) {
                memcpy(&hb->Feedback, &hb->NewFeedback, sizeof(SerialFeedback));
                hb->is_connected = true; 
                digitalWrite(LED_PIN, HIGH);
                lastTimeLed = millis();
                led_is_on = true;
            }
            hb->idx = 0;
        }
        hb->incomingBytePrev = incomingByte;
    }
}

void loop(void) { 
  unsigned long timeNow = millis();
  ProcessReceive(&hb1);
  ProcessReceive(&hb2);
  handleRumble(timeNow);

  if (led_is_on && (timeNow - lastTimeLed >= 50)) { digitalWrite(LED_PIN, LOW); led_is_on = false; }

  if (timeNow - lastTimeSend >= TIME_SEND) {
    lastTimeSend = timeNow;
    
    int max_speed_cmd = (current_gear == 2) ? GEAR_2_MAX : (current_gear == 3 ? GEAR_3_MAX : GEAR_1_MAX);

    if (Ps3.isConnected() && (hb1_power_on || hb2_power_on)) {
      
      // PRIORITĀTE: L2 Bremze (Momentāna apstāšanās)
      if (Ps3.data.analog.button.l2 > 0) {
          targetSpeed = 0;
          targetSteer = 0;
          currentSpeed = 0; // Momentāns reset
          currentSteer = 0;
          stick_was_in_deadzone = true; 
      } 
      else {
          int raw_ly = Ps3.data.analog.stick.ly;
          int raw_lx = Ps3.data.analog.stick.lx;

          // Ātruma deadzone (20)
          if (abs(raw_ly) <= 20) {
              targetSpeed = 0;
          } else {
              if (rear_parking_brake) {
                  targetSpeed = 0;
                  if (stick_was_in_deadzone) requested_rumble = 3; 
              } else {
                  targetSpeed = map(raw_ly, 127, -128, -max_speed_cmd, max_speed_cmd);
              }
          }
          stick_was_in_deadzone = (abs(raw_ly) <= 20);

          // Stūres deadzone (50)
          if (abs(raw_lx) <= 50) {
              targetSteer = 0;
          } else {
              targetSteer = map(raw_lx, -128, 127, -MAX_STEER_CMD, MAX_STEER_CMD);
          }
      }
    } else {
      targetSpeed = 0;
      targetSteer = 0;
      stick_was_in_deadzone = true;
    }

    // Dinamiska soļa izvēle
    if (Ps3.data.analog.button.l2 == 0) {
        int step_to_use = ACCEL_STEP; // Noklusējums: lēzens
        
        // Aktīva bremzēšana TIKAI tad, ja džoistiks ir nospiests pretēji reālajam kustības virzienam
        if ((targetSpeed < 0 && currentSpeed > 0) || 
            (targetSpeed > 0 && currentSpeed < 0)) {
            step_to_use = BRAKE_STEP;
        }

        if (currentSpeed < targetSpeed) {
            currentSpeed += step_to_use;
            if (currentSpeed > targetSpeed) currentSpeed = targetSpeed;
        } else if (currentSpeed > targetSpeed) {
            currentSpeed -= step_to_use;
            if (currentSpeed < targetSpeed) currentSpeed = targetSpeed;
        }
        
        currentSteer = targetSteer; // Momentāna stūrēšana
    }

    int speed_HB1 = currentSpeed;
    int steer_HB1 = currentSteer;
    int speed_HB2 = currentSpeed;
    int steer_HB2 = currentSteer;

    if (rear_parking_brake) { speed_HB1 = 0; steer_HB1 = 0; speed_HB2 = 0; steer_HB2 = 0; }

    int currentSpeedRear = speed_HB2 * REAR_WHEEL_RATIO;
    int currentSteerRear = steer_HB2 * REAR_WHEEL_RATIO;
    
    SendToHB(&hb1, steer_HB1, speed_HB1);
    SendToHB(&hb2, (int16_t)currentSteerRear, (int16_t)currentSpeedRear);
  }

  if (timeNow - lastTimePrint >= TIME_PRINT) {
    lastTimePrint = timeNow;
    Serial.printf("HB1: %s | HB2: %s | Gear: %d | Brake: %s | L2: %d\n", 
                  hb1_power_on ? "ON" : "OFF", hb2_power_on ? "ON" : "OFF", 
                  current_gear, rear_parking_brake ? "ON" : "OFF", Ps3.data.analog.button.l2);
    if (hb1.is_connected) Serial.printf("HB1: %.2fV | %d RPM\n", (float)hb1.Feedback.batVoltage/100.0, hb1.Feedback.speedL_meas);
    if (hb2.is_connected) Serial.printf("HB2: %.2fV | %d RPM\n", (float)hb2.Feedback.batVoltage/100.0, hb2.Feedback.speedL_meas);
  }
}
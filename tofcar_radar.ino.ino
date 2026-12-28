#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ---------- Motor pins (L298N) ----------
const int ENA = 23, IN1 = 19, IN2 = 18; // left channel
const int ENB = 17, IN3 = 16, IN4 = 4;  // right channel

// ---------- Motor settings ----------
const int PWM_FREQ = 1000;
const int PWM_RES_BITS = 8;
const int MAX_DUTY = 240;
const int MIN_DRIVE_DUTY = 120;
const bool LEFT_INVERTED = true;
const bool RIGHT_INVERTED = true;

// ---------- Safety / control timing ----------
const uint32_t WATCHDOG_MS = 350; // stop if no valid BLE command
const uint32_t LOOP_MS = 20;      // 50 Hz motor update
const float THR_RAMP = 3.0f;      // throttle slew per tick
const float TURN_RAMP = 4.0f;     // steering slew per tick

// ---------- BLE UUIDs (Nordic UART style) ----------
#define SERVICE_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define RX_UUID      "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define TX_UUID      "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

BLECharacteristic* txChar = nullptr;

enum SensorMode : uint8_t {
  SENSOR_TOF = 0,        // VL53L1X laser ToF
  SENSOR_ULTRASONIC = 1  // HC-SR04 ultrasonic
};

volatile bool bleConnected = false;
volatile bool emergencyStop = false;
volatile int targetThrottle = 0;
volatile int targetTurn = 0;
volatile uint32_t lastCmdMs = 0;
volatile uint8_t requestedSensor = SENSOR_TOF; // flags bit1

// ---------- SG90 servo ----------
const int SERVO_PIN = 5;
const int SERVO_FREQ = 50;
const int SERVO_RES_BITS = 14;
const int SERVO_CHANNEL = 2;
const uint32_t SERVO_MAX_DUTY = (1UL << SERVO_RES_BITS) - 1;

const float SERVO_MIN_US = 500.0f;
const float SERVO_MAX_US = 2500.0f;
const float SERVO_TRIM_DEG = 0.0f;
const bool SERVO_REVERSED = true; // physical angle = 180 - logical angle

// Logical bearings: 90 = straight ahead, 30 = left, 150 = right.
const int SCAN_ANGLES[] = {
  30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150
};
const int NUM_ANGLES = sizeof(SCAN_ANGLES) / sizeof(SCAN_ANGLES[0]);

const uint32_t SERVO_SETTLE_MS = 180;
const uint32_t RADAR_TIMEOUT_MS = 1200;

// ---------- VL53L1X ToF ----------
VL53L1X sensor;
const int SDA_PIN = 21;
const int SCL_PIN = 22;
const uint32_t TIMING_BUDGET_US = 200000; // longer budget helps weak targets
bool tofReady = false;

// ---------- HC-SR04 ultrasonic ----------
const int US_TRIG_PIN = 2;
const int US_ECHO_PIN = 15;
const uint32_t US_TRIGGER_PULSE_US = 10;
const uint32_t US_ECHO_TIMEOUT_US = 25000;
const uint32_t US_MEASURE_TIMEOUT_MS = 45;

// Provisional calibration from this prototype's 3.3 V wide-voltage module:
// 940 us -> 200 mm, 1800 us -> 400 mm, 3500 us -> 800 mm.
// The physical formula is mm = echo_us * 0.343 / 2 (0.1715 mm/us).
const float US_CAL_SLOPE_MM_PER_US = 0.2345f;
const float US_CAL_OFFSET_MM = -21.1f;

volatile bool usEchoHighSeen = false;
volatile bool usEchoReady = false;
volatile uint32_t usRiseUs = 0;
volatile uint32_t usPulseUs = 0;

// Echo pulse width is measured by edge interrupts, not by blocking pulseIn().
void IRAM_ATTR ultrasonicEchoISR() {
  uint32_t nowUs = micros();
  if (digitalRead(US_ECHO_PIN) == HIGH) {
    usRiseUs = nowUs;
    usEchoHighSeen = true;
  } else if (usEchoHighSeen) {
    usPulseUs = nowUs - usRiseUs;
    usEchoHighSeen = false;
    usEchoReady = true;
  }
}

// ---------- Radar scan state ----------
uint8_t activeSensor = SENSOR_TOF;
int radarIndex = 0;
int radarDir = 1; // +1: increasing angle, -1: decreasing angle
int radarAngle = 90;
uint32_t radarTimer = 0;
uint32_t lastRadarPollMs = 0;
uint8_t radarSeq = 0;

enum RadarPhase : uint8_t {
  RADAR_SETTLE,
  RADAR_TOF_WAIT,
  RADAR_US_WAIT
};
RadarPhase radarPhase = RADAR_SETTLE;

// ---------- LEDC compatibility (ESP32 core 2.x / 3.x) ----------
void setupPwm(uint8_t pin, uint8_t channel) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(pin, PWM_FREQ, PWM_RES_BITS);
#else
  ledcSetup(channel, PWM_FREQ, PWM_RES_BITS);
  ledcAttachPin(pin, channel);
#endif
}

void writePwm(uint8_t pin, uint8_t channel, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}

void setupServoPwm() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(SERVO_PIN, SERVO_FREQ, SERVO_RES_BITS);
#else
  ledcSetup(SERVO_CHANNEL, SERVO_FREQ, SERVO_RES_BITS);
  ledcAttachPin(SERVO_PIN, SERVO_CHANNEL);
#endif
}

void writeServoDuty(uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(SERVO_PIN, duty);
#else
  ledcWrite(SERVO_CHANNEL, duty);
#endif
}

// Convert a physical servo angle to a 50 Hz PWM pulse.
void setServoAngle(float angle) {
  angle = constrain(angle, 0.0f, 180.0f);
  float pulseUs = SERVO_MIN_US +
                  (SERVO_MAX_US - SERVO_MIN_US) * angle / 180.0f;
  uint32_t duty = (uint32_t)lroundf(pulseUs / 20000.0f * SERVO_MAX_DUTY);
  writeServoDuty(duty);
}

// Map logical radar angle to physical servo angle (handles mirror mounting).
void setRadarServoAngle(float logicalAngle) {
  float physicalAngle = logicalAngle + SERVO_TRIM_DEG;
  if (SERVO_REVERSED) physicalAngle = 180.0f - physicalAngle;
  setServoAngle(physicalAngle);
}

// ---------- BLE callbacks ----------
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) override {
    (void)pServer;
    bleConnected = true;
    emergencyStop = false;
    lastCmdMs = 0;
    targetThrottle = 0;
    targetTurn = 0;
  }

  void onDisconnect(BLEServer* pServer) override {
    (void)pServer;
    bleConnected = false;
    emergencyStop = false;
    lastCmdMs = 0;
    targetThrottle = 0;
    targetTurn = 0;
    BLEDevice::getAdvertising()->start();
  }
};

// Phone -> ESP32: [0xAA, seq, throttle, turn, flags, xor]
// throttle/turn are signed int8. flags bit0=stop, bit1=ultrasonic.
class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pChar) override {
    auto v = pChar->getValue();
    if (v.length() != 6) return;

    uint8_t b[6];
    for (int i = 0; i < 6; i++) b[i] = (uint8_t)v[i];
    if (b[0] != 0xAA) return;

    uint8_t checksum = 0;
    for (int i = 0; i < 5; i++) checksum ^= b[i];
    if (checksum != b[5]) return;

    int8_t thr = (int8_t)b[2];
    int8_t trn = (int8_t)b[3];
    if (thr < -100 || thr > 100 || trn < -100 || trn > 100) return;

    requestedSensor = (b[4] & 0x02) ? SENSOR_ULTRASONIC : SENSOR_TOF;

    if (b[4] & 0x01) {
      emergencyStop = true;
      targetThrottle = 0;
      targetTurn = 0;
    } else {
      emergencyStop = false;
      targetTurn = trn;
      // Both channels are inverted; flip throttle only so steering stays correct.
      targetThrottle = -thr;
    }
    lastCmdMs = millis();
  }
};

// ---------- Motor output ----------
int dutyFromPercent(int magnitude) {
  if (magnitude <= 0) return 0;
  magnitude = constrain(magnitude, 0, 100);
  float duty = MIN_DRIVE_DUTY +
               (MAX_DUTY - MIN_DRIVE_DUTY) * (magnitude / 100.0f);
  return constrain((int)lroundf(duty), 0, 255);
}

// speedPercent: -100..100, positive means forward.
void applyMotor(int in1, int in2, int enablePin, uint8_t channel,
                int speedPercent, bool inverted) {
  if (inverted) speedPercent = -speedPercent;
  speedPercent = constrain(speedPercent, -100, 100);

  if (abs(speedPercent) < 1) {
    writePwm(enablePin, channel, 0);
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    return;
  }

  bool forward = speedPercent > 0;
  digitalWrite(in1, forward ? HIGH : LOW);
  digitalWrite(in2, forward ? LOW : HIGH);
  writePwm(enablePin, channel, dutyFromPercent(abs(speedPercent)));
}

float approach(float current, float target, float step) {
  if (current < target) return min(current + step, target);
  if (current > target) return max(current - step, target);
  return target;
}

// ---------- Radar notification ----------
// [header, seq, logical_angle, dist_lo, dist_hi, xor]
// header 0x52 = ToF, 0x53 = ultrasonic; distance 0xFFFF = invalid.
void sendRadarSample(int angle, bool valid, uint16_t mm) {
  if (!bleConnected || txChar == nullptr) return;

  uint8_t header = (activeSensor == SENSOR_ULTRASONIC) ? 0x53 : 0x52;
  uint16_t dist = valid ? mm : 0xFFFF;
  uint8_t p[6] = {
    header, radarSeq++, (uint8_t)angle,
    (uint8_t)(dist & 0xFF), (uint8_t)(dist >> 8), 0x00
  };

  uint8_t checksum = 0;
  for (int i = 0; i < 5; i++) checksum ^= p[i];
  p[5] = checksum;
  txChar->setValue(p, 6);
  txChar->notify();
}

// ---------- Non-blocking radar state machine ----------
void radarStartMove(uint32_t now) {
  radarAngle = SCAN_ANGLES[radarIndex];
  setRadarServoAngle((float)radarAngle);
  radarTimer = now;
  radarPhase = RADAR_SETTLE;
}

void radarAdvance(uint32_t now) {
  if (radarDir > 0) {
    if (radarIndex >= NUM_ANGLES - 1) {
      radarDir = -1;
      radarIndex = NUM_ANGLES - 2;
    } else {
      radarIndex++;
    }
  } else {
    if (radarIndex <= 0) {
      radarDir = 1;
      radarIndex = 1;
    } else {
      radarIndex--;
    }
  }
  radarIndex = constrain(radarIndex, 0, NUM_ANGLES - 1);
  radarStartMove(now);
}

void updateRadar(uint32_t now) {
  // Restart scan when the phone changes sensor.
  uint8_t wanted = requestedSensor;
  if (wanted != activeSensor) {
    activeSensor = wanted;
    radarIndex = 0;
    radarDir = 1;
    radarStartMove(now);
    return;
  }

  if (radarPhase == RADAR_SETTLE) {
    if ((uint32_t)(now - radarTimer) < SERVO_SETTLE_MS) return;

    if (activeSensor == SENSOR_TOF) {
      if (!tofReady) {
        sendRadarSample(radarAngle, false, 0);
        radarAdvance(now);
        return;
      }
      // Start a fresh one-shot measurement after the servo has settled.
      (void)sensor.readRangeSingleMillimeters(false);
      radarTimer = now;
      radarPhase = RADAR_TOF_WAIT;
    } else {
      // HC-SR04: clear old echo, send 10 us trigger, then wait for ISR.
      noInterrupts();
      usEchoHighSeen = false;
      usEchoReady = false;
      usPulseUs = 0;
      interrupts();

      digitalWrite(US_TRIG_PIN, LOW);
      delayMicroseconds(2);
      digitalWrite(US_TRIG_PIN, HIGH);
      delayMicroseconds(US_TRIGGER_PULSE_US);
      digitalWrite(US_TRIG_PIN, LOW);

      radarTimer = now;
      radarPhase = RADAR_US_WAIT;
    }
    return;
  }

  if (radarPhase == RADAR_TOF_WAIT) {
    if ((uint32_t)(now - lastRadarPollMs) < 5) return;
    lastRadarPollMs = now;

    if (!sensor.dataReady()) {
      if ((uint32_t)(now - radarTimer) > RADAR_TIMEOUT_MS) {
        sendRadarSample(radarAngle, false, 0);
        radarAdvance(now);
      }
      return;
    }

    uint16_t mm = sensor.readRangeContinuousMillimeters(false);
    bool statusValid =
        sensor.ranging_data.range_status == VL53L1X::RangeValid;
    bool valid = !sensor.timeoutOccurred() &&
                 statusValid && mm >= 40 && mm < 8000;
    sendRadarSample(radarAngle, valid, mm);
    radarAdvance(now);
    return;
  }

  // RADAR_US_WAIT: ISR has captured a complete echo pulse.
  if (usEchoReady) {
    uint32_t durationUs = usPulseUs;
    bool valid = durationUs >= 100 && durationUs <= US_ECHO_TIMEOUT_US;
    float mmf = (float)durationUs * US_CAL_SLOPE_MM_PER_US +
                US_CAL_OFFSET_MM;
    uint16_t mm = (mmf > 0.0f) ? (uint16_t)lroundf(mmf) : 0;
    valid = valid && mm >= 20 && mm <= 4500;
    sendRadarSample(radarAngle, valid, mm);
    radarAdvance(now);
  } else if ((uint32_t)(now - radarTimer) >= US_MEASURE_TIMEOUT_MS) {
    sendRadarSample(radarAngle, false, 0);
    radarAdvance(now);
  }
}

// ---------- Setup ----------
void setup() {
  Serial.begin(115200);
  delay(500);

  // Stop both motor channels first.
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  setupPwm(ENA, 0);
  setupPwm(ENB, 1);
  writePwm(ENA, 0, 0);
  writePwm(ENB, 1, 0);

  // Servo starts at straight-ahead.
  setupServoPwm();
  setRadarServoAngle(90.0f);
  delay(500);

  // HC-SR04: GPIO2 output trigger, GPIO15 input with edge interrupt.
  pinMode(US_TRIG_PIN, OUTPUT);
  digitalWrite(US_TRIG_PIN, LOW);
  pinMode(US_ECHO_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(US_ECHO_PIN),
                  ultrasonicEchoISR, CHANGE);

  // VL53L1X over I2C. If it fails, BLE and ultrasonic still work.
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  sensor.setBus(&Wire);
  sensor.setTimeout(500);
  if (sensor.init()) {
    sensor.setDistanceMode(VL53L1X::Long);
    sensor.setMeasurementTimingBudget(TIMING_BUDGET_US);
    tofReady = true;
  } else {
    tofReady = false;
    Serial.println("WARN: VL53L1X init failed; BLE still works");
  }

  radarIndex = 0;
  radarDir = 1;
  radarStartMove(millis());

  // BLE GATT service and advertising.
  BLEDevice::init("ToFCar");
  BLEServer* pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());
  BLEService* pService = pServer->createService(SERVICE_UUID);

  txChar = pService->createCharacteristic(
      TX_UUID, BLECharacteristic::PROPERTY_READ |
               BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());

  BLECharacteristic* rxChar = pService->createCharacteristic(
      RX_UUID, BLECharacteristic::PROPERTY_WRITE |
               BLECharacteristic::PROPERTY_WRITE_NR);
  rxChar->setCallbacks(new RxCallbacks());
  pService->start();

  BLEAdvertising* pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->setMinPreferred(0x06);
  pAdv->setMinPreferred(0x12);
  BLEDevice::startAdvertising();
}

// ---------- Main loop (non-blocking) ----------
void loop() {
  static uint32_t lastControlMs = 0;
  static uint32_t lastNotifyMs = 0;
  static uint8_t ackSeq = 0;
  static float currentThr = 0;
  static float currentTurn = 0;

  uint32_t now = millis();

  // 50 Hz motor control with watchdog and emergency stop.
  if ((uint32_t)(now - lastControlMs) >= LOOP_MS) {
    lastControlMs = now;
    uint32_t last = lastCmdMs;
    bool linkAlive = bleConnected && last != 0 &&
                     (uint32_t)(now - last) <= WATCHDOG_MS;

    if (!linkAlive || emergencyStop) {
      currentThr = 0;
      currentTurn = 0;
    } else {
      currentThr = approach(currentThr, (float)targetThrottle, THR_RAMP);
      currentTurn = approach(currentTurn, (float)targetTurn, TURN_RAMP);
    }

    int left = (int)lroundf(currentThr + currentTurn);
    int right = (int)lroundf(currentThr - currentTurn);
    left = constrain(left, -100, 100);
    right = constrain(right, -100, 100);
    applyMotor(IN1, IN2, ENA, 0, left, LEFT_INVERTED);
    applyMotor(IN3, IN4, ENB, 1, right, RIGHT_INVERTED);
  }

  updateRadar(now);

  // Heartbeat: [0x55, seq, status], bit0=online, bit1=ultrasonic active.
  if (bleConnected && txChar != nullptr &&
      (uint32_t)(now - lastNotifyMs) >= 500) {
    lastNotifyMs = now;
    uint8_t status = 0x01 |
        ((activeSensor == SENSOR_ULTRASONIC) ? 0x02 : 0x00);
    uint8_t msg[3] = {0x55, ackSeq++, status};
    txChar->setValue(msg, 3);
    txChar->notify();
  }
}

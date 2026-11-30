/* KENNY_SIDE_V3 Adjustable-PWM Motor Controller Firmware
 * Target: ESP32-WROOM-32 (Arduino-ESP32 3.x) + L298N + 2x JGB37-520 Encoders
 *
 * Compatible with KENNY_SIDE_V3 serial protocol (115200 baud):
 *   HELLO                -> KENNY_SIDE_V3 115200 TWO_MOTORS ENCODER_X4 SPEED_CTRL WATCHDOG_200MS MAX_PWM=<cap>
 *   SIDE <L|R>           -> Sets board side (persisted in NVS); Left reverses M2 H-bridge polarity
 *   MAXPWM <60..255>     -> Sets adjustable PWM ceiling (default 255, persisted in NVS)
 *   ARM                  -> Arms motor outputs and starts watchdog
 *   DISARM | STOP        -> Immediately stops motors (0 PWM, coast) and disarms
 *   P <seq> <p0> <p1>    -> Applies signed PWM clamped to [-maxPwm, +maxPwm] and feeds watchdog
 *   STATUS               -> S <uptime_ms> <armed> <seq> <c0> <c1> <err0> <err1> <pwm0> <pwm1>
 */
#include <Arduino.h>
#include <Preferences.h>

// Verified pinout (docs/ESP32_MOTOR_WIRING.md)
constexpr uint8_t PIN_ENA  = 32;
constexpr uint8_t PIN_IN1  = 23;
constexpr uint8_t PIN_IN2  = 13;

constexpr uint8_t PIN_ENB  = 27;
constexpr uint8_t PIN_IN3  = 19;
constexpr uint8_t PIN_IN4  = 4;

constexpr uint8_t PIN_ENC0_A = 34;  // Input-only, no internal pull-up
constexpr uint8_t PIN_ENC0_B = 25;
constexpr uint8_t PIN_ENC1_A = 18;
constexpr uint8_t PIN_ENC1_B = 21;

constexpr uint32_t PWM_FREQ_HZ      = 20000;
constexpr uint8_t  PWM_RES_BITS     = 8;
constexpr int      PWM_MIN_CAP      = 60;
constexpr int      PWM_HARD_MAX     = 255;
constexpr uint32_t WATCHDOG_MS      = 250;

struct EncoderChannel {
  uint8_t pinA;
  uint8_t pinB;
  volatile int32_t count;
  volatile uint32_t errors;
  volatile uint8_t prevAB;
};

EncoderChannel enc0 = {PIN_ENC0_A, PIN_ENC0_B, 0, 0, 0};
EncoderChannel enc1 = {PIN_ENC1_A, PIN_ENC1_B, 0, 0, 0};

portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;

// Quadrature x4 state transition table in DRAM for safe ISR access
DRAM_ATTR int8_t QDEC_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

void IRAM_ATTR onEncoderEdge(void* arg) {
  EncoderChannel* ch = static_cast<EncoderChannel*>(arg);
  uint8_t ab = (static_cast<uint8_t>(digitalRead(ch->pinA)) << 1) |
               static_cast<uint8_t>(digitalRead(ch->pinB));
  portENTER_CRITICAL_ISR(&encMux);
  uint8_t prev = ch->prevAB;
  if ((prev ^ ab) == 0x03) {
    ch->errors++;
  } else {
    ch->count += QDEC_TABLE[(prev << 2) | ab];
  }
  ch->prevAB = ab;
  portEXIT_CRITICAL_ISR(&encMux);
}

Preferences prefs;
char boardSide = 'R';
int maxPwm = PWM_HARD_MAX;
bool armed = false;
uint32_t lastSeq = 0;
uint32_t lastCmdMs = 0;
int curPwm0 = 0;
int curPwm1 = 0;

char rxBuf[128];
size_t rxLen = 0;

void applyMotorRaw(uint8_t pinEn, uint8_t pinInA, uint8_t pinInB, int pwm, bool invertDir) {
  if (pwm == 0) {
    ledcWrite(pinEn, 0);
    digitalWrite(pinInA, LOW);
    digitalWrite(pinInB, LOW);
    return;
  }
  bool forward = (pwm > 0);
  if (invertDir) forward = !forward;
  int duty = abs(pwm);
  if (duty > maxPwm) duty = maxPwm;
  if (duty > PWM_HARD_MAX) duty = PWM_HARD_MAX;

  digitalWrite(pinInA, forward ? HIGH : LOW);
  digitalWrite(pinInB, forward ? LOW : HIGH);
  ledcWrite(pinEn, static_cast<uint32_t>(duty));
}

void applyOutputs(int p0, int p1) {
  p0 = constrain(p0, -maxPwm, maxPwm);
  p1 = constrain(p1, -maxPwm, maxPwm);
  curPwm0 = p0;
  curPwm1 = p1;
  // Left side H-bridge polarity (opposite of previous left mapping)
  bool invertM1 = (boardSide == 'L');
  bool invertM2 = false;
  applyMotorRaw(PIN_ENA, PIN_IN1, PIN_IN2, p0, invertM1);
  applyMotorRaw(PIN_ENB, PIN_IN3, PIN_IN4, p1, invertM2);
}

void stopAndDisarm() {
  armed = false;
  curPwm0 = 0;
  curPwm1 = 0;
  applyMotorRaw(PIN_ENA, PIN_IN1, PIN_IN2, 0, false);
  applyMotorRaw(PIN_ENB, PIN_IN3, PIN_IN4, 0, false);
}

void sendStatus() {
  int32_t c0, c1;
  uint32_t e0, e1;
  portENTER_CRITICAL(&encMux);
  c0 = enc0.count;
  c1 = enc1.count;
  e0 = enc0.errors;
  e1 = enc1.errors;
  portEXIT_CRITICAL(&encMux);

  Serial.printf("S %lu %d %lu %ld %ld %lu %lu %d %d\n",
                static_cast<unsigned long>(millis()),
                armed ? 1 : 0,
                static_cast<unsigned long>(lastSeq),
                static_cast<long>(c0),
                static_cast<long>(c1),
                static_cast<unsigned long>(e0),
                static_cast<unsigned long>(e1),
                curPwm0,
                curPwm1);
}

void handleLine(char* line) {
  // Trim leading/trailing whitespace
  while (*line == ' ' || *line == '\t' || *line == '\r' || *line == '\n') line++;
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == ' ' || line[len - 1] == '\t' || line[len - 1] == '\r' || line[len - 1] == '\n')) {
    line[--len] = '\0';
  }
  if (len == 0) return;

  if (strcmp(line, "STATUS") == 0) {
    sendStatus();
    return;
  }
  if (strcmp(line, "HELLO") == 0) {
    Serial.printf("KENNY_SIDE_V3 115200 TWO_MOTORS ENCODER_X4 SPEED_CTRL WATCHDOG_200MS MAX_PWM=%d SIDE=%c\r\n",
                  maxPwm, boardSide);
    return;
  }
  if (strcmp(line, "ARM") == 0) {
    armed = true;
    lastCmdMs = millis();
    applyOutputs(0, 0);
    Serial.println("OK ARM");
    return;
  }
  if (strcmp(line, "DISARM") == 0 || strcmp(line, "STOP") == 0) {
    stopAndDisarm();
    Serial.println("OK STOP");
    return;
  }
  if (strncmp(line, "SIDE ", 5) == 0) {
    char s = toupper(line[5]);
    if (s == 'L' || s == 'R') {
      boardSide = s;
      prefs.putChar("side", boardSide);
      if (armed) applyOutputs(curPwm0, curPwm1);
      Serial.printf("OK SIDE %c\n", boardSide);
    } else {
      Serial.println("ERR SIDE");
    }
    return;
  }
  if (strncmp(line, "MAXPWM ", 7) == 0 || strncmp(line, "PWMMAX ", 7) == 0) {
    int req = atoi(line + 7);
    maxPwm = constrain(req, PWM_MIN_CAP, PWM_HARD_MAX);
    prefs.putInt("max_pwm", maxPwm);
    if (armed) applyOutputs(curPwm0, curPwm1);
    Serial.printf("OK MAXPWM %d\n", maxPwm);
    return;
  }
  if (line[0] == 'P' && line[1] == ' ') {
    unsigned long seq = 0;
    int p0 = 0, p1 = 0;
    if (sscanf(line + 2, "%lu %d %d", &seq, &p0, &p1) == 3) {
      lastSeq = static_cast<uint32_t>(seq);
      lastCmdMs = millis();
      if (armed) {
        applyOutputs(p0, p1);
      } else {
        applyOutputs(0, 0);
      }
    }
    return;
  }
  if (strcmp(line, "ZERO") == 0) {
    portENTER_CRITICAL(&encMux);
    enc0.count = 0;
    enc1.count = 0;
    enc0.errors = 0;
    enc1.errors = 0;
    portEXIT_CRITICAL(&encMux);
    Serial.println("OK ZERO");
    return;
  }
}

void setup() {
  // Safe motor pin initialization before anything else
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);

  ledcAttach(PIN_ENA, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttach(PIN_ENB, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcWrite(PIN_ENA, 0);
  ledcWrite(PIN_ENB, 0);

  // Load persisted side and adjustable max PWM (default 255)
  prefs.begin("kenny_side", false);
  char savedSide = prefs.getChar("side", 'R');
  if (savedSide == 'L' || savedSide == 'R') boardSide = savedSide;
  int savedMax = prefs.getInt("max_pwm", PWM_HARD_MAX);
  maxPwm = constrain(savedMax, PWM_MIN_CAP, PWM_HARD_MAX);

  // Encoders
  pinMode(PIN_ENC0_A, INPUT);
  pinMode(PIN_ENC0_B, INPUT);
  pinMode(PIN_ENC1_A, INPUT);
  pinMode(PIN_ENC1_B, INPUT);

  enc0.prevAB = (static_cast<uint8_t>(digitalRead(PIN_ENC0_A)) << 1) |
                static_cast<uint8_t>(digitalRead(PIN_ENC0_B));
  enc1.prevAB = (static_cast<uint8_t>(digitalRead(PIN_ENC1_A)) << 1) |
                static_cast<uint8_t>(digitalRead(PIN_ENC1_B));

  attachInterruptArg(digitalPinToInterrupt(PIN_ENC0_A), onEncoderEdge, &enc0, CHANGE);
  attachInterruptArg(digitalPinToInterrupt(PIN_ENC0_B), onEncoderEdge, &enc0, CHANGE);
  attachInterruptArg(digitalPinToInterrupt(PIN_ENC1_A), onEncoderEdge, &enc1, CHANGE);
  attachInterruptArg(digitalPinToInterrupt(PIN_ENC1_B), onEncoderEdge, &enc1, CHANGE);

  Serial.begin(115200);
  delay(20);
  Serial.println("KENNY_SIDE_V3 READY_DISABLED");
}

void loop() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n') {
      rxBuf[rxLen] = '\0';
      handleLine(rxBuf);
      rxLen = 0;
    } else if (c != '\r') {
      if (rxLen + 1 < sizeof(rxBuf)) {
        rxBuf[rxLen++] = c;
      } else {
        rxLen = 0;
      }
    }
  }

  if (armed && (millis() - lastCmdMs > WATCHDOG_MS)) {
    stopAndDisarm();
  }
}

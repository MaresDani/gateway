#include <Arduino.h>

int lift_b=23;
int jib_b=22;
int rot_b=24;
int upr_b=25;
int downr_b=26;
int pot=A0;
int v1=A1;
int v2=A2;
int vars[16] = {0};
#define BAUD 19200

// PWM outputs to STM32
const uint8_t pwm_pin = 5;   // PA10 input on STM32
const uint8_t pb8_pin = 6;   // PB8 input on STM32 (mode select)
const uint8_t pb11_pin = 7;  // PB11 input on STM32 (enable, active-low)

static char linebuf[128];
static uint8_t linepos = 0;
static bool last_forward = true;
static uint32_t last_msg_ms = 0;
static int last_pwm_val = 0;
static bool last_pb8_on = false;
static bool last_enabled = false;
enum RemoteMode { MODE_IDLE = 0, MODE_LOW = 1, MODE_HIGH = 2 };
static RemoteMode last_mode = MODE_IDLE;

void setup() {
  pinMode(pot, INPUT);
  pinMode(v1,  INPUT);
  pinMode(v2,  INPUT);
  pinMode(lift_b,  INPUT_PULLUP);
  pinMode(jib_b,   INPUT_PULLUP);
  pinMode(rot_b,   INPUT_PULLUP);
  pinMode(upr_b,   INPUT_PULLUP);
  pinMode(downr_b, INPUT_PULLUP);

  pinMode(pwm_pin, OUTPUT);
  pinMode(pb8_pin, OUTPUT);
  pinMode(pb11_pin, OUTPUT);

  // Default: PWM off, PB8 low, PB11 high (disable)
  analogWrite(pwm_pin, 0);
  digitalWrite(pb8_pin, LOW);
  digitalWrite(pb11_pin, HIGH);

  Serial.begin(BAUD);
  Serial1.begin(BAUD);
  Serial2.begin(BAUD);
  Serial3.begin(BAUD);
}

void sendVars(Stream &out) {
  for (int i = 0; i < 16; i++) {
    out.print(vars[i]);
    if (i < 15) out.print(",");
  }
  out.println();
}

static void clearVars() {
  for (int i = 0; i < 16; ++i) vars[i] = 0;
}

static void resetHighRemoteState() {
  linepos = 0;
  last_msg_ms = 0;
  last_pwm_val = 0;
  last_pb8_on = false;
  last_enabled = false;
}

static bool parseLine(char *line) {
  int idx = 0;
  char *p = line;
  while (idx < 16) {
    char *comma = strchr(p, ',');
    if (comma) {
      *comma = '\0';
    }
    vars[idx++] = atoi(p);
    if (!comma) break;
    p = comma + 1;
  }
  // If we didn't get 16 values, keep rest as zero
  while (idx < 16) vars[idx++] = 0;
  return true;
}

static void handleUpRemote() {
  // Read lines from Serial3, forward to Serial1/2, and parse
  while (Serial3.available() > 0) {
    char c = (char)Serial3.read();
    Serial1.write((uint8_t)c);
    Serial2.write((uint8_t)c);

    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      linebuf[linepos] = '\0';
      parseLine(linebuf);
      linepos = 0;
      last_msg_ms = millis();
    } else if (linepos < sizeof(linebuf) - 1) {
      linebuf[linepos++] = c;
    } else {
      // overflow, reset buffer
      linepos = 0;
    }
  }

  // Map vars to PWM outputs
  // Indices (1-based): 2=frwd, 3=back, 7=safety (per user)
  int frwd = vars[1];
  int back = vars[2];
  int safety = vars[6];

  bool enabled = (safety == 1);
  int pwm_val = 0;
  bool pb8_on = false;

  bool has_frwd = (frwd >= 100);
  bool has_back = (back >= 100);

  if (has_frwd && has_back) {
    // keep previous direction
    pb8_on = last_forward;
    pwm_val = map(last_forward ? frwd : back, 100, 255, 0, 255);
  } else if (has_frwd) {
    pwm_val = map(frwd, 100, 255, 0, 255);
    pb8_on = true;
  } else if (has_back) {
    pwm_val = map(back, 100, 255, 0, 255);
    pb8_on = false;
  } else {
    pwm_val = 0;
    pb8_on = false;
  }

  if (pwm_val < 0) pwm_val = 0;
  if (pwm_val > 255) pwm_val = 255;

  last_pwm_val = pwm_val;
  last_pb8_on = pb8_on;
  last_enabled = enabled;

  if (pwm_val > 0) last_forward = pb8_on;
}

void loop() {
  RemoteMode mode = MODE_IDLE;
  if (digitalRead(downr_b) == LOW) mode = MODE_LOW;
  else if (digitalRead(upr_b) == LOW) mode = MODE_HIGH;

  if (mode != last_mode) {
    clearVars();
    resetHighRemoteState();
    analogWrite(pwm_pin, 0);
    digitalWrite(pb8_pin, LOW);
    digitalWrite(pb11_pin, HIGH);
    last_mode = mode;
  }

  if (digitalRead(downr_b) == LOW) {         // downremote
    // Ensure high-remote data doesn't linger
    resetHighRemoteState();
    last_enabled = false;
    if (digitalRead(lift_b) == LOW) {  // lift = 0
      int p = analogRead(pot); vars[8] = (p < 500) ? 1 : (p > 530) ? 2 : 0;
      if (vars[8] != 0) vars[3] = 1;
      else              vars[3] = 0;
      vars[7]=1;
    } else if (digitalRead(jib_b) == LOW) {  // jib = 0
      int p = analogRead(pot); vars[5] = (p < 500) ? 1 : (p > 530) ? 2 : 0;
      if (vars[5] != 0) vars[3] = 1;
      else              vars[3] = 0;
      vars[7]=1;
    } else if (digitalRead(rot_b) == LOW) {  // rot = 0
      int p = analogRead(pot); vars[9] = (p < 500) ? 1 : (p > 530) ? 2 : 0;
      if (vars[9] != 0) vars[3] = 1;
      else              vars[3] = 0;
      vars[7]=1;
    } else {
      clearVars();
    }

    sendVars(Serial1);
    sendVars(Serial2);

  } else if (digitalRead(upr_b) == LOW) {    // upremote
    handleUpRemote();

    // Apply outputs every loop, with timeout
    if (!last_enabled || (millis() - last_msg_ms) > 500) {
      analogWrite(pwm_pin, 0);
      digitalWrite(pb8_pin, LOW);
      digitalWrite(pb11_pin, HIGH); // disable
    } else {
      analogWrite(pwm_pin, last_pwm_val);
      digitalWrite(pb8_pin, last_pb8_on ? HIGH : LOW);
      digitalWrite(pb11_pin, LOW); // enable active-low
    }
  } else {
    // idle: disable outputs
    analogWrite(pwm_pin, 0);
    digitalWrite(pb8_pin, LOW);
    digitalWrite(pb11_pin, HIGH);
  }
}

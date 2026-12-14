/*
 * 스마트 금고(202501519 이수현) - 마이크로컨트롤러응용 2026 프로젝트
 *
 * 동작 흐름
 *  1) 잠김   : 버튼 3개로 3단계 조합 입력 (동시에 누르는 단계 포함)
 *              가변저항을 그냥 돌려서는 열리지 않음
 *  2) 다이얼 : 조합이 맞으면 가변저항을 돌리는 만큼 서보 빗장이 같이 움직이고
 *              끝까지 돌리면 0->90도 (완전히 열림)
 *  3) 열림   : 금고 안쪽 LED 켜짐, 조도센서로 문 열림 감지, 방치하면 경고
 *              문을 닫고 가변저항을 처음 위치로 돌리면 다시 잠기고 LED 꺼짐
 *  4) 경보   : 오류 3회 -> 릴레이로 서보 전원 차단(총 30초) + DC모터 진동
 *              + 사이렌 + 빨강 연출 -> 쿨다운 -> 서보 전원 복구
 */
#include <Arduino.h>
#include <DHT.h>
#include <avr/interrupt.h>
#include <Adafruit_NeoPixel.h>

// ================== 모드 설정 ==================
#define DEMO_MODE 1    // 1: 시연용, 0: 실사용 값
#define DEBUG_SENSOR 0 // 1: 1초마다 센서값 출력 (임계값 조정용)

// ================== 핀 배치 ==================
const int POT_PIN = A0;                // 가변저항(다이얼)
const int CDS_PIN = A1;                // 조도센서
const int BUZZER_PIN = A2;             // 수동 부저
const int TRIG_PIN = A4;               // HC-SR04 TRIG
const int DHT_PIN = A5;                // DHT22
const int ECHO_PIN = 12;               // HC-SR04 ECHO
const int BTN_PINS[3] = {2, 3, 10};    // 버튼 1, 2, 3
const int PIXEL_PIN = 5;               // NeoPixel Ring DIN
const int RELAY_PIN = 6;               // 릴레이 IN (서보 전원 차단용)
const int INNER_LED_PIN = 13;          // 금고 안쪽 조명 LED
const int MOTOR_IN1_PIN = 11;          // AIN1
const int MOTOR_IN2_PIN = A3;          // AIN2
const int ERR_LED_PINS[3] = {4, 7, 8}; // 오류 1/2/3회 표시 LED
// 릴레이 모듈 논리: 이 모듈은 HIGH 에서 릴레이가 붙는다 (테스트로 확인한 값).
//       => 릴레이 OFF 일 때 서보에 전원 연결, 릴레이 ON 일 때 서보 전원 차단
const int RELAY_ON = HIGH;
const int RELAY_OFF = LOW;
const int ERR_LED_ON = HIGH;
const int NUM_PIXELS = 24;

// ================== 동작 설정값 ==================
// 비밀 조합 (비트 0 = 버튼1, 비트 1 = 버튼2, 비트 2 = 버튼3)
//   1단계: 버튼 1+3 동시  2단계: 버튼 2  3단계: 버튼 2+3 동시
byte secret[3] = {0b101, 0b010, 0b110};        // PC 의 SETPW 명령으로 변경 가능 (해제 상태에서만)
const unsigned long PATTERN_TIMEOUT_MS = 5000; // 단계 사이 최대 간격
const int DIAL_OPEN_VALUE = 800;               // 다이얼을 이 값 이상 돌리면 해제
const int DIAL_LOCK_VALUE = 200;               // 다이얼을 이 값 이하로 돌리면 잠금
const unsigned long DIAL_TIMEOUT_MS = 10000;   // 조합 성공 후 다이얼 입력 제한 시간

const int SERVO_LOCK = 0;
const int SERVO_OPEN = 90;

// 사람 접근 (초음파, 히스테리시스) - 상자 위에서 앞쪽의 몸을 감지
const int NEAR_CM = 60; // 이 이하면 '사람 접근'
const int FAR_CM = 80;  // 이 이상이면 '멀어짐'

// 문 열림 (금고 안쪽 조도센서, 히스테리시스). 밝을수록 값이 커지는 배선 기준
// 안쪽 LED 가 켜져 있어도 구분되도록, 해제 직후(문 닫힘 + LED 켜짐)의 밝기를 기준(doorBase)으로
// 삼는다.
const int DOOR_OPEN_DELTA = 150; // 기준보다 이 만큼 밝아지면 '열림' (현장에서 조정)
const int DOOR_CLOSE_DELTA = 60; // 기준보다 이 정도 이하면 '닫힘' (현장에서 조정)

#if DEMO_MODE
const unsigned long DOOR_WARN_MS = 3000; // 문 열림 방치 경고 시간
const unsigned long ALARM_MS = 5000;     // 경보 지속 시간
const unsigned long COOLDOWN_MS =
    25000;                     // 경보 후 잠금 시간 (경보 5초 + 25초 = 서보 전원 30초 차단)
const float TEMP_LIMIT = 28.0; // 현재 실내 온도 +1~2도로 설정
const float HUMI_LIMIT = 70.0; // 입김을 불면 넘는 값으로 설정
#else
const unsigned long DOOR_WARN_MS = 5000;
const unsigned long ALARM_MS = 8000;
const unsigned long COOLDOWN_MS = 22000; // 경보 8초 + 22초 = 서보 전원 30초 차단
const float TEMP_LIMIT = 30.0;
const float HUMI_LIMIT = 80.0;
#endif

// PC(UART)에서 바꿀 수 있는 설정값 (시작값은 위의 상수)
float tempLimit = TEMP_LIMIT;
float humiLimit = HUMI_LIMIT;
unsigned long doorWarnMs = DOOR_WARN_MS;

// ================== 객체 ==================
DHT dht(DHT_PIN, DHT22);
Adafruit_NeoPixel pixels(NUM_PIXELS, PIXEL_PIN, NEO_GRB + NEO_KHZ800);

// ================== 서보 (Timer1 인터럽트, D9 = PB1) ==================
const unsigned int PULSE_MIN = 500;                // 0도 펄스 폭 (us)
const unsigned int PULSE_MAX = 2400;               // 180도 펄스 폭 (us)
volatile unsigned int pulse_ticks = PULSE_MIN * 2; // 1us = 2칸

ISR(TIMER1_COMPA_vect) { // 20ms 마다: 펄스 시작
  PORTB |= (1 << PORTB1);
  OCR1B = pulse_ticks; // 이번 펄스가 끝날 시각
}

ISR(TIMER1_COMPB_vect) { // 펄스 끝
  PORTB &= ~(1 << PORTB1);
}

void servo_begin() {
  DDRB |= (1 << DDB1);     // D9 출력
  PORTB &= ~(1 << PORTB1); // 처음에는 LOW

  noInterrupts();
  TCCR1A = 0;                          // 핀 직접 출력은 안 쓴다
  TCCR1B = (1 << WGM12) | (1 << CS11); // CTC, 8분주 (1칸 = 0.5us)
  TCNT1 = 0;
  OCR1A = 39999; // 20ms
  OCR1B = pulse_ticks;
  TIFR1 = (1 << OCF1A) | (1 << OCF1B);    // 남아 있는 플래그 지우기
  TIMSK1 = (1 << OCIE1A) | (1 << OCIE1B); // 인터럽트 A, B 허용
  interrupts();
}

void servo_write(int angle) {
  unsigned int us = PULSE_MIN + (long)angle * (PULSE_MAX - PULSE_MIN) / 180;
  noInterrupts(); // 2바이트 값이라 쓰는 동안 인터럽트를 막는다
  pulse_ticks = us * 2;
  interrupts();
}

// ================== 가변저항 -> 서보 연동 ==================
int servo_angle = 0; // 지금 서보에 보낸 각도

int read_pot() { // ADC 를 8번 읽어 평균 (떨림 줄이기)
  int sum = 0;   // 1023 x 8 = 8184 라서 int 로 충분
  for (int i = 0; i < 8; i++)
    sum += analogRead(POT_PIN);
  return 1023 - (sum + 4) / 8; // + 4 는 반올림. 1023 - 값: 잠긴 쪽 = 0, 열리는 쪽 = 1023
}

// 다이얼 0 ~ DIAL_OPEN_VALUE -> 서보 SERVO_LOCK ~ SERVO_OPEN (넘으면 끝 각도 유지)
int pot_to_angle(int adc) {
  if (adc >= DIAL_OPEN_VALUE)
    return SERVO_OPEN;
  return (int)((long)adc * (SERVO_OPEN - SERVO_LOCK) / DIAL_OPEN_VALUE) + SERVO_LOCK;
}

// 가변저항 값에 맞춰 서보를 움직인다. 2도 이상 바뀌었거나 양 끝이면 움직임
void dialFollow(int pot) {
  int angle = pot_to_angle(pot);
  if (abs(angle - servo_angle) >= 2 || angle == SERVO_LOCK || angle == SERVO_OPEN) {
    if (angle != servo_angle) {
      servo_angle = angle;
      servo_write(servo_angle);
    }
  }
}

// ================== 출력 장치: 서보 전원 / 내부 LED / DC 모터 ==================
// 서보 전원: 릴레이 OFF = 전원 연결, 릴레이 ON = 전원 차단 (COM-NC 배선 기준)
void servoPower(bool on) {
  digitalWrite(RELAY_PIN, on ? RELAY_OFF : RELAY_ON);
}

// 금고 안쪽 조명 LED
void innerLed(bool on) {
  digitalWrite(INNER_LED_PIN, on ? HIGH : LOW);
}

// DC 모터 : 방향 핀 2개만 제어
void motor_forward() {
  digitalWrite(MOTOR_IN2_PIN, LOW);
  digitalWrite(MOTOR_IN1_PIN, HIGH);
}

void motor_stop() {
  digitalWrite(MOTOR_IN1_PIN, LOW);
  digitalWrite(MOTOR_IN2_PIN, LOW);
}

// ================== 상태 ==================
enum State { S_LOCKED, S_DIAL, S_UNLOCKED, S_ALARM, S_COOLDOWN };
State state = S_LOCKED;
unsigned long stateStart = 0;

int errCount = 0;

// 버튼 조합 입력
byte inputBuf[3];
int inputCount = 0;
byte rawMask = 0, stableMask = 0, groupMask = 0;
unsigned long lastChange = 0, lastEntryEnd = 0;

// 사람 접근 (초음파)
bool personNear = false;
int nearCnt = 0;
long lastDist = 999;
unsigned long lastApproachMs = 0;

// 문 열림 (조도센서)
bool doorOpen = false;
int doorCnt = 0;
int doorBase = 0; // LED 켠 직후(문 닫힘)의 조도센서 기준값
bool wasOpened = false, doorWarned = false, closeHinted = false;
unsigned long openSince = 0, lastBeep = 0, lastDoorMs = 0;

// 환경
bool tempHigh = false, humiHigh = false;
float curT = 0, curH = 0; // 마지막으로 읽은 온습도 (PC 로 전송)
unsigned long lastEnvMs = 0;

// NeoPixel 캐시 (바뀔 때만 show 호출)
uint32_t lastColor = 0xFFFFFFFF;
int lastBarN = -1;

unsigned long lastDebugMs = 0;

// ================== 유틸 ==================
// 문자열을 플래시에 두어 SRAM(2KB)을 아낀다: LOG("...") 로 사용
#define LOG(msg) logEvent(F(msg))

void logEvent(const __FlashStringHelper* msg) {
  Serial.print(millis() / 1000.0, 1);
  Serial.print(F("s  "));
  Serial.println(msg);
}

// ================== UART 패킷 송신 (PC 연동) ==================
// 형식: $종류,필드1,필드2,...*CS\n   (CS = '$' 와 '*' 사이 모든 문자의 XOR, 16진수 2자리)
// 통신 설정: 9600 bps, 8N1.  '$' 로 시작하지 않는 줄은 사람이 보는 디버그 문장이므로 PC 가
// 무시한다. 보내는 동안 체크섬을 같이 계산하기 위해 Print 를 상속한 작은 클래스를 쓴다 (버퍼 없이
// SRAM 절약).
class PktOut : public Print {
public:
  byte cs = 0;
  size_t write(uint8_t c) override {
    cs ^= c;
    return Serial.write(c);
  }
};
PktOut pkt;
unsigned long lastStatusMs = 0;
const unsigned long STATUS_MS = 500; // 상태 패킷 주기

void pktBegin() {
  pkt.cs = 0;
  Serial.write('$');
}

void pktEnd() {
  Serial.write('*');
  if (pkt.cs < 16)
    Serial.write('0');
  Serial.print(pkt.cs, HEX);
  Serial.write('\n');
}

// $ST,상태,오류횟수,다이얼,조도,거리,온도,습도,서보각,내부LED,문열림,사람접근*CS
void sendStatus() {
  pktBegin();
  pkt.print(F("ST,"));
  pkt.print((int)state);
  pkt.print(',');
  pkt.print(errCount);
  pkt.print(',');
  pkt.print(read_pot()); // 뒤집은 값 (잠긴 쪽 = 0)
  pkt.print(',');
  pkt.print(analogRead(CDS_PIN));
  pkt.print(',');
  pkt.print(lastDist);
  pkt.print(',');
  pkt.print(curT, 1);
  pkt.print(',');
  pkt.print(curH, 1);
  pkt.print(',');
  pkt.print(servo_angle);
  pkt.print(',');
  pkt.print(digitalRead(INNER_LED_PIN) == HIGH ? 1 : 0);
  pkt.print(',');
  pkt.print(doorOpen ? 1 : 0);
  pkt.print(',');
  pkt.print(personNear ? 1 : 0);
  pktEnd();
}

// $CFG,온도임계,습도임계,문경고초*CS
void sendCfg() {
  pktBegin();
  pkt.print(F("CFG,"));
  pkt.print(tempLimit, 1);
  pkt.print(',');
  pkt.print(humiLimit, 1);
  pkt.print(',');
  pkt.print(doorWarnMs / 1000UL);
  pktEnd();
}

// $EV,코드[,값]*CS
void sendEvent(const __FlashStringHelper* code, int arg = -1) {
  pktBegin();
  pkt.print(F("EV,"));
  pkt.print(code);
  if (arg >= 0) {
    pkt.print(',');
    pkt.print(arg);
  }
  pktEnd();
}

// $ACK,명령*CS
void sendAck(const char* cmd) {
  pktBegin();
  pkt.print(F("ACK,"));
  pkt.print(cmd);
  pktEnd();
}

// $NAK,명령,오류코드*CS   (오류코드: FORMAT BADCS LEN TIMEOUT UNKNOWN ARG STATE)
void sendNak(const char* cmd, const __FlashStringHelper* err) {
  pktBegin();
  pkt.print(F("NAK,"));
  pkt.print(cmd);
  pkt.print(',');
  pkt.print(err);
  pktEnd();
}

void sendStatusPeriodic(unsigned long now) {
  if (now - lastStatusMs < STATUS_MS)
    return;
  lastStatusMs = now;
  sendStatus();
}

void invalidateCache() {
  lastColor = 0xFFFFFFFF;
  lastBarN = -1;
}

void showColor(uint8_t r, uint8_t g, uint8_t b) {
  uint32_t c = pixels.Color(r, g, b);
  if (c == lastColor)
    return;
  lastColor = c;
  lastBarN = -1;
  for (int i = 0; i < NUM_PIXELS; i++)
    pixels.setPixelColor(i, c);
  pixels.show();
}

void showBar(int n, uint8_t r, uint8_t g, uint8_t b) {
  if (n == lastBarN)
    return;
  lastBarN = n;
  lastColor = 0xFFFFFFFF;
  for (int i = 0; i < NUM_PIXELS; i++) {
    pixels.setPixelColor(i, i < n ? pixels.Color(r, g, b) : 0);
  }
  pixels.show();
}

// 오류 횟수만큼 LED 를 앞에서부터 켠다 (0~3)
void setErrLeds(int n) {
  int offLevel = (ERR_LED_ON == HIGH) ? LOW : HIGH;
  for (int i = 0; i < 3; i++) {
    digitalWrite(ERR_LED_PINS[i], i < n ? ERR_LED_ON : offLevel);
  }
}

// 평소 표시: 사람 접근(흰색) > 환경 경고(습함 파랑 / 뜨거움 주황) > 꺼짐
void showIdle() {
  if (personNear) {
    showColor(255, 255, 255);
  } else if (tempHigh && humiHigh) {
    if ((millis() / 1000UL) % 2UL == 0)
      showColor(255, 100, 0);
    else
      showColor(0, 80, 255);
  } else if (tempHigh) {
    showColor(255, 100, 0);
  } else if (humiHigh) {
    showColor(0, 80, 255);
  } else {
    showColor(0, 0, 0);
  }
}

// ================== 센서 ==================
void updateEnv(unsigned long now) {
  if (now - lastEnvMs < 2000)
    return;
  lastEnvMs = now;
  float h = dht.readHumidity();
  float t = dht.readTemperature();
  if (isnan(h) || isnan(t)) {
    LOG("DHT read fail");
    return;
  }
  curT = t;
  curH = h;
  bool th = (t > tempLimit);
  bool hh = (h > humiLimit);
  if (th != tempHigh) {
    tempHigh = th;
    sendEvent(F("TEMP"), th ? 1 : 0);
    if (th)
      LOG("TEMP HIGH -> orange");
    else
      LOG("temp normal");
  }
  if (hh != humiHigh) {
    humiHigh = hh;
    sendEvent(F("HUMI"), hh ? 1 : 0);
    if (hh)
      LOG("HUMIDITY HIGH -> blue");
    else
      LOG("humidity normal");
  }
  Serial.print(F("   T="));
  Serial.print(t, 1);
  Serial.print(F("C  H="));
  Serial.print(h, 1);
  Serial.println(F("%"));
}

long readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long d = pulseIn(ECHO_PIN, HIGH, 15000UL);
  if (d == 0)
    return 999; // 에코 없음 = 멀리 있음
  return d / 58;
}

// 사람 접근 감지 (초음파, 2번 연속 같은 값이면 확정)
void updateApproach(unsigned long now) {
  if (now - lastApproachMs < 100)
    return;
  lastApproachMs = now;
  lastDist = readDistanceCm();
  bool want = personNear;
  if (lastDist <= NEAR_CM)
    want = true;
  else if (lastDist >= FAR_CM)
    want = false;
  if (want != personNear) {
    if (++nearCnt >= 2) {
      personNear = want;
      nearCnt = 0;
      sendEvent(F("NEAR"), want ? 1 : 0);
      if (want)
        LOG("person NEAR -> white");
      else
        LOG("person away");
    }
  } else {
    nearCnt = 0;
  }
}

// LED 를 켠 직후(문은 아직 닫힘)의 밝기를 기준으로 삼는다.
// LED 빛이 센서에 닿아도 문 열림을 구분하기 위함
void calibrateDoor() {
  delay(150); // LED 밝기가 안정될 때까지
  long sum = 0;
  for (int i = 0; i < 8; i++) {
    sum += analogRead(CDS_PIN);
    delay(5);
  }
  doorBase = (int)(sum / 8);
  Serial.print(F("   door base light="));
  Serial.println(doorBase);
}

// 문 열림 감지 (조도센서, 3번 연속 같은 값이면 확정)
void updateDoor(unsigned long now) {
  if (now - lastDoorMs < 100)
    return;
  lastDoorMs = now;
  int light = analogRead(CDS_PIN);
  bool want = doorOpen;
  if (light >= doorBase + DOOR_OPEN_DELTA)
    want = true;
  else if (light <= doorBase + DOOR_CLOSE_DELTA)
    want = false;
  if (want != doorOpen) {
    if (++doorCnt >= 3) {
      doorOpen = want;
      doorCnt = 0;
    }
  } else {
    doorCnt = 0;
  }
}

// ================== 출력 연출 ==================
void motorPulse(unsigned long ms) { // DC 모터를 잠깐 돌려 진동
  motor_forward();
  delay(ms);
  motor_stop();
}

// 해제 성공: 초록 점이 원을 그리며 2바퀴(+상승음) -> 하나씩 채움 -> 반짝반짝 -> 꺼짐
void successEffect() {
  const unsigned int st[3] = {0, 250, 500};        // 음이 시작하는 시각 [ms]
  const unsigned int freq[3] = {1000, 1400, 1900}; // 음 높이 [Hz]
  const unsigned int du[3] = {150, 150, 350};      // 음 길이 [ms]
  unsigned long t0 = millis();
  long prev = -1;

  // 1) 점이 원을 그리며 이동
  for (int lap = 0; lap < 2; lap++) {
    for (int h = 0; h < NUM_PIXELS; h++) {
      long el = (long)(millis() - t0);
      for (int k = 0; k < 3; k++) {
        if (prev < (long)st[k] && el >= (long)st[k])
          tone(BUZZER_PIN, freq[k], du[k]);
      }
      prev = el;
      for (int i = 0; i < NUM_PIXELS; i++) {
        int d = (h - i + NUM_PIXELS) % NUM_PIXELS;
        uint8_t g = (d == 0) ? 255 : (d == 1) ? 110 : (d == 2) ? 40 : 0;
        pixels.setPixelColor(i, pixels.Color(0, g, 0));
      }
      pixels.show();
      delay(50);
    }
  }
  // 2) 한 칸씩 채워짐
  for (int i = 0; i < NUM_PIXELS; i++) {
    pixels.setPixelColor(i, pixels.Color(0, 200, 40));
    pixels.show();
    delay(60);
  }
  // 3) 반짝반짝 (무작위 3개가 밝게)
  for (int f = 0; f < 14; f++) {
    for (int i = 0; i < NUM_PIXELS; i++)
      pixels.setPixelColor(i, pixels.Color(0, 50, 10));
    for (int k = 0; k < 3; k++) {
      int p = (int)random(NUM_PIXELS);
      pixels.setPixelColor(p, pixels.Color(120, 255, 120));
    }
    pixels.show();
    delay(70);
  }
  // 4) 끄기
  pixels.clear();
  pixels.show();
  invalidateCache();
}

// 오류 1/2회: 횟수만큼 빨강 번쩍 (+ 2회째는 약한 진동 1번)
void wrongFeedback(int n) {
  for (int k = 0; k < n; k++) {
    showColor(255, 0, 0);
    tone(BUZZER_PIN, 900 + k * 200, 150);
    delay(180);
    showColor(0, 0, 0);
    delay(120);
  }
  if (n >= 2)
    motorPulse(150);
}

// 경보 연출: 전체 점멸 -> 홀짝 번갈아 -> 빠르게 도는 빨간 혜성 (0.8초씩 반복)
void alarmFrame(long f, unsigned long el) {
  unsigned long phase = (el / 800UL) % 3UL;
  int head = (int)(f % NUM_PIXELS);
  for (int i = 0; i < NUM_PIXELS; i++) {
    uint8_t v = 0;
    if (phase == 0) {
      v = ((f % 2) == 0) ? 255 : 0;
    } else if (phase == 1) {
      v = ((i % 2) == (f % 2)) ? 255 : 0;
    } else {
      int d = (head - i + NUM_PIXELS) % NUM_PIXELS;
      v = (d == 0) ? 255 : (d == 1) ? 120 : (d == 2) ? 40 : 0;
    }
    pixels.setPixelColor(i, pixels.Color(v, 0, 0));
  }
  pixels.show();
  invalidateCache();
}

// ================== 상태 전환 ==================
void relock() {
  servo_angle = SERVO_LOCK;
  servo_write(servo_angle);
  innerLed(false); // 잠기면 안쪽 LED 도 꺼진다
  tone(BUZZER_PIN, 700, 150);
  state = S_LOCKED;
  stateStart = millis();
  inputCount = 0;
  groupMask = 0;
  sendEvent(F("LOCK"));
  LOG("LOCKED");
}

void startAlarm() {
  state = S_ALARM;
  stateStart = millis();
  servoPower(false); // 서보 전원 차단 (쿨다운이 끝나면 복구)
  sendEvent(F("ALARM"));
  LOG("ALARM! 3 wrong attempts -> servo power OFF");
}

void checkPattern() {
  bool ok = true;
  for (int i = 0; i < 3; i++) {
    if (inputBuf[i] != secret[i])
      ok = false;
  }
  inputCount = 0;
  if (ok) {
    errCount = 0;
    setErrLeds(0);
    LOG("combination OK");
    sendEvent(F("COMBO_OK"));
    successEffect();
    state = S_DIAL;
    stateStart = millis();
    LOG("turn the dial");
  } else {
    errCount++;
    setErrLeds(errCount);
    Serial.print(F("   wrong combination, count="));
    Serial.println(errCount);
    LOG("combination WRONG");
    sendEvent(F("COMBO_FAIL"), errCount);
    if (errCount >= 3)
      startAlarm();
    else
      wrongFeedback(errCount);
  }
}

// ================== UART 명령 수신 (PC -> UNO) ==================
const int RX_MAX = 40;                    // 한 줄 최대 길이 (넘으면 LEN 오류)
const unsigned long RX_TIMEOUT_MS = 1000; // 한 줄이 이 시간 안에 끝나지 않으면 버림
char rxBuf[RX_MAX + 1];
int rxLen = 0;
bool rxOverflow = false;
unsigned long rxStart = 0;

int hexVal(char c) {
  if (c >= '0' && c <= '9')
    return c - '0';
  if (c >= 'A' && c <= 'F')
    return c - 'A' + 10;
  if (c >= 'a' && c <= 'f')
    return c - 'a' + 10;
  return -1;
}

// 숫자 문자열 검사 (부호 없음, 소수점은 선택)
bool isNumber(const char* s, bool allowDot) {
  bool digit = false, dot = false;
  for (; *s; s++) {
    if (*s >= '0' && *s <= '9')
      digit = true;
    else if (allowDot && *s == '.' && !dot)
      dot = true;
    else
      return false;
  }
  return digit;
}

// PC 의 ALARMOFF: 경보/쿨다운을 바로 끝내고 서보 전원을 복구한 뒤 잠금 상태로
void endLockout() {
  noTone(BUZZER_PIN);
  motor_stop();
  servoPower(true);
  errCount = 0;
  setErrLeds(0);
  inputCount = 0;
  groupMask = 0;
  invalidateCache();
  state = S_LOCKED;
  stateStart = millis();
  sendEvent(F("LOCKOUT_END"));
  LOG("lockout ended by PC -> LOCKED");
}

// 체크섬까지 검증된 한 줄($ 와 *CS 를 뺀 본문)을 처리한다
void processCommand(char* body) {
  char* cmd = strtok(body, ",");
  if (cmd == NULL) {
    sendNak("?", F("FORMAT"));
    return;
  }
  char* arg[3];
  for (int i = 0; i < 3; i++)
    arg[i] = strtok(NULL, ",");
  if (strtok(NULL, ",") != NULL) {
    sendNak(cmd, F("ARG"));
    return;
  } // 인자가 너무 많음

  if (strcmp(cmd, "GET") == 0) {
    if (arg[0]) {
      sendNak(cmd, F("ARG"));
      return;
    }
    sendStatus();
    sendCfg();
    sendAck(cmd);

  } else if (strcmp(cmd, "LOCK") == 0) {
    if (arg[0]) {
      sendNak(cmd, F("ARG"));
      return;
    }
    // 경보 중이거나, 문이 열려 있는데 빗장을 닫으면 안 된다
    if (state == S_ALARM || state == S_COOLDOWN || (state == S_UNLOCKED && doorOpen)) {
      sendNak(cmd, F("STATE"));
      return;
    }
    if (state != S_LOCKED)
      relock();
    sendAck(cmd);

  } else if (strcmp(cmd, "ALARMOFF") == 0) {
    if (arg[0]) {
      sendNak(cmd, F("ARG"));
      return;
    }
    if (state != S_ALARM && state != S_COOLDOWN) {
      sendNak(cmd, F("STATE"));
      return;
    }
    endLockout();
    sendAck(cmd);

  } else if (strcmp(cmd, "SET") == 0) { // SET,TEMP|HUMI|WARN,값
    if (!arg[0] || !arg[1] || arg[2] || !isNumber(arg[1], true)) {
      sendNak(cmd, F("ARG"));
      return;
    }
    float v = atof(arg[1]);
    if (strcmp(arg[0], "TEMP") == 0 && v >= 0 && v <= 60)
      tempLimit = v;
    else if (strcmp(arg[0], "HUMI") == 0 && v >= 0 && v <= 100)
      humiLimit = v;
    else if (strcmp(arg[0], "WARN") == 0 && v >= 1 && v <= 60)
      doorWarnMs = (unsigned long)(v * 1000.0);
    else {
      sendNak(cmd, F("ARG"));
      return;
    }
    sendCfg();
    sendAck(cmd);

  } else if (strcmp(cmd, "SETPW") == 0) { // SETPW,a,b,c (각 1~7, 해제 상태에서만)
    if (state != S_UNLOCKED) {
      sendNak(cmd, F("STATE"));
      return;
    }
    byte np[3];
    for (int i = 0; i < 3; i++) {
      if (!arg[i] || !isNumber(arg[i], false)) {
        sendNak(cmd, F("ARG"));
        return;
      }
      int v = atoi(arg[i]);
      if (v < 1 || v > 7) {
        sendNak(cmd, F("ARG"));
        return;
      }
      np[i] = (byte)v;
    }
    for (int i = 0; i < 3; i++)
      secret[i] = np[i];
    LOG("combination changed by PC");
    sendAck(cmd);

  } else {
    sendNak(cmd, F("UNKNOWN"));
  }
}

void processLine(char* s, int len) {
  char* star = strrchr(s, '*');
  if (s[0] != '$' || star == NULL || (s + len) - star != 3) {
    sendNak("?", F("FORMAT"));
    return;
  }
  int h1 = hexVal(star[1]), h2 = hexVal(star[2]);
  if (h1 < 0 || h2 < 0) {
    sendNak("?", F("FORMAT"));
    return;
  }
  byte cs = 0;
  for (char* p = s + 1; p < star; p++)
    cs ^= (byte)*p;
  if (cs != (byte)((h1 << 4) | h2)) {
    sendNak("?", F("BADCS"));
    return;
  }
  *star = 0;
  processCommand(s + 1);
}

// loop() 에서 매번 호출: 논블로킹으로 한 글자씩 모아 '\n' 이 오면 처리
void handleSerial(unsigned long now) {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r')
      continue;
    if (c == '\n') {
      if (rxOverflow)
        sendNak("?", F("LEN"));
      else if (rxLen > 0) {
        rxBuf[rxLen] = 0;
        processLine(rxBuf, rxLen);
      }
      rxLen = 0;
      rxOverflow = false;
      continue;
    }
    if (rxLen == 0 && !rxOverflow)
      rxStart = now;
    if (rxLen < RX_MAX)
      rxBuf[rxLen++] = c;
    else
      rxOverflow = true;
  }
  if ((rxLen > 0 || rxOverflow) && now - rxStart > RX_TIMEOUT_MS) {
    rxLen = 0;
    rxOverflow = false;
    sendNak("?", F("TIMEOUT"));
  }
}

// ================== 버튼 조합 입력 ==================
byte readButtons() {
  byte m = 0;
  for (int i = 0; i < 3; i++) {
    if (digitalRead(BTN_PINS[i]) == LOW)
      m |= (1 << i);
  }
  return m;
}

void printChord(byte m) { // 예: 비트 0,2 -> "1+3"
  bool first = true;
  for (int i = 0; i < 3; i++) {
    if (m & (1 << i)) {
      if (!first)
        Serial.print('+');
      Serial.print(i + 1);
      first = false;
    }
  }
}

// 버튼이 하나라도 눌려 있는 동안 눌린 버튼을 모두 모아 두었다가,
// 전부 떼는 순간 한 단계의 입력으로 확정한다. (동시에 누르면 한 단계로 묶임)
void handleButtons(unsigned long now) {
  byte raw = readButtons();
  if (raw != rawMask) {
    rawMask = raw;
    lastChange = now;
  }
  if (now - lastChange >= 30 && stableMask != rawMask) { // 30ms 디바운스
    stableMask = rawMask;
    if (stableMask != 0) {
      groupMask |= stableMask;
    } else if (groupMask != 0) {
      byte entry = groupMask;
      groupMask = 0;
      lastEntryEnd = now;
      if (inputCount < 3)
        inputBuf[inputCount++] = entry;
      tone(BUZZER_PIN, 1500, 40);
      Serial.print(F("   step "));
      Serial.print(inputCount);
      Serial.print(F(": "));
      printChord(entry);
      Serial.println();
      if (inputCount >= 3)
        checkPattern();
    }
  }
  // 입력 중간에 오래 멈추면 처음부터
  if (inputCount > 0 && stableMask == 0 && now - lastEntryEnd > PATTERN_TIMEOUT_MS) {
    inputCount = 0;
    LOG("input timeout, reset");
  }
}

// ================== 상태별 처리 ==================
void runLocked(unsigned long now) {
  updateApproach(now);
  handleButtons(now); // 이 상태에서는 가변저항을 읽지 않으므로 돌려도 안 열린다
  showIdle();
}

void runDial(unsigned long now) {
  updateApproach(now);
  int pot = read_pot();
  dialFollow(pot); // 다이얼을 돌리는 만큼 빗장이 같이 움직인다
  if (pot >= DIAL_OPEN_VALUE) {
    tone(BUZZER_PIN, 1800, 200);
    innerLed(true);  // 완전히 해제되면 안쪽 LED 켜짐
    calibrateDoor(); // LED 켠 상태의 밝기를 문 닫힘 기준으로 저장
    state = S_UNLOCKED;
    stateStart = now;
    wasOpened = false;
    doorWarned = false;
    closeHinted = false;
    doorOpen = false;
    doorCnt = 0;
    sendEvent(F("UNLOCK"));
    LOG("UNLOCKED (servo 90)");
  } else if (now - stateStart >= DIAL_TIMEOUT_MS) {
    LOG("dial timeout");
    relock();
  }
  showIdle();
}

void runUnlocked(unsigned long now) {
  updateApproach(now);
  updateDoor(now);
  int pot = read_pot();
  dialFollow(pot); // 다이얼을 되돌리면 빗장도 같이 돌아온다
  bool warnActive = false;
  if (doorOpen) {
    closeHinted = false;
    if (!wasOpened) {
      wasOpened = true;
      openSince = now;
      sendEvent(F("DOOR_OPEN"));
      LOG("door opened");
    }
    if (now - openSince >= doorWarnMs) {
      warnActive = true;
      if (now - lastBeep >= 700) {
        lastBeep = now;
        tone(BUZZER_PIN, 1200, 300);
        if (!doorWarned) {
          doorWarned = true;
          sendEvent(F("DOOR_WARN"));
          LOG("WARNING: door left open");
        }
      }
    }
  } else {
    if (wasOpened && !closeHinted) {
      closeHinted = true;
      sendEvent(F("DOOR_CLOSE"));
      LOG("door closed - turn the dial back to lock");
    }
    // 문이 닫힌 상태에서 다이얼을 처음 위치로 돌려야 잠긴다
    if (pot <= DIAL_LOCK_VALUE) {
      LOG("door closed + dial back -> relock");
      relock();
      return;
    }
  }
  if (warnActive) { // 문 방치 경고: 빨강 깜빡
    if (((now - openSince) / 300UL) % 2UL == 0)
      showColor(255, 0, 0);
    else
      showColor(0, 0, 0);
  } else {
    showIdle();
  }
}

void runAlarm(unsigned long now) {
  static long lastStep = -1;
  static long lastFrame = -1;
  unsigned long el = now - stateStart;
  if (el >= ALARM_MS) {
    noTone(BUZZER_PIN);
    motor_stop(); // 서보 전원은 쿨다운이 끝날 때까지 계속 차단
    lastStep = -1;
    lastFrame = -1;
    setErrLeds(3);
    state = S_COOLDOWN;
    stateStart = now;
    LOG("COOLDOWN start");
    return;
  }
  // 진동: 0.15초 ON / 0.08초 OFF 반복
  if ((el % 230UL) < 150UL)
    motor_forward();
  else
    motor_stop();
  // 사이렌: 250ms 마다 주파수 교대 (바뀔 때만 tone 호출)
  long step = el / 250UL;
  if (step != lastStep) {
    lastStep = step;
    tone(BUZZER_PIN, (step % 2) ? 1000 : 600);
  }
  // 빨강 난리 연출 (80ms 마다 한 프레임)
  long frame = el / 80UL;
  if (frame != lastFrame) {
    lastFrame = frame;
    alarmFrame(frame, el);
  }
  // 오류 LED 3개도 같이 깜빡
  setErrLeds(((el / 150UL) % 2UL) == 0 ? 3 : 0);
}

void runCooldown(unsigned long now) {
  unsigned long el = now - stateStart;
  if (el >= COOLDOWN_MS) {
    errCount = 0;
    setErrLeds(0);
    inputCount = 0;
    groupMask = 0;
    state = S_LOCKED;
    stateStart = now;
    servoPower(true); // 서보 전원 복구
    sendEvent(F("LOCKOUT_END"));
    LOG("COOLDOWN end -> servo power ON, LOCKED");
    return;
  }
  int n = NUM_PIXELS - (int)((unsigned long)NUM_PIXELS * el / COOLDOWN_MS);
  showBar(n, 255, 0, 0); // 빨강 진행바가 줄어듦
}

// ================== setup / loop ==================
void setup() {
  Serial.begin(9600);

  digitalWrite(RELAY_PIN, RELAY_OFF); // 부팅 시 서보 전원 연결 상태
  pinMode(RELAY_PIN, OUTPUT);
  for (int i = 0; i < 3; i++)
    pinMode(BTN_PINS[i], INPUT_PULLUP);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  for (int i = 0; i < 3; i++)
    pinMode(ERR_LED_PINS[i], OUTPUT);
  setErrLeds(0);

  randomSeed(analogRead(A3)); // A3 를 출력으로 쓰기 전에, 빈 핀의 잡음으로 난수 시드

  pinMode(INNER_LED_PIN, OUTPUT);
  innerLed(false);
  pinMode(MOTOR_IN1_PIN, OUTPUT);
  pinMode(MOTOR_IN2_PIN, OUTPUT);
  motor_stop();

  dht.begin();
  pixels.begin();
  pixels.setBrightness(40); // 24개 기준. 모터/서보와 같이 쓸 때 전류를 아끼려고 낮춤
  pixels.clear();
  pixels.show();

  servo_begin(); // Timer1 인터럽트로 서보 펄스 시작
  servo_write(SERVO_LOCK);

  state = S_LOCKED;
  stateStart = millis();
  LOG("SMART SAFE READY (LOCKED)");
  sendEvent(F("BOOT"));
  sendCfg();
}

void loop() {
  unsigned long now = millis();

  updateEnv(now);
  handleSerial(now);       // PC 명령 수신
  sendStatusPeriodic(now); // 0.5초마다 상태 전송

  switch (state) {
  case S_LOCKED:
    runLocked(now);
    break;
  case S_DIAL:
    runDial(now);
    break;
  case S_UNLOCKED:
    runUnlocked(now);
    break;
  case S_ALARM:
    runAlarm(now);
    break;
  case S_COOLDOWN:
    runCooldown(now);
    break;
  }

#if DEBUG_SENSOR
  if (now - lastDebugMs >= 1000) {
    lastDebugMs = now;
    Serial.print(F("   [dbg] pot="));
    Serial.print(read_pot());
    Serial.print(F(" light="));
    Serial.print(analogRead(CDS_PIN));
    Serial.print(F(" dist="));
    Serial.print(lastDist);
    Serial.print(F(" btn="));
    Serial.print(stableMask);
    Serial.print(F(" state="));
    Serial.println((int)state);
  }
#endif
}

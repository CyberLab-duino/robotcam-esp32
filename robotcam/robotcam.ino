// robotcam — пан-тилт для вебки на ESP32-C3 Super Mini. Управление по Wi-Fi и по USB.
//
// Сеть: при старте подключается к сохранённой Wi-Fi. Не вышло (или сети нет) —
// поднимает точку доступа "robotcam" / 11223344 (адрес 192.168.4.1) и продолжает
// раз в минуту пробовать домашнюю сеть. Сеть выбирается на веб-странице.
// Имя в сети: robotcam.local. OTA-обновление: robotcam.local, пароль 11223344.
//
// Каналы управления (один и тот же текстовый протокол, строка + \n):
//   USB-CDC 115200 и TCP-порт 3333 (Python: serial.serial_for_url("socket://robotcam.local:3333"))
//   P<град> T<град>   — повернуть (можно одну ось: "P100"), плавно, затем импульсы снимаются
//   UP<мкс> / UT<мкс> — ширина импульса напрямую (калибровка)
//   V<град/с>         — скорость поворота до перезагрузки; SPEED <град/с> — задать и запомнить (NVS)
//   H                 — держать: импульсы не снимать после поворота (запоминается в NVS)
//   R                 — отпустить: снимать импульсы после поворота (по умолчанию)
//   ?                 — состояние ("ST ...")
//   W                 — состояние Wi-Fi ("WIFI mode=... ap=... sta=... ip=... rssi=...")
//   L                 — настройки осей: "LIM P <мин°> <макс°> <центр°> <dir> <ход°> T ..."
//                       dir: пан +1 = «влево» — угол растёт; наклон +1 = «вверх» — угол растёт
// Калибровка (настройки в ОЗУ до SAVE):
//   CAL 1 / CAL 0     — режим калибровки: UP/UT ходят мимо пределов (500..2500 мкс); сам гаснет через 10 мин
//   MARK P LEFT|RIGHT|CENTER, MARK T UP|DOWN|CENTER — текущее положение оси = край / центр
//   DIR P 1|-1        — направление (см. dir выше);  TRAVEL P 180|270 — полный ход сервы, °
//   LIM P <мин мкс> <макс мкс> <центр мкс> — пределы напрямую
//   PIN P|T <gpio>    — пин сервы (из разрешённых), сразу в память и перезагрузка
//   SAVE              — записать настройки в память платы;  RESET — заводские (и стереть сохранённые)
// Ответ на движение: "OK P<град> T<град> UP<мкс> UT<мкс> V<скорость> HOLD|FREE" — когда сервы доехали.
// Новая команда прерывает текущий поворот (прерванной сразу уходит OK с текущим положением).
// Ошибка: "ERR <текст>".
//
// Веб: http://robotcam.local/ (или 192.168.4.1 в режиме точки доступа)
//   /api/state, /api/move?p=&t=, /api/cmd?c=<строка протокола>, /api/scan, POST /api/wifi (ssid, pass)

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
// Откуда пришла команда — туда и ответ.
enum Src { SRC_NONE, SRC_SERIAL, SRC_TCP };

const char *HOST    = "robotcam";
const char *AP_PASS = "11223344";
const uint16_t TCP_PORT = 3333;
// У C3 Super Mini часто плохая антенна: на полной мощности Wi-Fi пропадает. 8,5 дБм — обычное лекарство.
const wifi_power_t TX_POWER = WIFI_POWER_8_5dBm;

// GPIO выбраны мимо strapping-пинов (2, 8, 9) и USB (18, 19). Пины меняются в веб-интерфейсе (NVS ppin/tpin).
const int PIN_PAN  = 3;
const int PIN_TILT = 4;
// Разрешённые для серв выводы C3 Super Mini: без 2/8/9 (strapping, 8 — светодиод), 18/19 (USB) и 21 (TX)
const int PINS_OK[] = {0, 1, 3, 4, 5, 6, 7, 10, 20};   // 21 = TX: при загрузке туда идёт лог ПЗУ — серва дёрнется
auto pinOk = [](int g) { for (int x : PINS_OK) if (x == g) return true; return false; };   // лямбда: функция здесь сбила бы автопрототипы Arduino
// Синий светодиод C3 Super Mini — GPIO8, горит при низком уровне.
// Подключение к Wi-Fi: мигает (меняет состояние каждый проход цикла ожидания);
// подключилась — горит, нет сети — погашен.
const int PIN_LED = 8;
const int LED_ON = LOW, LED_OFF = HIGH;

// Полный ход сервы (0..travel°) = US_MIN..US_MAX. Для 180° и 270° серв шкала одна и та же,
// меняется только число градусов на этот промежуток.
const int US_MIN = 600;
const int US_MAX = 2400;
const int US_HW_LO = 500, US_HW_HI = 2500;   // жёсткий предел даже в калибровке
const int LEDC_BITS = 14;
const int LEDC_FREQ = 50;  // период 20 мс
const int SETTLE_MS = 250; // дать серве доехать после последнего шага
// Пределы, центр, направление и ход каждой оси задаются в веб-интерфейсе (раздел «Настройка»)
// и хранятся в памяти платы. Заводские — весь ход, центр 1500, направления +1, 180°.

struct Axis {
  const char *name;
  int pin, ch;
  float us;        // текущая ширина импульса
  bool attached;
  int lo, hi;      // программные пределы, мкс
  int center;      // центр, мкс
  int dir;         // пан: +1 — «влево» = угол растёт; наклон: +1 — «вверх» = угол растёт
  int travel;      // полный ход сервы, ° (180 / 270)
};

Axis ax[2] = {
  {"P", PIN_PAN,  0, 1500, false, US_MIN, US_MAX, 1500, 1, 180},
  {"T", PIN_TILT, 2, 1500, false, US_MIN, US_MAX, 1500, 1, 180},
};

bool calMode = false;
uint32_t pendingRestart = 0;   // PIN: перезагрузка после ответа
uint32_t calUntil = 0;

const float SPEED_DEF = 60;
float speedDegS = SPEED_DEF;
float speedSaved = SPEED_DEF;   // скорость при включении (NVS "spd")
bool holdMode = false;

// ---------- сервы ----------

static uint32_t usToDuty(float us) {
  return (uint32_t)(us * ((1 << LEDC_BITS) - 1) / 20000.0f + 0.5f);
}
static float usPerDeg(const Axis &a) { return (US_MAX - US_MIN) / (float)a.travel; }
static float degToUs(const Axis &a, float d) { return US_MIN + d * usPerDeg(a); }
static float usToDeg(const Axis &a, float us) { return (us - US_MIN) / usPerDeg(a); }
float clampUs(Axis &a, float us) {
  if (calMode) return constrain(us, (float)US_HW_LO, (float)US_HW_HI);
  return constrain(us, (float)a.lo, (float)a.hi);
}

void writeUs(Axis &a, float us) {
  a.us = us;
  ledcWrite(a.ch, usToDuty(us));
  a.attached = true;
}

// «Отпустить» = скважность 0: линия в нуле, импульсов нет. Канал остаётся подключён,
// таймер не перенастраивается — раньше detach/attach с ledcSetup сбивал соседний канал.
void release(Axis &a) {
  if (!a.attached) return;
  ledcWrite(a.ch, 0);
  a.attached = false;
}

// ---------- ответы ----------

WiFiServer tcpServer(TCP_PORT);
WiFiClient tcpClient;

String state(const char *prefix) {
  char b[96];
  snprintf(b, sizeof b, "%s P%.1f T%.1f UP%d UT%d V%.0f %s", prefix,
           usToDeg(ax[0], ax[0].us), usToDeg(ax[1], ax[1].us),
           (int)ax[0].us, (int)ax[1].us, speedDegS, holdMode ? "HOLD" : "FREE");
  return b;
}

void sendTo(Src src, const String &s) {
  if (src == SRC_SERIAL) Serial.println(s);
  else if (src == SRC_TCP && tcpClient && tcpClient.connected()) tcpClient.print(s + "\n");
}

// ---------- плавный поворот без блокировки ----------

struct Motion {
  float from[2], target[2];
  bool moved[2];
  uint32_t t0, dur, lastStep, settleUntil;
  bool active, settling;
  Src replyTo;
} mo = {};

void finishReply() {
  if (mo.replyTo != SRC_NONE) { sendTo(mo.replyTo, state("OK")); mo.replyTo = SRC_NONE; }
}

// tp/tt — цели в мкс, NAN = ось не трогать
void startMove(float tp, float tt, Src src) {
  if (calMode) calUntil = millis() + 600000;
  finishReply();                       // прерванной команде — ответ с текущим положением
  float target[2] = {tp, tt};
  float maxDeg = 0;
  for (int i = 0; i < 2; i++) {
    mo.from[i] = ax[i].us;
    mo.moved[i] = !isnan(target[i]) || (mo.moved[i] && (mo.active || mo.settling));
    mo.target[i] = isnan(target[i]) ? ax[i].us : target[i];
    maxDeg = max(maxDeg, fabsf(mo.target[i] - mo.from[i]) / usPerDeg(ax[i]));
  }
  mo.dur = (uint32_t)(maxDeg / speedDegS * 1000.0f);
  mo.t0 = millis();
  mo.lastStep = 0;
  mo.active = true;
  mo.settling = false;
  mo.replyTo = src;
}

void updateMotion() {
  uint32_t now = millis();
  if (mo.active) {
    if (mo.lastStep && now - mo.lastStep < 20) return;   // шаг = один период ШИМ
    mo.lastStep = now;
    float k = mo.dur ? min(1.0f, (float)(now - mo.t0) / mo.dur) : 1.0f;
    float e = k * k * (3 - 2 * k);                        // плавный разгон и торможение
    for (int i = 0; i < 2; i++)
      if (mo.moved[i]) writeUs(ax[i], mo.from[i] + (mo.target[i] - mo.from[i]) * e);
    if (k >= 1.0f) { mo.active = false; mo.settling = true; mo.settleUntil = now + SETTLE_MS; }
  } else if (mo.settling && (int32_t)(now - mo.settleUntil) >= 0) {
    mo.settling = false;
    if (!holdMode) for (int i = 0; i < 2; i++) if (mo.moved[i]) release(ax[i]);
    mo.moved[0] = mo.moved[1] = false;
    finishReply();
  }
}

bool busy() { return mo.active || mo.settling; }

// ---------- настройки осей ----------

Preferences prefs;

void cfgDefaults() {
  for (auto &a : ax) { a.lo = US_MIN; a.hi = US_MAX; a.center = 1500; a.dir = 1; a.travel = 180; }
}

void cfgFix(Axis &a) {
  if (a.travel != 270) a.travel = 180;
  if (a.dir != -1) a.dir = 1;
  a.lo = constrain(a.lo, US_HW_LO, US_HW_HI);
  a.hi = constrain(a.hi, US_HW_LO, US_HW_HI);
  if (a.lo > a.hi) { int t = a.lo; a.lo = a.hi; a.hi = t; }
  if (a.hi - a.lo < 50) { a.lo = US_MIN; a.hi = US_MAX; }
  if (a.center < a.lo || a.center > a.hi) a.center = (a.lo + a.hi) / 2;
}

void cfgLoad() {
  cfgDefaults();
  for (auto &a : ax) {
    String k = String(a.name[0] == 'P' ? "p" : "t");
    a.lo = prefs.getInt((k + "lo").c_str(), a.lo);
    a.hi = prefs.getInt((k + "hi").c_str(), a.hi);
    a.center = prefs.getInt((k + "c").c_str(), a.center);
    a.dir = prefs.getInt((k + "dir").c_str(), a.dir);
    a.travel = prefs.getInt((k + "tr").c_str(), a.travel);
    cfgFix(a);
  }
  int pp = prefs.getInt("ppin", PIN_PAN), tp = prefs.getInt("tpin", PIN_TILT);
  if (!pinOk(pp) || !pinOk(tp) || pp == tp) { pp = PIN_PAN; tp = PIN_TILT; }
  ax[0].pin = pp; ax[1].pin = tp;
  speedSaved = prefs.getFloat("spd", SPEED_DEF);
  if (!(speedSaved >= 1 && speedSaved <= 500)) speedSaved = SPEED_DEF;
  speedDegS = speedSaved;
  holdMode = prefs.getBool("hold", false);   // «Держать сервы» тоже помнится
}

void cfgSave() {
  for (auto &a : ax) {
    String k = String(a.name[0] == 'P' ? "p" : "t");
    prefs.putInt((k + "lo").c_str(), a.lo);
    prefs.putInt((k + "hi").c_str(), a.hi);
    prefs.putInt((k + "c").c_str(), a.center);
    prefs.putInt((k + "dir").c_str(), a.dir);
    prefs.putInt((k + "tr").c_str(), a.travel);
  }
}

void cfgErase() {
  for (const char *k : {"plo", "phi", "pc", "pdir", "ptr", "tlo", "thi", "tc", "tdir", "ttr", "spd", "ppin", "tpin", "hold"}) prefs.remove(k);
}

String limits() {
  char b[160];
  snprintf(b, sizeof b, "LIM P %.1f %.1f %.1f %d %d T %.1f %.1f %.1f %d %d%s",
           usToDeg(ax[0], ax[0].lo), usToDeg(ax[0], ax[0].hi), usToDeg(ax[0], ax[0].center), ax[0].dir, ax[0].travel,
           usToDeg(ax[1], ax[1].lo), usToDeg(ax[1], ax[1].hi), usToDeg(ax[1], ax[1].center), ax[1].dir, ax[1].travel,
           calMode ? " CAL" : "");
  return b;
}

int axisIndex(const String &w) { return w == "P" ? 0 : w == "T" ? 1 : -1; }

// Команды настройки. true — команда распознана (ответ уже отправлен).
bool handleCfg(const String &line, Src src) {
  String w[5];
  int n = 0, from = 0;
  while (n < 5 && from < (int)line.length()) {
    int sp = line.indexOf(' ', from);
    if (sp < 0) sp = line.length();
    if (sp > from) w[n++] = line.substring(from, sp);
    from = sp + 1;
  }
  if (!n) return false;
  const String &c = w[0];
  if (c == "L") { sendTo(src, limits()); return true; }
  if (c == "CAL") {
    calMode = w[1] == "1";
    calUntil = millis() + 600000;
    if (!calMode) for (auto &a : ax) if (a.us < a.lo || a.us > a.hi) {   // вышли из калибровки за пределами — вернуть
      float t[2] = {NAN, NAN}; t[&a - ax] = constrain(a.us, (float)a.lo, (float)a.hi); startMove(t[0], t[1], SRC_NONE);
    }
    sendTo(src, limits()); return true;
  }
  if (c == "SAVE") { for (auto &a : ax) cfgFix(a); cfgSave(); sendTo(src, "OK SAVED " + limits()); return true; }
  if (c == "SPEED") {                       // SPEED <°/с> — задать и запомнить скорость
    float v = w[1].toFloat();
    if (v < 1 || v > 500) { sendTo(src, "ERR SPEED 1..500"); return true; }
    speedDegS = speedSaved = v;
    prefs.putFloat("spd", v);
    sendTo(src, state("OK SAVED")); return true;
  }
  if (c == "PIN") {                          // PIN P|T <gpio> — сохранить и перезагрузиться (ШИМ на ходу не перецепляем)
    int i = axisIndex(w[1]), g = w[2].toInt();
    if (i < 0 || !w[2].length()) { sendTo(src, "ERR PIN P|T <gpio>"); return true; }
    if (!pinOk(g)) { sendTo(src, "ERR PIN 0 1 3 4 5 6 7 10 20"); return true; }
    if (g == ax[1 - i].pin) { sendTo(src, "ERR PIN busy"); return true; }
    if (g == ax[i].pin) { sendTo(src, "OK PIN " + w[1] + " " + String(g)); return true; }
    prefs.putInt(i ? "tpin" : "ppin", g);
    sendTo(src, "OK PIN " + w[1] + " " + String(g) + " RESTART");
    pendingRestart = millis() + 800;
    return true;
  }
  if (c == "RESET") { cfgErase(); cfgDefaults(); speedDegS = speedSaved = SPEED_DEF; holdMode = false; sendTo(src, "OK RESET " + limits()); return true; }
  if (c == "MARK" || c == "DIR" || c == "TRAVEL" || c == "LIM") {
    int i = axisIndex(w[1]);
    if (i < 0) { sendTo(src, "ERR axis P|T"); return true; }
    Axis &a = ax[i];
    int cur = (int)(a.us + 0.5f);
    if (c == "MARK") {
      // край «влево» (пан) / «вверх» (наклон) — там, куда растёт угол при dir=+1
      bool pos = w[2] == "LEFT" || w[2] == "UP";
      bool neg = w[2] == "RIGHT" || w[2] == "DOWN";
      if (w[2] == "CENTER") a.center = cur;
      else if (pos || neg) { if ((pos ? 1 : -1) * a.dir > 0) a.hi = cur; else a.lo = cur; }
      else { sendTo(src, "ERR MARK P LEFT|RIGHT|CENTER, T UP|DOWN|CENTER"); return true; }
      if (a.lo > a.hi) { int t = a.lo; a.lo = a.hi; a.hi = t; }
      if (a.center < a.lo || a.center > a.hi) a.center = (a.lo + a.hi) / 2;
    } else if (c == "DIR") {
      a.dir = w[2].toInt() < 0 ? -1 : 1;
    } else if (c == "TRAVEL") {
      a.travel = w[2].toInt() == 270 ? 270 : 180;
    } else {
      a.lo = w[2].toInt(); a.hi = w[3].toInt(); a.center = w[4].toInt();
      cfgFix(a);
    }
    sendTo(src, limits()); return true;
  }
  return false;
}

// ---------- протокол ----------

String wifiInfo();

void handle(String line, Src src) {
  line.trim();
  line.toUpperCase();
  if (!line.length()) return;
  if (line == "W") { sendTo(src, wifiInfo()); return; }
  if (handleCfg(line, src)) return;
  if (line == "?") { sendTo(src, state("ST")); return; }
  if (line == "H") { holdMode = true; prefs.putBool("hold", true); sendTo(src, state("OK")); return; }
  if (line == "R") {
    holdMode = false; prefs.putBool("hold", false);
    if (!busy()) for (auto &a : ax) release(a);
    sendTo(src, state("OK")); return;
  }
  if (line[0] == 'V') {
    float v = line.substring(1).toFloat();
    if (v < 1 || v > 500) { sendTo(src, "ERR V 1..500"); return; }
    speedDegS = v; sendTo(src, state("OK")); return;
  }
  if (line.startsWith("UP") || line.startsWith("UT")) {
    int i = line[1] == 'P' ? 0 : 1;
    float us = line.substring(2).toFloat();
    if (us < US_HW_LO || us > US_HW_HI) { sendTo(src, "ERR us 500..2500"); return; }
    float t[2] = {NAN, NAN};
    t[i] = clampUs(ax[i], us);
    startMove(t[0], t[1], src); return;
  }
  float t[2] = {NAN, NAN};
  bool any = false;
  for (int i = 0; i < 2; i++) {
    int p = line.indexOf(ax[i].name[0]);
    if (p < 0) continue;
    float d = line.substring(p + 1).toFloat();
    // края могут быть чуть за 0..ход (500–2500 мкс) — проверяем по железному пределу, дальше обрежет clampUs
    float dlo = usToDeg(ax[i], US_HW_LO), dhi = usToDeg(ax[i], US_HW_HI);
    if (d < dlo - 0.5f || d > dhi + 0.5f) { sendTo(src, "ERR deg " + String(dlo, 0) + ".." + String(dhi, 0)); return; }
    t[i] = clampUs(ax[i], degToUs(ax[i], d));
    any = true;
  }
  if (!any) { sendTo(src, "ERR unknown"); return; }
  startMove(t[0], t[1], src);
}

// ---------- Wi-Fi ----------

String wifiSsid, wifiPass;
DNSServer dns;
bool apOn = false;
uint32_t lastTry = 0, staSince = 0, staLostAt = 0;

void startAP() {
  if (apOn) return;
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(HOST, AP_PASS);
  WiFi.setTxPower(TX_POWER);
  dns.start(53, "*", WiFi.softAPIP());
  apOn = true;
  Serial.printf("AP %s %s\n", HOST, WiFi.softAPIP().toString().c_str());
}

void stopAP() {
  if (!apOn) return;
  dns.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(TX_POWER);
  apOn = false;
  Serial.println("AP off");
}

void wifiSetup() {
  wifiSsid = prefs.getString("ssid", "");
  wifiPass = prefs.getString("pass", "");
  WiFi.persistent(false);
  WiFi.setHostname(HOST);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setTxPower(TX_POWER);
  if (wifiSsid.length()) {
    WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
    uint32_t t = millis();
    bool led = false;
    while (WiFi.status() != WL_CONNECTED && millis() - t < 15000) {
      led = !led;
      digitalWrite(PIN_LED, led ? LED_ON : LED_OFF);
      delay(100);
    }
  }
  digitalWrite(PIN_LED, WiFi.status() == WL_CONNECTED ? LED_ON : LED_OFF);
  if (WiFi.status() == WL_CONNECTED) {
    staSince = millis();
    Serial.printf("WIFI %s %s\n", wifiSsid.c_str(), WiFi.localIP().toString().c_str());
  } else {
    startAP();
  }
  lastTry = millis();
}

// Ответ на W: "WIFI mode=AP+STA ap=1 ap_clients=0 ssid=... sta=0 ip=... rssi=... tx=..."
String wifiInfo() {
  wifi_mode_t m = WiFi.getMode();
  const char *ms = m == WIFI_AP_STA ? "AP+STA" : m == WIFI_AP ? "AP" : m == WIFI_STA ? "STA" : "OFF";
  bool sta = WiFi.status() == WL_CONNECTED;
  char b[200];
  snprintf(b, sizeof b, "WIFI mode=%s ap=%d ap_clients=%d ssid=%s sta=%d status=%d ip=%s rssi=%d tx=%.1f up=%lus",
           ms, apOn, apOn ? WiFi.softAPgetStationNum() : 0, wifiSsid.length() ? wifiSsid.c_str() : "-",
           sta, (int)WiFi.status(), sta ? WiFi.localIP().toString().c_str() : "-", sta ? WiFi.RSSI() : 0,
           WiFi.getTxPower() / 4.0f, (unsigned long)(millis() / 1000));
  return b;
}

void wifiLoop() {
  uint32_t now = millis();
  bool up = WiFi.status() == WL_CONNECTED;
  static bool ledUp = false;
  if (up != ledUp) { ledUp = up; digitalWrite(PIN_LED, up ? LED_ON : LED_OFF); }
  if (up) {
    if (!staSince) { staSince = now; Serial.printf("WIFI %s %s\n", wifiSsid.c_str(), WiFi.localIP().toString().c_str()); }
    staLostAt = 0;
    // домашняя сеть есть — точку доступа гасим, когда к ней 2 минуты никто не подключён
    if (apOn && now - staSince > 120000 && WiFi.softAPgetStationNum() == 0) stopAP();
  } else {
    staSince = 0;
    if (!staLostAt) staLostAt = now;
    if (!apOn && now - staLostAt > 60000) startAP();          // сеть пропала на минуту
    if (apOn && wifiSsid.length() && now - lastTry > 60000 &&
        WiFi.softAPgetStationNum() == 0) {                     // пока к точке не подключены
      lastTry = now;
      WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
    }
  }
  if (apOn) dns.processNextRequest();
}

// ---------- веб ----------

WebServer web(80);

const char PAGE[] PROGMEM = R"rawliteral(<!doctype html><html lang="ru"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>robotcam</title>
<style>
body{font-family:system-ui,sans-serif;background:#111;color:#eee;margin:0;padding:16px;max-width:520px;margin:auto}
h1{font-size:22px;margin:4px 0 12px}h2{font-size:17px;margin:22px 0 8px;color:#9cf}
.card{background:#1c1c1c;border-radius:12px;padding:14px;margin-bottom:12px}
label{display:block;margin:10px 0 4px;color:#aaa;font-size:14px}
input[type=range]{width:100%;height:34px}
.row{display:flex;gap:8px;flex-wrap:wrap;margin-top:8px}
button{flex:1;min-width:56px;padding:12px 8px;border:0;border-radius:10px;background:#2d5d9f;color:#fff;font-size:15px}
button.g{background:#333}button.w{background:#7a5a12}button.r{background:#7a2020}
input[type=text],input[type=password],select{width:100%;box-sizing:border-box;padding:10px;border-radius:8px;border:1px solid #444;background:#222;color:#eee;font-size:16px}
.v{float:right;color:#fff}.s{color:#888;font-size:13px;margin-top:8px}
.ends{display:flex;justify-content:space-between}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:12px}
summary{font-size:17px;color:#9cf;cursor:pointer;margin:22px 0 8px}
.ax{border-top:1px solid #333;padding-top:10px;margin-top:10px}.ax:first-child{border:0;margin:0;padding:0}
.inl{display:flex;gap:12px;align-items:center;margin-top:10px}.inl label{margin:0;display:flex;gap:6px;align-items:center}
.inl select{width:auto}
.inl button.m{flex:0 0 auto;padding:10px 14px}.inl button.m.on{background:#2d7a4a}
.pos i{color:#777;font-style:normal;font-size:13px}.pos{display:flex;align-items:center;gap:6px;margin-top:8px}.pos span{flex:1;font-size:15px}.pos b{width:46px;text-align:center}
.pos button{flex:0 0 auto;min-width:0}.pos button.a{width:44px;padding:12px 0;user-select:none;-webkit-user-select:none;touch-action:none}.pos button.w{padding:12px 10px}
#wifi summary{font-size:16px}
details.more summary{font-size:14px;color:#888;margin:16px 0 4px}
</style></head><body>
<h1>robotcam</h1>
<div class="card">
<label>Поворот <span class="v" id="pv"></span></label>
<input type="range" id="pan" step="1">
<div class="s ends"><span>← влево</span><span>вправо →</span></div>
<label>Наклон <span class="v" id="tv"></span></label>
<input type="range" id="tilt" step="1">
<div class="s ends"><span>вниз</span><span>вверх</span></div>
<div class="pad">
<span></span><button class="g" onclick="step(0,10)">↑</button><span></span>
<button class="g" onclick="step(10,0)">←</button><button onclick="mv(C.p.c,C.t.c)">Центр</button><button class="g" onclick="step(-10,0)">→</button>
<span></span><button class="g" onclick="step(0,-10)">↓</button><span></span>
</div>
<label>Скорость, °/с <span class="v" id="sv"></span></label>
<input type="range" id="spd" min="10" max="300" step="10">
<label><input type="checkbox" id="hold"> Держать сервы после поворота</label>
<div class="s" id="st"></div>
</div>

<details id="cal"><summary>Настройка сервоприводов</summary>
<div class="card">
<div class="s">Стрелками в строке подведите камеру (градусы меняются) и нажмите «Запомнить». Удерживайте стрелку — пойдёт быстрее.</div>
<div class="ax"><label>Поворот</label>
<div class="inl"><label>Пин <select id="pinp" onchange="setPin('P',this)"></select></label><button class="g m" id="mirp" onclick="flip('p')">⇄ Зеркально</button></div>
<div class="pos"><span>Край влево <i id="dpL"></i></span><button class="g a" data-r="pL" data-s="1">◀</button><b id="pL"></b><button class="g a" data-r="pL" data-s="-1">▶</button><button class="w" onclick="mark('pL')">Запомнить</button></div>
<div class="pos"><span>Центр <i id="dpC"></i></span><button class="g a" data-r="pC" data-s="1">◀</button><b id="pC"></b><button class="g a" data-r="pC" data-s="-1">▶</button><button class="w" onclick="mark('pC')">Запомнить</button></div>
<div class="pos"><span>Край вправо <i id="dpR"></i></span><button class="g a" data-r="pR" data-s="1">◀</button><b id="pR"></b><button class="g a" data-r="pR" data-s="-1">▶</button><button class="w" onclick="mark('pR')">Запомнить</button></div>
</div>
<div class="ax"><label>Наклон</label>
<div class="inl"><label>Пин <select id="pint" onchange="setPin('T',this)"></select></label><button class="g m" id="mirt" onclick="flip('t')">⇅ Зеркально</button></div>
<div class="pos"><span>Верх <i id="dtU"></i></span><button class="g a" data-r="tU" data-s="1">▲</button><b id="tU"></b><button class="g a" data-r="tU" data-s="-1">▼</button><button class="w" onclick="mark('tU')">Запомнить</button></div>
<div class="pos"><span>Центр <i id="dtC"></i></span><button class="g a" data-r="tC" data-s="1">▲</button><b id="tC"></b><button class="g a" data-r="tC" data-s="-1">▼</button><button class="w" onclick="mark('tC')">Запомнить</button></div>
<div class="pos"><span>Низ <i id="dtD"></i></span><button class="g a" data-r="tD" data-s="1">▲</button><b id="tD"></b><button class="g a" data-r="tD" data-s="-1">▼</button><button class="w" onclick="mark('tD')">Запомнить</button></div>
</div>
<div class="ax"><label>Скорость поворота <i style="color:#777;font-style:normal;font-size:13px" id="ssv"></i><span class="v" id="spv"></span></label>
<input type="range" id="spd2" min="10" max="300" step="10">
<div class="row"><button class="w" onclick="saveSpd()">Запомнить</button></div>
<div class="s">Сохраняется в плате и действует после перезагрузки. Ползунок скорости вверху меняет её только до перезагрузки.</div>
</div>
<div class="s" id="cmsg"></div>
<details class="more"><summary>Дополнительно</summary>
<div class="s">Ход — сколько градусов у сервопривода.</div>
<div class="inl"><span style="width:70px">Поворот</span>
<label>ход <select id="trp" onchange="saveCmd('TRAVEL P '+this.value)"><option>180</option><option>270</option></select>°</label></div>
<div class="inl"><span style="width:70px">Наклон</span>
<label>ход <select id="trt" onchange="saveCmd('TRAVEL T '+this.value)"><option>180</option><option>270</option></select>°</label></div>
<div class="row" style="margin-top:14px"><button class="r" onclick="reset()">Сбросить всё к заводским</button></div>
</details>
</div></details>

<details id="wifi"><summary id="wfs">Wi-Fi</summary>
<div class="card">
<div id="wf" class="s"></div>
<label>Сеть</label>
<div class="row"><select id="ssid"><option value="">— нажмите «Найти» —</option></select><button class="g" style="flex:0" onclick="scan()">Найти</button></div>
<label>или имя сети вручную</label><input type="text" id="ssid2" autocapitalize="off">
<label>Пароль</label><input type="password" id="pass">
<div class="row" style="margin-top:12px"><button onclick="savewifi()">Сохранить и перезапустить</button></div>
<div class="s" id="wmsg"></div>
</div></details>
<script>
const $=id=>document.getElementById(id);
// C.p / C.t: lo, hi, c (°), dir (пан +1: влево = угол растёт; наклон +1: вверх = угол растёт), tr (ход), u* (мкс)
let wifiShown=false,S={},C={p:{lo:0,hi:180,c:90,dir:1,tr:180},t:{lo:0,hi:180,c:90,dir:1,tr:180}},drag=false,tm=0;
const cl=(v,a)=>Math.max(a.lo,Math.min(a.hi,v));
// ползунок: слева направо = влево→вправо (пан), вниз→вверх (наклон)
const panToSl=p=>C.p.dir>0?C.p.lo+C.p.hi-p:p, slToPan=v=>C.p.dir>0?C.p.lo+C.p.hi-v:+v;
const tiltToSl=t=>C.t.dir>0?t:C.t.lo+C.t.hi-t, slToTilt=v=>C.t.dir>0?+v:C.t.lo+C.t.hi-v;
const rel=(v,a,pw,nw)=>{const d=(v-a.c)*a.dir;return Math.abs(d)<1?'прямо':Math.round(Math.abs(d))+'° '+(d>0?pw:nw)};
function show(s){
  S=s;C.p=s.cp;C.t=s.ct;
  for(const [id,a] of [['pan',C.p],['tilt',C.t]]){$(id).min=a.lo;$(id).max=a.hi;}
  if(!drag){$('pan').value=panToSl(s.pan);$('tilt').value=tiltToSl(s.tilt);}
  $('pv').textContent=rel(s.pan,C.p,'влево','вправо')+' ('+Math.round(s.pan)+'°)';
  $('tv').textContent=rel(s.tilt,C.t,'вверх','вниз')+' ('+Math.round(s.tilt)+'°)';
  $('sv').textContent=s.speed;if(document.activeElement!==$('spd'))$('spd').value=s.speed;
  $('hold').checked=s.hold;
  if(document.activeElement!==$('spd2')&&!spdTouched)$('spd2').value=s.sspd;
  $('spv').textContent=$('spd2').value+' °/с';$('ssv').textContent='(сохранено '+s.sspd+' °/с)';
  $('st').textContent=(s.moving?'едет… ':'')+(s.hold?'держит':'отпущены')+(s.cal?' · калибровка':'');
  for(const r in ROWS){if(!(r in E))$(r).textContent=Math.round(deg(r,saved(r)))+'°';$('d'+r).textContent='('+Math.round(deg(r,factory(r)))+'°)'}
  $('mirp').classList.toggle('on',C.p.dir<0);$('mirt').classList.toggle('on',C.t.dir<0);
  for(const [id,a,o] of [['pinp',C.p,C.t],['pint',C.t,C.p]])if(document.activeElement!==$(id))
    $(id).innerHTML=PINS.map(g=>'<option value="'+g+'"'+(g==a.pin?' selected':'')+(g==o.pin?' disabled':'')+'>GPIO'+g+(g==o.pin?' (занят)':'')+'</option>').join('');$('trp').value=C.p.tr;$('trt').value=C.t.tr;
  $('wfs').textContent=s.sta?'Wi-Fi: подключено к «'+s.ssid+'», '+s.rssi+' дБм — сменить сеть':'Wi-Fi: '+(s.ssid?'«'+s.ssid+'» не подключена':'сеть не задана')+' — настроить';
  if(!s.sta&&!wifiShown){wifiShown=true;$('wifi').open=true}
  $('wf').innerHTML=(s.sta?'Подключено к «'+s.ssid+'», '+s.ip+', '+s.rssi+' дБм':'Домашняя сеть: '+(s.ssid?'«'+s.ssid+'» не подключена':'не задана'))+
    (s.ap?'<br>Точка доступа robotcam: 192.168.4.1':'');
}
async function api(u){try{const r=await fetch(u);const s=await r.json();show(s);return s}catch(e){}}
const cmd=c=>api('/api/cmd?c='+encodeURIComponent(c));
function mv(p,t){return api('/api/move?p='+cl(p,C.p)+'&t='+cl(t,C.t))}
function step(l,u){mv(S.pan+C.p.dir*l,S.tilt+C.t.dir*u)}
function slid(){const now=Date.now();if(now-tm<120)return;tm=now;mv(slToPan($('pan').value),slToTilt($('tilt').value))}
for(const id of ['pan','tilt']){const e=$(id);
  e.addEventListener('input',()=>{drag=true;slid()});
  e.addEventListener('change',()=>{tm=0;slid();drag=false});}
$('spd').addEventListener('change',()=>cmd('V'+$('spd').value));
let spdTouched=false;
$('spd2').addEventListener('input',()=>{spdTouched=true;$('spv').textContent=$('spd2').value+' °/с'});
async function saveSpd(){await cmd('SPEED '+$('spd2').value);spdTouched=false;$('cmsg').textContent='Скорость '+$('spd2').value+' °/с — запомнено.';setTimeout(()=>$('cmsg').textContent='',3000)}
$('hold').addEventListener('change',()=>cmd($('hold').checked?'H':'R'));
$('cal').addEventListener('toggle',()=>{if(!$('cal').open)E={};cmd('CAL '+($('cal').open?1:0))});
addEventListener('pagehide',()=>{if($('cal').open)navigator.sendBeacon('/api/cmd?c=CAL%200')});
const PINS=[0,1,3,4,5,6,7,10,20];   // = PINS_OK в прошивке
// зеркально: стрелки и ползунок оси — в обратную сторону
function flip(k){saveCmd('DIR '+k.toUpperCase()+' '+(-C[k].dir))}
async function setPin(k,sel){
  const a=C[k.toLowerCase()],g=sel.value;
  if(!confirm('Серва '+(k=='P'?'поворота':'наклона')+': GPIO'+a.pin+' → GPIO'+g+'. Плата сохранит и перезагрузится (~10 с).')){sel.value=a.pin;return}
  await cmd('PIN '+k+' '+g);$('cmsg').textContent='Пин сохранён, перезагрузка…';
  setTimeout(()=>location.reload(),9000);
}
// каждое «Запомнить» — сразу в память платы
async function saveCmd(c){await cmd(c);await cmd('SAVE');$('cmsg').textContent='Сохранено.';setTimeout(()=>$('cmsg').textContent='',2500)}
// Строки настройки: ось, какое положение. E — значения строк, которые двигали стрелками (мкс), до «Запомнить».
const ROWS={pL:['p','pos','Край влево'],pC:['p','c','Центр поворота'],pR:['p','neg','Край вправо'],
            tU:['t','pos','Верх'],tC:['t','c','Центр наклона'],tD:['t','neg','Низ']};
let E={};
const AX=r=>C[ROWS[r][0]];
// «pos» — край, куда ведёт ◀/▲ (влево/вверх): при dir=+1 это верхний предел в мкс
function saved(r){const a=AX(r),k=ROWS[r][1];return k=='c'?a.uc:((k=='pos')==(a.dir>0)?a.uhi:a.ulo)}
const deg=(r,us)=>(us-600)*AX(r).tr/1800;
// заводские значения (RESET): весь ход 600–2400 мкс, центр 1500
function factory(r){const a=AX(r),k=ROWS[r][1];return k=='c'?1500:((k=='pos')==(a.dir>0)?2400:600)}
function nudge(r,sgn){
  const a=AX(r),us=Math.max(500,Math.min(2500,(r in E?E[r]:saved(r))+sgn*a.dir*1800/a.tr));
  E[r]=us;$(r).textContent=Math.round(deg(r,us))+'°';
  cmd((ROWS[r][0]=='p'?'UP':'UT')+Math.round(us));
}
async function mark(r){
  const a=AX(r),k=ROWS[r][1],us=Math.round(r in E?E[r]:saved(r));
  let lo=a.ulo,hi=a.uhi,c=a.uc;
  if(k=='c')c=us;else if((k=='pos')==(a.dir>0))hi=us;else lo=us;
  if(lo>hi)[lo,hi]=[hi,lo];
  await cmd('LIM '+ROWS[r][0].toUpperCase()+' '+lo+' '+hi+' '+c);await cmd('SAVE');delete E[r];
  $('cmsg').textContent=ROWS[r][2]+' — запомнено.';setTimeout(()=>$('cmsg').textContent='',3000);
}
// стрелки: нажатие — шаг 1°, удержание — повтор
document.querySelectorAll('button.a').forEach(b=>{let t1,t2;
  const stop=()=>{clearTimeout(t1);clearInterval(t2)};
  b.addEventListener('pointerdown',e=>{e.preventDefault();const r=b.dataset.r,s=+b.dataset.s;nudge(r,s);
    t1=setTimeout(()=>{t2=setInterval(()=>nudge(r,s),150)},400)});
  ['pointerup','pointerleave','pointercancel'].forEach(ev=>b.addEventListener(ev,stop));});
async function reset(){if(confirm('Вернуть заводские настройки (весь ход, центр посередине) и стереть сохранённые?')){await cmd('RESET');$('cmsg').textContent='Сброшено к заводским.'}}
async function scan(){
  const sel=$('ssid');sel.innerHTML='<option>поиск…</option>';
  try{const l=await (await fetch('/api/scan')).json();
    sel.innerHTML=l.map(n=>'<option value="'+n.ssid.replace(/"/g,'&quot;')+'">'+n.ssid.replace(/</g,'&lt;')+' ('+n.rssi+' дБм'+(n.open?', открытая':'')+')</option>').join('')||'<option value="">ничего не найдено</option>';
  }catch(e){sel.innerHTML='<option value="">ошибка</option>'}
}
async function savewifi(){
  const ssid=$('ssid2').value.trim()||$('ssid').value;
  const m=$('wmsg');
  if(!ssid){m.style.color='#e88';m.textContent='Сначала выберите сеть (кнопка «Найти») или впишите её имя.';return}
  const b=new URLSearchParams({ssid,pass:$('pass').value});
  try{await fetch('/api/wifi',{method:'POST',body:b})}catch(e){}
  m.style.color='#8c8';m.textContent='Сохранено. robotcam перезапускается и подключается к «'+ssid+'» — через полминуты откройте http://robotcam.local/';
}
api('/api/state');setInterval(()=>{if(!drag)api('/api/state')},1500);
</script></body></html>)rawliteral";

String jsonEsc(const String &s) {
  String o;
  for (char c : s) {
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((uint8_t)c < 0x20) o += ' ';
    else o += c;
  }
  return o;
}

void sendState() {
  bool sta = WiFi.status() == WL_CONNECTED;
  String j = "{";
  j += "\"pan\":" + String(usToDeg(ax[0], ax[0].us), 1);
  j += ",\"tilt\":" + String(usToDeg(ax[1], ax[1].us), 1);
  for (int i = 0; i < 2; i++) {
    Axis &a = ax[i];
    j += String(",\"") + (i ? "ct" : "cp") + "\":{\"lo\":" + String(usToDeg(a, a.lo), 1) +
         ",\"hi\":" + String(usToDeg(a, a.hi), 1) + ",\"c\":" + String(usToDeg(a, a.center), 1) +
         ",\"dir\":" + String(a.dir) + ",\"tr\":" + String(a.travel) + ",\"pin\":" + String(a.pin) +
         ",\"ulo\":" + String(a.lo) + ",\"uhi\":" + String(a.hi) + ",\"uc\":" + String(a.center) + "}";
  }
  j += ",\"cal\":" + String(calMode ? "true" : "false");
  j += ",\"up\":" + String((int)ax[0].us) + ",\"ut\":" + String((int)ax[1].us);
  j += ",\"speed\":" + String((int)speedDegS);
  j += ",\"sspd\":" + String((int)speedSaved);
  j += ",\"hold\":" + String(holdMode ? "true" : "false");
  j += ",\"moving\":" + String(busy() ? "true" : "false");
  j += ",\"sta\":" + String(sta ? "true" : "false");
  j += ",\"ap\":" + String(apOn ? "true" : "false");
  j += ",\"ssid\":\"" + jsonEsc(wifiSsid) + "\"";
  j += ",\"ip\":\"" + (sta ? WiFi.localIP().toString() : String("")) + "\"";
  j += ",\"rssi\":" + String(sta ? WiFi.RSSI() : 0);
  j += "}";
  web.send(200, "application/json", j);
}

void webSetup() {
  web.on("/", [] { web.send_P(200, "text/html; charset=utf-8", PAGE); });
  web.on("/api/state", sendState);
  web.on("/api/move", [] {
    float t[2] = {NAN, NAN};
    if (web.hasArg("p")) t[0] = clampUs(ax[0], degToUs(ax[0], web.arg("p").toFloat()));
    if (web.hasArg("t")) t[1] = clampUs(ax[1], degToUs(ax[1], web.arg("t").toFloat()));
    if (!isnan(t[0]) || !isnan(t[1])) startMove(t[0], t[1], SRC_NONE);
    sendState();
  });
  web.on("/api/cmd", [] {
    handle(web.arg("c"), SRC_NONE);
    sendState();
  });
  web.on("/api/scan", [] {
    int n = WiFi.scanNetworks();
    String j = "[";
    for (int i = 0; i < n; i++) {
      if (WiFi.SSID(i).isEmpty()) continue;
      bool dup = false;                         // одна сеть с нескольких точек — один раз
      for (int k = 0; k < i; k++) if (WiFi.SSID(k) == WiFi.SSID(i)) { dup = true; break; }
      if (dup) continue;
      if (j.length() > 1) j += ",";
      j += "{\"ssid\":\"" + jsonEsc(WiFi.SSID(i)) + "\",\"rssi\":" + String(WiFi.RSSI(i)) +
           ",\"open\":" + String(WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "true" : "false") + "}";
    }
    j += "]";
    WiFi.scanDelete();
    web.send(200, "application/json", j);
  });
  web.on("/api/wifi", HTTP_POST, [] {
    String s = web.arg("ssid"), p = web.arg("pass");
    if (!s.length()) { web.send(400, "text/plain", "ssid?"); return; }
    prefs.putString("ssid", s);
    prefs.putString("pass", p);
    web.send(200, "text/plain", "OK");
    Serial.printf("WIFI saved %s, restart\n", s.c_str());
    delay(500);
    ESP.restart();
  });
  // захватывающий портал: в режиме точки доступа любые адреса ведут на страницу
  web.onNotFound([] {
    if (apOn) {
      web.sendHeader("Location", "http://192.168.4.1/", true);
      web.send(302, "text/plain", "");
    } else web.send(404, "text/plain", "not found");
  });
  web.begin();
}

// ---------- TCP 3333 ----------

String tcpBuf, serBuf;

void tcpLoop() {
  if (tcpServer.hasClient()) {
    WiFiClient c = tcpServer.available();
    if (tcpClient && tcpClient.connected()) tcpClient.stop();   // новый клиент вытесняет старого
    tcpClient = c;
    tcpClient.setNoDelay(true);
    tcpBuf = "";
  }
  while (tcpClient && tcpClient.connected() && tcpClient.available()) {
    char c = tcpClient.read();
    if (c == '\n' || c == '\r') { handle(tcpBuf, SRC_TCP); tcpBuf = ""; }
    else if (tcpBuf.length() < 64) tcpBuf += c;
  }
}

// ---------- старт ----------

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LED_OFF);
  prefs.begin("robotcam", false);
  cfgLoad();
  for (auto &a : ax) {
    ledcSetup(a.ch, LEDC_FREQ, LEDC_BITS);  // один раз
    ledcWrite(a.ch, 0);
    ledcAttachPin(a.pin, a.ch);
  }
  // при включении — в центр из настроек, затем отпустить
  writeUs(ax[0], ax[0].center);
  writeUs(ax[1], ax[1].center);
  delay(600);
  if (!holdMode) for (auto &a : ax) release(a);

  wifiSetup();
  ArduinoOTA.setHostname(HOST);
  ArduinoOTA.setPassword(AP_PASS);
  ArduinoOTA.begin();                        // заодно поднимает mDNS robotcam.local
  MDNS.addService("http", "tcp", 80);
  MDNS.addService("robotcam", "tcp", TCP_PORT);
  webSetup();
  tcpServer.begin();
  tcpServer.setNoDelay(true);
  Serial.println(state("READY"));
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { handle(serBuf, SRC_SERIAL); serBuf = ""; }
    else if (serBuf.length() < 64) serBuf += c;
  }
  tcpLoop();
  updateMotion();
  if (pendingRestart && (int32_t)(millis() - pendingRestart) >= 0) ESP.restart();
  if (calMode && (int32_t)(millis() - calUntil) >= 0) handle("CAL 0", SRC_NONE);  // забытая калибровка
  web.handleClient();
  ArduinoOTA.handle();
  wifiLoop();
  delay(1);
}

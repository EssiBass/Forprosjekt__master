/*
 * ============================================================================
 *  XYZ-gantry V7 – PC-styring, program 1 og 2, vibrasjonsmåling og enable
 *  Masteroppgave: utstyr for ugressfjerning med drone
 * ============================================================================
 *
 *  Brukes sammen med nettsiden gantry_kontroll_v7.html (Chrome eller Edge).
 *  Nettsiden planlegger programmene og sender dem som rette linjer og
 *  ventetider. Arduinoen kjører linjene med myk akselerasjon, og alle aksene
 *  i en linje kommer fram samtidig, så gantryen går i rett linje.
 *
 *  KOBLINGER
 *    X-akse:  STEP = D5   DIR = D6   EN = D11
 *    Y-akse:  STEP = D3   DIR = D4   EN = D12  (begge Y-driverne)
 *    Z-akse:  STEP = D7   DIR = D8   EN = D2
 *    MS1 og MS2 til 5 V på alle fire driverne (1/8-steg), MS3 løs.
 *    GY-521:  VCC til 5V, GND til GND, SDA til A4, SCL til A5.
 *             AD0 løs eller til GND (adresse 0x68). XDA, XCL og INT løse.
 *    GY-85:   VCC_IN til 5V, GND til GND, SDA til A4, SCL til A5.
 *             3.3V, DRDY, INTA og INTB løse. (Bruk GY-521 eller GY-85, ikke begge.)
 *
 *  ENABLE
 *    EN på A4988 er aktiv lav: lav = driveren er på, høy = driveren er av.
 *    Når driveren er av, går det ingen strøm i motoren, og motoren har
 *    ingen holdekraft. Uten ledning på EN er driveren alltid på.
 *    Nettsiden velger for hver akse om den skal slås av når den har stått
 *    stille en stund. Før aksen skal gå igjen, slås driveren på og får
 *    10 ms før første steg.
 *
 *  AKSELEROMETERET (GY-521 eller GY-85)
 *    Koden finner selv ut hvilket kort som er koblet til.
 *    GY-521 (MPU-6050): 1000 målinger i sekundet, vibrasjoner opp til ca. 250 Hz.
 *    GY-85 (ADXL345):    800 målinger i sekundet, vibrasjoner opp til ca. 400 Hz.
 *    Begge måler x, y og z, ±4 g. Sensoren legger målingene i sin egen buffer
 *    (FIFO) i helt jevn takt, og Arduinoen henter dem hvert 4. ms og sender dem
 *    til PC-en. Hver måling har et løpenummer, så nettsiden ser om noen
 *    mangler. Gyroskopet og kompasset på GY-85 brukes ikke. Fest sensoren hardt
 *    til gantryen (skruer eller lim), og hold I2C-ledningene korte og unna
 *    motorledningene.
 *
 *  KONTROLLSUM
 *    Støy på USB-kabelen kan ødelegge tegn underveis. Derfor har alle kommandoer
 *    fra PC-en formen  $kommando*CCCC  der CCCC er en kontrollsum (CRC-16,
 *    XMODEM) av teksten mellom $ og *. Svarene fra Arduinoen (unntatt målingene
 *    og meldingene) slutter også med *CCCC. Linjer med feil kontrollsum blir
 *    forkastet, og PC-en sender dem på nytt. Linjene i køen (G og W) er nummerert
 *    fra 1 og blir bare tatt imot i riktig rekkefølge, så ingen linje kan bli
 *    hoppet over eller kjørt to ganger.
 *
 *  KOMMANDOER FRA PC-EN (500 000 baud, én kommando per linje)
 *    J x y z f          Manuell kjøring. x, y og z er -1, 0 eller 1, f er fart
 *                       i prosent. Må sendes minst hvert 300. ms.
 *    B                  Nytt program: neste linje i køen har nummer 1
 *    G id x y z v a     Kjør i rett linje til posisjonen x, y, z (i steg, regnet
 *                       fra nullpunktet). v = fart og a = akselerasjon for aksen
 *                       som har lengst vei (steg/s og steg/s²). Legges i kø.
 *    W id ms            Vent ms millisekunder. Legges i kø.
 *    H                  Pause: bremser ned og venter midt i linjen
 *    R                  Fortsett etter pause
 *    S                  Stopp alt: bremser ned og tømmer køen
 *    K                  Livstegn fra PC-en mens et program kjører
 *    N                  Nullstill posisjonene (bare når gantryen står stille)
 *    E maske ms         Enable: maske = akser som slås av når de står stille
 *                       (1 = X, 2 = Y, 4 = Z), ms = hvor lenge de må stå stille
 *    M 1 / M 0          Slå målingene fra akselerometeret på / av
 *    ?                  Send KLAR-, AX- og IMU-linjene på nytt (virker også uten $ og *)
 *
 *  SVAR FRA ARDUINOEN
 *    KLAR n v k         Klar. n = steg per omdreining, v = versjon, k = plasser i køen
 *    AX v a v a v a     Toppfart (steg/s) og akselerasjon (steg/s²) for X, Y og Z
 *    IMU id hz lsb      Akselerometeret er funnet («IMU 0 0 0» = ikke funnet)
 *    A...               Én måling: «A», løpenummer og x, y, z (heksadesimalt)
 *    L n                n målinger gikk tapt fordi bufferen i sensoren ble full
 *    P x y z s e d h    Posisjon i steg, tilstand, enable, siste ferdige linje og
 *                       pause/stopp, 25 ganger i sekundet.
 *                       s: I = står, J = manuell kjøring, M = kjører linje,
 *                          W = venter, B = bremser, H = pause.
 *                       e: driverne som er på (1 = X, 2 = Y, 4 = Z, summert)
 *                       d: nummeret på siste linje eller ventetid som er ferdig
 *                       h: 1 = pause er bedt om, 2 = stopper (etter S), 0 = ingen av delene
 *    QB                 Klar for et nytt program (svar på B)
 *    Q id               Alle linjer til og med dette nummeret er tatt imot
 *    D id               Linjen eller ventetiden med dette nummeret er ferdig
 *    X                  Programmet er stoppet og køen tømt (svar på S)
 *    NULL               Posisjonene er nullstilt
 *    # tekst            Melding til brukeren
 *
 *  SIKKERHET
 *    - Manuell kjøring stopper hvis PC-en tier i 300 ms.
 *    - Et program settes på pause hvis PC-en tier i 1 s.
 *    - Vakthunden (watchdog) starter Arduinoen på nytt hvis programmet henger
 *      i mer enn 0,25 s. Da stopper motorene, og posisjonen må nullstilles igjen.
 *
 *  Ingen eksterne biblioteker trengs (Wire følger med Arduino IDE).
 */

#include <Wire.h>
#include <avr/wdt.h>
#include <util/crc16.h>

// ============================================================================
//  INNSTILLINGER – normalt er det bare her du trenger å endre noe
// ============================================================================

const unsigned long BAUD_RATE = 500000;  // må være likt på nettsiden
const uint8_t FIRMWARE_VERSION = 8;      // 8: kommandoer og svar med kontrollsum

// Steg per omdreining = 200 (1,8°-motor) × mikrosteg.
// MS1 + MS2 til 5 V = 1/8-steg -> 8.  Alle løse = fullsteg -> 1.  Alle tre til 5 V = 1/16 -> 16.
const int MOTOR_STEPS_PER_REV = 200;
const int MICROSTEPS = 8;

// Aksene
//   enPin:     pinnen som går til EN på driveren (begge Y-driverne på samme pinne)
//   reverse:   sett til true hvis aksen går motsatt vei av tasten
//   maxRps:    toppfart (100 %) i omdreininger per sekund
//   accelRps2: akselerasjon i omdr/s² (8 gir 0 -> 3 omdr/s på 0,375 s)
struct AxisConfig {
  char name;
  uint8_t stepPin;
  uint8_t dirPin;
  uint8_t enPin;
  bool reverse;
  float maxRps;
  float accelRps2;
};

const AxisConfig AXES[] = {
  // navn  STEP  DIR  EN   reverse  maxRps  accelRps2
  { 'X', 5, 6, 11, false, 3.0, 8.0 },
  { 'Y', 3, 4, 12, false, 3.0, 8.0 },
  { 'Z', 7, 8, 2, false, 2.0, 6.0 },
};

const unsigned long COMMAND_TIMEOUT_MS = 300;    // manuell kjøring stopper hvis PC-en tier så lenge
const unsigned long PROGRAM_TIMEOUT_MS = 1000;   // programmet settes på pause hvis PC-en tier så lenge
const unsigned long CONTROL_INTERVAL_US = 2000;  // farten oppdateres hvert 2. ms
const unsigned long REPORT_INTERVAL_MS = 40;     // posisjonen sendes 25 ganger i sekundet
const unsigned long ENABLE_SETTLE_MS = 10;       // fra driveren slås på til første steg
const float MIN_LINE_SPEED = 200;                // laveste fart i en linje [steg/s], så slutten ikke kryper

// Akselerometeret: GY-521 (MPU-6050) eller GY-85 (ADXL345)
const uint8_t MPU_ADDRESS = 0x68;         // GY-521. 0x69 hvis AD0 er koblet til VCC
const uint8_t ADXL_ADDRESS = 0x53;        // GY-85
const uint8_t IMU_RANGE_G = 4;            // måleområde: 2, 4, 8 eller 16 g
const uint16_t MPU_RATE_HZ = 1000;        // GY-521: 1000 målinger per sekund (det høyeste den klarer)
const uint16_t ADXL_RATE_HZ = 800;        // GY-85: 800 per sekund (det høyeste som anbefales med I2C)
const unsigned long IMU_POLL_US = 4000;   // hent målinger fra sensoren hvert 4. ms
const unsigned long IMU_RETRY_MS = 2000;  // let etter sensoren så ofte hvis den mangler

// ============================================================================
//  STEGGENERERING (Timer2-avbrudd) – trenger normalt ikke endres
// ============================================================================
//  Avbruddet går 25 000 ganger i sekundet. Stegpulsen settes høy i ett
//  avbrudd og lav i det neste, så den varer ca. 40 µs (A4988 krever 1 µs).
//  Høyst ett steg annethvert avbrudd: maks 12 500 steg/s per akse.
//
//  Manuell kjøring: hver akse har sin egen 16-bits «fase-akkumulator». I hvert
//  avbrudd legges aksens fartstall (inc) til. Når den går rundt, tas ett steg.
//  Fartstall = steg/s × 65536 / 25 000.
//
//  Program (rette linjer): aksen med lengst vei styres av én akkumulator. For
//  hvert steg den tar, bestemmer Bresenhams linjealgoritme om de andre aksene
//  også skal ta et steg. Da går gantryen i rett linje, og alle aksene kommer
//  fram på nøyaktig samme steg.

const uint8_t NUM_AXES = sizeof(AXES) / sizeof(AXES[0]);
const uint32_t STEP_ISR_HZ = 25000;
const uint16_t MAX_STEP_INC = 32768;
const float INC_PER_STEP_PER_SEC = 65536.0 / STEP_ISR_HZ;
const float MAX_STEPS_PER_SEC = MAX_STEP_INC / INC_PER_STEP_PER_SEC;  // 12 500

static_assert(F_CPU / 8 / STEP_ISR_HZ - 1 <= 255, "STEP_ISR_HZ er for lav for Timer2");

// Alt avbruddet trenger for én akse, samlet på ett sted
struct StepChannel {
  volatile uint8_t* port;  // PORT-registeret til STEP-pinnen
  uint8_t mask;            // bitmasken til STEP-pinnen
  uint16_t phase;          // fase-akkumulator (manuell kjøring)
  volatile uint16_t inc;   // fartstall (manuell kjøring), settes av hovedløkka
  volatile int8_t dir;     // +1 eller -1: retningen DIR-pinnen står i
  volatile long pos;       // posisjon i steg
};
StepChannel channel[NUM_AXES];

enum MotionMode : uint8_t { MODE_JOG,
                            MODE_LINE };
volatile uint8_t motionMode = MODE_JOG;
volatile uint16_t lineInc = 0;  // fartstall for aksen med lengst vei
uint16_t linePhase = 0;
volatile uint32_t lineTicksLeft = 0;  // steg igjen for aksen med lengst vei
uint32_t lineN = 1;                   // steg for aksen med lengst vei i hele linjen
uint32_t lineDelta[NUM_AXES];         // steg for hver akse i hele linjen
uint32_t lineErr[NUM_AXES];           // Bresenham-telleren for hver akse

ISR(TIMER2_COMPA_vect) {
  // Avslutt pulsene fra forrige avbrudd
  for (StepChannel* c = channel; c < channel + NUM_AXES; c++) *c->port &= ~c->mask;

  if (motionMode == MODE_LINE) {
    if (lineTicksLeft == 0) return;
    uint16_t inc = lineInc;
    uint16_t sum = linePhase + inc;
    linePhase = sum;
    if (sum >= inc) return;  // ikke tid for neste steg ennå
    for (uint8_t i = 0; i < NUM_AXES; i++) {
      uint32_t e = lineErr[i] + lineDelta[i];
      if (e >= lineN) {
        e -= lineN;
        *channel[i].port |= channel[i].mask;
        channel[i].pos += channel[i].dir;
      }
      lineErr[i] = e;
    }
    lineTicksLeft--;
    return;
  }

  for (StepChannel* c = channel; c < channel + NUM_AXES; c++) {
    uint16_t inc = c->inc;
    uint16_t sum = c->phase + inc;
    c->phase = sum;
    if (sum < inc) {  // akkumulatoren gikk rundt: ett steg
      *c->port |= c->mask;
      c->pos += c->dir;
    }
  }
}

void startStepTimer() {
  noInterrupts();
  TCCR2A = _BV(WGM21);                  // CTC: teller til OCR2A og starter på nytt
  TCCR2B = _BV(CS21);                   // prescaler 8 -> 2 MHz
  OCR2A = F_CPU / 8 / STEP_ISR_HZ - 1;  // 79 -> 25 kHz
  TCNT2 = 0;
  TIFR2 = _BV(OCF2A);    // fjern et eventuelt gammelt avbruddsflagg
  TIMSK2 = _BV(OCIE2A);  // slå på avbruddet
  interrupts();
}

// Setter DIR-pinnen. Kalles bare når aksen står stille.
void setDirection(uint8_t i, int8_t dir) {
  bool high = (dir > 0) != AXES[i].reverse;
  digitalWrite(AXES[i].dirPin, high ? HIGH : LOW);
  channel[i].dir = dir;
}

void readPositions(long pos[]) {
  noInterrupts();
  for (uint8_t i = 0; i < NUM_AXES; i++) pos[i] = channel[i].pos;
  interrupts();
}

// ============================================================================
//  SVAR MED KONTROLLSUM
// ============================================================================
//  out.begin(); out.print(...); out.end();  sender en linje som slutter med
//  *CCCC, der CCCC er CRC-16 (XMODEM) av teksten foran.

class FramedLine : public Print {
public:
  void begin() {
    crc_ = 0;
  }
  size_t write(uint8_t c) override {
    crc_ = _crc_xmodem_update(crc_, c);
    return Serial.write(c);
  }
  using Print::write;
  void end() {
    static const char H[] = "0123456789ABCDEF";
    Serial.write('*');
    Serial.write(H[(crc_ >> 12) & 15]);
    Serial.write(H[(crc_ >> 8) & 15]);
    Serial.write(H[(crc_ >> 4) & 15]);
    Serial.write(H[crc_ & 15]);
    Serial.write('\n');
  }
private:
  uint16_t crc_ = 0;
};
FramedLine out;

// ============================================================================
//  ENABLE
// ============================================================================

uint8_t enAutoMask = 0;            // akser som slås av når de står stille (fra nettsiden)
unsigned long enOffDelayMs = 500;  // så lenge må aksen stå stille før den slås av
bool enOn[NUM_AXES];
unsigned long enOnSinceMs[NUM_AXES];
unsigned long enLastNeededMs[NUM_AXES];

void setEnable(uint8_t i, bool on) {
  if (enOn[i] == on) return;
  digitalWrite(AXES[i].enPin, on ? LOW : HIGH);  // A4988: lav = på
  enOn[i] = on;
  if (on) enOnSinceMs[i] = millis();
}

// Driveren er på og har hatt tid til å få strøm i motoren
bool axisReady(uint8_t i) {
  return enOn[i] && millis() - enOnSinceMs[i] >= ENABLE_SETTLE_MS;
}

uint8_t enabledMask() {
  uint8_t m = 0;
  for (uint8_t i = 0; i < NUM_AXES; i++)
    if (enOn[i]) m |= 1 << i;
  return m;
}

// ============================================================================
//  MANUELL KJØRING
// ============================================================================

float speedNow[NUM_AXES];  // fart nå [steg/s], fortegnet er retningen
float speedMax[NUM_AXES];  // toppfart [steg/s]
float accel[NUM_AXES];     // akselerasjon [steg/s²]
unsigned long lastControlUs;

int8_t jogDir[NUM_AXES];      // retning fra siste J-kommando: -1, 0 eller 1
uint8_t jogPercent = 0;       // fart fra siste J-kommando, 0–100 %
bool jogActive = false;       // true så lenge minst én akse skal gå
unsigned long lastJogMs = 0;  // når siste J-kommando kom

// Endrer farten gradvis mot ønsket fart og gir den nye farten til avbruddet.
void updateAxis(uint8_t i, float target, float dt) {
  float v = speedNow[i];
  float aim = target;

  // Retningsbytte: brems helt ned til 0 først. Farten står da på 0 i minst
  // én oppdatering før DIR byttes.
  if ((v > 0 && aim < 0) || (v < 0 && aim > 0)) aim = 0;

  float dv = accel[i] * dt;
  if (v < aim) {
    v += dv;
    if (v > aim) v = aim;
  } else if (v > aim) {
    v -= dv;
    if (v < aim) v = aim;
  }
  speedNow[i] = v;

  int8_t dir = (v > 0) ? 1 : (v < 0) ? -1
                                     : 0;
  if (dir != 0 && dir != channel[i].dir) setDirection(i, dir);

  float f = fabs(v) * INC_PER_STEP_PER_SEC;
  uint16_t inc = (f >= MAX_STEP_INC) ? MAX_STEP_INC : (uint16_t)(f + 0.5);
  noInterrupts();
  channel[i].inc = inc;
  interrupts();
}

bool jogBusy() {
  if (jogActive) return true;
  for (uint8_t i = 0; i < NUM_AXES; i++)
    if (speedNow[i] != 0) return true;
  return false;
}

void stopJog() {
  jogActive = false;
  for (uint8_t i = 0; i < NUM_AXES; i++) jogDir[i] = 0;
}

void jogControl(float dt) {
  if (jogActive && millis() - lastJogMs > COMMAND_TIMEOUT_MS) {
    stopJog();
    Serial.println(F("# Stopper: ingen kommando fra PC-en på 300 ms."));
  }
  float factor = jogActive ? jogPercent / 100.0 : 0.0;
  for (uint8_t i = 0; i < NUM_AXES; i++) {
    float target = jogDir[i] * factor * speedMax[i];
    if (!axisReady(i)) target = 0;  // driveren er nettopp slått på
    updateAxis(i, target, dt);
  }
}

// ============================================================================
//  PROGRAM: kø med rette linjer og ventetider
// ============================================================================

const uint8_t QUEUE_SIZE = 4;

enum EntryKind : uint8_t { ENTRY_LINE = 1,
                           ENTRY_DWELL = 2 };
struct Entry {
  uint8_t kind;
  uint16_t id;
  long target[NUM_AXES];  // linje: målposisjon i steg. Venting: target[0] = ms
  long speed;             // steg/s for aksen med lengst vei
  long accel;             // steg/s² for aksen med lengst vei
};
Entry queue[QUEUE_SIZE];
uint8_t qHead = 0;
uint8_t qCount = 0;

enum RunState : uint8_t { RUN_NONE,
                          RUN_LINE,
                          RUN_DWELL };
RunState runState = RUN_NONE;
Entry cur;                     // linjen eller ventetiden som kjører nå
bool holdRequested = false;    // pause
bool abortRequested = false;   // stopp og tøm køen
float lineSpeed = 0;           // fart nå [steg/s for aksen med lengst vei]
float lineTarget = 0;          // ønsket fart
float lineAccel = 1;           // akselerasjon
uint32_t lineSteps[NUM_AXES];  // steg for hver akse i linjen (kopi for hovedløkka)
unsigned long dwellLeftMs = 0;
unsigned long dwellLastMs = 0;
unsigned long lastPcMs = 0;  // når siste hele kommando kom fra PC-en
uint16_t nextId = 1;         // nummeret neste linje i køen må ha (B setter 1)
uint16_t lastDoneId = 0;     // nummeret på siste ferdige linje eller ventetid
bool reportSoon = false;     // send posisjonslinjen med en gang (en linje ble ferdig)

bool programActive() {
  return runState != RUN_NONE || qCount > 0;
}

void setLineInc(float v) {
  float f = v * INC_PER_STEP_PER_SEC;
  uint16_t inc = (f >= MAX_STEP_INC) ? MAX_STEP_INC : (uint16_t)(f + 0.5);
  noInterrupts();
  lineInc = inc;
  interrupts();
}

// Tilbake til manuell kjøring når programmet er ferdig
void endLineMode() {
  noInterrupts();
  lineTicksLeft = 0;
  lineInc = 0;
  motionMode = MODE_JOG;
  interrupts();
}

void finishEntry() {
  runState = RUN_NONE;
  lastDoneId = cur.id;
  reportSoon = true;  // P-linjen har også nummeret, i tilfelle D blir ødelagt
  out.begin();
  out.print(F("D "));
  out.print(cur.id);
  out.end();
  if (!programActive()) endLineMode();
}

void finishAbort() {
  endLineMode();
  qCount = 0;
  runState = RUN_NONE;
  lineSpeed = 0;
  abortRequested = false;
  holdRequested = false;
  out.begin();
  out.print('X');
  out.end();
}

void startNextEntry() {
  cur = queue[qHead];
  qHead = (qHead + 1) % QUEUE_SIZE;
  qCount--;

  if (cur.kind == ENTRY_DWELL) {
    runState = RUN_DWELL;
    dwellLeftMs = cur.target[0];
    dwellLastMs = millis();
    return;
  }

  long pos[NUM_AXES];
  readPositions(pos);
  uint32_t n = 0;
  for (uint8_t i = 0; i < NUM_AXES; i++) {
    long d = cur.target[i] - pos[i];
    lineSteps[i] = (d >= 0) ? d : -d;
    if (d != 0) setDirection(i, d > 0 ? 1 : -1);
    if (lineSteps[i] > n) n = lineSteps[i];
  }
  if (n == 0) {  // står allerede der
    finishEntry();
    return;
  }

  // Ingen akse skal gå fortere eller akselerere raskere enn den tåler
  float vMax = MAX_STEPS_PER_SEC, aMax = 1e9;
  for (uint8_t i = 0; i < NUM_AXES; i++) {
    if (lineSteps[i] == 0) continue;
    float k = (float)n / lineSteps[i];
    if (speedMax[i] * k < vMax) vMax = speedMax[i] * k;
    if (accel[i] * k < aMax) aMax = accel[i] * k;
  }
  lineTarget = constrain((float)cur.speed, 1.0, vMax);
  lineAccel = constrain((float)cur.accel, 1.0, aMax);
  lineSpeed = 0;

  noInterrupts();
  lineN = n;
  for (uint8_t i = 0; i < NUM_AXES; i++) {
    lineDelta[i] = lineSteps[i];
    lineErr[i] = n / 2;  // steg fordeles jevnt langs linjen
  }
  linePhase = 0;
  lineInc = 0;
  lineTicksLeft = n;
  motionMode = MODE_LINE;
  interrupts();
  runState = RUN_LINE;
}

// Fart langs linjen: myk start, toppfart og myk inn mot målet. Ved pause og
// stopp bremses det ned med samme akselerasjon (stopp: dobbelt så raskt).
void lineControl(float dt) {
  uint32_t left;
  noInterrupts();
  left = lineTicksLeft;
  interrupts();

  if (left == 0) {
    lineSpeed = 0;
    setLineInc(0);
    finishEntry();
    return;
  }

  bool ready = true;
  for (uint8_t i = 0; i < NUM_AXES; i++) {
    if (lineSteps[i] && !axisReady(i)) ready = false;
  }
  bool stopping = holdRequested || abortRequested || !ready;
  float a = abortRequested ? 2 * lineAccel : lineAccel;
  float v = lineSpeed;

  if (!stopping) {
    float vStop = sqrt(2.0 * a * left);  // høyeste fart vi fortsatt kan bremse fra
    float aim = min(lineTarget, vStop);
    if (v < aim) {
      v += a * dt;
      if (v > aim) v = aim;
    } else {
      v = aim;
    }
    if (v < MIN_LINE_SPEED) v = min(MIN_LINE_SPEED, lineTarget);
  } else {
    v -= a * dt;
    if (v < MIN_LINE_SPEED) v = 0;
  }
  lineSpeed = v;
  setLineInc(v);

  if (v == 0 && abortRequested) finishAbort();
}

void programControl(float dt) {
  unsigned long now = millis();

  // Hører vi ikke fra PC-en, settes programmet på pause
  if (programActive() && !holdRequested && !abortRequested && now - lastPcMs > PROGRAM_TIMEOUT_MS) {
    holdRequested = true;
    Serial.println(F("# Pause: ingen kontakt med PC-en på 1 s."));
  }

  if (runState == RUN_NONE) {
    if (abortRequested) {
      finishAbort();
      return;
    }
    if (qCount == 0 || holdRequested || jogBusy()) return;
    startNextEntry();
    return;
  }

  if (runState == RUN_DWELL) {
    if (abortRequested) {
      finishAbort();
      return;
    }
    if (!holdRequested) {
      unsigned long elapsed = now - dwellLastMs;
      dwellLeftMs = (elapsed >= dwellLeftMs) ? 0 : dwellLeftMs - elapsed;
    }
    dwellLastMs = now;
    if (dwellLeftMs == 0) finishEntry();
    return;
  }

  lineControl(dt);
}

// Slår driverne av og på etter innstillingen fra nettsiden
void enableControl() {
  unsigned long now = millis();
  for (uint8_t i = 0; i < NUM_AXES; i++) {
    bool needed;
    if (motionMode == MODE_JOG) {
      needed = (jogActive && jogDir[i] != 0) || speedNow[i] != 0;
    } else {
      bool stopped = (holdRequested || abortRequested) && lineSpeed == 0;
      needed = runState == RUN_LINE && lineSteps[i] != 0 && !stopped;
    }
    if (needed) enLastNeededMs[i] = now;
    if (needed || !(enAutoMask & (1 << i))) setEnable(i, true);
    else if (now - enLastNeededMs[i] >= enOffDelayMs) setEnable(i, false);
  }
}

// Kalles fra loop() så ofte som mulig, men gjør jobben bare hvert 2. ms
void control() {
  unsigned long now = micros();
  unsigned long elapsed = now - lastControlUs;
  if (elapsed < CONTROL_INTERVAL_US) return;
  lastControlUs = now;

  float dt = elapsed * 1e-6;
  if (dt > 0.02) dt = 0.02;  // unngå et stort sprang i fart hvis løkka er blitt forsinket

  if (motionMode == MODE_JOG) jogControl(dt);
  programControl(dt);
  enableControl();
}

// ============================================================================
//  AKSELEROMETER: GY-521 (MPU-6050) eller GY-85 (ADXL345)
// ============================================================================
//  Koden ser først etter GY-85 (ADXL345 på adresse 0x53), og så etter GY-521
//  (MPU-6050 på 0x68). Målingene sendes likt til PC-en for begge. Nettsiden
//  får takten og skalaen fra IMU-linjen.

// Registre i MPU-6050 (GY-521)
const uint8_t REG_SMPLRT_DIV = 0x19;
const uint8_t REG_CONFIG = 0x1A;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_ACCEL_CONFIG2 = 0x1D;  // finnes bare på MPU-6500-varianter
const uint8_t REG_FIFO_EN = 0x23;
const uint8_t REG_USER_CTRL = 0x6A;
const uint8_t REG_PWR_MGMT_1 = 0x6B;
const uint8_t REG_FIFO_COUNT_H = 0x72;
const uint8_t REG_FIFO_R_W = 0x74;
const uint8_t REG_WHO_AM_I = 0x75;

// Registre i ADXL345 (GY-85)
const uint8_t ADXL_DEVID = 0x00;  // svarer alltid 0xE5
const uint8_t ADXL_BW_RATE = 0x2C;
const uint8_t ADXL_POWER_CTL = 0x2D;
const uint8_t ADXL_DATA_FORMAT = 0x31;
const uint8_t ADXL_DATAX0 = 0x32;
const uint8_t ADXL_FIFO_CTL = 0x38;
const uint8_t ADXL_FIFO_STATUS = 0x39;

const uint16_t MPU_FIFO_SIZE = 1024;  // byte
const uint8_t ADXL_FIFO_SIZE = 32;    // målinger
const uint8_t IMU_SAMPLE_SIZE = 6;    // x, y og z, 2 byte hver
const uint8_t IMU_MAX_PER_POLL = 20;  // hent høyst så mange målinger per runde

// Sensoren går gjennom tre tilstander: mangler -> nullstilles (bare GY-521,
// 100 ms) -> klar. Ventetiden skjer uten delay(), så styringen aldri stopper opp.
enum ImuState : uint8_t { IMU_MISSING,
                          IMU_RESETTING,
                          IMU_READY };
enum ImuType : uint8_t { TYPE_NONE,
                         TYPE_MPU,
                         TYPE_ADXL };
ImuState imuState = IMU_MISSING;
ImuType imuType = TYPE_NONE;
uint8_t imuAddr = MPU_ADDRESS;  // adressen imuWrite() og imuRead() bruker
unsigned long imuStateMs = 0;   // når nullstillingen startet
uint8_t imuId = 0;              // typenummer: 0x68, 0x70 … (GY-521) eller 0xE5 (GY-85). 0 = ikke funnet
uint16_t imuRateHz = 0;         // målinger per sekund
uint16_t imuLsb = 0;            // tall per g
bool imuStreaming = false;      // slått på med «M 1»
uint8_t imuSeq = 0;             // løpenummer, så nettsiden kan se om noe mangler
unsigned long imuLastPollUs = 0;
unsigned long imuLastGoodMs = 0;
unsigned long imuRetryMs = 0;

uint8_t imuRangeBits() {
  return (IMU_RANGE_G >= 16) ? 3 : (IMU_RANGE_G >= 8) ? 2
                                 : (IMU_RANGE_G >= 4) ? 1
                                                      : 0;
}

bool imuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// Leser n byte fra registeret reg. Gir false ved feil på I2C-bussen.
bool imuRead(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;  // gjentatt start, slipp ikke bussen
  if (Wire.requestFrom(imuAddr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

// Tømmer bufferen i sensoren, så neste måling starter på en hel prøve
bool imuResetFifo() {
  if (imuType == TYPE_ADXL) {
    return imuWrite(ADXL_FIFO_CTL, 0x00) && imuWrite(ADXL_FIFO_CTL, 0x80);  // av og på igjen tømmer den
  }
  return imuWrite(REG_USER_CTRL, 0x04) && imuWrite(REG_USER_CTRL, 0x40);
}

void announceImu() {
  out.begin();
  out.print(F("IMU "));
  out.print(imuId, HEX);
  out.print(' ');
  out.print(imuId ? imuRateHz : 0);
  out.print(' ');
  out.print(imuId ? imuLsb : 0);
  out.end();
}

void imuFound() {
  imuState = IMU_READY;
  imuSeq = 0;
  imuLastGoodMs = millis();
  if (imuType == TYPE_ADXL) Serial.println(F("# Akselerometeret er funnet: GY-85 (ADXL345)."));
  else Serial.println(F("# Akselerometeret er funnet: GY-521 (MPU-6050)."));
}

// GY-85: ADXL345 trenger ingen nullstilling og settes opp med en gang
bool adxlSetup() {
  imuAddr = ADXL_ADDRESS;
  uint8_t id = 0;
  if (!imuRead(ADXL_DEVID, &id, 1) || id != 0xE5) return false;
  bool ok =
    imuWrite(ADXL_POWER_CTL, 0x00) &&                     // hvile mens den settes opp
    imuWrite(ADXL_BW_RATE, 0x0D) &&                       // 800 målinger per sekund
    imuWrite(ADXL_DATA_FORMAT, 0x08 | imuRangeBits()) &&  // full oppløsning: 256 per g
    imuWrite(ADXL_FIFO_CTL, 0x00) &&                      // tøm bufferen
    imuWrite(ADXL_FIFO_CTL, 0x80) &&                      // bufferen fylles hele tiden
    imuWrite(ADXL_POWER_CTL, 0x08);                       // start målingene
  if (!ok) return false;
  imuType = TYPE_ADXL;
  imuId = id;
  imuRateHz = ADXL_RATE_HZ;
  imuLsb = 256;
  return true;
}

// GY-521 steg 1: ber MPU-6050 nullstille seg. Gir true hvis den svarer.
bool imuBeginReset() {
  imuAddr = MPU_ADDRESS;
  if (!imuWrite(REG_PWR_MGMT_1, 0x80)) return false;
  imuState = IMU_RESETTING;
  imuStateMs = millis();
  return true;
}

// GY-521 steg 2 (100 ms senere): leser typenummeret og setter opp målingene.
bool imuConfigure() {
  imuAddr = MPU_ADDRESS;
  uint8_t id = 0;
  if (!imuRead(REG_WHO_AM_I, &id, 1) || id == 0x00 || id == 0xFF) return false;

  // Ekte MPU-6050 svarer 0x68. Mange GY-521 har en MPU-6500-variant (0x70, 0x71,
  // 0x73 …) med litt andre filterinnstillinger for samme takt.
  bool mpu6050 = (id == 0x68);
  bool ok =
    imuWrite(REG_PWR_MGMT_1, 0x01) &&                                                                 // våkn, takt fra gyroen (stabil klokke)
    imuWrite(REG_CONFIG, mpu6050 ? 0x00 : 0x01) &&                                                    // filter: 260 Hz (6050) / 1 kHz-takt (6500)
    imuWrite(REG_SMPLRT_DIV, mpu6050 ? 7 : 0) &&                                                      // 8 kHz / 8 eller 1 kHz / 1 = 1000 Hz
    imuWrite(REG_ACCEL_CONFIG, imuRangeBits() << 3) &&                                                // måleområde
    (mpu6050 || imuWrite(REG_ACCEL_CONFIG2, 0x00)) &&                                                 // 6500: akselerometerfilter 218 Hz
    imuWrite(REG_FIFO_EN, 0x00) && imuWrite(REG_USER_CTRL, 0x04) && imuWrite(REG_USER_CTRL, 0x40) &&  // tøm bufferen
    imuWrite(REG_FIFO_EN, 0x08);                                                                      // bare akselerometeret i bufferen
  if (!ok) return false;

  imuType = TYPE_MPU;
  imuId = id;
  imuRateHz = MPU_RATE_HZ;
  imuLsb = 16384 / (IMU_RANGE_G / 2);  // 2 g -> 16384, 4 g -> 8192, 8 g -> 4096, 16 g -> 2048
  return true;
}

// Leter etter et akselerometer: GY-85 først, så GY-521
void imuSearch() {
  if (adxlSetup()) {
    imuFound();
    announceImu();
  } else if (!imuBeginReset()) {
    imuState = IMU_MISSING;
  }
}

void imuLost() {
  imuId = 0;
  imuType = TYPE_NONE;
  imuState = IMU_MISSING;
  imuRetryMs = millis();
  Wire.clearWireTimeoutFlag();
  Serial.println(F("# Mistet kontakten med akselerometeret. Prøver igjen ..."));
  announceImu();
}

// Sender én måling som «A» + løpenummer + x, y og z (høy byte først, heksadesimalt)
void sendSample(const uint8_t* s) {
  static const char HEX_DIGITS[] = "0123456789ABCDEF";
  char line[16];
  line[0] = 'A';
  line[1] = HEX_DIGITS[imuSeq >> 4];
  line[2] = HEX_DIGITS[imuSeq & 0x0F];
  for (uint8_t i = 0; i < IMU_SAMPLE_SIZE; i++) {
    line[3 + 2 * i] = HEX_DIGITS[s[i] >> 4];
    line[4 + 2 * i] = HEX_DIGITS[s[i] & 0x0F];
  }
  line[15] = '\n';
  Serial.write(line, sizeof(line));
  imuSeq++;
}

// GY-521: henter målingene fra bufferen i MPU-6050
void mpuPoll() {
  uint8_t c[2];
  if (!imuRead(REG_FIFO_COUNT_H, c, 2)) {
    imuLost();
    return;
  }
  uint16_t count = ((uint16_t)c[0] << 8) | c[1];

  // Er bufferen (nesten) full, kan målinger ha gått tapt, og prøvene er ikke
  // lenger hele. Tøm den og si fra hvor mange som mangler.
  if (count >= MPU_FIFO_SIZE - IMU_SAMPLE_SIZE) {
    unsigned long lost = (millis() - imuLastGoodMs) * imuRateHz / 1000;
    if (!imuResetFifo()) {
      imuLost();
      return;
    }
    imuLastGoodMs = millis();
    out.begin();
    out.print(F("L "));
    out.print(lost);
    out.end();
    return;
  }

  uint16_t samples = count / IMU_SAMPLE_SIZE;
  if (samples > IMU_MAX_PER_POLL) samples = IMU_MAX_PER_POLL;
  while (samples > 0) {
    uint8_t n = samples > 5 ? 5 : samples;  // Wire tar 32 byte om gangen
    uint8_t buf[5 * IMU_SAMPLE_SIZE];
    if (!imuRead(REG_FIFO_R_W, buf, n * IMU_SAMPLE_SIZE)) {
      imuLost();
      return;
    }
    for (uint8_t k = 0; k < n; k++) sendSample(buf + k * IMU_SAMPLE_SIZE);
    samples -= n;
  }
  imuLastGoodMs = millis();
}

// GY-85: henter målingene fra bufferen i ADXL345, én måling per lesing
void adxlPoll() {
  uint8_t st;
  if (!imuRead(ADXL_FIFO_STATUS, &st, 1)) {
    imuLost();
    return;
  }
  uint8_t entries = st & 0x3F;

  // Full buffer: de eldste målingene kan være skrevet over. Anslå hvor mange ut fra tiden.
  if (entries >= ADXL_FIFO_SIZE) {
    long lost = (long)((millis() - imuLastGoodMs) * imuRateHz / 1000) - ADXL_FIFO_SIZE;
    if (lost > 0) {
      out.begin();
      out.print(F("L "));
      out.print(lost);
      out.end();
    }
  }

  if (entries > IMU_MAX_PER_POLL) entries = IMU_MAX_PER_POLL;
  for (uint8_t k = 0; k < entries; k++) {
    uint8_t b[IMU_SAMPLE_SIZE];
    if (!imuRead(ADXL_DATAX0, b, IMU_SAMPLE_SIZE)) {
      imuLost();
      return;
    }
    // ADXL345 sender lav byte først. Snu, så det blir likt som fra MPU-6050.
    const uint8_t s[IMU_SAMPLE_SIZE] = { b[1], b[0], b[3], b[2], b[5], b[4] };
    sendSample(s);
  }
  imuLastGoodMs = millis();
}

// Henter målingene som har samlet seg i sensoren og sender dem til PC-en
void imuPoll() {
  if (imuState == IMU_MISSING) {
    if (millis() - imuRetryMs >= IMU_RETRY_MS) {
      imuRetryMs = millis();
      imuSearch();
    }
    return;
  }
  if (imuState == IMU_RESETTING) {
    if (millis() - imuStateMs < 100) return;
    if (imuConfigure()) {
      imuFound();
      announceImu();
    } else {
      imuState = IMU_MISSING;
      imuRetryMs = millis();
    }
    return;
  }
  if (!imuStreaming) return;

  unsigned long now = micros();
  if (now - imuLastPollUs < IMU_POLL_US) return;
  imuLastPollUs = now;

  if (imuType == TYPE_ADXL) adxlPoll();
  else mpuPoll();
}

// «M 1» kan komme flere ganger (PC-en sender den jevnlig). Bufferen tømmes bare
// når målingene slås på etter å ha vært av.
void setStreaming(bool on) {
  bool start = on && !imuStreaming;
  imuStreaming = on;
  if (start && imuState == IMU_READY) {
    if (!imuResetFifo()) {
      imuLost();
      return;
    }
    imuSeq = 0;
    imuLastGoodMs = millis();
  }
}

// ============================================================================
//  KOMMANDOER FRA PC-EN
// ============================================================================

void printReady() {
  out.begin();
  out.print(F("KLAR "));
  out.print(MOTOR_STEPS_PER_REV * MICROSTEPS);
  out.print(' ');
  out.print(FIRMWARE_VERSION);
  out.print(' ');
  out.print(QUEUE_SIZE);
  out.end();
  out.begin();
  out.print(F("AX"));
  for (uint8_t i = 0; i < NUM_AXES; i++) {
    out.print(' ');
    out.print((long)speedMax[i]);
    out.print(' ');
    out.print((long)accel[i]);
  }
  out.end();
  announceImu();
}

// Leser et heltall og flytter pekeren forbi det. Gir false hvis det ikke står et tall der.
bool parseNumber(char*& s, long& value) {
  char* end;
  value = strtol(s, &end, 10);
  if (end == s) return false;
  s = end;
  return true;
}

bool parseNumbers(char*& s, long values[], uint8_t count) {
  for (uint8_t k = 0; k < count; k++) {
    if (!parseNumber(s, values[k])) return false;
  }
  return true;
}

// Legger en linje eller ventetid bakerst i køen
void enqueue(uint16_t id, uint8_t kind, const long target[], long speed, long acc) {
  Entry& e = queue[(qHead + qCount) % QUEUE_SIZE];
  e.kind = kind;
  e.id = (uint16_t)id;
  for (uint8_t i = 0; i < NUM_AXES; i++) e.target[i] = target[i];
  e.speed = speed;
  e.accel = acc;
  qCount++;
}

// Svar på G og W: alle linjer til og med nextId - 1 er tatt imot
void sendAck() {
  out.begin();
  out.print(F("Q "));
  out.print((uint16_t)(nextId - 1));
  out.end();
}

void handleCommand(char* line) {
  while (*line == ' ') line++;
  char cmd = toupper((unsigned char)*line);
  if (cmd == '\0') return;
  char* s = line + 1;

  if (cmd == 'J') {
    long v[NUM_AXES + 1];  // retning for hver akse + fart i prosent
    if (!parseNumbers(s, v, NUM_AXES + 1)) {
      Serial.println(F("# Feil: J trenger fire tall, for eksempel J 1 0 0 50"));
      return;
    }
    if (programActive()) {
      static bool noted = false;
      static unsigned long lastNoteMs = 0;
      if (!noted || millis() - lastNoteMs > 1000) {
        noted = true;
        lastNoteMs = millis();
        Serial.println(F("# Et program kjører. Manuell kjøring er stengt til det er ferdig."));
      }
      return;
    }
    holdRequested = false;  // manuell kjøring: ingen pause henger igjen
    bool any = false;
    for (uint8_t i = 0; i < NUM_AXES; i++) {
      jogDir[i] = (v[i] > 0) ? 1 : (v[i] < 0) ? -1
                                              : 0;
      if (jogDir[i] != 0) any = true;
    }
    jogPercent = constrain(v[NUM_AXES], 0, 100);
    jogActive = any && jogPercent > 0;
    lastJogMs = millis();
  } else if (cmd == 'B') {
    if (programActive()) {
      Serial.println(F("# Et program kjører allerede. Stopp det først."));
      return;
    }
    nextId = 1;
    lastDoneId = 0;
    holdRequested = false;
    abortRequested = false;
    out.begin();
    out.print(F("QB"));
    out.end();
  } else if (cmd == 'G' || cmd == 'W') {
    // G: nummer, x, y, z, fart, akselerasjon.  W: nummer, millisekunder
    long v[NUM_AXES + 3];
    if (!parseNumbers(s, v, cmd == 'G' ? NUM_AXES + 3 : 2)) {
      Serial.println(F("# Feil: G trenger seks tall og W to tall."));
      return;
    }
    // Bare neste nummer tas imot. Et nummer vi alt har (sendt på nytt) eller
    // et nummer for langt fram (en linje imellom gikk tapt) svares med hvor
    // langt vi er kommet, så PC-en vet hva den må sende på nytt.
    bool free = qCount < QUEUE_SIZE && !abortRequested && !(motionMode == MODE_JOG && jogBusy());
    if ((uint16_t)v[0] == nextId && free) {
      if (cmd == 'G') {
        enqueue(nextId, ENTRY_LINE, v + 1, v[NUM_AXES + 1], v[NUM_AXES + 2]);
      } else {
        long target[NUM_AXES] = { constrain(v[1], 0L, 3600000L) };
        enqueue(nextId, ENTRY_DWELL, target, 0, 0);
      }
      nextId++;
    }
    sendAck();
  } else if (cmd == 'H') {
    holdRequested = true;  // gjelder også linjer som ikke er kommet ennå
  } else if (cmd == 'R') {
    if (!abortRequested) holdRequested = false;
  } else if (cmd == 'S') {
    stopJog();
    holdRequested = false;
    if (programActive()) {
      abortRequested = true;  // X sendes når gantryen står
    } else {
      out.begin();  // ingenting å stoppe: bekreft med en gang
      out.print('X');
      out.end();
    }
  } else if (cmd == 'K') {
    // livstegn: tiden er allerede oppdatert i readSerial()
  } else if (cmd == 'N') {
    if (programActive() || jogBusy()) {
      Serial.println(F("# Kan ikke nullstille mens gantryen kjører."));
      return;
    }
    noInterrupts();
    for (uint8_t i = 0; i < NUM_AXES; i++) channel[i].pos = 0;
    interrupts();
    out.begin();
    out.print(F("NULL"));
    out.end();
  } else if (cmd == 'E') {
    long v[2];
    if (!parseNumbers(s, v, 2)) {
      Serial.println(F("# Feil: E trenger to tall: E maske millisekunder"));
      return;
    }
    enAutoMask = v[0] & 0x07;
    enOffDelayMs = constrain(v[1], 0L, 600000L);
  } else if (cmd == 'M') {
    long on;
    if (parseNumber(s, on)) setStreaming(on != 0);
    else Serial.println(F("# Feil: skriv M 1 for å starte målingene eller M 0 for å stoppe dem"));
  } else if (cmd == '?') {
    printReady();
  } else {
    Serial.print(F("# Ukjent kommando: "));
    Serial.println(line);
  }
}

char lineBuf[80];
uint8_t lineLen = 0;
bool lineTooLong = false;
bool lineFramed = false;      // linjen startet med $
unsigned long badFrames = 0;  // forkastede kommandoer siden oppstart

void badFrame() {
  static unsigned long lastNoteMs = 0;
  static bool noted = false;
  badFrames++;
  if (!noted || millis() - lastNoteMs > 5000) {  // høyst én melding hvert 5. sekund
    noted = true;
    lastNoteMs = millis();
    Serial.print(F("# Forkastet en ødelagt kommando fra PC-en ("));
    Serial.print(badFrames);
    Serial.println(F(" hittil). PC-en sender den på nytt."));
  }
}

bool isHex(char c) {
  return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'F');
}

// Sjekker kontrollsummen og utfører kommandoen
void processLine() {
  lineBuf[lineLen] = '\0';
  if (lineTooLong) {
    if (lineFramed) badFrame();
    return;
  }
  if (!lineFramed) {
    // Uten $ godtas bare «?» (nyttig i Seriell monitor). Alt annet er støy.
    char* p = lineBuf;
    while (*p == ' ') p++;
    if (p[0] == '?' && (p[1] == '\0' || p[1] == ' ')) printReady();
    return;
  }
  char* star = strrchr(lineBuf, '*');
  if (!star || strlen(star) != 5 || !isHex(star[1]) || !isHex(star[2]) || !isHex(star[3]) || !isHex(star[4])) {
    badFrame();
    return;
  }
  uint16_t crc = 0;
  for (char* p = lineBuf; p < star; p++) crc = _crc_xmodem_update(crc, (uint8_t)*p);
  if ((uint16_t)strtoul(star + 1, NULL, 16) != crc) {
    badFrame();
    return;
  }
  *star = '\0';
  lastPcMs = millis();
  handleCommand(lineBuf);
}

// Samler tegn til en hel kommando. $ starter en ny kommando, så støy foran
// blir kastet. Mangler linjeskiftet, avsluttes kommandoen av neste $.
void readSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '$') {
      if (lineFramed && lineLen > 0) processLine();
      lineLen = 0;
      lineTooLong = false;
      lineFramed = true;
    } else if (c == '\n') {
      processLine();
      lineLen = 0;
      lineTooLong = false;
      lineFramed = false;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineTooLong = true;  // for lang linje: hele linjen ignoreres
    }
  }
}

char stateChar() {
  if (programActive()) {
    if (abortRequested) return 'B';
    if (holdRequested) return lineSpeed > 0 ? 'B' : 'H';
    return runState == RUN_DWELL ? 'W' : 'M';
  }
  return jogBusy() ? 'J' : 'I';
}

// Sender posisjon, tilstand, enable, siste ferdige linje og pause/stopp 25 ganger
// i sekundet. Nettsiden ser også på dette som et livstegn fra Arduinoen.
void reportPosition() {
  static unsigned long lastMs = 0;
  unsigned long now = millis();
  if (!reportSoon && now - lastMs < REPORT_INTERVAL_MS) return;
  reportSoon = false;
  lastMs = now;

  long pos[NUM_AXES];
  readPositions(pos);
  out.begin();
  out.print('P');
  for (uint8_t i = 0; i < NUM_AXES; i++) {
    out.print(' ');
    out.print(pos[i]);
  }
  out.print(' ');
  out.print(stateChar());
  out.print(' ');
  out.print(enabledMask());
  out.print(' ');
  out.print(lastDoneId);
  out.print(' ');
  out.print(abortRequested ? 2 : holdRequested ? 1
                                               : 0);
  out.end();
}

// ============================================================================
//  OPPSTART
// ============================================================================

void setup() {
  wdt_disable();
  Serial.begin(BAUD_RATE);
  Serial.println();
  Serial.println(F("# XYZ-gantry V7 (versjon 8)"));

  float stepsPerRev = (float)MOTOR_STEPS_PER_REV * MICROSTEPS;
  for (uint8_t i = 0; i < NUM_AXES; i++) {
    pinMode(AXES[i].enPin, OUTPUT);
    digitalWrite(AXES[i].enPin, LOW);  // driveren på
    enOn[i] = true;

    pinMode(AXES[i].stepPin, OUTPUT);
    digitalWrite(AXES[i].stepPin, LOW);
    pinMode(AXES[i].dirPin, OUTPUT);
    setDirection(i, 1);

    channel[i].port = portOutputRegister(digitalPinToPort(AXES[i].stepPin));
    channel[i].mask = digitalPinToBitMask(AXES[i].stepPin);

    speedMax[i] = AXES[i].maxRps * stepsPerRev;
    accel[i] = AXES[i].accelRps2 * stepsPerRev;
    if (speedMax[i] > MAX_STEPS_PER_SEC) {
      speedMax[i] = MAX_STEPS_PER_SEC;
      Serial.print(F("# Merk: toppfarten til "));
      Serial.print(AXES[i].name);
      Serial.println(F(" er begrenset til 12 500 steg/s."));
    }
  }

  Wire.begin();
  Wire.setClock(400000);            // rask I2C: 1000 målinger i sekundet
  Wire.setWireTimeout(3000, true);  // aldri heng på I2C-bussen
  if (adxlSetup()) {                // GY-85
    imuFound();
  } else {  // GY-521
    bool found = imuBeginReset();
    delay(100);
    if (found && imuConfigure()) {
      imuFound();
    } else {
      imuState = IMU_MISSING;
      imuRetryMs = millis();
      Serial.println(F("# Fant ikke akselerometeret. Sjekk SDA til A4, SCL til A5, VCC og GND."));
    }
  }

  lastControlUs = micros();
  lastPcMs = millis();
  startStepTimer();
  printReady();
  wdt_enable(WDTO_250MS);  // start på nytt hvis programmet henger
}

void loop() {
  wdt_reset();
  readSerial();
  control();
  imuPoll();
  reportPosition();
}

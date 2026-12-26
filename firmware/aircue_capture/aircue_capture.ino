/*
  AirCue - acquisizione dati gesti (MPU6050 -> microSD, formato CSV per Edge Impulse)
  Scheda: ESP32S3 Dev Module, PSRAM OPI, Flash 16MB, Serial 115200. Libreria: U8g2.

  Stessi collegamenti dello sketch di test:
    SDA=8, SCL=9 (OLED 0x3C + MPU6050 0x68), SD: CS=10 MOSI=11 SCK=12 MISO=13,
    tasti UP/DOWN/LEFT/RIGHT = GPIO 4/5/6/7 (verso GND, pull-up interno).

  Uso:
    RIGHT = etichetta successiva    LEFT = etichetta precedente
    UP    = registra un campione (countdown 1 s, poi registrazione)
    DOWN  = cancella l'ultimo campione registrato
  Ogni campione viene salvato in /data/<etichetta>.<NNN>.csv
  (Edge Impulse ricava l'etichetta dal nome del file prima del primo punto).
  Colonne: timestamp (ms), accX, accY, accZ (m/s^2), gyrX, gyrY, gyrZ (gradi/s)
  Frequenza: 100 Hz. Durata: 2 s per i gesti, 10 s per idle/talking.
  Durante la registrazione l'OLED non viene aggiornato, per non disturbare il campionamento.
*/
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <U8g2lib.h>

// ---- pin ----
static const int PIN_SDA = 8, PIN_SCL = 9;
static const int PIN_SD_CS = 10, PIN_SD_MOSI = 11, PIN_SD_SCK = 12, PIN_SD_MISO = 13;
static const int PIN_BTN[4] = {4, 5, 6, 7};
static const uint8_t IMU_ADDR = 0x68;

// ---- etichette ----
struct Label { const char *name; uint16_t seconds; };
static const Label LABELS[] = {
  {"idle",         10},
  {"swipe_right",   2},
  {"swipe_left",    2},
  {"circle",        2},
  {"tilt",          2},
  {"talking",      10},
};
static const int NLABELS = sizeof(LABELS) / sizeof(LABELS[0]);

static const uint32_t SAMPLE_US = 10000;       // 100 Hz
static const int MAX_SAMPLES = 1000;           // 10 s

struct Raw { int16_t ax, ay, az, gx, gy, gz; };
static Raw buf[MAX_SAMPLES];

U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

static int curLabel = 0;
static int counts[NLABELS];
static char lastFile[48] = "";
static bool sdReady = false;
static char status1[24] = "";

// ---------------- IMU ----------------
static bool imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool imuRead(Raw &r) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)IMU_ADDR, 14) != 14) return false;
  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();
  r.ax = (int16_t)((b[0] << 8) | b[1]);
  r.ay = (int16_t)((b[2] << 8) | b[3]);
  r.az = (int16_t)((b[4] << 8) | b[5]);
  // b[6..7] = temperatura, ignorata
  r.gx = (int16_t)((b[8] << 8) | b[9]);
  r.gy = (int16_t)((b[10] << 8) | b[11]);
  r.gz = (int16_t)((b[12] << 8) | b[13]);
  return true;
}

static bool imuBegin() {
  if (!imuWrite(0x6B, 0x80)) return false;   // reset
  delay(100);
  if (!imuWrite(0x6B, 0x01)) return false;   // sveglia, clock = PLL gyro X
  imuWrite(0x1A, 0x03);                      // filtro digitale ~44 Hz
  imuWrite(0x1B, 0x08);                      // giroscopio +-500 dps
  imuWrite(0x1C, 0x08);                      // accelerometro +-4 g
  delay(50);
  Raw r;
  return imuRead(r);
}

// ---------------- tasti ----------------
static bool btnState[4], btnLast[4];
static uint32_t btnT[4];

static void buttonsInit() {
  for (int i = 0; i < 4; i++) {
    pinMode(PIN_BTN[i], INPUT_PULLUP);
    btnState[i] = btnLast[i] = false;
    btnT[i] = 0;
  }
}

// restituisce l'indice del tasto appena premuto, -1 se nessuno
static int buttonPressed() {
  int ev = -1;
  for (int i = 0; i < 4; i++) {
    bool p = (digitalRead(PIN_BTN[i]) == LOW);
    if (p != btnLast[i]) { btnLast[i] = p; btnT[i] = millis(); }
    if ((millis() - btnT[i]) > 20 && p != btnState[i]) {
      btnState[i] = p;
      if (p && ev < 0) ev = i;
    }
  }
  return ev;
}

// ---------------- OLED ----------------
static void draw(const char *l1, const char *l2, const char *l3) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 11, l1);
  u8g2.setFont(u8g2_font_9x15B_tf);
  u8g2.drawStr(0, 32, l2);
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 46, l3);
  u8g2.drawStr(0, 62, "<> label UP:REC DN:del");
  u8g2.sendBuffer();
}

static void drawMain() {
  char l1[32], l2[32], l3[32];
  snprintf(l1, sizeof(l1), "Etichetta %d/%d", curLabel + 1, NLABELS);
  snprintf(l2, sizeof(l2), "%s", LABELS[curLabel].name);
  snprintf(l3, sizeof(l3), "%us  campioni:%d %s", (unsigned)LABELS[curLabel].seconds,
           counts[curLabel], status1);
  draw(l1, l2, l3);
}

// ---------------- SD ----------------
static void makeName(char *out, size_t n, int label, int idx) {
  snprintf(out, n, "/data/%s.%03d.csv", LABELS[label].name, idx);
}

static void countFiles() {
  for (int i = 0; i < NLABELS; i++) {
    int idx = 0;
    char name[48];
    for (;;) {
      makeName(name, sizeof(name), i, idx + 1);
      if (!SD.exists(name)) break;
      idx++;
    }
    counts[i] = idx;
  }
}

static bool saveSample(int label, int n) {
  int idx = counts[label] + 1;
  char name[48];
  makeName(name, sizeof(name), label, idx);
  File f = SD.open(name, FILE_WRITE);
  if (!f) return false;
  f.print("timestamp,accX,accY,accZ,gyrX,gyrY,gyrZ\n");   // solo \n, come le righe dei dati
  const float ka = 9.80665f / 8192.0f;   // +-4 g -> m/s^2
  const float kg = 1.0f / 65.5f;         // +-500 dps -> gradi/s
  char line[96];
  bool ok = true;
  for (int i = 0; i < n && ok; i++) {
    int len = snprintf(line, sizeof(line), "%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                       i * 10, buf[i].ax * ka, buf[i].ay * ka, buf[i].az * ka,
                       buf[i].gx * kg, buf[i].gy * kg, buf[i].gz * kg);
    ok = (f.write((const uint8_t *)line, len) == (size_t)len);
  }
  f.close();
  if (!ok) { SD.remove(name); return false; }
  counts[label] = idx;
  strncpy(lastFile, name, sizeof(lastFile) - 1);
  lastFile[sizeof(lastFile) - 1] = 0;
  Serial.printf("salvato %s (%d campioni)\n", name, n);
  return true;
}

// ---------------- registrazione ----------------
static void recordOne() {
  if (!sdReady) { strcpy(status1, "NO SD"); return; }
  const int n = LABELS[curLabel].seconds * 100;

  // countdown 1 s: l'OLED puo' ancora aggiornarsi
  for (int c = 1; c >= 1; c--) {
    draw("Preparati...", LABELS[curLabel].name, "Parto tra 1 s");
    delay(1000);
  }
  draw("REGISTRO", LABELS[curLabel].name, "Esegui il gesto!");

  // campionamento a 100 Hz in RAM, senza toccare display/SD
  uint32_t next = micros();
  int got = 0, errors = 0;
  while (got < n) {
    while ((int32_t)(micros() - next) < 0) { }
    next += SAMPLE_US;
    if (imuRead(buf[got])) got++; else errors++;
    if (errors > 20) break;
  }
  if (got < n) {
    strcpy(status1, "ERR IMU");
    Serial.printf("errore IMU: %d campioni su %d\n", got, n);
    return;
  }
  draw("Salvo...", LABELS[curLabel].name, "");
  if (saveSample(curLabel, n)) strcpy(status1, "OK");
  else strcpy(status1, "ERR SD");
}

static void deleteLast() {
  if (lastFile[0] == 0) { strcpy(status1, "nulla"); return; }
  if (SD.remove(lastFile)) {
    Serial.printf("cancellato %s\n", lastFile);
    countFiles();
    lastFile[0] = 0;
    strcpy(status1, "del OK");
  } else {
    strcpy(status1, "del ERR");
  }
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\nAirCue - acquisizione gesti");
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  buttonsInit();
  u8g2.setI2CAddress(0x3C << 1);
  u8g2.begin();

  bool imuOk = imuBegin();
  Serial.printf("MPU6050: %s\n", imuOk ? "OK" : "ERRORE");

  SPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
  sdReady = SD.begin(PIN_SD_CS, SPI, 4000000);
  if (sdReady) {
    if (!SD.exists("/data")) SD.mkdir("/data");
    countFiles();
  }
  Serial.printf("microSD: %s\n", sdReady ? "OK" : "ERRORE");

  if (!imuOk || !sdReady) {
    draw(imuOk ? "IMU ok" : "IMU ERRORE", sdReady ? "SD ok" : "SD ERRORE", "Controlla i cavi");
    for (;;) delay(1000);
  }
  drawMain();
}

void loop() {
  int b = buttonPressed();
  if (b >= 0) {
    status1[0] = 0;
    // indici: 0 = UP (GPIO4), 1 = DOWN (GPIO5), 2 = LEFT (GPIO6), 3 = RIGHT (GPIO7)
    if (b == 3) curLabel = (curLabel + 1) % NLABELS;                  // RIGHT: etichetta successiva
    else if (b == 2) curLabel = (curLabel + NLABELS - 1) % NLABELS;   // LEFT: etichetta precedente
    else if (b == 0) recordOne();                                      // UP: registra
    else if (b == 1) deleteLast();                                     // DOWN: cancella l'ultimo
    drawMain();
    Serial.printf("etichetta=%s campioni=%d\n", LABELS[curLabel].name, counts[curLabel]);
  }
  delay(2);
}

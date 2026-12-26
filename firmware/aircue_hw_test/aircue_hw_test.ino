/*
  AirCue - test hardware di bring-up
  ==================================
  Scheda: ESP32-S3-DevKitC-1 (N16R8)
  Verifica in un colpo solo:
    - OLED 0.96" SSD1306 128x64 (I2C)
    - 4 tasti
    - microSD (SPI)
    - MPU6050 (I2C), con test opzionale del pin INT

  Impostazioni Arduino IDE (core "esp32" di Espressif):
    Board ............ ESP32S3 Dev Module
    PSRAM ............ OPI PSRAM    (N16R8: NON usare "QSPI PSRAM")
    Flash Size ....... 16MB (128Mb)
    USB CDC On Boot .. Enabled se usi la porta USB nativa ("USB");
                       Disabled se usi la porta "UART"
    Serial Monitor ... 115200 baud
  Libreria da installare: "U8g2" (Oliver Kraus). Le altre sono nel core.

  COLLEGAMENTI
    OLED     SDA -> GPIO8   SCL -> GPIO9   VCC -> 3V3   GND -> GND
    MPU6050  SDA -> GPIO8   SCL -> GPIO9   VCC -> 3V3   GND -> GND
             AD0 -> GND (indirizzo 0x68)   INT -> GPIO15 (opzionale)
    Tasti    UP -> GPIO4, DOWN -> GPIO5, LEFT -> GPIO6, RIGHT -> GPIO7
             (l'altro capo di ogni tasto a GND: pull-up interno)
    microSD  CS -> GPIO10  MOSI -> GPIO11  SCK -> GPIO12  MISO -> GPIO13
             Alimentazione: controlla il tuo modulo (vedi note nel messaggio)

  Pin evitati di proposito: 35/36/37 (PSRAM ottale), 0/3/45/46 (strapping),
  19/20 (USB nativa), 43/44 (UART0), 26-32 (flash interna).

  Comandi da Serial Monitor:  s = riscansione I2C   d = ripeti test SD
*/

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <U8g2lib.h>
#include <math.h>

// ======================= MAPPA DEI PIN =======================
static const uint8_t PIN_SDA     = 8;
static const uint8_t PIN_SCL     = 9;
static const uint8_t PIN_IMU_INT = 15;   // opzionale
static const uint8_t PIN_SD_CS   = 10;
static const uint8_t PIN_SD_MOSI = 11;
static const uint8_t PIN_SD_SCK  = 12;
static const uint8_t PIN_SD_MISO = 13;
static const uint8_t BTN_PINS[4]  = {4, 5, 6, 7};
static const char *BTN_NAMES[4] = {"UP", "DOWN", "LEFT", "RIGHT"};

// ======================= REGISTRI MPU6050 =======================
static const uint8_t REG_SMPLRT_DIV   = 0x19;
static const uint8_t REG_CONFIG       = 0x1A;
static const uint8_t REG_GYRO_CONFIG  = 0x1B;
static const uint8_t REG_ACCEL_CONFIG = 0x1C;
static const uint8_t REG_INT_PIN_CFG  = 0x37;
static const uint8_t REG_INT_ENABLE   = 0x38;
static const uint8_t REG_ACCEL_XOUT_H = 0x3B;
static const uint8_t REG_PWR_MGMT_1   = 0x6B;
static const uint8_t REG_WHO_AM_I     = 0x75;

// ======================= OGGETTI E STATO =======================
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

struct ImuData { float ax, ay, az, gx, gy, gz, tempC; };

bool     oledFound = false;
uint8_t  oledAddr  = 0x3C;

bool     imuFound      = false;
uint8_t  imuAddr       = 0x68;
uint8_t  imuWho        = 0x00;
bool     imuOk         = false;
bool     imuGravityOk  = false;
float    imuGravityMag = 0.0f;
int      imuIntState   = -1;      // -1 non testato, 0 nessun impulso, 1 ok
uint32_t imuIntCount   = 0;

bool     sdMounted  = false;
bool     sdOk       = false;      // scheda inizializzata
bool     sdRwOk     = false;      // scrittura/lettura verificate
float    sdGB       = 0.0f;
uint32_t sdWriteKBs = 0;
uint32_t sdReadKBs  = 0;

bool     btnNow[4]   = {false, false, false, false};
bool     btnRaw[4]   = {false, false, false, false};
bool     btnSeen[4]  = {false, false, false, false};
uint32_t btnLast[4]  = {0, 0, 0, 0};
uint16_t btnCount[4] = {0, 0, 0, 0};

volatile uint32_t isrCount = 0;
void IRAM_ATTR imuIsr() { isrCount++; }

ImuData lastImu = {0, 0, 0, 0, 0, 0, 0};
bool    lastImuValid = false;

// ======================= I2C: SCANSIONE =======================
void i2cScan() {
  Serial.println(F("\n--- Scansione I2C ---"));
  oledFound = false;
  imuFound  = false;
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      n++;
      Serial.printf("  trovato 0x%02X", a);
      if (a == 0x3C || a == 0x3D) {
        Serial.print(F("  -> OLED SSD1306?"));
        if (!oledFound) { oledFound = true; oledAddr = a; }
      }
      if (a == 0x68 || a == 0x69) {
        Serial.print(F("  -> MPU6050?"));
        if (!imuFound) { imuFound = true; imuAddr = a; }
      }
      Serial.println();
    }
  }
  if (n == 0) {
    Serial.println(F("  nessun dispositivo: controlla SDA(8)/SCL(9), GND e 3V3"));
  }
}

// ======================= MPU6050 =======================
bool imuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool imuReadRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t got = Wire.requestFrom(imuAddr, len);
  if (got != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool imuReadSample(ImuData &d) {
  uint8_t b[14];
  if (!imuReadRegs(REG_ACCEL_XOUT_H, b, 14)) return false;
  int16_t ax = (int16_t)((b[0]  << 8) | b[1]);
  int16_t ay = (int16_t)((b[2]  << 8) | b[3]);
  int16_t az = (int16_t)((b[4]  << 8) | b[5]);
  int16_t tr = (int16_t)((b[6]  << 8) | b[7]);
  int16_t gx = (int16_t)((b[8]  << 8) | b[9]);
  int16_t gy = (int16_t)((b[10] << 8) | b[11]);
  int16_t gz = (int16_t)((b[12] << 8) | b[13]);
  // tutti zero o tutti 0xFFFF: bus ok ma il sensore non risponde davvero
  if (ax == 0 && ay == 0 && az == 0) return false;
  if (ax == -1 && ay == -1 && az == -1) return false;
  d.ax = ax / 8192.0f;      // +-4 g  -> 8192 LSB/g
  d.ay = ay / 8192.0f;
  d.az = az / 8192.0f;
  d.gx = gx / 65.5f;        // +-500 dps -> 65.5 LSB/(deg/s)
  d.gy = gy / 65.5f;
  d.gz = gz / 65.5f;
  d.tempC = tr / 340.0f + 36.53f;
  return true;
}

bool imuBegin() {
  if (!imuFound) return false;
  uint8_t id = 0;
  if (!imuReadRegs(REG_WHO_AM_I, &id, 1)) return false;
  imuWho = id;
  imuWriteReg(REG_PWR_MGMT_1, 0x80);    // reset
  delay(100);
  imuWriteReg(REG_PWR_MGMT_1, 0x01);    // sveglia, clock = PLL gyro X
  delay(50);
  imuWriteReg(REG_SMPLRT_DIV, 0x00);
  imuWriteReg(REG_CONFIG, 0x03);        // filtro digitale ~44 Hz
  imuWriteReg(REG_GYRO_CONFIG, 0x08);   // +-500 dps
  imuWriteReg(REG_ACCEL_CONFIG, 0x08);  // +-4 g
  delay(50);
  ImuData d;
  return imuReadSample(d);
}

// Con la scheda ferma, il modulo del vettore accelerazione deve essere ~1 g
void imuGravityCheck() {
  float sum = 0.0f;
  int ok = 0;
  for (int i = 0; i < 50; i++) {
    ImuData d;
    if (imuReadSample(d)) {
      sum += sqrtf(d.ax * d.ax + d.ay * d.ay + d.az * d.az);
      ok++;
    }
    delay(10);
  }
  if (ok < 40) {
    imuGravityMag = 0.0f;
    imuGravityOk = false;
    return;
  }
  imuGravityMag = sum / ok;
  imuGravityOk = (imuGravityMag > 0.85f && imuGravityMag < 1.15f);
}

// Test opzionale del pin INT: conta gli impulsi "data ready"
void imuIntTest() {
  imuIntState = -1;
  imuIntCount = 0;
  if (!imuOk) return;
  pinMode(PIN_IMU_INT, INPUT);
  isrCount = 0;
  attachInterrupt(digitalPinToInterrupt(PIN_IMU_INT), imuIsr, RISING);
  imuWriteReg(REG_INT_PIN_CFG, 0x00);   // attivo alto, push-pull, impulso breve
  imuWriteReg(REG_INT_ENABLE, 0x01);    // abilita data-ready
  delay(200);
  imuWriteReg(REG_INT_ENABLE, 0x00);
  detachInterrupt(digitalPinToInterrupt(PIN_IMU_INT));
  imuIntCount = isrCount;
  imuIntState = (imuIntCount > 20) ? 1 : 0;
}

void testIMU() {
  Serial.println(F("\n--- Test MPU6050 ---"));
  imuOk = false;
  imuGravityOk = false;
  imuIntState = -1;
  if (!imuFound) {
    Serial.println(F("  MPU6050 non trovato a 0x68/0x69: controlla SDA/SCL, 3V3, GND"));
    return;
  }
  imuOk = imuBegin();
  Serial.printf("  indirizzo 0x%02X, WHO_AM_I = 0x%02X ", imuAddr, imuWho);
  if (imuWho == 0x68) {
    Serial.println(F("(MPU6050)"));
  } else if (imuWho == 0x70 || imuWho == 0x71 || imuWho == 0x72 ||
             imuWho == 0x73 || imuWho == 0x98) {
    Serial.println(F("(compatibile/clone: di solito funziona lo stesso)"));
  } else {
    Serial.println(F("(valore inatteso)"));
  }
  if (!imuOk) {
    Serial.println(F("  lettura dati fallita o tutti zero: sensore non sveglio o guasto"));
    return;
  }
  Serial.println(F("  tieni la scheda FERMA per il controllo della gravita'..."));
  imuGravityCheck();
  Serial.printf("  |a| a riposo = %.3f g -> %s\n", imuGravityMag,
                imuGravityOk ? "OK (~1 g)" : "FUORI RANGE (scheda in movimento o sensore da verificare)");
  imuIntTest();
  if (imuIntState == 1) {
    Serial.printf("  pin INT (GPIO%u): OK, %lu impulsi in 200 ms\n", PIN_IMU_INT, (unsigned long)imuIntCount);
  } else {
    Serial.printf("  pin INT (GPIO%u): nessun impulso (opzionale: se non e' collegato e' normale)\n", PIN_IMU_INT);
  }
}

// ======================= microSD =======================
void testSD() {
  sdOk = false;
  sdRwOk = false;
  sdGB = 0.0f;
  sdWriteKBs = 0;
  sdReadKBs = 0;
  Serial.println(F("\n--- Test microSD ---"));
  if (sdMounted) {
    SD.end();
    sdMounted = false;
  }
  SPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
  if (!SD.begin(PIN_SD_CS, SPI, 4000000)) {
    Serial.println(F("  SD.begin() fallito. Cause tipiche: scheda assente, non FAT32/exFAT,"));
    Serial.println(F("  cablaggio CS/MOSI/SCK/MISO errato o alimentazione del modulo sbagliata (3V3 vs 5V)."));
    return;
  }
  sdMounted = true;
  uint8_t t = SD.cardType();
  if (t == CARD_NONE) {
    Serial.println(F("  nessuna scheda rilevata"));
    return;
  }
  const char *tn = (t == CARD_MMC) ? "MMC" : (t == CARD_SD) ? "SDSC" : (t == CARD_SDHC) ? "SDHC/SDXC" : "?";
  uint64_t mb = SD.cardSize() / (1024ULL * 1024ULL);
  sdGB = mb / 1024.0f;
  sdOk = true;
  Serial.printf("  tipo: %s, capacita': %llu MB\n", tn, (unsigned long long)mb);

  // 1) scrittura/lettura di un file di testo
  const char *path = "/aircue_test.txt";
  const char *msg  = "AirCue SD test OK";
  SD.remove(path);
  bool textOk = false;
  File f = SD.open(path, FILE_WRITE);
  if (f) {
    f.print(msg);
    f.close();
    f = SD.open(path, FILE_READ);
    if (f) {
      char buf[48];
      size_t n = f.readBytes(buf, sizeof(buf) - 1);
      buf[n] = 0;
      f.close();
      textOk = (strcmp(buf, msg) == 0);
    }
  }
  Serial.printf("  scrittura/lettura testo: %s\n", textOk ? "OK" : "ERRORE");

  // 2) prova di velocita' con verifica dei dati (128 KB in blocchi da 512 B)
  const size_t BLK = 512;
  const int BLOCKS = 256;
  static uint8_t block[BLK];
  static uint8_t rb[BLK];
  for (size_t i = 0; i < BLK; i++) block[i] = (uint8_t)(i * 7 + 3);
  SD.remove("/speed.bin");
  bool wOk = false;
  uint32_t tw = 0;
  f = SD.open("/speed.bin", FILE_WRITE);
  if (f) {
    wOk = true;
    uint32_t t0 = millis();
    for (int i = 0; i < BLOCKS && wOk; i++) wOk = (f.write(block, BLK) == BLK);
    f.flush();
    f.close();
    tw = millis() - t0;
  }
  bool rOk = false;
  uint32_t tr = 0;
  f = SD.open("/speed.bin", FILE_READ);
  if (f) {
    rOk = true;
    size_t total = 0;
    uint32_t t0 = millis();
    while (f.available()) {
      size_t n = f.read(rb, BLK);
      if (n == 0) break;
      if (n == BLK && memcmp(rb, block, BLK) != 0) rOk = false;
      total += n;
    }
    tr = millis() - t0;
    f.close();
    if (total != BLK * BLOCKS) rOk = false;
  }
  if (tw > 0) sdWriteKBs = (uint32_t)((BLK * BLOCKS / 1024.0f) * 1000.0f / tw);
  if (tr > 0) sdReadKBs  = (uint32_t)((BLK * BLOCKS / 1024.0f) * 1000.0f / tr);
  Serial.printf("  scrittura 128 KB: %s, %lu KB/s\n", wOk ? "OK" : "ERRORE", (unsigned long)sdWriteKBs);
  Serial.printf("  lettura + verifica: %s, %lu KB/s\n", rOk ? "OK" : "ERRORE", (unsigned long)sdReadKBs);
  sdRwOk = textOk && wOk && rOk;

  SD.remove(path);
  SD.remove("/speed.bin");

  // 3) elenco della radice
  Serial.println(F("  contenuto della radice:"));
  File root = SD.open("/");
  int cnt = 0;
  if (root) {
    File e = root.openNextFile();
    while (e && cnt < 12) {
      Serial.printf("    %s%s  (%u B)\n", e.name(), e.isDirectory() ? "/" : "", (unsigned)e.size());
      e.close();
      e = root.openNextFile();
      cnt++;
    }
    root.close();
  }
  if (cnt == 0) Serial.println(F("    (vuota)"));
}

// ======================= TASTI =======================
void updateButtons() {
  uint32_t now = millis();
  for (int i = 0; i < 4; i++) {
    bool raw = (digitalRead(BTN_PINS[i]) == LOW);
    if (raw != btnRaw[i]) {
      btnRaw[i] = raw;
      btnLast[i] = now;
    }
    if ((now - btnLast[i]) > 20 && raw != btnNow[i]) {
      btnNow[i] = raw;
      if (raw) {
        btnSeen[i] = true;
        btnCount[i]++;
        Serial.printf("[TASTO] %s premuto (GPIO%u, totale %u)\n", BTN_NAMES[i], BTN_PINS[i], btnCount[i]);
      } else {
        Serial.printf("[TASTO] %s rilasciato\n", BTN_NAMES[i]);
      }
    }
  }
}

bool allButtonsSeen() {
  for (int i = 0; i < 4; i++) if (!btnSeen[i]) return false;
  return true;
}

// ======================= OLED =======================
static const uint8_t LINE_Y[6] = {8, 19, 30, 41, 52, 63};

void oledReport() {
  if (!oledFound) return;
  char l[32];
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(0, LINE_Y[0], "AirCue HW test");
  snprintf(l, sizeof(l), "OLED OK @0x%02X", oledAddr);
  u8g2.drawStr(0, LINE_Y[1], l);
  snprintf(l, sizeof(l), "IMU %s a%02X id%02X", imuOk ? "OK" : "FAIL", imuAddr, imuWho);
  u8g2.drawStr(0, LINE_Y[2], l);
  snprintf(l, sizeof(l), "GRAV %s %.2fg", imuGravityOk ? "OK" : "??", imuGravityMag);
  u8g2.drawStr(0, LINE_Y[3], l);
  if (!sdOk) snprintf(l, sizeof(l), "SD FAIL");
  else if (!sdRwOk) snprintf(l, sizeof(l), "SD %.1fGB R/W ERR", sdGB);
  else snprintf(l, sizeof(l), "SD OK %.1fGB", sdGB);
  u8g2.drawStr(0, LINE_Y[4], l);
  if (imuIntState == 1) snprintf(l, sizeof(l), "INT OK (%lu)", (unsigned long)imuIntCount);
  else snprintf(l, sizeof(l), "INT n/a (opz.)");
  u8g2.drawStr(0, LINE_Y[5], l);
  u8g2.sendBuffer();
}

void oledLive() {
  if (!oledFound) return;
  char l[32];
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);

  // riga 1: tasti  (# = premuto ora, + = premuto almeno una volta, - = mai)
  char s[4];
  for (int i = 0; i < 4; i++) s[i] = btnNow[i] ? '#' : (btnSeen[i] ? '+' : '-');
  if (allButtonsSeen()) snprintf(l, sizeof(l), "TASTI OK  %c%c%c%c", s[0], s[1], s[2], s[3]);
  else snprintf(l, sizeof(l), "UP%c DN%c LT%c RT%c", s[0], s[1], s[2], s[3]);
  u8g2.drawStr(0, LINE_Y[0], l);

  if (lastImuValid) {
    snprintf(l, sizeof(l), "X%+5.2f Y%+5.2f Z%+5.2f", lastImu.ax, lastImu.ay, lastImu.az);
    u8g2.drawStr(0, LINE_Y[1], l);
    snprintf(l, sizeof(l), "G%+5.0f %+5.0f %+5.0f", lastImu.gx, lastImu.gy, lastImu.gz);
    u8g2.drawStr(0, LINE_Y[2], l);
    float mag = sqrtf(lastImu.ax * lastImu.ax + lastImu.ay * lastImu.ay + lastImu.az * lastImu.az);
    snprintf(l, sizeof(l), "T%.1fC |a|=%.2fg", lastImu.tempC, mag);
    u8g2.drawStr(0, LINE_Y[3], l);
  } else {
    u8g2.drawStr(0, LINE_Y[1], "IMU: nessun dato");
  }

  if (sdRwOk) snprintf(l, sizeof(l), "SD OK W%lu R%luK/s", (unsigned long)sdWriteKBs, (unsigned long)sdReadKBs);
  else if (sdOk) snprintf(l, sizeof(l), "SD R/W ERRORE");
  else snprintf(l, sizeof(l), "SD FAIL");
  u8g2.drawStr(0, LINE_Y[4], l);

  snprintf(l, sizeof(l), "up %lus", (unsigned long)(millis() / 1000));
  u8g2.drawStr(0, LINE_Y[5], l);
  u8g2.sendBuffer();
}

// ======================= SETUP / LOOP =======================
void printSummary() {
  Serial.println(F("\n=========== RIEPILOGO ==========="));
  Serial.printf("OLED     : %s\n", oledFound ? "OK" : "NON TROVATO");
  Serial.printf("MPU6050  : %s\n", imuOk ? "OK" : "FAIL");
  Serial.printf("Gravita' : %s (%.3f g)\n", imuGravityOk ? "OK" : "DA VERIFICARE", imuGravityMag);
  Serial.printf("Pin INT  : %s\n", imuIntState == 1 ? "OK" : "non rilevato (opzionale)");
  Serial.printf("microSD  : %s\n", sdRwOk ? "OK" : (sdOk ? "R/W ERRORE" : "FAIL"));
  Serial.println(F("Tasti    : premi UP, DOWN, LEFT, RIGHT (stato in tempo reale)"));
  Serial.println(F("=================================\n"));
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);
  delay(300);
  Serial.println(F("\n\n=== AirCue - test hardware (ESP32-S3) ==="));

  for (int i = 0; i < 4; i++) pinMode(BTN_PINS[i], INPUT_PULLUP);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  i2cScan();

  if (oledFound) {
    u8g2.setI2CAddress(oledAddr << 1);   // U8g2 vuole l'indirizzo a 8 bit
    u8g2.begin();
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x10_tf);
    u8g2.drawStr(0, LINE_Y[0], "AirCue HW test");
    u8g2.drawStr(0, LINE_Y[1], "avvio... tieni");
    u8g2.drawStr(0, LINE_Y[2], "la scheda ferma");
    u8g2.sendBuffer();
  } else {
    Serial.println(F("  [OLED] NON trovato a 0x3C/0x3D: controlla SDA/SCL e alimentazione"));
  }

  testIMU();
  testSD();
  printSummary();
  oledReport();
  delay(5000);   // tempo per leggere il report sul display
}

void loop() {
  updateButtons();

  static uint32_t tDisp = 0, tSer = 0;
  uint32_t now = millis();

  if (now - tDisp >= 100) {
    tDisp = now;
    if (imuOk) lastImuValid = imuReadSample(lastImu);
    oledLive();
  }

  if (now - tSer >= 500) {
    tSer = now;
    if (lastImuValid) {
      Serial.printf("ACC[g] %+.2f %+.2f %+.2f | GYR[dps] %+.0f %+.0f %+.0f | T %.1fC | BTN %c%c%c%c\n",
                    lastImu.ax, lastImu.ay, lastImu.az,
                    lastImu.gx, lastImu.gy, lastImu.gz, lastImu.tempC,
                    btnNow[0] ? 'U' : '-', btnNow[1] ? 'D' : '-',
                    btnNow[2] ? 'L' : '-', btnNow[3] ? 'R' : '-');
    }
  }

  while (Serial.available()) {
    char c = Serial.read();
    if (c == 's') { i2cScan(); }
    if (c == 'd') { testSD(); }
  }
}

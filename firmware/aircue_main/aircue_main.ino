/*
  AirCue - firmware: riconoscimento gesti sul chip + tastiera Bluetooth LE (HID) + misura dei falsi scatti

  Scheda: ESP32S3 Dev Module, PSRAM OPI, Flash 16MB, Serial 115200.
  IMPORTANTE: Strumenti > Partition Scheme = una con APP da 3 MB o piu' (es. "16M Flash (3MB APP/9.9MB FATFS)"),
  perche' modello + Bluetooth non stanno nella partizione predefinita da 1,3 MB.
  Se il Bluetooth non compila, metti ENABLE_BLE a 0 qui sotto: il resto funziona lo stesso.
  Librerie: U8g2 + "NimBLE-Arduino" (autore h2zero, Gestore Librerie) + la libreria Edge Impulse "AirCue_inferencing" (ZIP).
  Il Bluetooth usa NimBLE (non la libreria BLE del core), perche' quella va in crash sul core 3.x.

  Come funziona
    - L'MPU6050 campiona a 100 Hz con la sua FIFO interna (nessun campione perso anche se
      il display o il modello impiegano tempo). Unita': accelerometro m/s^2, giroscopio gradi/s,
      le stesse dei dati di addestramento.
    - Ogni 100 ms il modello classifica gli ultimi 1,5 s (150 campioni x 6 assi).
    - Un gesto scatta solo se: probabilita' >= soglia, stessa classe per N finestre di fila,
      e dopo l'ultimo scatto sono passati almeno COOLDOWN_MS.
    - In parallelo gira un rilevatore semplice a soglia (modulo del giroscopio) come CONFRONTO:
      cosi' misuri quanti scatti falsi fa il modello rispetto alla soglia, a parita' di movimento.

  Collegamento: sul PC o telefono cerca il dispositivo Bluetooth "AirCue" e associalo (e' una tastiera).

  Tasti
    UP    = attiva / disattiva i gesti (all'accensione sono DISATTIVATI)
    LEFT  = freccia sinistra (diapositiva precedente), anche senza gesti
    RIGHT = freccia destra (diapositiva successiva), anche senza gesti
    DOWN  = tocco breve: cambia pagina (principale / dettagli per gesto)
            pressione lunga (1 s): azzera i contatori e il tempo

  Gesti (solo se attivati): swipe_right = freccia destra, swipe_left = freccia sinistra,
                            circle = tasto B (schermo nero), tilt = tasto F5 (avvia la presentazione)

  Comandi da seriale:  r = riepilogo    a / z = soglia del modello +0,05 / -0,05
                       + / - = soglia del confronto +-25 gradi/s
  Registro su microSD (se presente): /events.csv con ogni scatto (AI e BASE) e gli azzeramenti.

  Come misurare i falsi scatti: premi DOWN, poi parla e gesticola normalmente per 10 minuti
  SENZA fare i gesti voluti. Ogni scatto contato e' un falso scatto. Confronta "AI" e "BASE".
*/
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <U8g2lib.h>
#include <AirCue_inferencing.h>
#include <esp_system.h>

// piu' stack per il task di loop (il modello ne usa parecchio)
#ifdef SET_LOOP_TASK_STACK_SIZE
SET_LOOP_TASK_STACK_SIZE(16 * 1024);
#endif

#define ENABLE_BLE 1
#if ENABLE_BLE
#include <NimBLEDevice.h>      // libreria "NimBLE-Arduino" (h2zero), da installare dal Gestore Librerie
#include <NimBLEHIDDevice.h>
#endif

// ---------------- pin ----------------
static const int PIN_SDA = 8, PIN_SCL = 9;
static const int PIN_BTN[4] = {4, 5, 6, 7};      // 0 UP, 1 DOWN, 2 LEFT, 3 RIGHT
static const uint8_t IMU_ADDR = 0x68;
static const int PIN_SD_CS = 10, PIN_SD_MOSI = 11, PIN_SD_SCK = 12, PIN_SD_MISO = 13;

static void bootMsg(const char *msg);   // definita piu' sotto

// ---------------- parametri regolabili ----------------
static float    AI_THRESHOLD   = 0.85f;   // probabilita' minima per un gesto
static const int AI_CONSECUTIVE = 3;      // finestre consecutive necessarie
static const uint32_t COOLDOWN_MS = 1500; // pausa dopo uno scatto (come la finestra)
static float    BASE_THRESHOLD = 200.0f;  // gradi/s, confronto a soglia

// ---------------- IMU ----------------
static const int FRAME = EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME;   // 6
static const int NSAMP = EI_CLASSIFIER_RAW_SAMPLE_COUNT;        // 150
static const int STRIDE = 10;                                   // un'inferenza ogni 10 campioni = 100 ms

static float ring[NSAMP * 6];
static int   ringHead = 0;
static uint32_t samplesSeen = 0;
static uint32_t pendingInfer = 0;
static uint32_t fifoOverflows = 0;

static bool imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool imuReadBytes(uint8_t reg, uint8_t *dst, int n) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)IMU_ADDR, n) != n) return false;
  for (int i = 0; i < n; i++) dst[i] = Wire.read();
  return true;
}

static void imuFifoReset() {
  imuWrite(0x6A, 0x04);   // reset FIFO
  delay(2);
  imuWrite(0x6A, 0x40);   // FIFO abilitata
}

static bool imuBegin() {
  if (!imuWrite(0x6B, 0x80)) return false;   // reset
  delay(100);
  imuWrite(0x6B, 0x01);                      // sveglia, clock = PLL gyro X
  delay(10);
  imuWrite(0x1A, 0x03);                      // filtro digitale ~44 Hz (uscita a 1 kHz)
  imuWrite(0x19, 9);                         // 1000 / (1 + 9) = 100 Hz
  imuWrite(0x1B, 0x08);                      // giroscopio +-500 dps
  imuWrite(0x1C, 0x08);                      // accelerometro +-4 g
  imuWrite(0x6A, 0x04);                      // reset FIFO
  delay(5);
  imuWrite(0x23, 0x78);                      // nella FIFO: acc XYZ + gyro XYZ (12 byte a campione)
  imuWrite(0x6A, 0x40);                      // FIFO abilitata
  delay(50);
  uint8_t who = 0;
  if (!imuReadBytes(0x75, &who, 1)) return false;
  return (who != 0x00 && who != 0xFF);
}

// ---------------- classi ----------------
static int idxIdle = -1, idxTalking = -1;

static bool isGesture(int i) { return i != idxIdle && i != idxTalking; }

// ---------------- confronto a soglia ----------------
static uint32_t baseTriggers = 0;
static uint32_t baseLastMs = 0;
static bool     baseHasFired = false;

// ---------------- stato AI ----------------
static uint32_t aiTriggers = 0;
static uint32_t aiPerClass[EI_CLASSIFIER_LABEL_COUNT];
static int      candClass = -1;
static int      candCount = 0;
static uint32_t aiLastMs = 0;
static bool     aiHasFired = false;
static int      lastTrigClass = -1;
static float    lastTrigProb = 0;
static float    curProb[EI_CLASSIFIER_LABEL_COUNT];
static int      curTop = -1;
static int      lastDspMs = 0, lastNnMs = 0;

static bool     paused = false;      // non usato: lasciato a false
static bool     gesturesArmed = false;  // i gesti inviano i tasti solo se attivati (UP)
static bool     bleConnected = false;
static uint32_t runningMs = 0;      // tempo di flusso dati contato (senza pausa)
static float    effRate = 0;        // campioni/s misurati

// ---------------- tasti ----------------
static bool btnState[4], btnLast[4];
static uint32_t btnT[4];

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

// ---------------- registro su microSD ----------------
static bool sdOk = false;
static uint8_t page = 0;     // 0 = principale, 1 = dettagli

static void logEvent(uint32_t streamMs, const char *type, const char *label, float value) {
  if (!sdOk) return;
  File f = SD.open("/events.csv", FILE_APPEND);
  if (!f) return;
  char line[96];
  int n = snprintf(line, sizeof(line), "%.2f,%s,%s,%.2f,%.2f,%.0f\n", streamMs / 1000.0f, type, label, value, AI_THRESHOLD, BASE_THRESHOLD);
  f.write((const uint8_t *)line, n);
  f.close();
}

// ---------------- display ----------------
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

static void drawStatus() {
  char l[40];
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);

  if (page == 1) {
    uint32_t s1 = runningMs / 1000;
    snprintf(l, sizeof(l), "Scatti AI %02lu:%02lu:%02lu", (unsigned long)(s1 / 3600), (unsigned long)((s1 / 60) % 60), (unsigned long)(s1 % 60));
    u8g2.drawStr(0, 9, l);
    int y = 21;
    for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
      if (!isGesture(i)) continue;
      snprintf(l, sizeof(l), "%-11s %lu", ei_classifier_inferencing_categories[i], (unsigned long)aiPerClass[i]);
      u8g2.drawStr(0, y, l);
      y += 11;
    }
    if (lastTrigClass >= 0) snprintf(l, sizeof(l), "ult %s SD:%s", ei_classifier_inferencing_categories[lastTrigClass], sdOk ? "ok" : "no");
    else snprintf(l, sizeof(l), "tot AI %lu SD:%s", (unsigned long)aiTriggers, sdOk ? "ok" : "no");
    u8g2.drawStr(0, 63, l);
    u8g2.sendBuffer();
    return;
  }

  if (curTop >= 0) snprintf(l, sizeof(l), "%s %.2f", ei_classifier_inferencing_categories[curTop], curProb[curTop]);
  else snprintf(l, sizeof(l), "avvio...");
  u8g2.drawStr(0, 9, l);

  snprintf(l, sizeof(l), "BLE:%s GESTI:%s", bleConnected ? "ok" : "--", gesturesArmed ? "ON" : "OFF");
  u8g2.drawStr(0, 21, l);

  float hours = runningMs / 3600000.0f;
  float aiRate = hours > 0.0005f ? aiTriggers / hours : 0;
  float baRate = hours > 0.0005f ? baseTriggers / hours : 0;
  snprintf(l, sizeof(l), "AI  %lu  (%.0f/h)", (unsigned long)aiTriggers, aiRate);
  u8g2.drawStr(0, 33, l);
  snprintf(l, sizeof(l), "BASE %lu (%.0f/h)", (unsigned long)baseTriggers, baRate);
  u8g2.drawStr(0, 45, l);

  uint32_t s = runningMs / 1000;
  snprintf(l, sizeof(l), "%02lu:%02lu:%02lu T%.2f B%.0f", (unsigned long)(s / 3600), (unsigned long)((s / 60) % 60), (unsigned long)(s % 60), AI_THRESHOLD, BASE_THRESHOLD);
  u8g2.drawStr(0, 57, l);
  u8g2.sendBuffer();
}

// ---------------- Bluetooth LE: tastiera HID ----------------
#define KEY_RIGHT 0x4F
#define KEY_LEFT  0x50
#define KEY_B     0x05
#define KEY_F5    0x3E

#if ENABLE_BLE
static NimBLEHIDDevice *hid = nullptr;
static NimBLECharacteristic *hidInput = nullptr;

static const uint8_t HID_REPORT_MAP[] = {
  0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, 0x01,             // tastiera, report ID 1
  0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, // modificatori
  0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
  0x95, 0x01, 0x75, 0x08, 0x81, 0x01,                         // riservato
  0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02,  // LED (uscita)
  0x95, 0x01, 0x75, 0x03, 0x91, 0x01,
  0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65,             // 6 tasti
  0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00,
  0xC0
};

// Due firme di onConnect/onDisconnect (senza "override"): NimBLE-Arduino 2.x usa quelle con
// NimBLEConnInfo, la 1.4 quelle corte. Ne viene chiamata una sola, quella che la tua versione usa.
class AirCueServerCallbacks : public NimBLEServerCallbacks {
 public:
  void onConnect(NimBLEServer *server, NimBLEConnInfo &connInfo) { bleConnected = true; Serial.println("BLE: connesso"); }
  void onDisconnect(NimBLEServer *server, NimBLEConnInfo &connInfo, int reason) {
    bleConnected = false;
    Serial.println("BLE: disconnesso, riavvio la pubblicita'");
    NimBLEDevice::startAdvertising();
  }
  void onConnect(NimBLEServer *server) { bleConnected = true; Serial.println("BLE: connesso"); }
  void onDisconnect(NimBLEServer *server) {
    bleConnected = false;
    Serial.println("BLE: disconnesso, riavvio la pubblicita'");
    NimBLEDevice::startAdvertising();
  }
};

static void bleBegin() {
  // ogni passo viene scritto su OLED e seriale: l'ultimo messaggio visibile indica dove si blocca
  bootMsg("B1 NimBLE init");
  NimBLEDevice::init("AirCue");
  NimBLEDevice::setSecurityAuth(true, false, true);   // bonding, senza PIN, connessione sicura
  bootMsg("B2 createServer");
  NimBLEServer *server = NimBLEDevice::createServer();
  server->setCallbacks(new AirCueServerCallbacks());
  bootMsg("B3 HID device");
  hid = new NimBLEHIDDevice(server);
  hidInput = hid->getInputReport(1);
  hid->getOutputReport(1);
  bootMsg("B4 info");
  hid->setManufacturer("AirCue");
  hid->setPnp(0x02, 0xe502, 0xa111, 0x0210);
  hid->setHidInfo(0x00, 0x01);
  bootMsg("B5 reportMap");
  hid->setReportMap((uint8_t *)HID_REPORT_MAP, sizeof(HID_REPORT_MAP));
  bootMsg("B6 startServices");
  hid->startServices();
  hid->setBatteryLevel(100);
  bootMsg("B7 advertising");
  NimBLEDevice::setPower(9);    // potenza di trasmissione massima (+9 dBm)
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  adv->setName("AirCue");       // il nome deve stare nella pubblicita', altrimenti molte liste lo nascondono
  adv->setAppearance(0x03C1);   // tastiera
  adv->addServiceUUID(hid->getHidService()->getUUID());
  adv->enableScanResponse(true);
  bool advOk = adv->start();
  String addr = String(NimBLEDevice::getAddress().toString().c_str());
  Serial.printf("BLE: pubblicita' %s, indirizzo %s\n", advOk ? "AVVIATA" : "ERRORE", addr.c_str());
  bootMsg(advOk ? "BLE annuncio: ok" : "BLE annuncio: ERRORE");
  bootMsg(addr.c_str());
}

static void hidKey(uint8_t code) {
  if (!bleConnected || !hidInput) return;
  uint8_t rep[8] = {0, 0, code, 0, 0, 0, 0, 0};
  hidInput->setValue(rep, sizeof(rep));
  hidInput->notify();
  delay(10);
  uint8_t rel[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  hidInput->setValue(rel, sizeof(rel));
  hidInput->notify();
}
#else
static void bleBegin() {}
static void hidKey(uint8_t) {}
#endif

// ---------------- azione sul gesto ----------------
static void doAction(int cls, float prob, uint32_t streamMs) {
  const char *name = ei_classifier_inferencing_categories[cls];
  Serial.printf("[AI] %lu ms  %s  p=%.2f  %s\n", (unsigned long)streamMs, name, prob, gesturesArmed ? "INVIATO" : "(gesti disattivati)");
  logEvent(streamMs, "AI", name, prob);
  if (!gesturesArmed) return;
  if (strcmp(name, "swipe_right") == 0) hidKey(KEY_RIGHT);
  else if (strcmp(name, "swipe_left") == 0) hidKey(KEY_LEFT);
  else if (strcmp(name, "circle") == 0) hidKey(KEY_B);
  else if (strcmp(name, "tilt") == 0) hidKey(KEY_F5);   // avvia la presentazione
}

// ---------------- inferenza ----------------
static float winBuf[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];

static void runInference() {
  // linearizza l'anello: il campione piu' vecchio e' alla posizione ringHead
  for (int i = 0; i < NSAMP; i++) {
    int src = ((ringHead + i) % NSAMP) * FRAME;
    for (int k = 0; k < FRAME; k++) winBuf[i * FRAME + k] = ring[src + k];
  }
  signal_t signal;
  int err = numpy::signal_from_buffer(winBuf, EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE, &signal);
  if (err != 0) { Serial.printf("ERR signal %d\n", err); return; }
  ei_impulse_result_t result = {};
  EI_IMPULSE_ERROR e = run_classifier(&signal, &result, false);
  if (e != EI_IMPULSE_OK) { Serial.printf("ERR classificatore %d\n", (int)e); return; }
  lastDspMs = result.timing.dsp;
  lastNnMs = result.timing.classification;

  int top = 0;
  for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
    curProb[i] = result.classification[i].value;
    if (curProb[i] > curProb[top]) top = i;
  }
  curTop = top;
  if (paused) { candClass = -1; candCount = 0; return; }

  // miglior gesto (esclusi idle e talking)
  int bg = -1;
  for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++)
    if (isGesture(i) && (bg < 0 || curProb[i] > curProb[bg])) bg = i;

  if (bg >= 0 && curProb[bg] >= AI_THRESHOLD) {
    if (bg == candClass) candCount++; else { candClass = bg; candCount = 1; }
  } else {
    candClass = -1;
    candCount = 0;
  }

  uint32_t tms = samplesSeen * 10UL;
  if (candClass >= 0 && candCount >= AI_CONSECUTIVE) {
    if (!aiHasFired || (tms - aiLastMs) >= COOLDOWN_MS) {
      aiHasFired = true;
      aiLastMs = tms;
      aiTriggers++;
      aiPerClass[candClass]++;
      lastTrigClass = candClass;
      lastTrigProb = curProb[candClass];
      doAction(candClass, lastTrigProb, tms);
    }
  }
}

// ---------------- campioni dalla FIFO ----------------
static void pushSample(const uint8_t *b) {
  const float ka = 9.80665f / 8192.0f;   // +-4 g -> m/s^2
  const float kg = 1.0f / 65.5f;         // +-500 dps -> gradi/s
  int16_t v[6];
  for (int i = 0; i < 6; i++) v[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
  float *dst = &ring[ringHead * FRAME];
  dst[0] = v[0] * ka; dst[1] = v[1] * ka; dst[2] = v[2] * ka;
  dst[3] = v[3] * kg; dst[4] = v[4] * kg; dst[5] = v[5] * kg;
  ringHead = (ringHead + 1) % NSAMP;
  samplesSeen++;
  if (!paused) runningMs += 10;

  // confronto a soglia sul modulo del giroscopio
  if (!paused) {
    float gm = sqrtf(dst[3] * dst[3] + dst[4] * dst[4] + dst[5] * dst[5]);
    uint32_t tms = samplesSeen * 10UL;
    if (gm > BASE_THRESHOLD && (!baseHasFired || (tms - baseLastMs) >= COOLDOWN_MS)) {
      baseHasFired = true;
      baseLastMs = tms;
      baseTriggers++;
      Serial.printf("[BASE] %lu ms  gyro=%.0f dps\n", (unsigned long)tms, gm);
      logEvent(tms, "BASE", "gyro", gm);
    }
  }
  if (samplesSeen >= (uint32_t)NSAMP && (samplesSeen % STRIDE) == 0) pendingInfer++;
}

static void readFifo() {
  uint8_t c[2];
  if (!imuReadBytes(0x72, c, 2)) return;
  int cnt = (c[0] << 8) | c[1];
  if (cnt >= 1000) {            // FIFO quasi piena: si e' perso qualcosa, ricomincia
    imuFifoReset();
    fifoOverflows++;
    return;
  }
  int n = cnt / 12;
  uint8_t buf[120];
  while (n > 0) {
    int chunk = n > 10 ? 10 : n;
    if (!imuReadBytes(0x74, buf, chunk * 12)) return;
    for (int i = 0; i < chunk; i++) pushSample(&buf[i * 12]);
    n -= chunk;
  }
}

// ---------------- riepilogo ----------------
static void printSummary() {
  float hours = runningMs / 3600000.0f;
  Serial.println(F("\n===== RIEPILOGO ====="));
  Serial.printf("Tempo: %lu s   soglia AI %.2f   soglia BASE %.0f dps\n",
                (unsigned long)(runningMs / 1000), AI_THRESHOLD, BASE_THRESHOLD);
  Serial.printf("AI   scatti: %lu  (%.1f / ora)\n", (unsigned long)aiTriggers, hours > 0 ? aiTriggers / hours : 0);
  for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++)
    if (isGesture(i)) Serial.printf("       %-12s %lu\n", ei_classifier_inferencing_categories[i], (unsigned long)aiPerClass[i]);
  Serial.printf("BASE scatti: %lu  (%.1f / ora)\n", (unsigned long)baseTriggers, hours > 0 ? baseTriggers / hours : 0);
  Serial.printf("Frequenza misurata: %.1f campioni/s   overflow FIFO: %lu\n", effRate, (unsigned long)fifoOverflows);
  Serial.printf("Tempo modello: DSP %d ms + rete %d ms\n", lastDspMs, lastNnMs);
  Serial.println(F("====================\n"));
}

static void resetCounters() {
  logEvent(samplesSeen * 10UL, "RESET", "-", 0);
  aiTriggers = 0;
  baseTriggers = 0;
  for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) aiPerClass[i] = 0;
  runningMs = 0;
  aiHasFired = false;
  baseHasFired = false;
  candClass = -1;
  candCount = 0;
  lastTrigClass = -1;
}

// ---------------- messaggi di avvio sull'OLED ----------------
static char bootLines[5][26];
static int  bootCount = 0;

static void bootMsg(const char *msg) {
  Serial.println(msg);
  if (bootCount < 5) {
    strncpy(bootLines[bootCount], msg, 25);
    bootLines[bootCount][25] = 0;
    bootCount++;
  } else {
    for (int i = 0; i < 4; i++) strcpy(bootLines[i], bootLines[i + 1]);
    strncpy(bootLines[4], msg, 25);
    bootLines[4][25] = 0;
  }
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  for (int i = 0; i < bootCount; i++) u8g2.drawStr(0, 10 + i * 12, bootLines[i]);
  u8g2.sendBuffer();
}

static const char *resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "accensione";
    case ESP_RST_SW:       return "software";
    case ESP_RST_PANIC:    return "CRASH (panic)";
    case ESP_RST_INT_WDT:  return "watchdog int.";
    case ESP_RST_TASK_WDT: return "watchdog task";
    case ESP_RST_WDT:      return "watchdog";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_DEEPSLEEP: return "deep sleep";
    default:               return "altro";
  }
}

// prova del modello a vuoto all'avvio: se qui si blocca lo vedi sull'OLED
static bool modelSelfTest() {
  for (int i = 0; i < EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE; i++) winBuf[i] = 0;
  signal_t signal;
  if (numpy::signal_from_buffer(winBuf, EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE, &signal) != 0) return false;
  ei_impulse_result_t result = {};
  if (run_classifier(&signal, &result, false) != EI_IMPULSE_OK) return false;
  lastDspMs = result.timing.dsp;
  lastNnMs = result.timing.classification;
  return true;
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  delay(300);
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  for (int i = 0; i < 4; i++) { pinMode(PIN_BTN[i], INPUT_PULLUP); btnState[i] = btnLast[i] = false; btnT[i] = 0; }
  u8g2.setI2CAddress(0x3C << 1);
  u8g2.begin();

  char m[32];
  bootMsg("AirCue avvio");
  snprintf(m, sizeof(m), "Reset: %s", resetReasonText());
  bootMsg(m);
  bool skipBle = (digitalRead(PIN_BTN[0]) == LOW);   // UP tenuto premuto all'accensione = senza Bluetooth

  SPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
  sdOk = SD.begin(PIN_SD_CS, SPI, 4000000);
  if (sdOk && !SD.exists("/events.csv")) {
    File f = SD.open("/events.csv", FILE_WRITE);
    if (f) { f.print("stream_s,event,label,value,ai_threshold,base_threshold\n"); f.close(); }
  }
  bootMsg(sdOk ? "microSD ok" : "microSD assente");
  logEvent(0, "BOOT", "-", 0);

  for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
    if (strcmp(ei_classifier_inferencing_categories[i], "idle") == 0) idxIdle = i;
    if (strcmp(ei_classifier_inferencing_categories[i], "talking") == 0) idxTalking = i;
  }
  Serial.printf("Classi: %d  (idle=%d, talking=%d)\n", EI_CLASSIFIER_LABEL_COUNT, idxIdle, idxTalking);

  if (!imuBegin()) {
    bootMsg("IMU ERRORE: controlla i cavi");
    for (;;) delay(1000);
  }
  bootMsg("IMU ok (100 Hz, FIFO)");

  bootMsg("Provo il modello...");
  if (!modelSelfTest()) {
    bootMsg("MODELLO ERRORE");
    for (;;) delay(1000);
  }
  snprintf(m, sizeof(m), "Modello ok %d+%d ms", lastDspMs, lastNnMs);
  bootMsg(m);

  if (skipBle || !ENABLE_BLE) {
    bootMsg("Bluetooth: spento");
  } else {
    snprintf(m, sizeof(m), "heap %uK max %uK", (unsigned)(ESP.getFreeHeap() / 1024), (unsigned)(ESP.getMaxAllocHeap() / 1024));
    bootMsg(m);
    bootMsg("Bluetooth: avvio...");
    bleBegin();
    bootMsg("Bluetooth: AirCue");
  }
  bootMsg("Pronto");
  delay(800);
}

void loop() {
  static uint32_t tDisp = 0, tRate = 0, lastSamples = 0;
  readFifo();

  if (pendingInfer > 0) {
    pendingInfer = 0;
    runInference();
  }

  int b = buttonPressed();
  // DOWN: tocco breve = cambia pagina, pressione lunga (1 s) = azzera
  static bool downHeld = false, downLongDone = false;
  static uint32_t downStart = 0;
  if (b == 1) { downHeld = true; downLongDone = false; downStart = millis(); }
  if (downHeld && btnState[1] && !downLongDone && (millis() - downStart) > 1000) {
    downLongDone = true;
    resetCounters();
    Serial.println("Contatori azzerati");
    drawStatus();
  }
  if (downHeld && !btnState[1]) {
    downHeld = false;
    if (!downLongDone) { page = 1 - page; drawStatus(); }
  }
  if (b >= 0) {
    if (b == 0) { gesturesArmed = !gesturesArmed; Serial.println(gesturesArmed ? "Gesti ATTIVATI" : "Gesti DISATTIVATI"); }
    else if (b == 2) { hidKey(KEY_LEFT);  Serial.println("Tasto LEFT: freccia sinistra"); }
    else if (b == 3) { hidKey(KEY_RIGHT); Serial.println("Tasto RIGHT: freccia destra"); }
    drawStatus();
  }

  while (Serial.available()) {
    int c = Serial.read();
    if (c == 'r') printSummary();
    else if (c == 'a') { AI_THRESHOLD = min(0.99f, AI_THRESHOLD + 0.05f); Serial.printf("Soglia AI %.2f\n", AI_THRESHOLD); }
    else if (c == 'z') { AI_THRESHOLD = max(0.50f, AI_THRESHOLD - 0.05f); Serial.printf("Soglia AI %.2f\n", AI_THRESHOLD); }
    else if (c == '+') { BASE_THRESHOLD += 25; Serial.printf("Soglia BASE %.0f dps\n", BASE_THRESHOLD); }
    else if (c == '-') { BASE_THRESHOLD = max(25.0f, BASE_THRESHOLD - 25); Serial.printf("Soglia BASE %.0f dps\n", BASE_THRESHOLD); }
  }

  uint32_t now = millis();
  if (now - tRate >= 1000) {
    effRate = (samplesSeen - lastSamples) * 1000.0f / (now - tRate);
    lastSamples = samplesSeen;
    tRate = now;
  }
  if (now - tDisp >= 250) {
    tDisp = now;
    drawStatus();
  }
  delay(5);
}

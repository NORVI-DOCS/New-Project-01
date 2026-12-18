/*
  NORVI XN-MAIN - Serial bring-up test (CPU only, no expansion modules)

  Open the Serial Monitor at 115200 baud (USB CDC On Boot = Enabled).

  Tests (results are listed in a TEST SUMMARY at the end of setup()):
    1. Chip info  : flash size, PSRAM
    2. I2C scan   : touch 0x15, PCA9536 0x41, DS3231 0x68, PCA9539 0x75
    3. PCA9536    : onboard LED1 / LED2 / PB1 / PB3 (checked live in loop())
    4. PCA9539    : output walk on CS1-CS4, OUTPUT19/20/33/34/38 (readback)
    5. GPIO walk  : OUTPUT5/6/7/10/14/39/40 (readback)
    6. DS3231 RTC : time, temperature, oscillator-stop flag
    7. Ethernet   : W5500 chip version register over SPI
    8. microSD    : mount, card type and size
    9. RS485      : transmit and read back (echo)

  Notes:
    - OUTPUT21 (GPIO21) is skipped: it is shared with the expansion PCA reset.
    - GPIO35/36/37 are not used (not available with PSRAM enabled).
    - Set RUN_OUTPUT_WALK to 0 if loads or expansion modules are connected.
*/

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <FS.h>
#include <SD.h>

#define RUN_OUTPUT_WALK   1
#define SET_RTC_IF_LOST   1     // write compile time to the DS3231 if it lost power

// ---------------- Pin map (XN-MAIN) ----------------
#define PIN_SDA        8
#define PIN_SCL        9
#define PIN_MOSI       11
#define PIN_SCLK       12
#define PIN_MISO       13
#define PIN_ETH_CS     1
#define PIN_ETH_RST    2
#define PIN_SD_CS      42
#define PIN_TFT_CS     45
#define PIN_TOUCH_RST  47       // shared with TFT reset
#define PIN_PORT_RST   38       // IO expander reset (drive HIGH to wake)
#define PIN_RS485_TX   15
#define PIN_RS485_RX   16

// ---------------- I2C addresses ----------------
#define ADDR_TOUCH     0x15
#define ADDR_PCA9536   0x41
#define ADDR_DS3231    0x68
#define ADDR_PCA9539   0x75

// PCA9536 registers (pins: P0 = PB1, P1 = LED1, P2 = LED2, P3 = PB3)
#define PCA9536_IN     0x00
#define PCA9536_OUT    0x01
#define PCA9536_CFG    0x03     // 1 = input, 0 = output

// PCA9539 registers
#define PCA9539_OUT0   0x02
#define PCA9539_OUT1   0x03
#define PCA9539_CFG0   0x06     // 1 = input, 0 = output
#define PCA9539_CFG1   0x07

// ---------------- Result bookkeeping ----------------
enum Result { R_PASS, R_FAIL, R_INFO };

struct TestEntry {
  const char *name;
  Result      result;
  char        detail[64];
};

TestEntry tests[16];
int       testCount = 0;

void record(const char *name, Result r, const char *fmt, ...) {
  if (testCount >= 16) return;
  TestEntry &t = tests[testCount++];
  t.name = name;
  t.result = r;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(t.detail, sizeof(t.detail), fmt, ap);
  va_end(ap);
  Serial.printf("[%s] %-12s %s\n", r == R_PASS ? "PASS" : (r == R_FAIL ? "FAIL" : "INFO"), name, t.detail);
}

// ---------------- I2C helpers ----------------
bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool i2cWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool i2cReadReg(uint8_t addr, uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, 1) != 1) return false;
  val = Wire.read();
  return true;
}

uint8_t bcd2dec(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
uint8_t dec2bcd(uint8_t v) { return ((v / 10) << 4) | (v % 10); }

// ---------------- PCA9539 output helpers ----------------
uint8_t p0out = 0, p1out = 0;

bool expSet(uint8_t port, uint8_t bit, bool on) {
  uint8_t &o = port ? p1out : p0out;
  if (on) o |= (1 << bit); else o &= ~(1 << bit);
  return i2cWriteReg(ADDR_PCA9539, port ? PCA9539_OUT1 : PCA9539_OUT0, o);
}

struct ExpOut { const char *name; uint8_t port; uint8_t bit; };
const ExpOut expOuts[] = {
  {"CS1", 1, 0}, {"OUTPUT19", 1, 1}, {"OUTPUT20", 1, 2},
  {"OUTPUT33", 1, 3}, {"OUTPUT34", 1, 4}, {"OUTPUT38", 1, 5},
  {"CS2", 0, 7}, {"CS3", 0, 6}, {"CS4", 0, 5}
};

struct GpioOut { const char *name; uint8_t pin; };
const GpioOut gpioOuts[] = {
  {"OUTPUT5", 5}, {"OUTPUT6", 6}, {"OUTPUT7", 7}, {"OUTPUT10", 10},
  {"OUTPUT14", 14}, {"OUTPUT39", 39}, {"OUTPUT40", 40}
};

// ---------------- PCA9536 state ----------------
uint8_t p36out = 0;

void ledSet(uint8_t pin, bool on) {
  if (on) p36out |= (1 << pin); else p36out &= ~(1 << pin);
  i2cWriteReg(ADDR_PCA9536, PCA9536_OUT, p36out);
}

// ---------------- Tests ----------------
void testChipInfo() {
  uint64_t mac = ESP.getEfuseMac();
  Serial.printf("Chip: %s rev %d, %d core(s), %d MHz, MAC %02X:%02X:%02X:%02X:%02X:%02X\n",
                ESP.getChipModel(), ESP.getChipRevision(), ESP.getChipCores(), ESP.getCpuFreqMHz(),
                (uint8_t)(mac), (uint8_t)(mac >> 8), (uint8_t)(mac >> 16),
                (uint8_t)(mac >> 24), (uint8_t)(mac >> 32), (uint8_t)(mac >> 40));
  uint32_t flashMB = ESP.getFlashChipSize() / (1024 * 1024);
  record("FLASH", flashMB == 16 ? R_PASS : R_FAIL, "%u MB (expected 16 MB)", flashMB);
  if (psramFound()) {
    record("PSRAM", R_PASS, "%u KB", (unsigned)(ESP.getPsramSize() / 1024));
  } else {
    record("PSRAM", R_FAIL, "not found (check PSRAM = QSPI PSRAM)");
  }
}

void testI2CScan() {
  struct Dev { uint8_t addr; const char *name; };
  const Dev expected[] = {
    {ADDR_TOUCH, "CST816S touch"}, {ADDR_PCA9536, "PCA9536"},
    {ADDR_DS3231, "DS3231 RTC"},   {ADDR_PCA9539, "PCA9539"}
  };
  Serial.println("I2C scan:");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (!i2cPresent(a)) continue;
    const char *n = "unknown";
    for (auto &d : expected) if (d.addr == a) n = d.name;
    Serial.printf("  0x%02X  %s\n", a, n);
    found++;
  }
  Serial.printf("  %d device(s) found\n", found);
  for (auto &d : expected) {
    bool ok = i2cPresent(d.addr);
    // The touch controller sleeps and may not ACK, so it is informational only.
    Result r = ok ? R_PASS : (d.addr == ADDR_TOUCH ? R_INFO : R_FAIL);
    record(d.name, r, ok ? "found at 0x%02X" : "NOT found at 0x%02X", d.addr);
  }
}

void testPCA9539Walk() {
#if RUN_OUTPUT_WALK
  if (!i2cPresent(ADDR_PCA9539)) { record("EXP OUTPUTS", R_FAIL, "PCA9539 missing"); return; }
  p0out = 0; p1out = 0;
  i2cWriteReg(ADDR_PCA9539, PCA9539_OUT0, 0);
  i2cWriteReg(ADDR_PCA9539, PCA9539_OUT1, 0);
  i2cWriteReg(ADDR_PCA9539, PCA9539_CFG0, 0x1F);   // P0_5..P0_7 outputs
  i2cWriteReg(ADDR_PCA9539, PCA9539_CFG1, 0xC0);   // P1_0..P1_5 outputs

  int bad = 0;
  for (auto &o : expOuts) {
    expSet(o.port, o.bit, true);
    delay(150);
    uint8_t rb = 0;
    bool ok = i2cReadReg(ADDR_PCA9539, o.port ? PCA9539_OUT1 : PCA9539_OUT0, rb) && (rb & (1 << o.bit));
    Serial.printf("  %-9s ON  readback %s\n", o.name, ok ? "ok" : "BAD");
    if (!ok) bad++;
    expSet(o.port, o.bit, false);
    delay(50);
  }
  record("EXP OUTPUTS", bad ? R_FAIL : R_PASS, "%d of %d outputs OK", (int)(sizeof(expOuts) / sizeof(expOuts[0])) - bad,
         (int)(sizeof(expOuts) / sizeof(expOuts[0])));
#else
  record("EXP OUTPUTS", R_INFO, "skipped (RUN_OUTPUT_WALK = 0)");
#endif
}

void testGpioWalk() {
#if RUN_OUTPUT_WALK
  int bad = 0;
  for (auto &g : gpioOuts) {
    pinMode(g.pin, OUTPUT);
    digitalWrite(g.pin, HIGH);
    delay(150);
    bool hi = digitalRead(g.pin) == HIGH;
    digitalWrite(g.pin, LOW);
    delay(50);
    bool lo = digitalRead(g.pin) == LOW;
    Serial.printf("  %-9s (GPIO%d) high:%s low:%s\n", g.name, g.pin, hi ? "ok" : "BAD", lo ? "ok" : "BAD");
    if (!hi || !lo) bad++;
  }
  record("GPIO OUTPUTS", bad ? R_FAIL : R_PASS, "%d of %d outputs OK", (int)(sizeof(gpioOuts) / sizeof(gpioOuts[0])) - bad,
         (int)(sizeof(gpioOuts) / sizeof(gpioOuts[0])));
#else
  record("GPIO OUTPUTS", R_INFO, "skipped (RUN_OUTPUT_WALK = 0)");
#endif
}

bool readRTC(uint8_t t[7]) {
  Wire.beginTransmission(ADDR_DS3231);
  Wire.write(0x00);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)ADDR_DS3231, 7) != 7) return false;
  for (int i = 0; i < 7; i++) t[i] = Wire.read();
  return true;
}

void setRTCFromCompileTime() {
  // __DATE__ = "Dec 18 2026", __TIME__ = "09:41:07"
  const char *months = "JanFebMarAprMayJunJulAugSepOctNovDec";
  char mon[4] = {__DATE__[0], __DATE__[1], __DATE__[2], 0};
  int m = (strstr(months, mon) - months) / 3 + 1;
  int d = atoi(__DATE__ + 4);
  int y = atoi(__DATE__ + 7) % 100;
  int hh = atoi(__TIME__), mm = atoi(__TIME__ + 3), ss = atoi(__TIME__ + 6);
  Wire.beginTransmission(ADDR_DS3231);
  Wire.write(0x00);
  Wire.write(dec2bcd(ss)); Wire.write(dec2bcd(mm)); Wire.write(dec2bcd(hh));
  Wire.write(1);                                   // day of week (not used)
  Wire.write(dec2bcd(d)); Wire.write(dec2bcd(m)); Wire.write(dec2bcd(y));
  Wire.endTransmission();
  uint8_t st;
  if (i2cReadReg(ADDR_DS3231, 0x0F, st)) i2cWriteReg(ADDR_DS3231, 0x0F, st & 0x7F);   // clear OSF
}

void printRTC(const uint8_t t[7]) {
  Serial.printf("20%02d-%02d-%02d %02d:%02d:%02d", bcd2dec(t[6]), bcd2dec(t[5] & 0x1F), bcd2dec(t[4]),
                bcd2dec(t[2] & 0x3F), bcd2dec(t[1]), bcd2dec(t[0] & 0x7F));
}

void testRTC() {
  if (!i2cPresent(ADDR_DS3231)) { record("RTC", R_FAIL, "DS3231 missing"); return; }
  uint8_t status = 0;
  i2cReadReg(ADDR_DS3231, 0x0F, status);
  bool lost = status & 0x80;
#if SET_RTC_IF_LOST
  if (lost) { Serial.println("RTC lost power - setting compile time"); setRTCFromCompileTime(); }
#endif
  uint8_t t1[7], t2[7];
  if (!readRTC(t1)) { record("RTC", R_FAIL, "read failed"); return; }
  delay(2100);
  if (!readRTC(t2)) { record("RTC", R_FAIL, "read failed"); return; }
  Serial.print("  RTC now: "); printRTC(t1); Serial.print(" -> "); printRTC(t2); Serial.println();

  uint8_t tmsb = 0, tlsb = 0;
  i2cReadReg(ADDR_DS3231, 0x11, tmsb);
  i2cReadReg(ADDR_DS3231, 0x12, tlsb);
  float temp = (int8_t)tmsb + (tlsb >> 6) * 0.25f;

  bool ticking = bcd2dec(t2[0] & 0x7F) != bcd2dec(t1[0] & 0x7F);
  record("RTC", ticking ? R_PASS : R_FAIL, "%s, %.2f C%s", ticking ? "ticking" : "NOT ticking", temp,
         (lost && !SET_RTC_IF_LOST) ? ", time invalid" : "");
}

void testEthernet() {
  pinMode(PIN_ETH_CS, OUTPUT);
  digitalWrite(PIN_ETH_CS, HIGH);
  pinMode(PIN_ETH_RST, OUTPUT);
  digitalWrite(PIN_ETH_RST, LOW);
  delay(10);
  digitalWrite(PIN_ETH_RST, HIGH);
  delay(250);                                        // W5500 needs ~150 ms after reset

  SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_ETH_CS, LOW);
  SPI.transfer(0x00);                                // address high
  SPI.transfer(0x39);                                // VERSIONR
  SPI.transfer(0x00);                                // control: common register, read, variable length
  uint8_t ver = SPI.transfer(0x00);
  digitalWrite(PIN_ETH_CS, HIGH);
  SPI.endTransaction();

  record("ETHERNET", ver == 0x04 ? R_PASS : R_FAIL, "W5500 version reg = 0x%02X (expect 0x04)", ver);
}

void testSD() {
  if (!SD.begin(PIN_SD_CS, SPI, 4000000)) {
    record("SD CARD", R_FAIL, "mount failed (card inserted?)");
    return;
  }
  uint8_t type = SD.cardType();
  const char *tn = type == CARD_MMC ? "MMC" : type == CARD_SD ? "SDSC" : type == CARD_SDHC ? "SDHC" : "unknown";
  record("SD CARD", type == CARD_NONE ? R_FAIL : R_PASS, "%s, %llu MB", tn, SD.cardSize() / (1024ULL * 1024ULL));
  SD.end();
}

void testRS485() {
  Serial2.begin(9600, SERIAL_8N1, PIN_RS485_RX, PIN_RS485_TX);
  while (Serial2.available()) Serial2.read();
  const char *msg = "RS485 01 SUCCESS";
  Serial2.print(msg);
  Serial2.flush();
  delay(200);
  char buf[40];
  int n = 0;
  while (Serial2.available() && n < (int)sizeof(buf) - 1) buf[n++] = Serial2.read();
  buf[n] = 0;
  if (n && strcmp(buf, msg) == 0) record("RS485", R_PASS, "echo received");
  else if (n)                     record("RS485", R_FAIL, "got %d byte(s), mismatch", n);
  else                            record("RS485", R_INFO, "sent OK, no echo (loop A-B to A-B to verify)");
}

void printSummary() {
  int pass = 0, fail = 0, info = 0;
  Serial.println();
  Serial.println("============ TEST SUMMARY ============");
  for (int i = 0; i < testCount; i++) {
    const TestEntry &t = tests[i];
    Serial.printf("%-6s %-13s %s\n", t.result == R_PASS ? "PASS" : (t.result == R_FAIL ? "FAIL" : "INFO"), t.name, t.detail);
    if (t.result == R_PASS) pass++; else if (t.result == R_FAIL) fail++; else info++;
  }
  Serial.printf("--------------------------------------\n%d pass, %d fail, %d info\n", pass, fail, info);
  Serial.println("======================================");
  Serial.println("Live: LED1/LED2 toggle every 500 ms, PB1/PB3 presses are printed, RTC prints every 5 s.");
}

// ---------------- Arduino entry points ----------------
void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);
  delay(300);
  Serial.println("\n=== NORVI XN-MAIN bring-up test ===");

  // Wake the IO expanders, then isolate all shared-SPI chip selects.
  pinMode(PIN_PORT_RST, OUTPUT);
  digitalWrite(PIN_PORT_RST, HIGH);
  delay(100);

  pinMode(PIN_TFT_CS, OUTPUT); digitalWrite(PIN_TFT_CS, HIGH);
  pinMode(PIN_SD_CS, OUTPUT);  digitalWrite(PIN_SD_CS, HIGH);
  pinMode(PIN_ETH_CS, OUTPUT); digitalWrite(PIN_ETH_CS, HIGH);
  SPI.begin(PIN_SCLK, PIN_MISO, PIN_MOSI, -1);

  // Pulse the shared touch/TFT reset so the sleeping touch controller answers on I2C.
  pinMode(PIN_TOUCH_RST, OUTPUT);
  digitalWrite(PIN_TOUCH_RST, LOW);
  delay(10);
  digitalWrite(PIN_TOUCH_RST, HIGH);
  delay(60);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);

  testChipInfo();
  testI2CScan();

  if (i2cPresent(ADDR_PCA9536)) {
    p36out = 0;
    i2cWriteReg(ADDR_PCA9536, PCA9536_OUT, p36out);
    i2cWriteReg(ADDR_PCA9536, PCA9536_CFG, 0x09);    // P0, P3 inputs (buttons); P1, P2 outputs (LEDs)
    record("PCA9536 IO", R_PASS, "buttons/LEDs configured (live test in loop)");
  } else {
    record("PCA9536 IO", R_FAIL, "not responding");
  }

  testPCA9539Walk();
  testGpioWalk();
  testRTC();
  testEthernet();
  testSD();
  testRS485();
  printSummary();
}

uint8_t  lastIn = 0xFF;
uint32_t lastLed = 0, lastRtc = 0;
uint8_t  ledPhase = 0;

void loop() {
  uint32_t now = millis();

  // Buttons: report every level change (PB1 = P0, PB3 = P3)
  uint8_t in;
  if (i2cReadReg(ADDR_PCA9536, PCA9536_IN, in)) {
    uint8_t pb1 = in & 0x01, pb3 = (in >> 3) & 0x01;
    if (lastIn != 0xFF) {
      if (pb1 != (lastIn & 0x01))        Serial.printf("PB1 level -> %d\n", pb1);
      if (pb3 != ((lastIn >> 3) & 0x01)) Serial.printf("PB3 level -> %d\n", pb3);
    }
    lastIn = in;
  }

  // LEDs: LED1 (P1) on, then LED2 (P2) on, every 500 ms
  if (now - lastLed >= 500) {
    lastLed = now;
    ledPhase = !ledPhase;
    ledSet(1, ledPhase);
    ledSet(2, !ledPhase);
  }

  // RTC time every 5 s
  if (now - lastRtc >= 5000) {
    lastRtc = now;
    uint8_t t[7];
    if (readRTC(t)) { Serial.print("RTC: "); printRTC(t); Serial.println(); }
  }

  delay(20);
}

/*
 * Tanári prezenter légegérrel, 40 tüskés ESP32S3-N16R8 Devboard-ra
 * Bozó Balázs
 *
 *   GPIO1   Előre    -> következő dia
 *   GPIO14  Vissza   -> előző dia
 *   GPIO21  Fekete   -> röviden: fekete képernyő (B), hosszan: vetítés (F5)
 *   GPIO47  Mutató   -> nyomva tartva a kéz mozgása viszi az egérmutatót,
 *                       gyors dupla nyomásra kattint
 *   Mutató nyomva + Előre / Vissza -> görgetés le / fel (PDF, weboldal)
 *   GPIO41  MPU-6050 SDA
 *   GPIO42  MPU-6050 SCL
 *
 * 30 perc tétlenség után elalszik; Előre, Vissza vagy Fekete ébreszti.
 *
 * Kell hozzá: esp32 csomag 3.3.x
 * ESP32S3 Dev Module, Flash Size: 16MB, Partition Scheme 16Mb (3Mb APP/9Mb FATFS) 
 */

#include <Arduino.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLESecurity.h>
#include <BLEHIDDevice.h>
#include <HIDTypes.h>
#include <driver/rtc_io.h>
#include <esp_sleep.h>

// Egy gomb adatai. Itt, a fájl elején kell lennie, különben az Arduino IDE nem fordítja le.
struct Gomb {
  uint8_t pin;
  uint8_t rovid;        // rövid nyomásra küldött billentyű
  uint8_t hosszu;       // hosszú nyomásra küldött billentyű, 0 = nincs
  bool lent;
  bool hosszuVolt;
  uint32_t valtozas;
};

// A 3.3.x könyvtár egy szolgáltatásban csak az első "Report" jellemzőt veszi fel,
// a másodikat (az egeret) szó nélkül kihagyja. Ezért az egeret ideiglenes
// azonosítóval vesszük fel, és utána kapja meg a valódit (0x2A4D).
struct UuidHozzaferes {
  typedef BLEUUID BLECharacteristic::*tipus;
  friend tipus uuidMezo(UuidHozzaferes);
};
template<typename T, typename T::tipus M> struct MezoNyito {
  friend typename T::tipus uuidMezo(T) { return M; }
};
template struct MezoNyito<UuidHozzaferes, &BLECharacteristic::m_bleUUID>;

// ---------- Beállítások ----------
const uint8_t PIN_ELORE  = 1;
const uint8_t PIN_VISSZA = 14;
const uint8_t PIN_FEKETE = 21;
const uint8_t PIN_MUTATO = 47;
const uint8_t PIN_SDA    = 41;
const uint8_t PIN_SCL    = 42;

// Melyik gyro-tengely mozgassa a mutatót: 0 = X, 1 = Y, 2 = Z.
// A modul beépítésétől függ. Ha fordítva mozog, át kell írni az előjelet.
const uint8_t VIZSZINTES_TENGELY = 2;
const float   VIZSZINTES_ELOJEL  = -1.0f;
const uint8_t FUGGOLEGES_TENGELY = 0;
const float   FUGGOLEGES_ELOJEL  = -1.0f;
const float   ERZEKENYSEG = 18.0f;   // képpont fokonként; nagyobb = gyorsabb
const float   HOLTSAV     = 1.0f;    // fok/s, ez alatt remegésnek számít

const uint32_t HOSSZU_MS = 600;                  // ennyitől hosszú a nyomás
const uint32_t GORGETES_MS = 120;                // nyomva tartva ennyinként görget egyet
const uint32_t ALVAS_MS  = 30UL * 60UL * 1000UL; // ennyi tétlenség után alszik el

// ---------- Billentyűkódok (USB HID) ----------
const uint8_t BILL_JOBBRA = 0x4F;
const uint8_t BILL_BALRA  = 0x50;
const uint8_t BILL_B      = 0x05;
const uint8_t BILL_F5     = 0x3E;

const uint8_t REPORT_AZON = 1;
const uint8_t EGER_AZON   = 2;

// Billentyűzet és egér leírása a számítógépnek
static const uint8_t kReportMap[] = {
  USAGE_PAGE(1),      0x01,
  USAGE(1),           0x06,
  COLLECTION(1),      0x01,
  REPORT_ID(1),       REPORT_AZON,
  USAGE_PAGE(1),      0x07,
  USAGE_MINIMUM(1),   0xE0,
  USAGE_MAXIMUM(1),   0xE7,
  LOGICAL_MINIMUM(1), 0x00,
  LOGICAL_MAXIMUM(1), 0x01,
  REPORT_SIZE(1),     0x01,
  REPORT_COUNT(1),    0x08,
  HIDINPUT(1),        0x02,
  REPORT_COUNT(1),    0x01,
  REPORT_SIZE(1),     0x08,
  HIDINPUT(1),        0x01,
  REPORT_COUNT(1),    0x06,
  REPORT_SIZE(1),     0x08,
  LOGICAL_MINIMUM(1), 0x00,
  LOGICAL_MAXIMUM(1), 0x65,
  USAGE_MINIMUM(1),   0x00,
  USAGE_MAXIMUM(1),   0x65,
  HIDINPUT(1),        0x00,
  END_COLLECTION(0),
  // Egér: 3 gomb, X, Y és görgő
  USAGE_PAGE(1),      0x01,
  USAGE(1),           0x02,
  COLLECTION(1),      0x01,
  USAGE(1),           0x01,
  COLLECTION(1),      0x00,
  REPORT_ID(1),       EGER_AZON,
  USAGE_PAGE(1),      0x09,
  USAGE_MINIMUM(1),   0x01,
  USAGE_MAXIMUM(1),   0x03,
  LOGICAL_MINIMUM(1), 0x00,
  LOGICAL_MAXIMUM(1), 0x01,
  REPORT_COUNT(1),    0x03,
  REPORT_SIZE(1),     0x01,
  HIDINPUT(1),        0x02,
  REPORT_COUNT(1),    0x01,
  REPORT_SIZE(1),     0x05,
  HIDINPUT(1),        0x01,
  USAGE_PAGE(1),      0x01,
  USAGE(1),           0x30,
  USAGE(1),           0x31,
  USAGE(1),           0x38,
  LOGICAL_MINIMUM(1), 0x81,
  LOGICAL_MAXIMUM(1), 0x7F,
  REPORT_SIZE(1),     0x08,
  REPORT_COUNT(1),    0x03,
  HIDINPUT(1),        0x06,
  END_COLLECTION(0),
  END_COLLECTION(0)
};

BLECharacteristic *billentyuzet = nullptr;
BLECharacteristic *eger = nullptr;
volatile bool kapcsolodva = false;
uint32_t utolsoHasznalat = 0;

// Egy billentyű lenyomása és felengedése
void kuld(uint8_t kod) {
  if (!kapcsolodva) {
    Serial.println("Nincs kapcsolat.");
    return;
  }
  uint8_t jelentes[8] = {0, 0, kod, 0, 0, 0, 0, 0};
  billentyuzet->setValue(jelentes, sizeof(jelentes));
  billentyuzet->notify();
  delay(30);
  jelentes[2] = 0;
  billentyuzet->setValue(jelentes, sizeof(jelentes));
  billentyuzet->notify();
  Serial.printf("Elküldve: 0x%02X\n", kod);
}

void egerKuld(uint8_t gombok, int8_t dx, int8_t dy) {
  if (!kapcsolodva) return;
  uint8_t jelentes[4] = {gombok, (uint8_t)dx, (uint8_t)dy, 0};
  eger->setValue(jelentes, sizeof(jelentes));
  eger->notify();
}

// Görgetés: -1 = lefelé, +1 = felfelé
void gorget(int8_t irany) {
  if (!kapcsolodva) return;
  uint8_t jelentes[4] = {0, 0, 0, (uint8_t)irany};
  eger->setValue(jelentes, sizeof(jelentes));
  eger->notify();
}

int8_t   gorgetIrany = 0;             // 0 = most nem görget
uint8_t  gorgetPin = 0;               // melyik gomb indította
uint32_t utolsoGorgetes = 0;
bool     mutatoFoglalt = false;       // görgetés után ne kattintson

// ---------- Gombok ----------
Gomb gombok[] = {
  {PIN_ELORE,  BILL_JOBBRA, 0,       false, false, 0},
  {PIN_VISSZA, BILL_BALRA,  0,       false, false, 0},
  {PIN_FEKETE, BILL_B,      BILL_F5, false, false, 0},
};

void gombKezeles(Gomb &g) {
  bool most = digitalRead(g.pin) == LOW;
  if (most != g.lent && millis() - g.valtozas > 30) {   // pergésmentesítés
    g.lent = most;
    g.valtozas = millis();
    utolsoHasznalat = millis();
    if (g.lent) {
      g.hosszuVolt = false;
      if (g.hosszu == 0 && digitalRead(PIN_MUTATO) == LOW) {
        gorgetIrany = (g.pin == PIN_ELORE) ? -1 : 1;
        gorgetPin = g.pin;
        mutatoFoglalt = true;
        gorget(gorgetIrany);
        utolsoGorgetes = millis();
      } else if (g.hosszu == 0) {
        kuld(g.rovid);                                  // azonnal lapoz
      }
    } else if (g.hosszu != 0 && !g.hosszuVolt) {
      kuld(g.rovid);
    }
  }
  if (gorgetIrany != 0 && g.pin == gorgetPin) {
    if (!g.lent) {
      gorgetIrany = 0;
    } else if (millis() - utolsoGorgetes >= GORGETES_MS) {
      gorget(gorgetIrany);                              // nyomva tartva folyamatos
      utolsoGorgetes = millis();
      utolsoHasznalat = millis();
    }
  }
  if (g.lent && g.hosszu != 0 && !g.hosszuVolt && millis() - g.valtozas >= HOSSZU_MS) {
    g.hosszuVolt = true;
    kuld(g.hosszu);
  }
}

// ---------- Gyro (MPU-6050 és kompatibilis chipek) ----------
uint8_t gyroCim = 0;                  // 0 = nincs gyro, csak a gombok élnek
float   nulla[3] = {0, 0, 0};         // nyugalmi eltérés, folyamatosan tanulja

bool gyroIr(uint8_t reg, uint8_t ertek) {
  Wire.beginTransmission(gyroCim);
  Wire.write(reg);
  Wire.write(ertek);
  return Wire.endTransmission() == 0;
}

// Szögsebesség fok/s-ban, a három tengelyen
bool gyroOlvas(float g[3]) {
  Wire.beginTransmission(gyroCim);
  Wire.write(0x43);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(gyroCim, (uint8_t)6) != 6) return false;
  for (int i = 0; i < 3; i++) {
    uint8_t felso = Wire.read();
    uint8_t also  = Wire.read();
    g[i] = (int16_t)((felso << 8) | also) / 65.5f;   // +-500 fok/s mérési tartomány
  }
  return true;
}

void gyroIndit() {
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  for (uint8_t cim : {0x68, 0x69}) {
    Wire.beginTransmission(cim);
    if (Wire.endTransmission() == 0) { gyroCim = cim; break; }
  }
  // A chip azonosítóját szándékosan nem ellenőrzi, így az utángyártott is jó.
  if (gyroCim) {
    bool ok = gyroIr(0x6B, 0x01);     // ébresztés
    delay(100);
    ok = ok && gyroIr(0x1A, 0x03);    // zajszűrő, kb. 42 Hz
    ok = ok && gyroIr(0x1B, 0x08);    // +-500 fok/s
    if (!ok) gyroCim = 0;
  }
  if (!gyroCim) {
    Serial.println("Gyro: NEM válaszol, csak a gombok működnek");
    return;
  }
  delay(50);
  float g[3], ossz[3] = {0, 0, 0};
  int db = 0;
  for (int n = 0; n < 100; n++) {
    if (gyroOlvas(g)) {
      for (int i = 0; i < 3; i++) ossz[i] += g[i];
      db++;
    }
    delay(3);
  }
  // Ha indításkor mozgatták, a nagy eltérést nem fogadja el.
  for (int i = 0; i < 3 && db > 0; i++) {
    float atlag = ossz[i] / db;
    if (fabsf(atlag) < 20.0f) nulla[i] = atlag;
  }
  Serial.println("Gyro: rendben");
}

void mutatoKezeles() {
  static bool lent = false, varKattintas = false;
  static uint32_t valtozas = 0, lenyomas = 0, elozoRovid = 0, elozoMeres = 0;
  static float maradekX = 0, maradekY = 0;
  static float elozoG[3] = {0, 0, 0};
  static uint32_t nyugalomKezdet = 0;

  bool most = digitalRead(PIN_MUTATO) == LOW;
  if (most != lent && millis() - valtozas > 30) {
    lent = most;
    valtozas = millis();
    utolsoHasznalat = millis();
    if (lent) {
      lenyomas = millis();
      maradekX = maradekY = 0;
      varKattintas = elozoRovid != 0 && millis() - elozoRovid < 350;
    } else {
      bool rovid = millis() - lenyomas < 250 && !mutatoFoglalt;
      mutatoFoglalt = false;
      if (rovid && varKattintas) {
        egerKuld(1, 0, 0);
        delay(20);
        egerKuld(0, 0, 0);
        elozoRovid = 0;
      } else {
        elozoRovid = rovid ? millis() : 0;
      }
    }
  }

  if (!gyroCim || millis() - elozoMeres < 15) return;
  float dt = min((millis() - elozoMeres) / 1000.0f, 0.05f);
  elozoMeres = millis();
  float g[3];
  if (!gyroOlvas(g)) return;

  // Ha fél másodperce nyugodt, lassan újratanulja a nullpontot.
  bool nyugodt = true;
  for (int i = 0; i < 3; i++) {
    if (fabsf(g[i] - elozoG[i]) > 1.0f || fabsf(g[i] - nulla[i]) > 6.0f) nyugodt = false;
    elozoG[i] = g[i];
  }
  if (!nyugodt || lent) nyugalomKezdet = millis();
  else if (millis() - nyugalomKezdet > 500) {
    for (int i = 0; i < 3; i++) nulla[i] += 0.02f * (g[i] - nulla[i]);
  }

  // Az első 120 ms-ban áll, hogy a kattintás ne rántsa el a mutatót.
  if (!lent || mutatoFoglalt || millis() - lenyomas < 120) return;
  float vx = VIZSZINTES_ELOJEL * (g[VIZSZINTES_TENGELY] - nulla[VIZSZINTES_TENGELY]);
  float vy = FUGGOLEGES_ELOJEL * (g[FUGGOLEGES_TENGELY] - nulla[FUGGOLEGES_TENGELY]);
  if (fabsf(vx) < HOLTSAV) vx = 0;
  if (fabsf(vy) < HOLTSAV) vy = 0;
  maradekX += vx * dt * ERZEKENYSEG;
  maradekY += vy * dt * ERZEKENYSEG;
  int dx = constrain((int)maradekX, -127, 127);
  int dy = constrain((int)maradekY, -127, 127);
  maradekX = constrain(maradekX - dx, -127.0f, 127.0f);
  maradekY = constrain(maradekY - dy, -127.0f, 127.0f);
  if (dx || dy) {
    egerKuld(0, dx, dy);
    utolsoHasznalat = millis();
  }
}

// ---------- Alvás ----------
void elalszik() {
  Serial.println("Alvás. Előre, Vissza vagy Fekete felébreszt.");
  Serial.flush();
  if (gyroCim) gyroIr(0x6B, 0x40);        // a gyro is aludjon
  uint64_t maszk = 0;
  for (Gomb &g : gombok) {
    maszk |= 1ULL << g.pin;
    rtc_gpio_pullup_en((gpio_num_t)g.pin);
    rtc_gpio_pulldown_dis((gpio_num_t)g.pin);
  }
  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
  esp_sleep_enable_ext1_wakeup(maszk, ESP_EXT1_WAKEUP_ANY_LOW);
  esp_deep_sleep_start();     // ébredéskor a program elölről indul
}

BLECharacteristic *masodikJelentes(BLEHIDDevice *hid, uint8_t azon) {
  BLECharacteristic *c = hid->hidService()->createCharacteristic(
    BLEUUID((uint16_t)0xFFF1), BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  c->*uuidMezo(UuidHozzaferes()) = BLEUUID((uint16_t)0x2A4D);
  BLEDescriptor *leiro = new BLEDescriptor(BLEUUID((uint16_t)0x2908));
  leiro->setAccessPermissions(ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE);
  uint8_t adat[] = {azon, 0x01};          // jelentés száma, 1 = bemenet
  leiro->setValue(adat, sizeof(adat));
  c->addDescriptor(leiro);
  return c;
}

class KapcsolatFigyelo : public BLEServerCallbacks {
  void onConnect(BLEServer *) override {
    kapcsolodva = true;
    Serial.println("Kapcsolódva");
  }
  void onDisconnect(BLEServer *) override {
    kapcsolodva = false;
    Serial.println("Kapcsolat bontva, újra látható vagyok");
    BLEDevice::startAdvertising();
  }
};

void setup() {
  setCpuFrequencyMhz(80);     // kisebb fogyasztás, ehhez bőven elég
  Serial.begin(115200);
  delay(300);
  Serial.println("\nTanari prezenter, v5");
  for (Gomb &g : gombok) {
    rtc_gpio_deinit((gpio_num_t)g.pin);   // alvás után újra sima láb
    pinMode(g.pin, INPUT_PULLUP);
  }
  pinMode(PIN_MUTATO, INPUT_PULLUP);
  delay(10);
  for (Gomb &g : gombok) {                // az ébresztő nyomás ne lapozzon
    g.lent = digitalRead(g.pin) == LOW;
    g.hosszuVolt = true;
  }

  gyroIndit();

  BLEDevice::init("Tanari prezenter");
  BLESecurity biztonsag;
  biztonsag.setCapability(ESP_IO_CAP_NONE);                // nincs kód, csak párosítás
  biztonsag.setAuthenticationMode(true, false, true);      // megjegyzi a párosítást

  BLEServer *szerver = BLEDevice::createServer();
  szerver->setCallbacks(new KapcsolatFigyelo());

  BLEHIDDevice *hid = new BLEHIDDevice(szerver);
  billentyuzet = hid->inputReport(REPORT_AZON);
  eger = masodikJelentes(hid, EGER_AZON);
  hid->manufacturer()->setValue("Espressif");
  hid->pnp(0x02, 0x303A, 0x1001, 0x0100);
  hid->hidInfo(0x00, 0x01);
  hid->reportMap((uint8_t *)kReportMap, sizeof(kReportMap));
  hid->setBatteryLevel(100);                               // nem mért érték
  hid->startServices();

  BLEAdvertising *hirdetes = BLEDevice::getAdvertising();
  hirdetes->setAppearance(HID_KEYBOARD);
  hirdetes->addServiceUUID(hid->hidService()->getUUID());
  hirdetes->setScanResponse(true);
  hirdetes->start();
  Serial.println("Párosítható: Tanari prezenter");
}

void loop() {
  for (Gomb &g : gombok) gombKezeles(g);
  mutatoKezeles();
  if (millis() - utolsoHasznalat >= ALVAS_MS) elalszik();
  delay(2);
}

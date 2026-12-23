#include <AccelStepper.h>
#include <MultiStepper.h>
// WE-R2.4 – Arduino Mega, 7 eksen (J1–J6 + tutucu), Rev 3 pinleri
const int N = 7;
const char* AD[N]      = {"J1", "J2", "J3", "J4", "J5", "J6", "TUT"};
const int LIMIT_PIN[6] = {2, 3, 18, 19, 20, 21};   // J1–J6 sınır anahtarları
const int EN_PIN       = 38;   // bütün sürücülerin EN'i: LOW = açık, HIGH = kapalı
const int ESTOP_PIN    = A0;   // acil stop (gerilim bölücü)
// 1 derece kaç adım: 200 adım x 16 mikroadım x 38,4 redüktör / 360 = 341,33
// Tutucu redüktörsüz varsayıldı: 200 x 16 / 360 = 8,89 (gerçek orana göre değiştir)
const float ADIM_DERECE[N] = {341.33, 341.33, 341.33, 341.33, 341.33, 341.33, 8.89};
const float MAX_HIZ = 1000;    // adım/sn (Mega'da 7 eksen için güvenli sınır)

AccelStepper m[N] = {
  AccelStepper(AccelStepper::DRIVER, 22, 23),   // J1
  AccelStepper(AccelStepper::DRIVER, 24, 25),   // J2
  AccelStepper(AccelStepper::DRIVER, 26, 27),   // J3
  AccelStepper(AccelStepper::DRIVER, 28, 29),   // J4
  AccelStepper(AccelStepper::DRIVER, 30, 31),   // J5
  AccelStepper(AccelStepper::DRIVER, 32, 33),   // J6
  AccelStepper(AccelStepper::DRIVER, 34, 35)    // Tutucu
};
MultiStepper grup;             // bütün eksenleri aynı anda başlatıp aynı anda bitirir
long hedef[N];                 // her eksenin hedef konumu (adım)
bool acil = false;
bool oncekiLim[6];
char satir[20];
int uz = 0;

bool acilBasili() { return analogRead(ESTOP_PIN) < 500; }

void hepsiniDurdur() {         // bütün motorları olduğu yerde durdur
  for (int i = 0; i < N; i++) {
    m[i].setCurrentPosition(m[i].currentPosition());
    hedef[i] = m[i].currentPosition();
  }
}

bool satirOku() {              // seri monitörden bir satır (Enter ile)
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (uz > 0) { satir[uz] = 0; uz = 0; return true; }
    } else if (uz < 19) {
      satir[uz++] = toupper(c);
    }
  }
  return false;
}

void konumYaz() {
  for (int i = 0; i < N; i++) {
    Serial.print(AD[i]); Serial.print(":");
    Serial.print(m[i].currentPosition() / ADIM_DERECE[i], 1); Serial.print("  ");
  }
  Serial.println();
}

void yardim() {
  Serial.println("Komutlar: J1 90 (J1..J6 derece) | G 45 (tutucu) | T (test) | 0 (sifira don)");
  Serial.println("          H (homing) | ? (konumlar) | D (acil stoptan sonra devam)");
}

void git(int i, float derece) {    // bir ekseni verilen dereceye götür
  hedef[i] = lround(derece * ADIM_DERECE[i]);
  grup.moveTo(hedef);
  Serial.print(AD[i]); Serial.print(" -> "); Serial.print(derece); Serial.println(" derece");
}

void homing() {                // her eksen sırayla sınır anahtarına gider
  Serial.println("HOMING: eksen donerken onun butonuna bas (= sinir). Atlamak icin A yaz.");
  for (int i = 0; i < 6; i++) {
    Serial.print(AD[i]); Serial.println(" sinira gidiyor...");
    m[i].setSpeed(-400);                        // yavaşça eksi yöne
    while (digitalRead(LIMIT_PIN[i]) == HIGH) { // anahtar basılana kadar
      if (acilBasili()) { hepsiniDurdur(); return; }
      if (Serial.available() && toupper(Serial.read()) == 'A') break;
      m[i].runSpeed();
    }
    m[i].setCurrentPosition(0);                 // burası artık 0 derece
    hedef[i] = 0;
    Serial.print(AD[i]); Serial.println(" sifirlandi");
  }
  m[6].setCurrentPosition(0);                   // tutucunun anahtarı yok
  hedef[6] = 0;
  Serial.println("HOMING bitti");
}

void komutIsle() {
  if (satir[0] == 'J' && satir[1] >= '1' && satir[1] <= '6') git(satir[1] - '1', atof(satir + 2));
  else if (satir[0] == 'G') git(6, atof(satir + 1));
  else if (strcmp(satir, "H") == 0) homing();
  else if (strcmp(satir, "?") == 0) konumYaz();
  else if (strcmp(satir, "T") == 0) {           // bütün eksenler aynı anda
    float a[N] = {20, 15, -15, 30, 20, 45, 30};
    for (int i = 0; i < N; i++) hedef[i] = lround(a[i] * ADIM_DERECE[i]);
    grup.moveTo(hedef);
    Serial.println("Test hareketi basladi");
  }
  else if (strcmp(satir, "0") == 0) {
    for (int i = 0; i < N; i++) hedef[i] = 0;
    grup.moveTo(hedef);
    Serial.println("Sifira donuluyor");
  }
  else yardim();
}

void setup() {
  Serial.begin(115200);
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);                    // sürücüleri aç
  for (int i = 0; i < 6; i++) { pinMode(LIMIT_PIN[i], INPUT_PULLUP); oncekiLim[i] = false; }
  for (int i = 0; i < N; i++) {
    m[i].setMinPulseWidth(5);                   // DM556 en az 2,5 µs ister
    m[i].setMaxSpeed(MAX_HIZ);
    grup.addStepper(m[i]);
    hedef[i] = 0;
  }
  Serial.println("WE-R2.4 hazir.");
  yardim();
}

void loop() {
  // 1) Acil stop: her şeyden önce
  if (acilBasili()) {
    if (!acil) {
      hepsiniDurdur();
      digitalWrite(EN_PIN, HIGH);               // sürücüleri kapat
      acil = true;
      Serial.println("ACIL STOP - motorlar kapali. Devam icin D yaz.");
    }
    return;
  }
  if (acil) {                                   // bırakıldı ama kendiliğinden başlama
    if (satirOku() && strcmp(satir, "D") == 0) {
      acil = false;
      digitalWrite(EN_PIN, LOW);
      Serial.println("Devam");
    }
    return;
  }
  // 2) Sınır anahtarları: eksen sınıra doğru giderken basılırsa o ekseni durdur
  for (int i = 0; i < 6; i++) {
    bool bas = (digitalRead(LIMIT_PIN[i]) == LOW);
    if (bas && !oncekiLim[i]) {
      Serial.print(AD[i]); Serial.print(" sinir anahtari basili");
      if (m[i].distanceToGo() < 0) {
        m[i].setCurrentPosition(m[i].currentPosition());
        hedef[i] = m[i].currentPosition();
        Serial.print(" -> eksen durduruldu");
      }
      Serial.println();
    }
    oncekiLim[i] = bas;
  }
  // 3) Komutlar ve hareket
  if (satirOku()) komutIsle();
  grup.run();
}
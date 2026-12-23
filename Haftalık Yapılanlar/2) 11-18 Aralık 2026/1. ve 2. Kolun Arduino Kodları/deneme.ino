#include <AccelStepper.h>   // Step motoru ivmeli (yumuşak) sürmek için kütüphane
// ---- Pin tanımları (Rev 3 şemasıyla aynı) ----
const int STEP_PIN  = 22;   // J1 sürücüsüne adım sinyali
const int DIR_PIN   = 23;   // J1 sürücüsüne yön sinyali
const int LIMIT_PIN = 2;    // J1 sınır anahtarı (kesme destekli pin)
const int ESTOP_PIN = A0;   // Acil stop: gerilim bölücüden gelen analog okuma

const long MESAFE = 3200;   // 1/16 mikroadımda motorun 1 tam turu

// DRIVER modu: sürücü STEP + DIR olmak üzere 2 pinle kontrol edilir
AccelStepper m(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

bool acilStopta     = false; // Şu an acil stop durumunda mıyız?
bool oncekiAnahtar  = false; // Sınır anahtarının bir önceki durumu

void setup() {
  Serial.begin(115200);              // Seri monitör haberleşmesi
  pinMode(LIMIT_PIN, INPUT_PULLUP);  // Dahili pull-up: basılınca LOW okunur
  m.setMinPulseWidth(5);   // DM556 için en az 2,5 µs adım darbesi gerekir, 5 µs verildi
  m.setMaxSpeed(1600);     // En yüksek hız (adım/sn)
  m.setAcceleration(800);  // İvme (adım/sn²) – ani kalkış olmasın
  m.moveTo(MESAFE);        // İlk hedef: 1 tur ileri
  Serial.println("Hazir. Acil stoptan sonra devam icin D yaz.");
}

void loop() {
  // 1) ACİL STOP KONTROLÜ – her şeyden önce gelir
  if (analogRead(ESTOP_PIN) < 500) {          // Gerilim düştü = acil stop basılı
    if (!acilStopta) {                        // Sadece ilk anda bir kez çalış
      m.setCurrentPosition(m.currentPosition()); // Motoru olduğu yerde anında durdur
      Serial.println("ACIL STOP");
      acilStopta = true;
    }
    return;                                   // Döngünün geri kalanını çalıştırma
  }

  // 2) Acil stop bırakıldıysa kendiliğinden başlama, kullanıcıdan "D" bekle
  if (acilStopta) {
    if (Serial.available() && toupper(Serial.read()) == 'D') {
      acilStopta = false;
      Serial.println("Devam");
    }
    return;
  }

  // 3) SINIR ANAHTARI – sadece basıldığı ilk anda mesaj yaz
  bool anahtar = (digitalRead(LIMIT_PIN) == LOW);
  if (anahtar && !oncekiAnahtar) Serial.println("J1 sinir anahtari basili");
  oncekiAnahtar = anahtar;

  // 4) İLERİ-GERİ HAREKET – hedefe varınca yön değiştir
  if (m.distanceToGo() == 0) {
    if (m.currentPosition() >= MESAFE) m.moveTo(-MESAFE); // 1 tur geri
    else                               m.moveTo(MESAFE);  // 1 tur ileri
  }
  m.run();   // Her döngüde gerekirse 1 adım at (motoru hareket ettiren satır)
}

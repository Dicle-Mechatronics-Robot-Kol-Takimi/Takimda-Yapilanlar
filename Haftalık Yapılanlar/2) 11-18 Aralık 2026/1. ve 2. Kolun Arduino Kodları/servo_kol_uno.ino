#include <Servo.h>
// Servolu ve Arduinolu Robotik Kol – Arduino Uno
// Eklemler: taban, omuz (2 servo), dirsek, bilek, el dönüş, tutucu
const int N = 6;
const char* AD[N]      = {"Taban", "Omuz", "Dirsek", "Bilek", "ElDonus", "Tutucu"};
const int SERVO_PIN[N] = {2, 3, 5, 6, 7, 8};
const int OMUZ2_PIN    = 4;                      // omuzun ikinci servosu (ters döner)
const int POT_PIN[N]   = {A0, A1, A2, A3, A4, A5};
const int MIN_ACI[N]   = {0, 0, 0, 0, 0, 0};             // kol monte edilince
const int MAX_ACI[N]   = {180, 180, 180, 180, 180, 180}; // çarpmayan aralığa daralt

Servo s[N];
Servo omuz2;
int aci[N];                       // servonun şu anki açısı
unsigned long tAdim = 0, tYaz = 0;

// Potu (0–1023) açıya (MIN–MAX) çevirir
int potAci(int i) {
  return map(analogRead(POT_PIN[i]), 0, 1023, MIN_ACI[i], MAX_ACI[i]);
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < N; i++) {
    aci[i] = potAci(i);           // açılışta pot neredeyse oradan başla
    s[i].attach(SERVO_PIN[i]);
    s[i].write(aci[i]);
  }
  omuz2.attach(OMUZ2_PIN);
  omuz2.write(180 - aci[1]);      // karşılıklı monte edildiği için ters açı
  Serial.println("Servo kol hazir. Potlari cevir.");
}

void loop() {
  // Her 15 ms'de bir her servo hedefine 1 derece yaklaşır → yumuşak hareket
  if (millis() - tAdim >= 15) {
    tAdim = millis();
    for (int i = 0; i < N; i++) {
      int hedef = potAci(i);
      if (aci[i] < hedef) aci[i]++;
      else if (aci[i] > hedef) aci[i]--;
      s[i].write(aci[i]);
    }
    omuz2.write(180 - aci[1]);
  }
  // Yarım saniyede bir açıları seri monitöre yaz
  if (millis() - tYaz >= 500) {
    tYaz = millis();
    for (int i = 0; i < N; i++) {
      Serial.print(AD[i]); Serial.print(":"); Serial.print(aci[i]); Serial.print("  ");
    }
    Serial.println();
  }
}
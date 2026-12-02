// ============================================================================
// 1. LIBRARY YANG DIGUNAKAN
// ============================================================================
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include <math.h>

// ============================================================================
// 2. KONFIGURASI HARDWARE & PEMETAAN PIN ESP32
// ============================================================================
// Layar OLED 0.96" I2C (SDA = GPIO 21, SCL = GPIO 22)
#define SCREEN_WIDTH   128
#define SCREEN_HEIGHT  64
#define OLED_RESET     -1
#define OLED_ADDR      0x3C

// Sensor Input
#define DHT_PIN        4     // Sensor DHT11 (Suhu & Kelembapan Udara)
#define DHTTYPE        DHT11
#define TRIG_PIN       5     // Ultrasonik HC-SR04 (Trigger)
#define ECHO_PIN       18    // Ultrasonik HC-SR04 (Echo)
#define SOIL_PIN       34    // Capacitive Soil Moisture (ADC1 Input-Only)

// Aktuator & Indikator Output
#define RELAY_PIN      26    // Modul Relay 1-Channel (Pompa Air)
#define SERVO_PIN      27    // Motor Servo (Katup Pengalih Air Hujan)
#define BUZZER_PIN     19    // Buzzer Alarm Air Habis
#define LED_MERAH      12    // Indikator Alarm / Error Tandon
#define LED_KUNING     14    // Indikator Mode Menu / Tandon Penuh
#define LED_HIJAU      13    // Indikator Pompa Menyiram (ON)

// Kontrol Input (Rotary Encoder KY-040)
#define ENCODER_CLK    32    // Arah Putaran
#define ENCODER_DT     33    // Arah Putaran
#define ENCODER_SW     25    // Tombol Klik Tengah

// Mode Logika Relay
// 1 = Active-HIGH (HIGH = ON, LOW = OFF)
// 2 = Active-LOW Anti-Bocor 3.3V->5V (OUTPUT LOW = ON, INPUT = OFF total)
#define MODE_RELAY     1

// ============================================================================
// 3. KONSTANTA KALIBRASI & INTERVAL WAKTU
// ============================================================================
// Kalibrasi Soil Moisture (Hasil Pengukuran ADC 12-bit)
const int ADC_KERING          = 2525; // Nilai ADC saat media kering (0%)
const int ADC_BASAH           = 1080; // Nilai ADC saat media basah (100%)

// Kalibrasi Tinggi Tandon Air (HC-SR04 dalam cm)
const int JARAK_TANDON_KOSONG = 30;   // Jarak sensor ke dasar tandon (0%)
const int JARAK_TANDON_PENUH  = 5;    // Jarak sensor ke permukaan penuh (100%)
const int BATAS_TANDON_PENUH  = 90;   // % volume untuk menutup katup servo
const int BATAS_TANDON_KOSONG = 10;   // % volume minimal agar pompa boleh nyala

// Interval Eksekusi Non-Blocking (milidetik)
const unsigned long INTERVAL_SENSOR = 500;  // Baca Soil & Tandon tiap 0,5 detik
const unsigned long INTERVAL_DHT    = 2000; // Baca DHT11 tiap 2 detik (sesuai datasheet)
const unsigned long INTERVAL_SERIAL = 1000; // Cetak log Serial tiap 1 detik
const unsigned long DEBOUNCE_KLIK   = 60;   // Filter anti-noise tombol SW (60 ms)
const unsigned long DEBOUNCE_PUTAR  = 5;    // Filter pantulan mekanis Rotary (5 ms)

// ============================================================================
// 4. OBJEK, STATE MACHINE, & VARIABEL GLOBAL
// ============================================================================
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
DHT dht(DHT_PIN, DHTTYPE);
Servo diverterServo;
Preferences preferences;

// Daftar Kondisi (State) Layar & Menu
enum MenuState {
  STATE_STANDBY,       // Layar utama monitoring
  STATE_MAIN_MENU,     // Daftar pilihan menu pengaturan
  STATE_SET_SOIL_MIN,  // Ubah batas minimal kelembapan tanah
  STATE_SET_SOIL_MAX,  // Ubah batas maksimal kelembapan tanah
  STATE_SET_HUM_MIN,   // Ubah batas minimal kelembapan udara
  STATE_SET_HUM_MAX,   // Ubah batas maksimal kelembapan udara
  STATE_SET_TEMP_MIN,  // Ubah batas minimal suhu udara
  STATE_SET_TEMP_MAX   // Ubah batas maksimal suhu udara
};

MenuState currentState = STATE_STANDBY;
int menuCursor = 0; // 0: Tanah, 1: Udara, 2: Suhu, 3: Kembali

// Parameter Batas Min-Max (Disimpan Permanen di Memori NVS ESP32)
int soilMin = 40, soilMax = 75;
int humMin  = 60, humMax  = 80;
int tempMin = 25, tempMax = 32;

// Data Pembacaan Sensor & Status Sistem
float temp              = 0.0;
float hum               = 0.0;
int rawSoilADC          = 0;
int soilMoisture        = 0;
int waterVolume         = 0;
bool sensorTandonValid  = false;
bool isPumping          = false;
bool isWaterEmptyAlert  = false;

// Variabel Timer & Status Input Rotary
int lastClk                  = HIGH;
bool lastSwState             = HIGH;
bool swTriggered             = false;
bool needMenuRedraw          = true;
unsigned long swPressStart   = 0;
unsigned long lastRotaryTime = 0;
unsigned long lastSensorRead = 0;
unsigned long lastDhtRead    = 0;
unsigned long lastSerialTime = 0;

// ============================================================================
// 5. SETUP (INISIALISASI AWAL SAAT ESP32 MENYALA)
// ============================================================================
void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  inisialisasiPin();
  muatMemoriPengaturan();

  dht.begin();
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println(F("[ERROR] Gagal mendeteksi OLED SSD1306!"));
    for (;;); // Berhenti jika OLED tidak terdeteksi
  }

  cetakHeaderSerial();
  tampilSplashScreen();
}

// ============================================================================
// 6. LOOP UTAMA (ALUR EKSEKUSI BERULANG)
// ============================================================================
void loop() {
  bacaKlikRotary();

  if (currentState == STATE_STANDBY) {
    jalankanModeMonitoring();
  } else {
    jalankanModeMenu();
  }
}

void jalankanModeMonitoring() {
  unsigned long sekarang = millis();

  // Baca DHT11 sesuai interval aman (2 detik)
  if (lastDhtRead == 0 || (sekarang - lastDhtRead >= INTERVAL_DHT)) {
    bacaSensorDHT();
    lastDhtRead = sekarang;
  }

  // Baca Soil, Tandon, proses kontrol pompa/servo, dan perbarui OLED (0,5 detik)
  if (lastSensorRead == 0 || (sekarang - lastSensorRead >= INTERVAL_SENSOR)) {
    bacaSensorTanah();
    bacaSensorTandon();
    kontrolSmartWater();
    tampilStandby();
    lastSensorRead = sekarang;
  }

  // Cetak laporan monitoring ke Serial Monitor (1 detik)
  if (sekarang - lastSerialTime >= INTERVAL_SERIAL) {
    cetakSerialMonitor();
    lastSerialTime = sekarang;
  }
}

void jalankanModeMenu() {
  // Demi keamanan, matikan pompa saat pengguna mengubah pengaturan
  aturPompa(false);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(LED_HIJAU, LOW);
  digitalWrite(LED_MERAH, LOW);
  digitalWrite(LED_KUNING, HIGH);

  bacaPutaranRotary();

  // Gambar ulang OLED hanya jika ada perpindahan menu atau perubahan angka
  if (needMenuRedraw) {
    tampilLayarMenu();
    needMenuRedraw = false;
  }
}

// ============================================================================
// 7. FUNGSI INISIALISASI & MEMORI PERMANEN (PREFERENCES / NVS)
// ============================================================================
void inisialisasiPin() {
  aturPompa(false); // Pastikan relay mati sejak awal booting

  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(LED_MERAH, OUTPUT);
  pinMode(LED_KUNING, OUTPUT);
  pinMode(LED_HIJAU, OUTPUT);

  pinMode(ECHO_PIN, INPUT);
  pinMode(ENCODER_CLK, INPUT_PULLUP);
  pinMode(ENCODER_DT, INPUT_PULLUP);
  pinMode(ENCODER_SW, INPUT_PULLUP);

  digitalWrite(TRIG_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(LED_MERAH, LOW);
  digitalWrite(LED_KUNING, LOW);
  digitalWrite(LED_HIJAU, LOW);

  diverterServo.attach(SERVO_PIN);
  diverterServo.write(0); // Posisi awal katup terbuka ke tandon
}

void muatMemoriPengaturan() {
  preferences.begin("smartwater", false);
  soilMin = preferences.getInt("soilMin", 40);
  soilMax = preferences.getInt("soilMax", 75);
  humMin  = preferences.getInt("humMin", 60);
  humMax  = preferences.getInt("humMax", 80);
  tempMin = preferences.getInt("tempMin", 25);
  tempMax = preferences.getInt("tempMax", 32);
}

// ============================================================================
// 8. MODUL PEMBACAAN SENSOR
// ============================================================================
void bacaSensorDHT() {
  float suhuBaru = dht.readTemperature();
  float humBaru  = dht.readHumidity();

  // Simpan nilai baru hanya jika valid (bukan NaN)
  if (!isnan(suhuBaru)) temp = suhuBaru;
  if (!isnan(humBaru))  hum  = humBaru;
}

void bacaSensorTanah() {
  // Rata-rata 5 sampel ADC untuk meredam noise sinyal analog
  long totalADC = 0;
  for (int i = 0; i < 5; i++) {
    totalADC += analogRead(SOIL_PIN);
    delay(2);
  }
  rawSoilADC = totalADC / 5;

  // Konversi nilai ADC terkalibrasi ke persentase 0% - 100%
  float persen = ((float)(ADC_KERING - rawSoilADC) /
                  (ADC_KERING - ADC_BASAH)) * 100.0;
  soilMoisture = (int)round(constrain(persen, 0.0, 100.0));
}

void bacaSensorTandon() {
  // Kirim pulsa trigger 10 mikrodetik ke HC-SR04
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long durasi = pulseIn(ECHO_PIN, HIGH, 30000); // Timeout 30 ms

  if (durasi == 0) {
    sensorTandonValid = false;
    waterVolume = 0;
  } else {
    sensorTandonValid = true;
    float jarakCm = (durasi * 0.0343) / 2.0;
    waterVolume = map((int)jarakCm, JARAK_TANDON_KOSONG, JARAK_TANDON_PENUH, 0, 100);
    waterVolume = constrain(waterVolume, 0, 100);
  }
}

// ============================================================================
// 9. MODUL KONTROL AKTUATOR (POMPA, SERVO, ALARM)
// ============================================================================
void aturPompa(bool nyala) {
  #if MODE_RELAY == 1
    pinMode(RELAY_PIN, OUTPUT);
    digitalWrite(RELAY_PIN, nyala ? HIGH : LOW);
  #else
    if (nyala) {
      pinMode(RELAY_PIN, OUTPUT);
      digitalWrite(RELAY_PIN, LOW);
    } else {
      pinMode(RELAY_PIN, INPUT); // Putus arus agar relay 5V mati total
    }
  #endif
}

void kontrolSmartWater() {
  // A. Kontrol Katup Servo Air Hujan
  if (sensorTandonValid && waterVolume >= BATAS_TANDON_PENUH) {
    diverterServo.write(90);        // Tutup jalur tandon (alihkan luapan air)
    digitalWrite(LED_KUNING, HIGH);
  } else {
    diverterServo.write(0);         // Buka jalur masuk ke tandon
    digitalWrite(LED_KUNING, LOW);
  }

  // B. Proteksi Pompa Jika Sensor Tandon Error atau Air <= 10%
  if (!sensorTandonValid || waterVolume <= BATAS_TANDON_KOSONG) {
    isPumping = false;
    isWaterEmptyAlert = true;
    aturPompa(false);
    digitalWrite(LED_HIJAU, LOW);

    // Kedipkan LED Merah & Buzzer sebagai peringatan
    bool statusAlarm = !digitalRead(LED_MERAH);
    digitalWrite(LED_MERAH, statusAlarm);
    digitalWrite(BUZZER_PIN, statusAlarm);
    return;
  }

  // C. Kondisi Tandon Aman -> Matikan Alarm
  isWaterEmptyAlert = false;
  digitalWrite(LED_MERAH, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  // D. Logika Histeresis Penyiraman (Berdasarkan Kelembapan Tanah)
  if (soilMoisture <= soilMin && !isPumping) {
    isPumping = true;
    Serial.println(F("\n[PENYIRAMAN] TANAH KERING -> POMPA ON"));
  } else if (soilMoisture >= soilMax && isPumping) {
    isPumping = false;
    Serial.println(F("\n[PENYIRAMAN] TARGET TERCAPAI -> POMPA OFF"));
  }

  // E. Eksekusi Status ke Relay & LED Hijau
  aturPompa(isPumping);
  digitalWrite(LED_HIJAU, isPumping ? HIGH : LOW);
}

// ============================================================================
// 10. MODUL INPUT ROTARY ENCODER (KLIK & PUTAR)
// ============================================================================
void bacaKlikRotary() {
  bool currentSw = digitalRead(ENCODER_SW);

  if (currentSw == LOW) {
    if (lastSwState == HIGH) {
      swPressStart = millis();
      swTriggered = false;
    } else if (!swTriggered && (millis() - swPressStart >= DEBOUNCE_KLIK)) {
      swTriggered = true;
      prosesAksiKlik();
    }
  } else {
    swTriggered = false;
  }

  lastSwState = currentSw;
}

void prosesAksiKlik() {
  switch (currentState) {
    case STATE_STANDBY:
      menuCursor = 0;
      currentState = STATE_MAIN_MENU;
      needMenuRedraw = true;
      Serial.println(F("\n[MENU] Masuk ke Menu Pengaturan Utama"));
      break;

    case STATE_MAIN_MENU:
      if (menuCursor == 0) {
        currentState = STATE_SET_SOIL_MIN;
        Serial.printf("[MENU] Atur Lembap Tanah MIN (Saat ini: %d%%)\n", soilMin);
      } else if (menuCursor == 1) {
        currentState = STATE_SET_HUM_MIN;
        Serial.printf("[MENU] Atur Lembap Udara MIN (Saat ini: %d%%)\n", humMin);
      } else if (menuCursor == 2) {
        currentState = STATE_SET_TEMP_MIN;
        Serial.printf("[MENU] Atur Suhu Udara MIN (Saat ini: %dC)\n", tempMin);
      } else {
        kembaliKeStandby();
        Serial.println(F("[MENU] Kembali ke Layar Monitoring\n"));
        return;
      }
      needMenuRedraw = true;
      break;

    case STATE_SET_SOIL_MIN:
      if (soilMax <= soilMin) soilMax = constrain(soilMin + 5, 5, 100);
      currentState = STATE_SET_SOIL_MAX;
      needMenuRedraw = true;
      Serial.printf("[MENU] Lanjut Lembap Tanah MAX (Saat ini: %d%%)\n", soilMax);
      break;

    case STATE_SET_SOIL_MAX:
      preferences.putInt("soilMin", soilMin);
      preferences.putInt("soilMax", soilMax);
      Serial.printf("[SIMPAN] Lembap Tanah: %d%% - %d%%\n\n", soilMin, soilMax);
      tampilNotifSimpan("LEMBAP TANAH", soilMin, soilMax, "%");
      kembaliKeStandby();
      break;

    case STATE_SET_HUM_MIN:
      if (humMax <= humMin) humMax = constrain(humMin + 5, 5, 100);
      currentState = STATE_SET_HUM_MAX;
      needMenuRedraw = true;
      Serial.printf("[MENU] Lanjut Lembap Udara MAX (Saat ini: %d%%)\n", humMax);
      break;

    case STATE_SET_HUM_MAX:
      preferences.putInt("humMin", humMin);
      preferences.putInt("humMax", humMax);
      Serial.printf("[SIMPAN] Lembap Udara: %d%% - %d%%\n\n", humMin, humMax);
      tampilNotifSimpan("LEMBAP UDARA", humMin, humMax, "%");
      kembaliKeStandby();
      break;

    case STATE_SET_TEMP_MIN:
      if (tempMax <= tempMin) tempMax = constrain(tempMin + 2, 15, 50);
      currentState = STATE_SET_TEMP_MAX;
      needMenuRedraw = true;
      Serial.printf("[MENU] Lanjut Suhu Udara MAX (Saat ini: %dC)\n", tempMax);
      break;

    case STATE_SET_TEMP_MAX:
      preferences.putInt("tempMin", tempMin);
      preferences.putInt("tempMax", tempMax);
      Serial.printf("[SIMPAN] Suhu Udara: %dC - %dC\n\n", tempMin, tempMax);
      tampilNotifSimpan("SUHU UDARA", tempMin, tempMax, "C");
      kembaliKeStandby();
      break;
  }
}

void kembaliKeStandby() {
  currentState = STATE_STANDBY;
  lastSensorRead = 0; // Paksa layar standby langsung tampil tanpa menunggu 500 ms
}

void bacaPutaranRotary() {
  int newClk = digitalRead(ENCODER_CLK);

  if (newClk != lastClk && newClk == LOW) {
    if (millis() - lastRotaryTime >= DEBOUNCE_PUTAR) {
      lastRotaryTime = millis();
      int step = (digitalRead(ENCODER_DT) == HIGH) ? 1 : -1;

      switch (currentState) {
        case STATE_MAIN_MENU: {
          menuCursor = (menuCursor + step + 4) % 4; // Siklus 0-3
          const char* label[] = {"1. Lembap Tanah", "2. Lembap Udara", "3. Suhu Udara", "4. Kembali"};
          Serial.printf("[ROTARY] Kursor -> %s\n", label[menuCursor]);
          break;
        }
        case STATE_SET_SOIL_MIN:
          soilMin = constrain(soilMin + step, 0, 95);
          Serial.printf("[ROTARY] Lembap Tanah MIN: %d%%\n", soilMin);
          break;
        case STATE_SET_SOIL_MAX:
          soilMax = constrain(soilMax + step, soilMin + 1, 100);
          Serial.printf("[ROTARY] Lembap Tanah MAX: %d%%\n", soilMax);
          break;
        case STATE_SET_HUM_MIN:
          humMin = constrain(humMin + step, 0, 95);
          Serial.printf("[ROTARY] Lembap Udara MIN: %d%%\n", humMin);
          break;
        case STATE_SET_HUM_MAX:
          humMax = constrain(humMax + step, humMin + 1, 100);
          Serial.printf("[ROTARY] Lembap Udara MAX: %d%%\n", humMax);
          break;
        case STATE_SET_TEMP_MIN:
          tempMin = constrain(tempMin + step, 10, 48);
          Serial.printf("[ROTARY] Suhu Udara MIN: %dC\n", tempMin);
          break;
        case STATE_SET_TEMP_MAX:
          tempMax = constrain(tempMax + step, tempMin + 1, 50);
          Serial.printf("[ROTARY] Suhu Udara MAX: %dC\n", tempMax);
          break;
        default:
          break;
      }
      needMenuRedraw = true;
    }
  }

  lastClk = newClk;
}

// ============================================================================
// 11. MODUL TAMPILAN LAYAR OLED 0.96"
// ============================================================================
void tampilSplashScreen() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.drawRect(0, 0, 128, 64, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(16, 18);
  display.println("SMART WATER MGMT");
  display.setCursor(22, 34);
  display.println("Sistem Anggrek");
  display.display();
  delay(1500);
}

void gambarHeader(const char* judul) {
  display.fillRect(0, 0, 128, 11, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  display.setTextSize(1);

  int16_t x1, y1;
  uint16_t w, h;
  display.getTextBounds(judul, 0, 0, &x1, &y1, &w, &h);
  display.setCursor((128 - w) / 2, 2);
  display.println(judul);

  display.setTextColor(SSD1306_WHITE);
}

void tampilStandby() {
  display.clearDisplay();
  gambarHeader("MONITORING ANGGREK");

  display.setTextSize(1);
  display.setCursor(2, 13);
  display.printf("Suhu Udara : %.1f C\n", temp);

  display.setCursor(2, 22);
  display.printf("Lembap Udr : %.1f %%\n", hum);

  display.setCursor(2, 31);
  display.printf("Lembap Tnh : %d %%\n", soilMoisture);

  display.setCursor(2, 40);
  if (sensorTandonValid) {
    display.printf("Air Tandon : %d %%\n", waterVolume);
  } else {
    display.println("Air Tandon : ERROR");
  }

  display.drawLine(0, 50, 128, 50, SSD1306_WHITE);
  display.setCursor(2, 54);
  if (!sensorTandonValid) {
    display.print("CEK SENSOR TANDON!");
  } else if (isWaterEmptyAlert) {
    display.print("AIR RENDAH! PMP:OFF");
  } else if (isPumping) {
    display.print("STATUS: MENYIRAM");
  } else {
    display.print("STATUS: BERHENTI");
  }

  display.display();
}

void tampilLayarMenu() {
  display.clearDisplay();

  switch (currentState) {
    case STATE_MAIN_MENU:
      gambarHeader("MENU PENGATURAN");
      display.setCursor(2, 13);
      display.printf("%sTanah (%d-%d%%)\n", (menuCursor == 0) ? "> " : "  ", soilMin, soilMax);
      display.setCursor(2, 22);
      display.printf("%sUdara (%d-%d%%)\n", (menuCursor == 1) ? "> " : "  ", humMin, humMax);
      display.setCursor(2, 31);
      display.printf("%sSuhu  (%d-%dC)\n",  (menuCursor == 2) ? "> " : "  ", tempMin, tempMax);
      display.setCursor(2, 40);
      display.printf("%sKembali\n",         (menuCursor == 3) ? "> " : "  ");
      display.drawLine(0, 50, 128, 50, SSD1306_WHITE);
      display.setCursor(2, 54);
      display.print("Putar:Pilih   Klik:OK");
      break;

    case STATE_SET_SOIL_MIN:
      gambarLayarInput("LEMBAP TANAH", "Batas Minimal:", soilMin, "%", "Klik: Lanjut ke Max");
      break;
    case STATE_SET_SOIL_MAX:
      gambarLayarInput("LEMBAP TANAH", "Batas Maksimal:", soilMax, "%", "Klik: Simpan Data");
      break;
    case STATE_SET_HUM_MIN:
      gambarLayarInput("LEMBAP UDARA", "Batas Minimal:", humMin, "%", "Klik: Lanjut ke Max");
      break;
    case STATE_SET_HUM_MAX:
      gambarLayarInput("LEMBAP UDARA", "Batas Maksimal:", humMax, "%", "Klik: Simpan Data");
      break;
    case STATE_SET_TEMP_MIN:
      gambarLayarInput("SUHU UDARA", "Batas Minimal:", tempMin, "C", "Klik: Lanjut ke Max");
      break;
    case STATE_SET_TEMP_MAX:
      gambarLayarInput("SUHU UDARA", "Batas Maksimal:", tempMax, "C", "Klik: Simpan Data");
      break;
    default:
      break;
  }

  display.display();
}

void gambarLayarInput(const char* judul, const char* subjudul, int nilai, const char* satuan, const char* footer) {
  gambarHeader(judul);
  display.setCursor(18, 15);
  display.println(subjudul);

  display.drawRoundRect(28, 25, 72, 22, 3, SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(40, 29);
  display.print(nilai);
  display.print(satuan);

  display.setTextSize(1);
  display.drawLine(0, 50, 128, 50, SSD1306_WHITE);
  display.setCursor(12, 54);
  display.println(footer);
}

void tampilNotifSimpan(const char* kategori, int minVal, int maxVal, const char* satuan) {
  display.clearDisplay();
  gambarHeader("BERHASIL DISIMPAN");
  display.setCursor(25, 18);
  display.println(kategori);

  display.setTextSize(2);
  display.setCursor(22, 34);
  display.printf("%d-%d%s\n", minVal, maxVal, satuan);
  display.display();
  delay(1200);
}

// ============================================================================
// 12. MODUL LOG SERIAL MONITOR
// ============================================================================
void cetakHeaderSerial() {
  Serial.println(F("=================================================="));
  Serial.println(F("   SISTEM MONITORING & PENYIRAMAN ANGGREK AKTIF   "));
  Serial.println(F("=================================================="));
  Serial.printf("[RELAY]     Mode Aktif             : MODE %d\n", MODE_RELAY);
  Serial.printf("[KALIBRASI] ADC Kering: %d | ADC Basah: %d\n", ADC_KERING, ADC_BASAH);
  Serial.printf("[MEMORI]    Lembap Tanah           : %d%% - %d%%\n", soilMin, soilMax);
  Serial.printf("[MEMORI]    Lembap Udara           : %d%% - %d%%\n", humMin, humMax);
  Serial.printf("[MEMORI]    Suhu Udara             : %dC - %dC\n", tempMin, tempMax);
  Serial.println(F("--------------------------------------------------"));
}

void cetakSerialMonitor() {
  Serial.println(F("========================================"));
  Serial.println(F("[MONITORING SENSOR]"));
  Serial.printf("Suhu Udara       : %.1f C\n", temp);
  Serial.printf("Kelembapan Udara : %.1f %%\n", hum);
  Serial.printf("ADC Tanah        : %d\n", rawSoilADC);
  Serial.printf("Kelembapan Tanah : %d %%\n", soilMoisture);
  Serial.printf("Batas Siram      : %d %% | Berhenti : %d %%\n", soilMin, soilMax);
  Serial.printf("Air Tandon       : %d %%\n", waterVolume);
  Serial.printf("Servo            : %s\n", (waterVolume >= BATAS_TANDON_PENUH) ? "TUTUP" : "BUKA");
  Serial.println(F("----------------------------------------"));

  if (!sensorTandonValid) {
    Serial.println(F("[PERINGATAN] SENSOR TANDON TIDAK VALID"));
    Serial.println(F("[POMPA] OFF - PERIKSA HC-SR04"));
  } else if (isWaterEmptyAlert) {
    Serial.println(F("[PERINGATAN] AIR TANDON HABIS / RENDAH"));
    Serial.println(F("[POMPA] OFF - PENYIRAMAN DIBATALKAN"));
  } else if (isPumping) {
    Serial.println(F("[STATUS] TANAH MEMBUTUHKAN AIR"));
    Serial.println(F("[POMPA] ON - SEDANG MENYIRAM"));
  } else {
    Serial.println(F("[STATUS] KELEMBAPAN TANAH CUKUP"));
    Serial.println(F("[POMPA] OFF - TIDAK MENYIRAM"));
  }
  Serial.println(F("========================================"));
}
#define BLYNK_TEMPLATE_ID "TMPL62_B-Ow5F"
#define BLYNK_TEMPLATE_NAME "Tempat Sampah Pintar"
#define BLYNK_AUTH_TOKEN "7Vk2GEiIF9YCRHQ33cgi_80X3Kxtnnw-"
#define BLYNK_PRINT Serial

#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include <Tempat_Sampah_Pintar_inferencing.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <BlynkSimpleEsp32.h>
#include <PubSubClient.h>
#include <ESP32Servo.h>
#include <ESP_I2S.h>
#include <time.h>

// --- KONFIGURASI JARINGAN ---
char ssid[] = "Y";
char pass[] = "1234567891";
const char* mqtt_server = "test.mosquitto.org";
const int mqtt_port = 1883;
const char* topic_publish = "esp32/proyek/status";
const char* topic_subscribe = "esp32/proyek/kontrol";
const char* ntpServer = "pool.ntp.org";

WiFiClient espClient;
PubSubClient mqttClient(espClient);
BlynkTimer timer;
Servo myServo;
I2SClass I2S;

// --- PIN HARDWARE ---
const int trigPin = 5, echoPin = 18, servoPin = 13, buzzerPin = 27;
#define I2S_WS 21
#define I2S_SCK 4
#define I2S_SD 2

// --- PARAMETER ULTRASONIK (Anti-Spike) ---
const int JARAK_MIN_VALID = 3;          // Abaikan noise < 3 cm
const int JARAK_BUKA = 12;              // Jarak tangan (< 12 cm)
const int KONFIRMASI_ULTRASONIK = 6;    // Wajib 6x bacaan median valid berturut-turut

// --- PARAMETER AUDIO AI & FILTER DSP ---
const float AMBANG_BUKA = 0.60;         // Minimal 60%
const float AMBANG_MAKS_NOISE = 0.25;   // Tolak jika noise > 25%
const float AMBANG_MAKS_UNKNOWN = 0.30; // Tolak jika unknown > 30%
const float SELISIH_UNGGUL = 0.30;      // Skor "buka" unggul >= 30% dari label lain
const int KONFIRMASI_BUKA = 1;          // 1x deteksi bersih langsung buka

const int AMBANG_VOLUME_MIN_BASE = 1000;// Diturunkan agar suara normal selalu terbaca
const int AMBANG_VOLUME_MAX = 6500;     // Abaikan clipping / teriakan ekstrem
const unsigned long durasiBuka = 3000;
const unsigned long JEDA_ANTAR_AI = 50; // Dipercepat agar responsif real-time

// --- VARIABEL GLOBAL & STATUS ---
const int SLICE_SAMPLES = EI_CLASSIFIER_RAW_SAMPLE_COUNT / 3;
const int START_SLICE_IDX = EI_CLASSIFIER_RAW_SAMPLE_COUNT - SLICE_SAMPLES;

volatile int distance = 0;
int jarakTerakhirKirim = -1, hitunganUltrasonik = 0;
volatile int jumlahTerbuka = 0;
volatile unsigned long waktuTerakhirTerpicu = 0, waktuTerakhirTutup = 0;
unsigned long seq = 0;

unsigned long lastMqttReconnect = 0;
unsigned long lastBlynkReconnect = 0;
unsigned long lastWifiCheck = 0;
unsigned long waktuTerakhirCekAI = 0;
int hitunganBukaValid = 0;
int noiseFloor = AMBANG_VOLUME_MIN_BASE;

volatile bool sedangTerbuka = false;
volatile bool kontrolManual = false;
volatile bool reqBuka = false;
volatile bool reqTutup = false;
volatile bool butuhSyncStatus = false;
char sumberPemicu[24] = "NONE";

int16_t sampleBuffer[EI_CLASSIFIER_RAW_SAMPLE_COUNT];
int audioIndex = START_SLICE_IDX;
int16_t currentDcOffset = 0;

uint64_t getTimestampMs() {
  struct timeval tv;
  if (gettimeofday(&tv, NULL) == 0) {
    return (uint64_t)tv.tv_sec * 1000ULL + (uint64_t)(tv.tv_usec / 1000ULL);
  }
  return 0;
}

void setPemicu(const char* sumber) {
  strncpy(sumberPemicu, sumber, sizeof(sumberPemicu) - 1);
  sumberPemicu[sizeof(sumberPemicu) - 1] = '\0';
}

// --- SETUP I2S ---
void setupI2S() {
  I2S.setPins(I2S_SCK, I2S_WS, -1, I2S_SD);
  if (!I2S.begin(I2S_MODE_STD, 16000, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT)) {
    Serial.println("[ERROR] Mikrofon INMP441 belum terdeteksi!");
  } else {
    Serial.println("[OK] Mikrofon INMP441 siap.");
  }
}

// --- FILTER MEDIAN 3X UNTUK ULTRASONIK ---
int bacaJarakSekali() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long dur = pulseIn(echoPin, HIGH, 12000);
  if (dur == 0) return -1;
  int cm = (int)(dur * 0.034 / 2);
  if (cm < 2 || cm > 200) return -1;
  return cm;
}

int bacaJarakMedian() {
  int a = bacaJarakSekali();
  vTaskDelay(pdMS_TO_TICKS(5));
  int b = bacaJarakSekali();
  vTaskDelay(pdMS_TO_TICKS(5));
  int c = bacaJarakSekali();

  int arr[3] = {a, b, c};
  if (arr[0] > arr[1]) { int t = arr[0]; arr[0] = arr[1]; arr[1] = t; }
  if (arr[1] > arr[2]) { int t = arr[1]; arr[1] = arr[2]; arr[2] = t; }
  if (arr[0] > arr[1]) { int t = arr[0]; arr[0] = arr[1]; arr[1] = t; }
  return arr[1];
}

// --- HITUNG VOLUME BERSIH & DC OFFSET ---
int hitungVolumeBersih() {
  long sum = 0;
  for (int i = 0; i < EI_CLASSIFIER_RAW_SAMPLE_COUNT; i++) {
    sum += sampleBuffer[i];
  }
  currentDcOffset = sum / EI_CLASSIFIER_RAW_SAMPLE_COUNT;

  long totalEnergi = 0;
  for (int i = 0; i < EI_CLASSIFIER_RAW_SAMPLE_COUNT; i++) {
    totalEnergi += abs((int32_t)sampleBuffer[i] - currentDcOffset);
  }
  return totalEnergi / EI_CLASSIFIER_RAW_SAMPLE_COUNT;
}

int bacaAudioSignal(size_t offset, size_t length, float *out_ptr) {
  for (size_t i = 0; i < length; i++) {
    out_ptr[i] = (float)((int32_t)sampleBuffer[offset + i] - currentDcOffset);
  }
  return 0;
}

// --- TASK HARDWARE (CORE 1) ---
void taskHardware(void *pvParameters) {
  for (;;) {
    if (reqBuka) {
      reqBuka = false;
      digitalWrite(buzzerPin, HIGH);
      myServo.write(180);
      vTaskDelay(pdMS_TO_TICKS(100));
      digitalWrite(buzzerPin, LOW);
      if (!sedangTerbuka) {
        jumlahTerbuka++;
        Serial.println("========================================");
        Serial.print("[SERVO] TERBUKA! PEMICU: "); Serial.println(sumberPemicu);
        Serial.println("[INFO] Total dibuka: " + String(jumlahTerbuka) + " kali");
        Serial.println("========================================");
      }
      sedangTerbuka = true;
      waktuTerakhirTerpicu = millis();
      butuhSyncStatus = true;
    }

    if (reqTutup) {
      reqTutup = false;
      if (sedangTerbuka) {
        myServo.write(0);
        sedangTerbuka = false;
        kontrolManual = false;
        waktuTerakhirTutup = millis();
        memset(sampleBuffer, 0, sizeof(sampleBuffer));
        audioIndex = START_SLICE_IDX;
        hitunganBukaValid = 0;
        butuhSyncStatus = true;
        Serial.println("[SERVO] TERTUTUP kembali.");
      }
    }

    int jarakBaru = bacaJarakMedian();
    if (jarakBaru > 0) {
      distance = jarakBaru;
    }

    if (jarakBaru >= JARAK_MIN_VALID && jarakBaru < JARAK_BUKA) {
      hitunganUltrasonik++;
      if (hitunganUltrasonik >= KONFIRMASI_ULTRASONIK) {
        waktuTerakhirTerpicu = millis();
        if (!sedangTerbuka) {
          setPemicu("ULTRASONIK");
          Serial.println(">>> Deteksi valid Ultrasonik: " + String(jarakBaru) + " cm");
          reqBuka = true;
        }
      }
    } else {
      hitunganUltrasonik = 0;
    }

    if (sedangTerbuka && !kontrolManual && (millis() - waktuTerakhirTerpicu >= durasiBuka)) {
      Serial.println("<<< Waktu buka habis, menutup kembali...");
      reqTutup = true;
    }

    vTaskDelay(pdMS_TO_TICKS(40));
  }
}

// --- TASK AUDIO AI (CORE 0, Prioritas 0 - Real-Time I2S + Blynk Aman) ---
void taskAudioAI(void *pvParameters) {
  int32_t rawBuffer[256];
  memset(sampleBuffer, 0, sizeof(sampleBuffer));

  for (;;) {
    size_t bytesRead = I2S.readBytes((char*)rawBuffer, sizeof(rawBuffer));
    if (bytesRead > 0) {
      int samples = bytesRead / 4;
      for (int i = 0; i < samples && audioIndex < EI_CLASSIFIER_RAW_SAMPLE_COUNT; i++) {
        int32_t val = rawBuffer[i] >> 14;
        if (val > 32767) val = 32767;
        if (val < -32768) val = -32768;
        sampleBuffer[audioIndex++] = (int16_t)val;
      }
    }

    if (audioIndex >= EI_CLASSIFIER_RAW_SAMPLE_COUNT) {
      unsigned long sekarang = millis();

      if ((sekarang - waktuTerakhirTutup >= 1000) && (sekarang - waktuTerakhirCekAI >= JEDA_ANTAR_AI)) {
        int vol = hitungVolumeBersih();
        int ambangDinamis = max(AMBANG_VOLUME_MIN_BASE, noiseFloor);

        if (vol > AMBANG_VOLUME_MAX) {
          Serial.print("Vol: "); Serial.print(vol);
          Serial.println(" -> DIABAIKAN (Terlalu keras/clipping)");
          hitunganBukaValid = 0;
        } else if (vol >= ambangDinamis) {
          waktuTerakhirCekAI = sekarang;
          signal_t signal;
          signal.total_length = EI_CLASSIFIER_RAW_SAMPLE_COUNT;
          signal.get_data = &bacaAudioSignal;
          ei_impulse_result_t result = { 0 };

          unsigned long tMulaiAI = millis();
          EI_IMPULSE_ERROR res = run_classifier(&signal, &result, false);
          unsigned long latencyAI = millis() - tMulaiAI;

          if (res == EI_IMPULSE_OK) {
            float skorBuka = 0, skorTutup = 0, skorNoise = 0, skorUnknown = 0;

            Serial.print("Vol: "); Serial.print(vol);
            Serial.print(" | AI: "); Serial.print(latencyAI); Serial.print("ms | ");

            for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
              String label = String(result.classification[ix].label);
              float nilai = result.classification[ix].value;
              Serial.print(label); Serial.print(":"); Serial.print(nilai * 100, 0); Serial.print("% ");

              if (label.equalsIgnoreCase("buka")) skorBuka = nilai;
              else if (label.equalsIgnoreCase("tutup")) skorTutup = nilai;
              else if (label.equalsIgnoreCase("noise")) skorNoise = nilai;
              else if (label.equalsIgnoreCase("unknown")) skorUnknown = nilai;
            }

            float skorLainTertinggi = max(skorTutup, max(skorNoise, skorUnknown));
            bool lolosSkorBuka = (skorBuka >= AMBANG_BUKA);
            bool lolosSelisih  = ((skorBuka - skorLainTertinggi) >= SELISIH_UNGGUL);
            bool bukanNoise    = (skorNoise <= AMBANG_MAKS_NOISE) && (skorUnknown <= AMBANG_MAKS_UNKNOWN);

            if (lolosSkorBuka && lolosSelisih && bukanNoise) {
              Serial.println("-> VALID 'BUKA'!");
              hitunganBukaValid = 0;
              waktuTerakhirTerpicu = millis();
              if (!sedangTerbuka) {
                setPemicu("SUARA_AI");
                reqBuka = true;
              }
              memset(sampleBuffer, 0, sizeof(sampleBuffer));
              audioIndex = START_SLICE_IDX;
              vTaskDelay(pdMS_TO_TICKS(10));
              continue;
            } else {
              Serial.println("-> DIABAIKAN");
            }
          }
        } else {
          // Tampilkan juga saat sunyi agar Serial Monitor tetap jalan terus
          Serial.print("Vol: "); Serial.print(vol);
          Serial.println(" (Di bawah ambang)");
        }
      } else {
        memset(sampleBuffer, 0, sizeof(sampleBuffer));
      }

      memmove(sampleBuffer, &sampleBuffer[SLICE_SAMPLES], START_SLICE_IDX * sizeof(int16_t));
      audioIndex = START_SLICE_IDX;
    }

    // Jeda 2ms (cukup untuk watchdog & Blynk tanpa membuang sampel audio I2S)
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// --- SINKRONISASI SAAT BLYNK ONLINE ---
BLYNK_CONNECTED() {
  Serial.println("[OK] BLYNK ONLINE (Synced)!");
  Blynk.virtualWrite(V1, sedangTerbuka ? 1 : 0);
  Blynk.virtualWrite(V3, jumlahTerbuka);
}

// --- CALLBACK BLYNK & MQTT ---
BLYNK_WRITE(V2) {
  int nilaiTombol = param.asInt();
  if (nilaiTombol == 1) {
    kontrolManual = true;
    setPemicu("BLYNK_TOMBOL_V2");
    reqBuka = true;
  } else if (nilaiTombol == 0 && kontrolManual) {
    reqTutup = true;
  }
}

BLYNK_WRITE(V4) {
  String perintahHP = param.asStr();
  perintahHP.trim(); perintahHP.toLowerCase();
  if (perintahHP.indexOf("buka") >= 0) {
    kontrolManual = false;
    waktuTerakhirTerpicu = millis();
    if (!sedangTerbuka) {
      setPemicu("BLYNK_TEXT_V4");
      reqBuka = true;
    }
    Blynk.virtualWrite(V4, "");
  } else if (perintahHP.indexOf("tutup") >= 0) {
    reqTutup = true;
    Blynk.virtualWrite(V4, "");
  }
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String pesan = "";
  for (int i = 0; i < length; i++) pesan += (char)payload[i];
  pesan.trim();
  if (pesan == "BUKA" || pesan == "buka") {
    kontrolManual = true;
    setPemicu("MQTT_REMOTE");
    reqBuka = true;
  } else if (pesan == "TUTUP" || pesan == "tutup") {
    reqTutup = true;
  }
}

void kirimKeBlynk() {
  if (Blynk.connected() && abs(distance - jarakTerakhirKirim) >= 2) {
    Blynk.virtualWrite(V0, distance);
    jarakTerakhirKirim = distance;
  }
}

void kirimKeMQTT() {
  if (mqttClient.connected()) {
    seq++;
    uint64_t ts = getTimestampMs();
    char payload[256];
    snprintf(
      payload, sizeof(payload),
      "{\"seq\":%lu,\"timestamp_ms\":%llu,\"jarak\":%d,\"status\":\"%s\",\"pemicu\":\"%s\",\"jumlah_buka\":%d}",
      seq, ts, distance, (sedangTerbuka ? "BUKA" : "TUTUP"), sumberPemicu, jumlahTerbuka
    );
    unsigned long tMulaiMQTT = millis();
    bool terkirim = mqttClient.publish(topic_publish, payload);
    unsigned long latencyMQTT = millis() - tMulaiMQTT;

    Serial.print("[MQTT] Publish seq#"); Serial.print(seq);
    Serial.print(terkirim ? " OK" : " GAGAL");
    Serial.print(" | Latency: "); Serial.print(latencyMQTT); Serial.println(" ms");
  }
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  delay(500);
  randomSeed(micros());

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  pinMode(buzzerPin, OUTPUT);
  digitalWrite(buzzerPin, LOW);

  ESP32PWM::allocateTimer(0); ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2); ESP32PWM::allocateTimer(3);
  myServo.setPeriodHertz(50);
  myServo.attach(servoPin, 500, 2400);
  myServo.write(0);

  // Konfigurasi WiFi Stabil
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  WiFi.begin(ssid, pass);

  Serial.print("Menghubungkan WiFi");
  int percobaan = 0;
  while (WiFi.status() != WL_CONNECTED && percobaan < 40) {
    delay(500);
    Serial.print(".");
    percobaan++;
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[OK] WIFI TERHUBUNG! IP: ");
    Serial.println(WiFi.localIP());
    Serial.print("[INFO] RSSI (Sinyal): ");
    Serial.print(WiFi.RSSI()); Serial.println(" dBm");
  } else {
    Serial.print("[ERROR] WiFi gagal (Status: ");
    Serial.print(WiFi.status());
    Serial.println("). Akan dicoba ulang otomatis di background.");
  }

  configTime(0, 0, ntpServer);

  // Gunakan server region Singapura (sgp1.blynk.cloud) port 8080
  Blynk.config(BLYNK_AUTH_TOKEN, "sgp1.blynk.cloud", 8080);
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("Menghubungkan ke Blynk (sgp1.blynk.cloud:8080)...");
    if (Blynk.connect(10000)) {
      Serial.println("[OK] BLYNK TERHUBUNG!");
      Blynk.virtualWrite(V3, jumlahTerbuka);
    } else {
      Serial.println("[INFO] Blynk belum terhubung, akan dicoba ulang di loop.");
    }
  }

  mqttClient.setServer(mqtt_server, mqtt_port);
  mqttClient.setBufferSize(512);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setSocketTimeout(1);

  setupI2S();

  // TaskHardware di Core 1, TaskAudioAI di Core 0 (Prioritas 0 agar tidak blokir Blynk di Core 1)
  xTaskCreatePinnedToCore(taskHardware, "TaskHardware", 4096, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(taskAudioAI, "TaskAudioAI", 10240, NULL, 0, NULL, 0);
  timer.setInterval(500L, kirimKeBlynk);
  timer.setInterval(3000L, kirimKeMQTT);

  Serial.println("=== SISTEM SIAP (ANTI-BISING + BLYNK STABIL) ===");
}

void loop() {
  unsigned long waktuSekarang = millis();

  if (WiFi.status() != WL_CONNECTED) {
    if (waktuSekarang - lastWifiCheck >= 20000) {
      lastWifiCheck = waktuSekarang;
      Serial.print("[WIFI] Menunggu koneksi (status=");
      Serial.print(WiFi.status());
      Serial.println(")...");
      // Gunakan WiFi.reconnect() hanya jika tidak sedang connecting
      if (WiFi.status() != WL_IDLE_STATUS) {
        WiFi.reconnect();
      }
    }
  } else {
    if (!Blynk.connected()) {
      if (waktuSekarang - lastBlynkReconnect >= 10000) {
        lastBlynkReconnect = waktuSekarang;
        Serial.println("[BLYNK] Mencoba menyambung ulang...");
        if (Blynk.connect(6000)) {
          Serial.println("[OK] BLYNK TERHUBUNG!");
          Blynk.virtualWrite(V3, jumlahTerbuka);
        }
      }
    } else {
      Blynk.run();
    }

    timer.run();

    if (butuhSyncStatus) {
      butuhSyncStatus = false;
      if (Blynk.connected()) {
        Blynk.virtualWrite(V1, sedangTerbuka ? 1 : 0);
        Blynk.virtualWrite(V3, jumlahTerbuka);
        if (!sedangTerbuka) Blynk.virtualWrite(V2, 0);
      }
      if (mqttClient.connected()) {
        mqttClient.publish(topic_publish, sedangTerbuka ? "TERBUKA" : "TERTUTUP");
      }
    }

    if (!mqttClient.connected() && (waktuSekarang - lastMqttReconnect >= 10000)) {
      lastMqttReconnect = waktuSekarang;
      String clientId = "ESP32_TSP_" + String(random(10000, 99999));
      if (mqttClient.connect(clientId.c_str())) {
        mqttClient.subscribe(topic_subscribe);
        Serial.println("[OK] MQTT TERHUBUNG!");
      }
    } else if (mqttClient.connected()) {
      mqttClient.loop();
    }
  }

  vTaskDelay(pdMS_TO_TICKS(5));
}
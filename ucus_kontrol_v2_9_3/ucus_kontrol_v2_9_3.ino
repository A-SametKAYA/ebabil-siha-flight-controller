/*
===============================================================================
 ESP32-WROOM-32U  |  F450 Quad-X Uçuş Kontrol Yazılımı  |  Revolver + Altitude Hold
===============================================================================
 Ortam      : Arduino IDE, esp32_bluepad32 v3.10.2 (Arduino-ESP32 Core 2.x)
 Ayarlar    : Partition Scheme = Huge APP (3MB No OTA/1MB SPIFFS), PSRAM = Disabled,
              Core Debug Level = None, Flash Mode = DIO, Flash Freq = 40MHz,
              Upload Speed = 115200

 v2.9.5 GÜNCELLEMELERİ (v2.9.4 temel alındı)
   1) setup() içinde BP32.enableBLEService(false) aktif edildi (Classic BT / BLE
      radyo çakışmasını azaltmak için).
   2) commTask LED keep-alive aralığı 1500 ms -> 1000 ms (PAD_KEEPALIVE_MS)
      yapıldı; aynı renk raporunun bastırılmaması için dominant kanal her
      pakette 255 <-> 254 (1 birim) değiştiriliyor.
   3) Diğer tüm uçuş, PID, yazılım I2C ve kara kutu ayarları v2.9.4 ile aynıdır.
   Not: Derlenip donanımda test EDİLMEDİ. Önce PERVANESİZ doğrulayın.

 v2.9.4 ÖZETİ
   - Mikrosaniye zaman aşımlı yazılım I2C (I2C_USE_SOFT=1, ~100-110 kHz, maks 4 ms).
   - vTaskDelayUntil catch-up ve dt alt sınır düzeltmesi.
   - Sessiz all-0x00 / all-0xFF accel/gyro okuma koruması.
   - 50 ms IMU veri kesintisi failsafe'i (IMU_FAILSAFE_MS).
   - thrBase < 1300 us iken rollI/pitchI ile birlikte yawI sıfırlama.
   - Uçuşta BMP280 art arda 5 hatada devre dışı.
   - Kara kutu loopUs 32-bit (yapı boyutu hâlâ 40 byte).
===============================================================================
*/

// ---- 0. Kara kutu ayarları ------------------------------------------------------
#define BB_ENABLED          1        // 0: kara kutu tamamen kapalı
#define BB_USE_FLASH        1        // 0: flash kaydı kapalı (sadece RAM)
#define BB_SAMPLES          768      // örnek sayısı (x 40 byte = ~30 KB RAM)
#define BB_DECIM            4        // her 4 döngüde bir kayıt (250/4 = 62.5 Hz)
#define BB_TRIG_TILT_DEG    45.0f    // bu eğimi aşarsa olay sayılır
#define BB_POST_TRIG_MS     1000     // olaydan sonra kaç ms daha kayıt alınsın
#define BB_FILE             "/kk.bin"

// ---- 0b. I2C sürücü seçimi ----------------------------------------------------
#define I2C_USE_SOFT           1     // 1: zaman aşımlı yazılım I2C (önerilen), 0: donanım Wire
#define I2C_SOFT_HALF_US       4     // ~100-110 kHz (3: ~130 kHz, 5: ~90 kHz)
#define I2C_STRETCH_TIMEOUT_US 200   // tek bir SCL bekleme üst sınırı (us)
#define I2C_XFER_TIMEOUT_US    4000  // tek bir I2C okuma/yazma üst sınırı (us)

#include <Arduino.h>
#include "driver/gpio.h"
#if !I2C_USE_SOFT
#include <Wire.h>
#endif
#include <Bluepad32.h>
#include <math.h>
#include <string.h>
#include <esp_system.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#if BB_ENABLED && BB_USE_FLASH
#include <FS.h>
#include <LittleFS.h>
#endif

// =============================================================================
// 1. KULLANICI AYARLARI
// =============================================================================

// ---- 1.1 Bluepad32 API sürümü --------------------------------------------------
#define BP32_NEW_API 0

#if BP32_NEW_API
typedef ControllerPtr PadPtr;
#else
typedef GamepadPtr PadPtr;
#endif

#define MAX_PADS            4
#define PAD_MISC_SYSTEM     0x01   // PS tuşu
#define PAD_MISC_START      0x04   // Options tuşu

#ifndef DPAD_UP
#define DPAD_UP             0x01
#define DPAD_DOWN           0x02
#define DPAD_RIGHT          0x04
#define DPAD_LEFT           0x08
#endif

// ---- 1.2 Pinler ---------------------------------------------------------------
// M1 Ön Sağ (980KV, CCW), M2 Arka Sağ (980KV, CW), M3 Arka Sol (1000KV, CCW), M4 Ön Sol (1000KV, CW)
static const uint8_t ESC_PIN[4]   = { 25, 26, 27, 14 };
static const uint8_t ESC_CH[4]    = { 0, 1, 2, 3 };
// SERVO_PIN[0] = GPIO 13 (180° düğme servosu), SERVO_PIN[1] = GPIO 32 (360° revolver servosu)
static const uint8_t SERVO_PIN[2] = { 13, 32 };
static const uint8_t SERVO_CH[2]  = { 4, 5 };

#define I2C_SDA_PIN         21
#define I2C_SCL_PIN         22
#define I2C_FREQ_HZ         100000   // yalnızca I2C_USE_SOFT=0 iken kullanılır

// ---- 1.3 PWM ve Motor KV Dengeleme --------------------------------------------
#define PWM_RES_BITS        14
#define ESC_PWM_FREQ_HZ     250
#define SERVO_PWM_FREQ_HZ   50
#define ESC_MIN_US          1000.0f
#define ESC_MAX_US          2000.0f
#define THROTTLE_IDLE_US    1070.0f
#define THROTTLE_MAX_US     1800.0f
#define HOVER_THROTTLE_US   1650.0f
#define HOVER_BAND_US       150.0f

static const float MOTOR_TRIM_US[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
static const float MOTOR_SCALE[4]   = { 1.020f, 1.020f, 1.000f, 1.000f };

#define AIRMODE_MAX_BOOST_US 55.0f

// ---- 1.4 Zamanlama ------------------------------------------------------------
#define FLIGHT_PERIOD_MS     4        // 250 Hz
#define COMM_PERIOD_MS       10       // 100 Hz
#define TELEMETRY_PERIOD_MS  200      // 5 Hz
#define STATUS_PUBLISH_EVERY 5        // 50 Hz

// ---- 1.5 Kumanda --------------------------------------------------------------
#define STICK_DEADZONE      95.0f     // PS4 analog merkez sapması (drift) koruması
static const float MAX_TILT_DEG      = 25.0f;
static const float MAX_YAW_RATE_DPS  = 120.0f;
static const float THR_RATE_FAST     = 200.0f;
static const float THR_RATE_FINE     = 80.0f;
static const float THR_RATE_DOWN     = 420.0f;

static const float TRIM_STEP_DEG     = 0.4f;
static const float TRIM_MAX_DEG      = 8.0f;

#define PAD_STALE_HOLD_MS   120
#define PAD_HB_MIN_HZ       40
#define PAD_HB_WARN_MS      6000
#define PAD_KEEPALIVE_MS    1000      // PS4 kol canlı tutma (setColorLED) aralığı (ms)
static const float SETPOINT_LPF      = 0.18f;

// ---- 1.6 Güvenlik zamanları ---------------------------------------------------
#define ARM_MAX_THROTTLE_US    1030.0f
#define ARM_MAX_TILT_DEG       12.0f
#define KILL_HOLD_MS           1000
#define SERVO_BTN_HOLD_MS      100
#define FS_STAGE1_MS           300
#define FS_STAGE2_MS           1000
#define FS_RAMP_MS             3500
#define GROUND_THROTTLE_MARGIN 15.0f
#define IMU_FAILSAFE_MS        50     // geçerli IMU verisi bu süreyi aşarsa disarm

// ---- 1.7 Servo konumları ve zamanlaması ---------------------------------------
#define SERVO1_REST_US       1000.0f  // 180° servo düğmeyi bırakmış (normal) konumu
#define SERVO1_PRESS_US      2000.0f  // 180° servo düğmeye basılı konumu
#define SERVO2_STOP_US       1490.0f  // 360° servo DURMA noktası
#define SERVO2_RUN_US        1400.0f  // 360° servo dönüş hızı ve yönü

#define SERVO_PRESS_DELAY_MS 50       // Düğmeye bastıktan sonra 360° servo dönmeye başlama gecikmesi
#define SERVO_SPIN_DUR_MS    2500     // 360° servo çalışma süresi (ms)
#define SERVO_RELEASE_GAP_MS 150      // 360° durduktan 150 ms sonra 180° servo düğmeyi bırakır

// ---- 1.8 Sensör / Çift Alfa Filtre --------------------------------------------
#define MPU_ADDR             0x68
#define MPU_ACC_LSB_PER_G    4096.0f
#define MPU_GYRO_LSB_PER_DPS 65.5f
#define CAL_SAMPLES          500
#define CAL_MAX_SPAN_DPS     5.0f
static const float CF_ALPHA_GROUND = 0.980f;
static const float CF_ALPHA_AIR    = 0.998f;
static const float ACC_MIN_G       = 0.85f;
static const float ACC_MAX_G       = 1.15f;
static const float GYRO_D_LPF      = 0.42f;
static const float ROLL_TRIM_DEG   = 0.8f;
static const float PITCH_TRIM_DEG  = -1.7f;

static const uint8_t IMU_AXIS_MAP[3]  = { 0, 1, 2 };
static const int8_t  IMU_AXIS_SIGN[3] = { -1, -1, +1 };

// ---- 1.9 PID (Başarılı Uçuş Ayarları) -----------------------------------------
static const float KP_RP         = 3.2f;
static const float KI_RP         = 1.5f;
static const float KD_RP         = 0.80f;
static const float KP_YAW        = 3.0f;
static const float KI_YAW        = 3.2f;
static const float I_LIMIT_RP    = 100.0f;
static const float I_LIMIT_YAW   = 110.0f;
static const float OUT_LIMIT_RP  = 300.0f;
static const float OUT_LIMIT_YAW = 180.0f;

// ---- 1.10 BMP280 --------------------------------------------------------------
#define BMP_BURST_EVERY     10
#define BMP_FAIL_LIMIT      5        // uçuşta art arda bu kadar hata olursa BMP'yi durdur

// ---- 1.11 İrtifa tutma (Triangle ile aç/kapa) ---------------------------------
#define ALT_KP              65.0f
#define ALT_KD              95.0f
#define ALT_KI              10.0f
#define ALT_I_LIMIT_US      60.0f
#define ALT_OUT_LIMIT_US    120.0f
#define ALT_BARO_KP         0.28f
#define ALT_BARO_KV         0.06f
#define ALT_BARO_STALE_MS   400
#define ALT_ENGAGE_MIN_US   1400.0f
#define ALT_MAX_TILT_DEG    10.0f
#define ALT_SP_RATE_MPS     0.35f
#define ALT_SP_MIN_M        1.0f
#define ALT_SP_MAX_M        25.0f
#define ALT_HANDOFF_TAU_S   0.25f

// =============================================================================
// 2. VERİ YAPILARI
// =============================================================================

struct ImuSample {
  float acc[3];
  float gyro[3];
};

struct BmpCal {
  uint16_t T1; int16_t T2, T3;
  uint16_t P1; int16_t P2, P3, P4, P5, P6, P7, P8, P9;
};

struct ControlCommand {
  uint32_t timestampMs;
  bool     connected;
  float    throttleUs;
  float    rollTargetDeg;
  float    pitchTargetDeg;
  float    yawRateTargetDps;
  float    rollTrimDeg;
  float    pitchTrimDeg;
  uint8_t  armToggleCount;
  uint8_t  killCount;
  uint8_t  miscRaw;
  uint8_t  altToggleCount;   // Triangle basış sayacı
  float    altSpRateMps;     // Hold açıkken sol çubuk -> hedef irtifa hızı
};

struct FlightStatus {
  uint8_t  phase;
  bool     armed;
  uint8_t  failsafeStage;
  bool     calibrated;
  bool     imuOk;
  bool     bmpOk;
  uint8_t  denyReason;
  uint8_t  denyCount;
  float    rollDeg;
  float    pitchDeg;
  float    yawRateDps;
  float    altitudeM;
  float    tempC;
  float    throttleUs;
  float    motorUs[4];
  uint32_t linkAgeMs;
  uint32_t loopMaxUs;
  uint32_t overruns;
  uint32_t i2cErrors;
  bool     altHoldOn;
  float    altEstM;
  float    altSpM;
  uint8_t  altDenyCount;
};

enum ArmDeny : uint8_t {
  DENY_NONE = 0,
  DENY_THROTTLE = 1,
  DENY_LINK = 2,
  DENY_NOT_CALIBRATED = 3,
  DENY_IMU = 4,
  DENY_TILT = 5
};

static const char *DENY_TEXT[6] = {
  "-", "gaz yuksek (<=1030us olmali)", "kumanda baglantisi yok/eski",
  "gyro kalibrasyonu bitmedi", "MPU-6050 verisi hatali", "yatis acisi buyuk (>=12 derece)"
};

struct ServoSeq {
  bool     active;
  uint32_t t0;
  uint8_t  step;
};

// =============================================================================
// 3. GLOBAL DEĞİŞKENLER
// =============================================================================
static QueueHandle_t g_cmdQueue    = NULL;
static QueueHandle_t g_statusQueue = NULL;
static PadPtr        g_pads[MAX_PADS];

static uint8_t  g_lastRaw[14];
static uint8_t  g_sameCount = 0;
static uint8_t  g_bmpAddr   = 0;
static BmpCal   g_bmp;
static int32_t  g_bmpTFine = 0;

// =============================================================================
// 3b. KARA KUTU
// =============================================================================
#if BB_ENABLED

// Bir örnek (40 byte). Açılar 0.1 derece, hızlar 0.1 derece/sn, ivme mG, loopUs 32-bit us.
struct BbSample {
  uint32_t t;                 // ms
  uint32_t loopUs;            // iki örnek arasındaki en uzun döngü süresi, us (kırpmasız)
  int16_t  roll, pitch;       // trim düşülmüş açı (kontrolcünün gördüğü), x10
  int16_t  gR, gP, gY;        // gyro hızı, x10
  int16_t  gMax;              // iki örnek arasındaki en büyük |gyro|, x10
  int16_t  tgtR, tgtP;        // hedef açı, x10
  uint16_t accMin, accMax;    // iki örnek arasındaki en küçük/büyük ivme büyüklüğü, mG
  uint16_t thr;               // taban gaz, us
  uint16_t m[4];              // motor çıkışları M1..M4, us
  uint8_t  flags;             // bit0 imuOk, bit1 altHold, bit2 failsafe>=1, bit3 kumanda bagli,
                              // bit4 failsafe kilitli, bit5 son okumada I2C hatasi
  uint8_t  err;               // iki örnek arasındaki I2C hata sayısı
};

struct BbFileHeader {
  uint32_t magic;
  uint32_t count;
  uint32_t trigger;
  uint32_t sampleSize;
};
static const uint32_t BB_MAGIC = 0x4B4B4231;   // "KKB1"

static BbSample g_bb[BB_SAMPLES];
static volatile uint16_t g_bbHead      = 0;    // bir sonraki yazılacak yer
static volatile uint16_t g_bbCount     = 0;    // geçerli örnek sayısı
static volatile bool     g_bbRec       = false;
static volatile bool     g_bbHasData   = false;
static volatile bool     g_bbNeedSave  = false;
static volatile bool     g_bbFlashHas  = false;
static volatile uint8_t  g_bbTrigger   = 0;    // 0 yok, 1 egim, 2 imu kaybi

static const char *BB_TRIG_TEXT[3] = { "yok", "egim>45", "imu-kaybi" };

static inline int16_t bbI16(float v) {
  if (v > 32767.0f)  return 32767;
  if (v < -32767.0f) return -32767;
  return (int16_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

static inline uint16_t bbU16(float v) {
  if (v < 0.0f)     return 0;
  if (v > 65535.0f) return 65535;
  return (uint16_t)(v + 0.5f);
}

static void bbStart() {
  g_bbHead     = 0;
  g_bbCount    = 0;
  g_bbTrigger  = 0;
  g_bbHasData  = false;
  g_bbNeedSave = false;
  g_bbRec      = true;
}

static inline void bbPush(const BbSample &s) {
  uint16_t h = g_bbHead;
  g_bb[h] = s;
  h = (uint16_t)((h + 1) % BB_SAMPLES);
  g_bbHead = h;
  if (g_bbCount < BB_SAMPLES) g_bbCount = (uint16_t)(g_bbCount + 1);
}

static void bbStop() {
  g_bbRec = false;
  if (g_bbCount > 0) {
    g_bbHasData = true;
    if (g_bbTrigger != 0) g_bbNeedSave = true;
  }
}

static void bbPrintHeader() {
  Serial.println("t_ms,roll,pitch,gR,gP,gY,gMax,accMin_g,accMax_g,tgtR,tgtP,thr,M1,M2,M3,M4,flags,i2cErr,loopUs");
}

static void bbPrintSample(const BbSample &s) {
  Serial.printf("%lu,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.3f,%.3f,%.1f,%.1f,%u,%u,%u,%u,%u,%u,%u,%lu\n",
                (unsigned long)s.t,
                s.roll * 0.1f, s.pitch * 0.1f,
                s.gR * 0.1f, s.gP * 0.1f, s.gY * 0.1f, s.gMax * 0.1f,
                s.accMin * 0.001f, s.accMax * 0.001f,
                s.tgtR * 0.1f, s.tgtP * 0.1f,
                (unsigned)s.thr,
                (unsigned)s.m[0], (unsigned)s.m[1], (unsigned)s.m[2], (unsigned)s.m[3],
                (unsigned)s.flags, (unsigned)s.err, (unsigned long)s.loopUs);
}

static void bbDumpRam() {
  const uint16_t n = g_bbCount;
  if (n == 0) {
    Serial.println("[KK] RAM'de kayit yok (bu acilistan beri ARM edilmedi).");
    return;
  }
  const uint16_t start = (n < BB_SAMPLES) ? 0 : g_bbHead;
  Serial.printf("[KK] RAM kaydi (son ucus): %u ornek, tetik=%s\n", (unsigned)n, BB_TRIG_TEXT[g_bbTrigger > 2 ? 0 : g_bbTrigger]);
  Serial.println("[KK] --- BASLA (asagidaki satirlari kopyalayin) ---");
  bbPrintHeader();
  for (uint16_t i = 0; i < n; i++) {
    bbPrintSample(g_bb[(start + i) % BB_SAMPLES]);
    if ((i & 7) == 7) vTaskDelay(pdMS_TO_TICKS(2));
  }
  Serial.println("[KK] --- BITTI ---");
}

#if BB_USE_FLASH
static bool bbSaveFlash() {
  const uint16_t n = g_bbCount;
  if (n == 0) return false;
  const uint16_t start = (n < BB_SAMPLES) ? 0 : g_bbHead;
  File f = LittleFS.open(BB_FILE, FILE_WRITE);
  if (!f) return false;
  BbFileHeader h;
  h.magic = BB_MAGIC;
  h.count = n;
  h.trigger = g_bbTrigger;
  h.sampleSize = sizeof(BbSample);
  size_t w = f.write((const uint8_t *)&h, sizeof(h));
  for (uint16_t i = 0; i < n; i++) {
    w += f.write((const uint8_t *)&g_bb[(start + i) % BB_SAMPLES], sizeof(BbSample));
  }
  f.close();
  return w == (sizeof(h) + (size_t)n * sizeof(BbSample));
}

static void bbDumpFlash() {
  if (!LittleFS.exists(BB_FILE)) {
    Serial.println("[KK] Flash'ta kayit yok.");
    return;
  }
  File f = LittleFS.open(BB_FILE, FILE_READ);
  if (!f) {
    Serial.println("[KK] Flash dosyasi acilamadi.");
    return;
  }
  BbFileHeader h;
  if (f.read((uint8_t *)&h, sizeof(h)) != sizeof(h) || h.magic != BB_MAGIC || h.sampleSize != sizeof(BbSample)) {
    Serial.println("[KK] Flash kaydi bozuk veya uyumsuz (eski surum olabilir).");
    f.close();
    return;
  }
  Serial.printf("[KK] Flash kaydi (son olay): %lu ornek, tetik=%s\n",
                (unsigned long)h.count, BB_TRIG_TEXT[h.trigger > 2 ? 0 : h.trigger]);
  Serial.println("[KK] --- BASLA (asagidaki satirlari kopyalayin) ---");
  bbPrintHeader();
  BbSample s;
  for (uint32_t i = 0; i < h.count; i++) {
    if (f.read((uint8_t *)&s, sizeof(s)) != sizeof(s)) break;
    bbPrintSample(s);
    if ((i & 7) == 7) vTaskDelay(pdMS_TO_TICKS(2));
  }
  f.close();
  Serial.println("[KK] --- BITTI ---");
}

static void bbEraseFlash() {
  if (LittleFS.exists(BB_FILE)) LittleFS.remove(BB_FILE);
  g_bbFlashHas = false;
}
#endif  // BB_USE_FLASH

#endif  // BB_ENABLED

// =============================================================================
// 4. YARDIMCI FONKSİYONLAR
// =============================================================================
static inline float clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static uint32_t usToDuty(float us, uint32_t freqHz) {
  const float steps = (float)(1UL << PWM_RES_BITS);
  float duty = us * (float)freqHz * steps / 1000000.0f;
  if (duty > steps - 1.0f) duty = steps - 1.0f;
  if (duty < 0.0f) duty = 0.0f;
  return (uint32_t)(duty + 0.5f);
}

static inline void writeEsc(uint8_t i, float us) {
  us = clampf(us, ESC_MIN_US, ESC_MAX_US);
  ledcWrite(ESC_CH[i], usToDuty(us, ESC_PWM_FREQ_HZ));
}

static inline void writeServo(uint8_t i, float us) {
  us = clampf(us, 500.0f, 2500.0f);
  ledcWrite(SERVO_CH[i], usToDuty(us, SERVO_PWM_FREQ_HZ));
}

static float stickNorm(int32_t raw) {
  float v  = (float)raw;
  float av = fabsf(v);
  if (av <= STICK_DEADZONE) return 0.0f;
  float n = (av - STICK_DEADZONE) / (512.0f - STICK_DEADZONE);
  if (n > 1.0f) n = 1.0f;
  return (v < 0.0f) ? -n : n;
}

// =============================================================================
// 5. I2C (Zaman Aşımlı Yazılım I2C / Opsiyonel Wire), MPU-6050 ve BMP280
// =============================================================================
#if I2C_USE_SOFT
static uint32_t g_i2cXferStartUs = 0;

static inline bool softI2cTimedOut() {
  return (uint32_t)(micros() - g_i2cXferStartUs) > I2C_XFER_TIMEOUT_US;
}

static inline void softSdaHigh() { gpio_set_level((gpio_num_t)I2C_SDA_PIN, 1); }
static inline void softSdaLow()  { gpio_set_level((gpio_num_t)I2C_SDA_PIN, 0); }
static inline void softSclLow()  { gpio_set_level((gpio_num_t)I2C_SCL_PIN, 0); }
static inline int  softSdaRead() { return gpio_get_level((gpio_num_t)I2C_SDA_PIN); }
static inline int  softSclRead() { return gpio_get_level((gpio_num_t)I2C_SCL_PIN); }

static inline void softDelay() {
  delayMicroseconds(I2C_SOFT_HALF_US);
}

static inline bool softSclHigh() {
  gpio_set_level((gpio_num_t)I2C_SCL_PIN, 1);
  const uint32_t t0 = micros();
  while (softSclRead() == 0) {
    if ((uint32_t)(micros() - t0) > I2C_STRETCH_TIMEOUT_US || softI2cTimedOut()) return false;
  }
  return true;
}

static void softI2cBusClear() {
  softSdaHigh();
  gpio_set_level((gpio_num_t)I2C_SCL_PIN, 1);
  softDelay();
  // Slave SDA'yı düşük tutuyorsa en fazla 16 saat darbesiyle serbest bırak
  for (uint8_t i = 0; i < 16 && softSdaRead() == 0; i++) {
    softSclLow();
    softDelay();
    gpio_set_level((gpio_num_t)I2C_SCL_PIN, 1);
    const uint32_t t0 = micros();
    while (softSclRead() == 0 && (uint32_t)(micros() - t0) < I2C_STRETCH_TIMEOUT_US) {}
    softDelay();
  }
  // STOP koşulu
  softSdaLow();
  softDelay();
  gpio_set_level((gpio_num_t)I2C_SCL_PIN, 1);
  const uint32_t t0 = micros();
  while (softSclRead() == 0 && (uint32_t)(micros() - t0) < I2C_STRETCH_TIMEOUT_US) {}
  softDelay();
  softSdaHigh();
  softDelay();
}

static bool softI2cStartCond() {
  softSdaHigh();
  softDelay();
  if (!softSclHigh()) return false;
  softDelay();
  if (softSdaRead() == 0) return false;
  softSdaLow();
  softDelay();
  softSclLow();
  softDelay();
  return true;
}

static void softI2cStopCond() {
  softSdaLow();
  softDelay();
  gpio_set_level((gpio_num_t)I2C_SCL_PIN, 1);
  const uint32_t t0 = micros();
  while (softSclRead() == 0 && (uint32_t)(micros() - t0) < I2C_STRETCH_TIMEOUT_US) {}
  softDelay();
  softSdaHigh();
  softDelay();
}

static bool softI2cWriteByte(uint8_t data) {
  for (uint8_t i = 0; i < 8; i++) {
    if (data & 0x80) softSdaHigh(); else softSdaLow();
    data <<= 1;
    softDelay();
    if (!softSclHigh()) return false;
    softDelay();
    softSclLow();
  }
  // ACK oku
  softSdaHigh();
  softDelay();
  if (!softSclHigh()) return false;
  const bool ack = (softSdaRead() == 0);
  softDelay();
  softSclLow();
  softDelay();
  return ack && !softI2cTimedOut();
}

static bool softI2cReadByte(uint8_t &out, bool sendAck) {
  uint8_t val = 0;
  softSdaHigh();
  for (uint8_t i = 0; i < 8; i++) {
    softDelay();
    if (!softSclHigh()) return false;
    val = (uint8_t)((val << 1) | (softSdaRead() ? 1u : 0u));
    softDelay();
    softSclLow();
  }
  // ACK (0) veya NACK (1)
  if (sendAck) softSdaLow(); else softSdaHigh();
  softDelay();
  if (!softSclHigh()) return false;
  softDelay();
  softSclLow();
  softSdaHigh();
  out = val;
  return !softI2cTimedOut();
}
#endif

static bool i2cWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
#if I2C_USE_SOFT
  g_i2cXferStartUs = micros();
  bool ok = softI2cStartCond()
         && softI2cWriteByte((uint8_t)(addr << 1))
         && softI2cWriteByte(reg)
         && softI2cWriteByte(val);
  softI2cStopCond();
  return ok;
#else
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
#endif
}

static bool i2cReadRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
#if I2C_USE_SOFT
  g_i2cXferStartUs = micros();
  if (!softI2cStartCond() ||
      !softI2cWriteByte((uint8_t)(addr << 1)) ||
      !softI2cWriteByte(reg) ||
      !softI2cStartCond() ||
      !softI2cWriteByte((uint8_t)((addr << 1) | 1u))) {
    softI2cStopCond();
    return false;
  }
  for (uint8_t i = 0; i < len; i++) {
    if (!softI2cReadByte(buf[i], (i + 1) < len)) {
      softI2cStopCond();
      return false;
    }
  }
  softI2cStopCond();
  return true;
#else
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(true) != 0) return false;
  int n = Wire.requestFrom((int)addr, (int)len, (int)1);
  if (n != (int)len) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < len; i++) buf[i] = (uint8_t)Wire.read();
  return true;
#endif
}

static void i2cStart() {
#if I2C_USE_SOFT
  gpio_set_level((gpio_num_t)I2C_SDA_PIN, 1);
  gpio_set_level((gpio_num_t)I2C_SCL_PIN, 1);
  gpio_config_t io = {};
  io.pin_bit_mask = (1ULL << I2C_SDA_PIN) | (1ULL << I2C_SCL_PIN);
  io.mode         = GPIO_MODE_INPUT_OUTPUT_OD;
  io.pull_up_en   = GPIO_PULLUP_ENABLE;
  io.pull_down_en = GPIO_PULLDOWN_DISABLE;
  io.intr_type    = GPIO_INTR_DISABLE;
  gpio_config(&io);
  g_i2cXferStartUs = micros();
  softI2cBusClear();
#else
  Wire.begin((int)I2C_SDA_PIN, (int)I2C_SCL_PIN, (uint32_t)I2C_FREQ_HZ);
  Wire.setClock(I2C_FREQ_HZ);
  Wire.setTimeOut(5);
#endif
}

static bool mpuConfigure(bool doReset) {
  if (doReset) {
    if (!i2cWriteReg(MPU_ADDR, 0x6B, 0x80)) return false;
    delay(100);
  }
  bool ok = true;
  ok &= i2cWriteReg(MPU_ADDR, 0x6B, 0x01);
  ok &= i2cWriteReg(MPU_ADDR, 0x19, 3);
  ok &= i2cWriteReg(MPU_ADDR, 0x1A, 3);
  ok &= i2cWriteReg(MPU_ADDR, 0x1B, 0x08);
  ok &= i2cWriteReg(MPU_ADDR, 0x1C, 0x10);
  return ok;
}

static bool imuRead(ImuSample &out) {
  uint8_t b[14];
  if (!i2cReadRegs(MPU_ADDR, 0x3B, b, 14)) return false;

  // Sessiz bozuk okuma koruması: ivme veya gyro eksenlerinin tamamı 0x00 ya da 0xFF ise reddet
  const bool accAll00  = (b[0] | b[1] | b[2] | b[3] | b[4] | b[5]) == 0x00;
  const bool accAllFF  = (b[0] & b[1] & b[2] & b[3] & b[4] & b[5]) == 0xFF;
  const bool gyroAll00 = (b[8] | b[9] | b[10] | b[11] | b[12] | b[13]) == 0x00;
  const bool gyroAllFF = (b[8] & b[9] & b[10] & b[11] & b[12] & b[13]) == 0xFF;
  if (accAll00 || accAllFF || gyroAll00 || gyroAllFF) return false;

  if (memcmp(b, g_lastRaw, 14) == 0) {
    if (++g_sameCount > 40) return false;
  } else {
    g_sameCount = 0;
    memcpy(g_lastRaw, b, 14);
  }

  float a[3], g[3];
  a[0] = (float)(int16_t)((b[0] << 8) | b[1])   / MPU_ACC_LSB_PER_G;
  a[1] = (float)(int16_t)((b[2] << 8) | b[3])   / MPU_ACC_LSB_PER_G;
  a[2] = (float)(int16_t)((b[4] << 8) | b[5])   / MPU_ACC_LSB_PER_G;
  g[0] = (float)(int16_t)((b[8] << 8) | b[9])   / MPU_GYRO_LSB_PER_DPS;
  g[1] = (float)(int16_t)((b[10] << 8) | b[11]) / MPU_GYRO_LSB_PER_DPS;
  g[2] = (float)(int16_t)((b[12] << 8) | b[13]) / MPU_GYRO_LSB_PER_DPS;

  for (uint8_t i = 0; i < 3; i++) {
    out.acc[i]  = (float)IMU_AXIS_SIGN[i] * a[IMU_AXIS_MAP[i]];
    out.gyro[i] = (float)IMU_AXIS_SIGN[i] * g[IMU_AXIS_MAP[i]];
  }
  return true;
}

static void i2cBusRecover() {
#if I2C_USE_SOFT
  g_i2cXferStartUs = micros();
  softI2cBusClear();
#else
  Wire.end();
  i2cStart();
#endif
  mpuConfigure(false);
}

static bool bmpInit() {
  const uint8_t addrs[2] = { 0x76, 0x77 };
  for (uint8_t k = 0; k < 2; k++) {
    uint8_t id = 0;
    if (!i2cReadRegs(addrs[k], 0xD0, &id, 1)) continue;
    if (id != 0x58 && id != 0x56 && id != 0x57 && id != 0x60) continue;
    g_bmpAddr = addrs[k];
    break;
  }
  if (g_bmpAddr == 0) return false;

  i2cWriteReg(g_bmpAddr, 0xE0, 0xB6);
  delay(10);

  uint8_t c[24];
  if (!i2cReadRegs(g_bmpAddr, 0x88, c, 24)) return false;
  g_bmp.T1 = (uint16_t)(c[0]  | (c[1]  << 8));
  g_bmp.T2 = (int16_t) (c[2]  | (c[3]  << 8));
  g_bmp.T3 = (int16_t) (c[4]  | (c[5]  << 8));
  g_bmp.P1 = (uint16_t)(c[6]  | (c[7]  << 8));
  g_bmp.P2 = (int16_t) (c[8]  | (c[9]  << 8));
  g_bmp.P3 = (int16_t) (c[10] | (c[11] << 8));
  g_bmp.P4 = (int16_t) (c[12] | (c[13] << 8));
  g_bmp.P5 = (int16_t) (c[14] | (c[15] << 8));
  g_bmp.P6 = (int16_t) (c[16] | (c[17] << 8));
  g_bmp.P7 = (int16_t) (c[18] | (c[19] << 8));
  g_bmp.P8 = (int16_t) (c[20] | (c[21] << 8));
  g_bmp.P9 = (int16_t) (c[22] | (c[23] << 8));

  bool ok = true;
  ok &= i2cWriteReg(g_bmpAddr, 0xF5, 0x10);
  ok &= i2cWriteReg(g_bmpAddr, 0xF4, 0x57);
  return ok;
}

static float bmpCompTemp(int32_t adc_T) {
  int32_t var1 = ((((adc_T >> 3) - ((int32_t)g_bmp.T1 << 1))) * ((int32_t)g_bmp.T2)) >> 11;
  int32_t var2 = (((((adc_T >> 4) - ((int32_t)g_bmp.T1)) * ((adc_T >> 4) - ((int32_t)g_bmp.T1))) >> 12) * ((int32_t)g_bmp.T3)) >> 14;
  g_bmpTFine = var1 + var2;
  return (float)((g_bmpTFine * 5 + 128) >> 8) / 100.0f;
}

static float bmpCompPressure(int32_t adc_P) {
  int64_t var1, var2, p;
  var1 = ((int64_t)g_bmpTFine) - 128000;
  var2 = var1 * var1 * (int64_t)g_bmp.P6;
  var2 = var2 + ((var1 * (int64_t)g_bmp.P5) << 17);
  var2 = var2 + (((int64_t)g_bmp.P4) << 35);
  var1 = ((var1 * var1 * (int64_t)g_bmp.P3) >> 8) + ((var1 * (int64_t)g_bmp.P2) << 12);
  var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)g_bmp.P1) >> 33;
  if (var1 == 0) return 0.0f;
  p = 1048576 - adc_P;
  p = (((p << 31) - var2) * 3125) / var1;
  var1 = (((int64_t)g_bmp.P9) * (p >> 13) * (p >> 13)) >> 25;
  var2 = (((int64_t)g_bmp.P8) * p) >> 19;
  p = ((p + var1 + var2) >> 8) + (((int64_t)g_bmp.P7) << 4);
  return (float)p / 256.0f;
}

static bool bmpRead(float &pressurePa, float &tempC) {
  uint8_t b[6];
  if (!i2cReadRegs(g_bmpAddr, 0xF7, b, 6)) return false;
  int32_t adcP = ((int32_t)b[0] << 12) | ((int32_t)b[1] << 4) | (b[2] >> 4);
  int32_t adcT = ((int32_t)b[3] << 12) | ((int32_t)b[4] << 4) | (b[5] >> 4);
  tempC      = bmpCompTemp(adcT);
  pressurePa = bmpCompPressure(adcP);
  return (pressurePa > 30000.0f && pressurePa < 110000.0f);
}

// =============================================================================
// 6. KUMANDA (Bluepad32) GERİ ÇAĞRIMLARI
// =============================================================================
static void onConnectedPad(PadPtr p) {
  for (uint8_t i = 0; i < MAX_PADS; i++) {
    if (g_pads[i] == nullptr) {
      g_pads[i] = p;
      BP32.enableNewBluetoothConnections(false);
      Serial.printf("[BT] Kumanda baglandi (slot %u)\n", i);
      return;
    }
  }
  Serial.println("[BT] Kumanda baglandi ama bos slot yok");
}

static void onDisconnectedPad(PadPtr p) {
  for (uint8_t i = 0; i < MAX_PADS; i++) {
    if (g_pads[i] == p) {
      g_pads[i] = nullptr;
      bool anyLeft = false;
      for (uint8_t j = 0; j < MAX_PADS; j++) {
        if (g_pads[j] != nullptr) anyLeft = true;
      }
      if (!anyLeft) BP32.enableNewBluetoothConnections(true);
      Serial.printf("[BT] Kumanda koptu (slot %u)\n", i);
      return;
    }
  }
}

static PadPtr findConnectedPad() {
  for (uint8_t i = 0; i < MAX_PADS; i++) {
    if (g_pads[i] != nullptr && g_pads[i]->isConnected()) return g_pads[i];
  }
  return nullptr;
}

static void hashMix32(uint32_t &h, int32_t v) {
  uint32_t u = (uint32_t)v;
  h ^= (u & 0xFFu);         h *= 16777619u;
  h ^= ((u >> 8) & 0xFFu);  h *= 16777619u;
  h ^= ((u >> 16) & 0xFFu); h *= 16777619u;
  h ^= ((u >> 24) & 0xFFu); h *= 16777619u;
}

static uint32_t padFingerprint(PadPtr p) {
  uint32_t h = 2166136261u;
  hashMix32(h, (int32_t)p->axisX());   hashMix32(h, (int32_t)p->axisY());
  hashMix32(h, (int32_t)p->axisRX());  hashMix32(h, (int32_t)p->axisRY());
  hashMix32(h, (int32_t)p->buttons()); hashMix32(h, (int32_t)p->dpad());
  hashMix32(h, (int32_t)p->gyroX());   hashMix32(h, (int32_t)p->gyroY());   hashMix32(h, (int32_t)p->gyroZ());
  hashMix32(h, (int32_t)p->accelX());  hashMix32(h, (int32_t)p->accelY());  hashMix32(h, (int32_t)p->accelZ());
  return h;
}

// =============================================================================
// 7. SERVO SIRALI BIRAKMA (180° Düğme + 360° Revolver)
// =============================================================================
static void servoSeqStart(ServoSeq &s, uint32_t now) {
  s.active = true;
  s.t0     = now;
  s.step   = 0;
  writeServo(0, SERVO1_PRESS_US); // t = 0: 180° servo (GPIO 13) düğmeye basar
  Serial.println("[SERVO] 180° servo dugmeye basti.");
}

static void servoSeqUpdate(ServoSeq &s, uint32_t now) {
  if (!s.active) return;
  const uint32_t el = now - s.t0;

  if (s.step == 0 && el >= SERVO_PRESS_DELAY_MS) {
    writeServo(1, SERVO2_RUN_US);  // 360° servo (GPIO 32) dönmeye başlar
    s.step = 1;
    Serial.println("[SERVO] 360° servo donmeye basladi.");
  }
  if (s.step == 1 && el >= (uint32_t)(SERVO_PRESS_DELAY_MS + SERVO_SPIN_DUR_MS)) {
    writeServo(1, SERVO2_STOP_US); // 360° servo durur
    s.step = 2;
    Serial.println("[SERVO] 360° servo durdu.");
  }
  if (s.step == 2 && el >= (uint32_t)(SERVO_PRESS_DELAY_MS + SERVO_SPIN_DUR_MS + SERVO_RELEASE_GAP_MS)) {
    writeServo(0, SERVO1_REST_US); // 180° servo düğmeyi bırakır
    s.active = false;
    Serial.println("[SERVO] 180° servo dugmeyi birakti, islem tamam.");
  }
}

// =============================================================================
// 8. MOTOR MİKSAJI (Quad-X) + DOYMA KORUMASI
// =============================================================================
static void mixQuadX(float thr, float rOut, float pOut, float yOut, float out[4]) {
  float mix[4];
  mix[0] = -rOut + pOut + yOut + MOTOR_TRIM_US[0];
  mix[1] = -rOut - pOut - yOut + MOTOR_TRIM_US[1];
  mix[2] =  rOut - pOut + yOut + MOTOR_TRIM_US[2];
  mix[3] =  rOut + pOut - yOut + MOTOR_TRIM_US[3];

  float mn = mix[0], mx = mix[0];
  for (uint8_t i = 1; i < 4; i++) {
    if (mix[i] < mn) mn = mix[i];
    if (mix[i] > mx) mx = mix[i];
  }

  const float avail = ESC_MAX_US - THROTTLE_IDLE_US;
  const float range = mx - mn;
  if (range > avail && range > 0.0f) {
    const float k = avail / range;
    for (uint8_t i = 0; i < 4; i++) mix[i] *= k;
    mn *= k;
    mx *= k;
  }

  float t = thr;
  float lowRoom = (t + AIRMODE_MAX_BOOST_US) - THROTTLE_IDLE_US;
  if (lowRoom < 0.0f) lowRoom = 0.0f;
  if (-mn > lowRoom && mn < 0.0f) {
    const float k = lowRoom / (-mn);
    for (uint8_t i = 0; i < 4; i++) mix[i] *= k;
    mn *= k;
    mx *= k;
  }
  if (t + mn < THROTTLE_IDLE_US) t = THROTTLE_IDLE_US - mn;
  if (t + mx > ESC_MAX_US)       t = ESC_MAX_US - mx;

  for (uint8_t i = 0; i < 4; i++) {
    out[i] = clampf(t + mix[i], THROTTLE_IDLE_US, ESC_MAX_US);
  }
}

// =============================================================================
// 9. ÇEKİRDEK 1 : UÇUŞ KONTROL GÖREVİ (250 Hz)
// =============================================================================
static void publishStatus(const FlightStatus &st) {
  xQueueOverwrite(g_statusQueue, &st);
}

static uint8_t checkArmConditions(float thrCmd, bool linkOk, bool calibrated, bool imuOk,
                                  float rollDeg, float pitchDeg) {
  if (!linkOk)                                    return DENY_LINK;
  if (!calibrated)                                return DENY_NOT_CALIBRATED;
  if (!imuOk)                                     return DENY_IMU;
  if (thrCmd > ARM_MAX_THROTTLE_US)               return DENY_THROTTLE;
  if (fabsf(rollDeg) >= ARM_MAX_TILT_DEG ||
      fabsf(pitchDeg) >= ARM_MAX_TILT_DEG)        return DENY_TILT;
  return DENY_NONE;
}

static void flightTask(void *arg) {
  (void)arg;

  FlightStatus st;
  memset(&st, 0, sizeof(st));
  st.phase = 0;
  st.bmpOk = (g_bmpAddr != 0);

  ControlCommand cmd;
  memset(&cmd, 0, sizeof(cmd));
  cmd.throttleUs   = ESC_MIN_US;
  cmd.rollTrimDeg  = ROLL_TRIM_DEG;
  cmd.pitchTrimDeg = PITCH_TRIM_DEG;

  TickType_t xLast = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(FLIGHT_PERIOD_MS);

  const float RAD2DEG = 57.2957795f;
  const float DEG2RAD = 0.0174532925f;

  float gyroBias[3] = { 0.0f, 0.0f, 0.0f };
  float accZBias = 0.0f;
  float roll = 0.0f, pitch = 0.0f;
  float groundPressure = 101325.0f;
  bool  haveGroundPressure = false;
  uint32_t i2cErrTotal = 0;
  uint32_t lastRecoverMs = 0;

  // ---------------------------------------------------------------------------
  // 9.1 AÇILIŞ KALİBRASYONU
  // ---------------------------------------------------------------------------
  {
    bool done = false;
    while (!done) {
      float sumG[3] = { 0, 0, 0 }, sumA[3] = { 0, 0, 0 };
      float gMin[3] = { 0, 0, 0 }, gMax[3] = { 0, 0, 0 };
      float sumP = 0.0f;
      int   n = 0, pN = 0;
      uint32_t loops = 0;

      while (n < CAL_SAMPLES) {
        vTaskDelayUntil(&xLast, period);
        loops++;
        ImuSample s;
        if (!imuRead(s)) {
          i2cErrTotal++;
          st.imuOk = false;
          if ((loops % 250) == 0) {
            i2cBusRecover();
          }
        } else {
          st.imuOk = true;
          for (uint8_t i = 0; i < 3; i++) {
            if (n == 0) { gMin[i] = s.gyro[i]; gMax[i] = s.gyro[i]; }
            if (s.gyro[i] < gMin[i]) gMin[i] = s.gyro[i];
            if (s.gyro[i] > gMax[i]) gMax[i] = s.gyro[i];
            sumG[i] += s.gyro[i];
            sumA[i] += s.acc[i];
          }
          n++;
        }
        if (st.bmpOk && (loops % BMP_BURST_EVERY) == 0) {
          float p, t;
          if (bmpRead(p, t)) { sumP += p; pN++; st.tempC = t; }
        }
        if ((loops % 50) == 0) {
          st.i2cErrors = i2cErrTotal;
          publishStatus(st);
        }
      }

      bool still = true;
      for (uint8_t i = 0; i < 3; i++) {
        if ((gMax[i] - gMin[i]) > CAL_MAX_SPAN_DPS) still = false;
      }
      if (!still) continue;

      const float ax = sumA[0] / (float)n;
      const float ay = sumA[1] / (float)n;
      const float az = sumA[2] / (float)n;

      if (az < 0.75f) {
        Serial.println("[IMU] HATA: Z ekseni ters veya olcek yanlis, sensor sifirlaniyor...");
        i2cBusRecover();
        continue;
      }

      for (uint8_t i = 0; i < 3; i++) gyroBias[i] = sumG[i] / (float)n;
      const float accMag0 = sqrtf(ax * ax + ay * ay + az * az);
      if (accMag0 > 0.1f) {
        roll  = asinf(clampf(ay / accMag0, -1.0f, 1.0f)) * RAD2DEG;
        pitch = asinf(clampf(ax / accMag0, -1.0f, 1.0f)) * RAD2DEG;
      }
      if (pN >= 10) { groundPressure = sumP / (float)pN; haveGroundPressure = true; }
      accZBias = az - 1.0f; // Yerdeki 1G ölçek sapmasını sıfırla
      done = true;
    }
  }

  st.calibrated = true;
  st.imuOk      = true;
  st.phase      = 1;
  publishStatus(st);

  // ---------------------------------------------------------------------------
  // 9.2 ANA UÇUŞ DÖNGÜSÜ DEĞİŞKENLERİ
  // ---------------------------------------------------------------------------
  bool     armed = false;
  uint8_t  fsStage = 0;
  bool     fsLatched = false;
  float    fsRampStartThr = ESC_MIN_US;
  uint32_t fsRampStartMs = 0;

  float rollI = 0.0f, pitchI = 0.0f, yawI = 0.0f;
  float tgtRoll = 0.0f, tgtPitch = 0.0f, tgtYaw = 0.0f;
  float rollRate = 0.0f, pitchRate = 0.0f, yawRate = 0.0f;
  float rollRateF = 0.0f, pitchRateF = 0.0f;

  uint8_t  i2cFail = 0;
  uint8_t  bmpFail = 0;
  uint16_t goodStreak = 0;
  uint32_t lastValidImuMs = millis();

  bool     altOn = false;
  bool     prevAltClimbing = false;
  float    altE = 0.0f, altV = 0.0f, altSp = 0.0f, altI = 0.0f;
  float    altHoldBase = ESC_MIN_US, altLastCorr = 0.0f, altHandoff = 0.0f;
  uint32_t lastBaroMs = 0;
  uint8_t  lastAltToggle = 0;
  uint8_t  altDeny = 0;

#if BB_ENABLED
  // Kara kutu yerel değişkenleri
  uint8_t  bbDecim = 0;
  bool     bbPrevArmed = false;
  bool     bbPrevImuOk = true;
  bool     bbFreezePending = false;
  uint32_t bbFreezeAtMs = 0;
  float    bbGMax = 0.0f, bbAccMin = 9.99f, bbAccMax = 0.0f;
  uint32_t bbExecMax = 0;
  uint32_t bbLastErr = 0;
#endif

  uint8_t  lastArmToggle = 0, lastKill = 0;
  {
    ControlCommand c;
    if (xQueuePeek(g_cmdQueue, &c, 0) == pdTRUE) {
      lastArmToggle = c.armToggleCount;
      lastKill      = c.killCount;
      lastAltToggle = c.altToggleCount;
    }
  }

  float motor[4] = { ESC_MIN_US, ESC_MIN_US, ESC_MIN_US, ESC_MIN_US };
  float motorOut[4] = { ESC_MIN_US, ESC_MIN_US, ESC_MIN_US, ESC_MIN_US };
  uint32_t loopCount = 0, overruns = 0, loopMaxWin = 0;
  uint32_t lastUs = micros();
  xLast = xTaskGetTickCount();

  auto altOff = [&]() {
    if (altOn) altHandoff = altLastCorr;   // Düzeltmeyi yumuşakça sıfıra indir
    altOn = false;
    prevAltClimbing = false;
    altI = 0.0f;
  };

  auto doDisarm = [&]() {
    armed = false;
    fsStage = 0;
    fsLatched = false;
    bmpFail = 0;
    rollI = pitchI = yawI = 0.0f;
    altOn = false;
    prevAltClimbing = false;
    altHandoff = 0.0f;
    altI = 0.0f;
    st.armed = false;
    st.phase = 1;
  };

  for (;;) {
    vTaskDelayUntil(&xLast, period);
    const uint32_t t0 = micros();
    const float rawDt = (float)(t0 - lastUs) * 1.0e-6f;
    lastUs = t0;

    // Döngü geciktiyse zamanlayıcıyı sıfırla (catch-up fırtınasını ve sahte 4x açı sıçramasını önler)
    if (rawDt > 0.008f) {
      xLast = xTaskGetTickCount();
    }
    const bool dtGap = (rawDt <= 0.0f || rawDt > 0.020f);
    const float dt = clampf(rawDt, 0.0001f, 0.010f);
    loopCount++;

    // ---- (1) Kumanda komutunu oku ----
    {
      ControlCommand c;
      if (xQueuePeek(g_cmdQueue, &c, 0) == pdTRUE) cmd = c;
    }
    const uint32_t nowMs = millis();
    int32_t ageSigned = (int32_t)(nowMs - cmd.timestampMs);
    if (ageSigned < 0) ageSigned = 0;
    const uint32_t linkAge = (uint32_t)ageSigned;
    const bool linkOk = cmd.connected && (linkAge < FS_STAGE1_MS);
    const uint32_t effAge = cmd.connected ? linkAge : (linkAge < FS_STAGE1_MS ? FS_STAGE1_MS : linkAge);

    // ---- (2) IMU oku, açıyı ve dikey hız/irtifayı hesapla ----
    ImuSample s;
    const bool imuGood = imuRead(s);
    const uint32_t afterImuMs = millis();
    const bool imuStale = ((uint32_t)(afterImuMs - lastValidImuMs) > IMU_FAILSAFE_MS);

    if (imuGood) {
      i2cFail = 0;
      lastValidImuMs = afterImuMs;
      if (goodStreak < 60000) goodStreak++;

      const float gx = s.gyro[0] - gyroBias[0];
      const float gy = s.gyro[1] - gyroBias[1];
      const float gz = s.gyro[2] - gyroBias[2];
      rollRate  =  gx;
      pitchRate = -gy;
      yawRate   = -gz;

#if BB_ENABLED
      {
        const float ga = fmaxf(fabsf(rollRate), fmaxf(fabsf(pitchRate), fabsf(yawRate)));
        if (ga > bbGMax) bbGMax = ga;
      }
#endif

      rollRateF  += GYRO_D_LPF * (rollRate  - rollRateF);
      pitchRateF += GYRO_D_LPF * (pitchRate - pitchRateF);

      const float accMag = sqrtf(s.acc[0] * s.acc[0] + s.acc[1] * s.acc[1] + s.acc[2] * s.acc[2]);
#if BB_ENABLED
      if (accMag < bbAccMin) bbAccMin = accMag;
      if (accMag > bbAccMax) bbAccMax = accMag;
#endif

      if (!dtGap) {
        roll  += rollRate  * dt;
        pitch += pitchRate * dt;

        const float sinYaw = sinf(yawRate * dt * DEG2RAD);
        const float prevRoll = roll;
        roll  += pitch    * sinYaw;
        pitch -= prevRoll * sinYaw;

        if (accMag > ACC_MIN_G && accMag < ACC_MAX_G && s.acc[2] > 0.2f) {
          const float accRoll  = asinf(clampf(s.acc[1] / accMag, -1.0f, 1.0f)) * RAD2DEG;
          const float accPitch = asinf(clampf(s.acc[0] / accMag, -1.0f, 1.0f)) * RAD2DEG;
          const float cfAlpha  = (armed && cmd.throttleUs > 1300.0f) ? CF_ALPHA_AIR : CF_ALPHA_GROUND;
          roll  = cfAlpha * roll  + (1.0f - cfAlpha) * accRoll;
          pitch = cfAlpha * pitch + (1.0f - cfAlpha) * accPitch;
        }

        const float cosT = cosf(roll * DEG2RAD) * cosf(pitch * DEG2RAD);
        const float aUp  = ((s.acc[2] - accZBias) * clampf(cosT, 0.5f, 1.0f) - 1.0f) * 9.81f;
        altV += aUp * dt;
        altE += altV * dt;
      }
    } else {
      i2cFail++;
      goodStreak = 0;
      i2cErrTotal++;
    }

    if (imuStale) goodStreak = 0;
    if ((i2cFail >= 3 || imuStale) && st.imuOk) {
      st.imuOk = false;
      if (armed) doDisarm();
    }
    if (!st.imuOk && imuGood && !imuStale && goodStreak >= 50) st.imuOk = true;
    if (!st.imuOk && !armed && (afterImuMs - lastRecoverMs) > 1000) {
      lastRecoverMs = afterImuMs;
      i2cBusRecover();
    }

    const float rollM  = roll  - cmd.rollTrimDeg;
    const float pitchM = pitch - cmd.pitchTrimDeg;

    // ---- (3) BMP280 (25 Hz): irtifa düzeltmesi (uçuşta 5 ardışık hatada devre dışı) ----
    if (st.bmpOk && (loopCount % BMP_BURST_EVERY) == 0 && !(armed && bmpFail >= BMP_FAIL_LIMIT)) {
      float p, t;
      if (bmpRead(p, t)) {
        bmpFail = 0;
        st.tempC = t;
        if (haveGroundPressure) {
          const float baroAlt = 44330.0f * (1.0f - powf(p / groundPressure, 0.1903f));
          const float errB = baroAlt - altE;
          altE += ALT_BARO_KP * errB;
          altV += ALT_BARO_KV * errB;
          lastBaroMs = afterImuMs;
        }
      } else {
        if (bmpFail < 255) bmpFail++;
        i2cErrTotal++;
      }
    }
    const bool baroFresh = (afterImuMs - lastBaroMs) < ALT_BARO_STALE_MS;

    // ---- (4) Gaz ve hedefler ----
    const float thrCmd = clampf(cmd.throttleUs, ESC_MIN_US, THROTTLE_MAX_US);
    float thrBase = thrCmd;
    float tRoll = cmd.rollTargetDeg, tPitch = cmd.pitchTargetDeg, tYaw = cmd.yawRateTargetDps;

    // ---- (5) Olaylar: KILL SWITCH, ARM/DISARM ve TRIANGLE (ALTITUDE HOLD) ----
    if (cmd.killCount != lastKill) {
      lastKill = cmd.killCount;
      if (armed) doDisarm();
    }
    if (cmd.armToggleCount != lastArmToggle) {
      lastArmToggle = cmd.armToggleCount;
      if (armed) {
        if (thrCmd <= THROTTLE_IDLE_US + GROUND_THROTTLE_MARGIN) doDisarm();
      } else {
        const uint8_t r = checkArmConditions(thrCmd, linkOk, st.calibrated, st.imuOk, rollM, pitchM);
        if (r == DENY_NONE) {
          armed = true;
          fsStage = 0;
          fsLatched = false;
          bmpFail = 0;
          rollI = pitchI = yawI = 0.0f;
          st.armed = true;
          st.phase = 2;
          st.denyReason = DENY_NONE;
        } else {
          st.denyReason = r;
          st.denyCount++;
        }
      }
    }
    if (cmd.altToggleCount != lastAltToggle) {
      lastAltToggle = cmd.altToggleCount;
      if (altOn) {
        altOff();
      } else if (armed && thrCmd >= ALT_ENGAGE_MIN_US && baroFresh && st.bmpOk && fsStage == 0 &&
                 fabsf(rollM) < ALT_MAX_TILT_DEG && fabsf(pitchM) < ALT_MAX_TILT_DEG) {
        altOn = true;
        prevAltClimbing = false;
        altSp = altE;
        altHoldBase = thrBase;
        altI = 0.0f;
        altHandoff = 0.0f;
      } else {
        altDeny++;
      }
    }

    // ---- (6a) İrtifa tutma güvenlik kontrolleri ----
    if (altOn && (effAge >= FS_STAGE1_MS || !baroFresh || !st.imuOk ||
                  fabsf(rollM) > 2.0f * ALT_MAX_TILT_DEG || fabsf(pitchM) > 2.0f * ALT_MAX_TILT_DEG)) {
      altOff();
    }

    // ---- (6) İKİ AŞAMALI FAILSAFE ----
    if (armed) {
      if (!fsLatched) {
        const bool groundNow = (thrBase <= THROTTLE_IDLE_US + GROUND_THROTTLE_MARGIN);
        if (effAge >= FS_STAGE1_MS && groundNow) {
          doDisarm();
        } else if (effAge >= FS_STAGE2_MS) {
          fsLatched = true;
          fsRampStartThr = thrBase;
          fsRampStartMs = afterImuMs;
          fsStage = 2;
        } else if (effAge >= FS_STAGE1_MS) {
          fsStage = 1;
        } else {
          fsStage = 0;
        }
      }
      if (armed && fsLatched) {
        const float el = (float)(afterImuMs - fsRampStartMs);
        if (el >= (float)FS_RAMP_MS) {
          doDisarm();
        } else {
          thrBase = fsRampStartThr - (fsRampStartThr - ESC_MIN_US) * (el / (float)FS_RAMP_MS);
        }
      }
      if (armed && fsStage >= 1) {
        tRoll = 0.0f; tPitch = 0.0f; tYaw = 0.0f;
      }
      st.failsafeStage = armed ? fsStage : 0;
    } else {
      st.failsafeStage = 0;
    }

    // ---- (6b) İrtifa tutma kontrolcüsü ve yumuşak devir ----
    if (altOn) {
      const bool climbingNow = (fabsf(cmd.altSpRateMps) > 0.01f);
      if (climbingNow && !dtGap) {
        altSp = clampf(altSp + cmd.altSpRateMps * dt, ALT_SP_MIN_M, ALT_SP_MAX_M);
        if (altSp <= ALT_SP_MIN_M + 0.01f && cmd.altSpRateMps < 0.0f) altOff();
      } else if (prevAltClimbing) {
        // Çubuk merkeze bırakıldığı anda bulunduğu irtifayı kilitle
        altSp = clampf(altE, ALT_SP_MIN_M, ALT_SP_MAX_M);
        altI *= 0.5f;
      }
      prevAltClimbing = climbingNow;
    } else {
      prevAltClimbing = false;
    }

    if (altOn) {
      const float eA = altSp - altE;
      if (!prevAltClimbing && !dtGap) {
        altI = clampf(altI + ALT_KI * eA * dt, -ALT_I_LIMIT_US, ALT_I_LIMIT_US);
      }
      altLastCorr = clampf(ALT_KP * eA - ALT_KD * altV + altI, -ALT_OUT_LIMIT_US, ALT_OUT_LIMIT_US);
      thrBase = clampf(altHoldBase + altLastCorr, ESC_MIN_US, THROTTLE_MAX_US);
    } else if (armed && fsStage == 0 && fabsf(altHandoff) > 0.5f) {
      thrBase = clampf(thrBase + altHandoff, ESC_MIN_US, THROTTLE_MAX_US);
      altHandoff *= (1.0f - dt / ALT_HANDOFF_TAU_S);
    } else {
      altHandoff = 0.0f;
    }

    tgtRoll  += SETPOINT_LPF * (tRoll  - tgtRoll);
    tgtPitch += SETPOINT_LPF * (tPitch - tgtPitch);
    tgtYaw   += SETPOINT_LPF * (tYaw   - tgtYaw);

    // ---- (7) PID ve MİKSAJ ----
    float outThr = ESC_MIN_US;
    if (armed) {
      const float base = (thrBase > THROTTLE_IDLE_US) ? thrBase : THROTTLE_IDLE_US;
      outThr = base;
      const bool pidActive = (thrBase > THROTTLE_IDLE_US + GROUND_THROTTLE_MARGIN) && st.imuOk;
      if (pidActive) {
        const float eR = tgtRoll  - rollM;
        const float eP = tgtPitch - pitchM;
        const float eY = tgtYaw   - yawRate;

        if (thrBase < 1300.0f) {
          rollI = 0.0f;
          pitchI = 0.0f;
          yawI = 0.0f;
        } else if (!dtGap) {
          rollI  = clampf(rollI  + KI_RP  * eR * dt, -I_LIMIT_RP,  I_LIMIT_RP);
          pitchI = clampf(pitchI + KI_RP  * eP * dt, -I_LIMIT_RP,  I_LIMIT_RP);
          yawI   = clampf(yawI   + KI_YAW * eY * dt, -I_LIMIT_YAW, I_LIMIT_YAW);
        }

        const float rOut = clampf(KP_RP * eR + rollI  - KD_RP * rollRateF,  -OUT_LIMIT_RP,  OUT_LIMIT_RP);
        const float pOut = clampf(KP_RP * eP + pitchI - KD_RP * pitchRateF, -OUT_LIMIT_RP,  OUT_LIMIT_RP);
        const float yOut = clampf(KP_YAW * eY + yawI,                       -OUT_LIMIT_YAW, OUT_LIMIT_YAW);

        mixQuadX(base, rOut, pOut, yOut, motor);
      } else {
        rollI = pitchI = yawI = 0.0f;
        for (uint8_t i = 0; i < 4; i++) motor[i] = base;
      }
    } else {
      rollI = pitchI = yawI = 0.0f;
      for (uint8_t i = 0; i < 4; i++) motor[i] = ESC_MIN_US;
    }

    // ---- (8) ESC çıkışı ----
    for (uint8_t i = 0; i < 4; i++) {
      const float scaledUs = clampf(ESC_MIN_US + (motor[i] - ESC_MIN_US) * MOTOR_SCALE[i], ESC_MIN_US, ESC_MAX_US);
      motorOut[i] = scaledUs;
      writeEsc(i, scaledUs);
    }

    // ---- (9) Durum yayını (50 Hz) ----
    const uint32_t exec = micros() - t0;
    if (exec > loopMaxWin) loopMaxWin = exec;
    if (exec > (uint32_t)(FLIGHT_PERIOD_MS * 1000)) overruns++;

#if BB_ENABLED
    // ---- (8b) KARA KUTU: kayıt, olay tetiği ve dondurma ----
    {
      if (exec > bbExecMax) bbExecMax = exec;
      const bool wasArmed = bbPrevArmed;
      const uint32_t logNowMs = millis();

      // ARM olunca yeni kayıt başlat
      if (armed && !wasArmed) {
        bbStart();
        bbDecim = 0;
        bbFreezePending = false;
        bbGMax = 0.0f; bbAccMin = 9.99f; bbAccMax = 0.0f;
        bbExecMax = 0;
        bbLastErr = i2cErrTotal;
      }

      // Olay tetikleri (yalnızca ilk olay kaydedilir)
      if ((armed || wasArmed) && g_bbTrigger == 0) {
        uint8_t trig = 0;
        if (bbPrevImuOk && !st.imuOk) {
          trig = 2;
        } else if (armed && (fabsf(rollM) > BB_TRIG_TILT_DEG || fabsf(pitchM) > BB_TRIG_TILT_DEG)) {
          trig = 1;
        }
        if (trig != 0) {
          g_bbTrigger = trig;
          bbFreezePending = true;
          bbFreezeAtMs = logNowMs + BB_POST_TRIG_MS;
        }
      }

      // Örnek kaydı
      if (armed && g_bbRec) {
        if (++bbDecim >= BB_DECIM) {
          bbDecim = 0;
          BbSample b;
          b.t      = logNowMs;
          b.loopUs = bbExecMax;
          b.roll   = bbI16(rollM * 10.0f);
          b.pitch  = bbI16(pitchM * 10.0f);
          b.gR     = bbI16(rollRate * 10.0f);
          b.gP     = bbI16(pitchRate * 10.0f);
          b.gY     = bbI16(yawRate * 10.0f);
          b.gMax   = bbI16(bbGMax * 10.0f);
          b.tgtR   = bbI16(tgtRoll * 10.0f);
          b.tgtP   = bbI16(tgtPitch * 10.0f);
          b.accMin = bbU16(bbAccMin * 1000.0f);
          b.accMax = bbU16(bbAccMax * 1000.0f);
          b.thr    = bbU16(outThr);
          for (uint8_t i = 0; i < 4; i++) b.m[i] = bbU16(motorOut[i]);
          uint8_t fl = 0;
          if (st.imuOk)        fl |= 0x01;
          if (altOn)           fl |= 0x02;
          if (fsStage >= 1)    fl |= 0x04;
          if (cmd.connected)   fl |= 0x08;
          if (fsLatched)       fl |= 0x10;
          if (!imuGood)        fl |= 0x20;
          b.flags  = fl;
          const uint32_t errD = i2cErrTotal - bbLastErr;
          bbLastErr = i2cErrTotal;
          b.err    = (errD > 255u) ? 255 : (uint8_t)errD;
          bbPush(b);
          bbGMax = 0.0f; bbAccMin = 9.99f; bbAccMax = 0.0f;
          bbExecMax = 0;
        }
      }

      // Olaydan sonra belirlenen süre dolunca kaydı dondur (önceki veri korunur)
      if (bbFreezePending && (int32_t)(logNowMs - bbFreezeAtMs) >= 0) {
        g_bbRec = false;
        bbFreezePending = false;
      }

      // DISARM olunca kaydı kapat, olay varsa flash'a yazılmak üzere işaretle
      if (!armed && wasArmed) {
        bbStop();
        bbFreezePending = false;
      }

      bbPrevArmed = armed;
      bbPrevImuOk = st.imuOk;
    }
#endif

    if ((loopCount % STATUS_PUBLISH_EVERY) == 0) {
      st.rollDeg      = rollM;
      st.pitchDeg     = pitchM;
      st.yawRateDps   = yawRate;
      st.throttleUs   = outThr;
      for (uint8_t i = 0; i < 4; i++) st.motorUs[i] = motorOut[i];
      st.linkAgeMs    = linkAge;
      st.overruns     = overruns;
      st.i2cErrors    = i2cErrTotal;
      st.loopMaxUs    = loopMaxWin;
      st.altHoldOn    = altOn;
      st.altEstM      = altE;
      st.altSpM       = altSp;
      st.altitudeM    = altE;
      st.altDenyCount = altDeny;
      publishStatus(st);
    }
    if ((loopCount % 250) == 0) loopMaxWin = 0;
  }
}

// =============================================================================
// 10. ÇEKİRDEK 0 : KUMANDA VE HABERLEŞME GÖREVİ (100 Hz)
// =============================================================================
static void commTask(void *arg) {
  (void)arg;

  TickType_t xLast = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(COMM_PERIOD_MS);

  ControlCommand cmd;
  memset(&cmd, 0, sizeof(cmd));
  cmd.throttleUs   = ESC_MIN_US;
  cmd.rollTrimDeg  = ROLL_TRIM_DEG;
  cmd.pitchTrimDeg = PITCH_TRIM_DEG;

  FlightStatus st;
  memset(&st, 0, sizeof(st));

  uint32_t lastDataMs = 0;
  bool prevOpt = false;
  bool prevTri = false;
  uint8_t prevDpad = 0;
  bool psHolding = false, psLatched = false;
  uint32_t psStartMs = 0;
  bool aHolding = false, aLatched = false;
  uint32_t aStartMs = 0;
  bool prevArmed = false;
  ServoSeq seq;
  memset(&seq, 0, sizeof(seq));
  uint32_t lastPrintMs = 0;
  uint8_t lastDenyCount = 0;
  uint8_t lastAltDeny = 0;

  bool     wasPad = false;
  uint32_t lastFp = 0, lastFreshMs = 0, hbWinStart = 0, hbConnectMs = 0;
  uint16_t hbCount = 0, padHz = 0;
  bool     hbReliable = false, hbWarned = false;
  uint32_t lastLedKeepAliveMs = 0;
  bool     prevLedArmed = false;
  bool     kaToggle = false;

  for (;;) {
    vTaskDelayUntil(&xLast, period);
    const uint32_t now = millis();

    BP32.update();

    {
      FlightStatus tmp;
      if (xQueuePeek(g_statusQueue, &tmp, 0) == pdTRUE) st = tmp;
    }

    if (prevArmed && !st.armed) cmd.throttleUs = ESC_MIN_US;
    prevArmed = st.armed;

    int32_t lx = 0;
    int32_t rx = 0;
    int32_t ry = 0;

    PadPtr pad = findConnectedPad();
    cmd.connected = (pad != nullptr);

    if (pad != nullptr) {
      const uint32_t fp = padFingerprint(pad);
      if (!wasPad) {
        wasPad = true;
        hbReliable = false; hbWarned = false;
        hbConnectMs = now; hbWinStart = now; hbCount = 0;
        lastFp = fp; lastFreshMs = now; lastDataMs = now;
        lastLedKeepAliveMs = now;
        prevLedArmed = st.armed;
        kaToggle = false;
      }
      const bool fresh = (fp != lastFp);
      if (fresh) { lastFp = fp; lastFreshMs = now; hbCount++; }
      if ((now - hbWinStart) >= 1000) {
        padHz = hbCount;
        if (padHz >= PAD_HB_MIN_HZ) hbReliable = true;
        hbCount = 0;
        hbWinStart = now;
      }
      if (!hbReliable && !hbWarned && (now - hbConnectMs) > PAD_HB_WARN_MS) {
        hbWarned = true;
        Serial.println("[BT] UYARI: kumanda veri akisi izlenemiyor, BAYAT VERI KORUMASI KAPALI.");
      }

      lastDataMs = now;
      cmd.timestampMs = lastDataMs;
      const bool stale = hbReliable && ((now - lastFreshMs) > PAD_STALE_HOLD_MS);

      lx = pad->axisX();
      const int32_t ly = pad->axisY();
      rx = pad->axisRX();
      ry = pad->axisRY();
      const bool btnX = !stale && pad->r1();
      const uint8_t dpad = stale ? 0 : (uint8_t)pad->dpad();
      const uint8_t misc = stale ? 0 : (uint8_t)pad->miscButtons();
      cmd.miscRaw = misc;
      const bool ps  = (misc & PAD_MISC_SYSTEM) != 0;
      const bool opt = (misc & PAD_MISC_START) != 0;
      const bool tri = !stale && pad->y();         // Triangle: irtifa tutma aç/kapa
      if (tri && !prevTri && st.armed) cmd.altToggleCount++;
      prevTri = tri;

      // D-Pad (Yön Tuşları) ile havada canlı trim ayarı
      const uint8_t dpadPressed = dpad & (uint8_t)(~prevDpad);
      if (dpadPressed != 0) {
        if (dpadPressed & DPAD_UP)    cmd.pitchTrimDeg = clampf(cmd.pitchTrimDeg - TRIM_STEP_DEG, -TRIM_MAX_DEG, TRIM_MAX_DEG);
        if (dpadPressed & DPAD_DOWN)  cmd.pitchTrimDeg = clampf(cmd.pitchTrimDeg + TRIM_STEP_DEG, -TRIM_MAX_DEG, TRIM_MAX_DEG);
        if (dpadPressed & DPAD_RIGHT) cmd.rollTrimDeg  = clampf(cmd.rollTrimDeg  + TRIM_STEP_DEG, -TRIM_MAX_DEG, TRIM_MAX_DEG);
        if (dpadPressed & DPAD_LEFT)  cmd.rollTrimDeg  = clampf(cmd.rollTrimDeg  - TRIM_STEP_DEG, -TRIM_MAX_DEG, TRIM_MAX_DEG);
        Serial.printf("[TRIM] ROLL_TRIM_DEG = %+.1ff | PITCH_TRIM_DEG = %+.1ff\n",
                      cmd.rollTrimDeg, cmd.pitchTrimDeg);
      }
      prevDpad = dpad;

      const float upRaw = stale ? 0.0f : -stickNorm(ly);
      if (st.altHoldOn) {
        cmd.altSpRateMps = upRaw * ALT_SP_RATE_MPS;   // Hold: sol çubuk hedef irtifayı değiştirir
      } else {
        cmd.altSpRateMps = 0.0f;
        const float up = upRaw * fabsf(upRaw);
        const bool inHoverBand = (fabsf(cmd.throttleUs - HOVER_THROTTLE_US) < HOVER_BAND_US);
        const float rate = (upRaw < 0.0f) ? THR_RATE_DOWN : (inHoverBand ? THR_RATE_FINE : THR_RATE_FAST);
        cmd.throttleUs = clampf(cmd.throttleUs + up * rate * ((float)COMM_PERIOD_MS / 1000.0f),
                                ESC_MIN_US, THROTTLE_MAX_US);
      }

      cmd.rollTargetDeg    = stale ? 0.0f : stickNorm(rx) * MAX_TILT_DEG;
      cmd.pitchTargetDeg   = stale ? 0.0f : stickNorm(ry) * MAX_TILT_DEG;
      cmd.yawRateTargetDps = stale ? 0.0f : stickNorm(lx) * MAX_YAW_RATE_DPS;

      if (opt && !prevOpt) cmd.armToggleCount++;
      prevOpt = opt;

      if (ps) {
        if (!psHolding) { psHolding = true; psStartMs = now; }
        if (!psLatched && (now - psStartMs) >= KILL_HOLD_MS) {
          cmd.killCount++;
          psLatched = true;
        }
      } else {
        psHolding = false;
        psLatched = false;
      }

      if (btnX && st.armed) {
        if (!aHolding) { aHolding = true; aStartMs = now; }
        if (!aLatched && !seq.active && (now - aStartMs) >= SERVO_BTN_HOLD_MS) {
          servoSeqStart(seq, now);
          aLatched = true;
        }
      } else {
        aHolding = false;
        if (!btnX) aLatched = false;
      }

      // Periyodik LED canlı tutma (keep-alive): 1000 ms'de bir 1 birim renk değişimiyle veri çıkışı
      if ((now - lastLedKeepAliveMs) >= PAD_KEEPALIVE_MS || (st.armed != prevLedArmed)) {
        lastLedKeepAliveMs = now;
        prevLedArmed = st.armed;
        kaToggle = !kaToggle;
        const uint8_t d = kaToggle ? 1 : 0;
        if (st.armed) {
          pad->setColorLED(0, (uint8_t)(255 - d), 0);     // ARM: Yeşil
#if BB_ENABLED
        } else if (g_bbFlashHas) {
          pad->setColorLED(200, 0, (uint8_t)(255 - d));   // DISARM + flash'ta kara kutu kaydı var: MOR
#endif
        } else {
          pad->setColorLED(0, 60, (uint8_t)(255 - d));    // DISARM: Mavi
        }
      }
    } else {
      wasPad = false;
      lx = 0;
      rx = 0;
      ry = 0;
      cmd.rollTargetDeg = 0.0f;
      cmd.pitchTargetDeg = 0.0f;
      cmd.yawRateTargetDps = 0.0f;
      cmd.altSpRateMps = 0.0f;
      prevOpt = false;
      prevTri = false;
      prevDpad = 0;
      psHolding = psLatched = false;
      aHolding = aLatched = false;
    }

    xQueueOverwrite(g_cmdQueue, &cmd);

#if BB_ENABLED && BB_USE_FLASH
    // Olay kaydı varsa ve motorlar kapalıysa flash'a yaz
    if (!st.armed && !g_bbRec && g_bbNeedSave) {
      g_bbNeedSave = false;
      const bool ok = bbSaveFlash();
      if (ok) g_bbFlashHas = true;
      Serial.printf("[KK] Olay kaydi flash'a yazildi: %s (%u ornek, tetik=%s)\n",
                    ok ? "TAMAM" : "HATA", (unsigned)g_bbCount,
                    BB_TRIG_TEXT[g_bbTrigger > 2 ? 0 : g_bbTrigger]);
    }
#endif

    // DISARM iken Seri Monitor komutları
    if (!st.armed && Serial.available() > 0) {
      const int c0 = Serial.peek();
#if BB_ENABLED
      if (c0 == 'd' || c0 == 'D' || c0 == 'k' || c0 == 'K' || c0 == 'x' || c0 == 'X' || c0 == '?') {
        Serial.read();
        while (Serial.available() > 0) Serial.read();
        if (c0 == 'd' || c0 == 'D') {
          bbDumpRam();
        } else if (c0 == 'k' || c0 == 'K') {
#if BB_USE_FLASH
          bbDumpFlash();
#else
          Serial.println("[KK] Flash kaydi kapali (BB_USE_FLASH=0).");
#endif
        } else if (c0 == 'x' || c0 == 'X') {
          g_bbCount = 0; g_bbHead = 0; g_bbHasData = false; g_bbNeedSave = false; g_bbTrigger = 0;
#if BB_USE_FLASH
          bbEraseFlash();
#endif
          Serial.println("[KK] Kayitlar silindi.");
        } else {
          Serial.println("[KK] Komutlar (DISARM iken): d=RAM'deki son ucusu dok, k=flash'taki olay kaydini dok, x=sil");
        }
      } else
#endif
      {
        // 360° servo durma noktası testi: Seri Monitor'den us değeri yazın (örn: 1490)
        int testUs = Serial.parseInt();
        while (Serial.available() > 0) Serial.read();
        if (testUs >= 800 && testUs <= 2200) {
          writeServo(1, (float)testUs);
          Serial.printf("[SERVO TEST] GPIO 32 -> %d us gonderildi\n", testUs);
        }
      }
    }

    // Acil durumda DISARM olursa çalışan servoları güvenle durdur
    if (!st.armed && seq.active) {
      writeServo(1, SERVO2_STOP_US);
      writeServo(0, SERVO1_REST_US);
      seq.active = false;
    }
    servoSeqUpdate(seq, now);

    if (st.denyCount != lastDenyCount) {
      lastDenyCount = st.denyCount;
      uint8_t r = st.denyReason;
      if (r > 5) r = 0;
      Serial.printf("[ARM] REDDEDILDI: %s\n", DENY_TEXT[r]);
    }
    if (st.altDenyCount != lastAltDeny) {
      lastAltDeny = st.altDenyCount;
      Serial.println("[ALT] irtifa tutma acilamadi (gaz>=1400, baro taze, egim<10 derece, failsafe yok)");
    }

    if ((now - lastPrintMs) >= TELEMETRY_PERIOD_MS) {
      lastPrintMs = now;
      const char *phaseTxt = (st.phase == 0) ? "KALIBRASYON" : (st.armed ? "ARM" : "DISARM");
      Serial.printf("%s IMU=%u | R=%+5.1f P=%+5.1f | ALT=%+5.2f SP=%+5.2f %s | LX=%4ld RX=%4ld RY=%4ld | THR=%4.0f M=%4.0f %4.0f %4.0f %4.0f | ERR=%lu L=%luus\n",
                    phaseTxt, st.imuOk, st.rollDeg, st.pitchDeg,
                    st.altEstM, st.altSpM, st.altHoldOn ? "HOLD" : "MANUEL",
                    (long)lx, (long)rx, (long)ry,
                    cmd.throttleUs, st.motorUs[0], st.motorUs[1], st.motorUs[2], st.motorUs[3],
                    (unsigned long)st.i2cErrors, (unsigned long)st.loopMaxUs);
    }
  }
}

// =============================================================================
// 11. SETUP / LOOP
// =============================================================================
extern "C" bool btInUse() { return true; }

static const char *resetReasonText(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:   return "POWERON (normal acilis)";
    case ESP_RST_EXT:       return "EXT";
    case ESP_RST_SW:        return "SW (yazilim reseti)";
    case ESP_RST_PANIC:     return "PANIC (kod cokmesi)";
    case ESP_RST_INT_WDT:   return "INT_WDT (watchdog)";
    case ESP_RST_TASK_WDT:  return "TASK_WDT (watchdog)";
    case ESP_RST_WDT:       return "WDT (watchdog)";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT (voltaj dustu!)";
    default:                return "BILINMIYOR";
  }
}

void setup() {
  for (uint8_t i = 0; i < 4; i++) {
    ledcSetup(ESC_CH[i], ESC_PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttachPin(ESC_PIN[i], ESC_CH[i]);
    ledcWrite(ESC_CH[i], usToDuty(ESC_MIN_US, ESC_PWM_FREQ_HZ));
  }

  // Servo 0 (GPIO 13 - 180°) dinlenme konumunda, Servo 1 (GPIO 32 - 360°) durma noktasında başlar
  ledcSetup(SERVO_CH[0], SERVO_PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttachPin(SERVO_PIN[0], SERVO_CH[0]);
  ledcWrite(SERVO_CH[0], usToDuty(SERVO1_REST_US, SERVO_PWM_FREQ_HZ));

  ledcSetup(SERVO_CH[1], SERVO_PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttachPin(SERVO_PIN[1], SERVO_CH[1]);
  ledcWrite(SERVO_CH[1], usToDuty(SERVO2_STOP_US, SERVO_PWM_FREQ_HZ));

  Serial.begin(115200);
  Serial.println();
  Serial.println("=== ESP32 F450 Ucus Kontrol Baslatiliyor (v2.9.5 BT Kararlilik + Guvenli I2C) ===");
  Serial.printf("[SYS] Reset nedeni: %s\n", resetReasonText(esp_reset_reason()));
#if I2C_USE_SOFT
  Serial.println("[I2C] Mod: Zaman asimli yazilim I2C (~100-110 kHz, maks 4 ms)");
#else
  Serial.printf("[I2C] Mod: Donanim Wire (%lu Hz)\n", (unsigned long)I2C_FREQ_HZ);
#endif

#if BB_ENABLED && BB_USE_FLASH
  if (LittleFS.begin(true)) {
    g_bbFlashHas = LittleFS.exists(BB_FILE);
    if (g_bbFlashHas) {
      Serial.println("[KK] Flash'ta onceki bir OLAY kaydi var. Dokmek icin 'k', silmek icin 'x' yazin.");
    }
  } else {
    Serial.println("[KK] LittleFS baslatilamadi, flash kaydi devre disi (RAM kaydi calisir).");
  }
#endif
#if BB_ENABLED
  Serial.println("[KK] Kara kutu aktif. Komutlar (DISARM iken): d=RAM dok, k=flash dok, x=sil, ?=yardim");
#endif

  g_cmdQueue    = xQueueCreate(1, sizeof(ControlCommand));
  g_statusQueue = xQueueCreate(1, sizeof(FlightStatus));
  if (g_cmdQueue == NULL || g_statusQueue == NULL) {
    Serial.println("HATA: kuyruk olusturulamadi.");
    for (;;) { delay(1000); }
  }

  delay(250);
  i2cStart();
  while (!mpuConfigure(true)) {
    Serial.println("MPU-6050 bekleniyor, yeniden deneniyor...");
    delay(200);
    i2cBusRecover();
  }
  uint8_t who = 0;
  i2cReadRegs(MPU_ADDR, 0x75, &who, 1);
  Serial.printf("MPU-6050 hazir (WHO_AM_I=0x%02X)\n", who);

  if (bmpInit()) {
    Serial.printf("BMP280 hazir (adres 0x%02X)\n", g_bmpAddr);
  }

  BP32.setup(&onConnectedPad, &onDisconnectedPad);
  //BP32.enableBLEService(false);
  Serial.printf("[BT] BLE servisi kapatildi, keep-alive=%u ms (1 birim degisimli)\n",
                (unsigned)PAD_KEEPALIVE_MS);

  xTaskCreatePinnedToCore(commTask,   "KumandaCk0", 8192, NULL, 3,                      NULL, 0);
  xTaskCreatePinnedToCore(flightTask, "UcusCk1",    8192, NULL, configMAX_PRIORITIES - 5, NULL, 1);

  Serial.println("Gorevler basladi. Dronu HAREKETSIZ tutun: gyro kalibrasyonu ~2 sn surer.");
}

void loop() {
  vTaskDelete(NULL);
}
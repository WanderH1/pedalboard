#include <SPI.h>
#include <TFT_eSPI.h>
#include <driver/i2s.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <math.h>
#include <stdio.h>

// =====================================================================
// 1. БЫСТРЫЕ НАСТРОЙКИ ЗВУКА, БАЛАНСА ГРОМКОСТИ И ЭЛАСТОМЕРА
// =====================================================================
#define INPUT_GAIN        3.5f   // Входное усиление гитары (1.0f .. 8.0f)
#define MASTER_VOL        0.80f  // Общая громкость наушников (0.1f .. 1.0f)
#define DELAY_MS          240    // Время эха в CHORUS (мс)

// Поправка нуля эластомера: вычитаем 25% (0.25f) фонового заполнения в покое
#define ELAST_ZERO_OFFSET 0.25f  // Диапазон: 0.0f .. 0.60f

// Тонкая подстройка громкости каждого эффекта под BYPASS (1.0f = авто-норма)
#define FX_NORM_FUZZ      1.00f
#define FX_NORM_CHORUS    1.00f
#define FX_NORM_TREM      1.00f
#define FX_NORM_METAL     1.00f
#define FX_NORM_WAH       1.00f

#define GATE_THRESH       0.003f
#define ELAST_DROP_MV     500.0f
#define ELAST_DEADZONE    0.05f
#define ELAST_INVERT      false

#define CORD_ON_MV        200.0f
#define CORD_OFF_MV       165.0f

#define PACKET_MAGIC      0xE1A57001UL
#define RF_TIMEOUT_MS     600

// =====================================================================
// 2. РАСПИНОВКА
// =====================================================================
#define I2S_MCLK          3      // RX0 -> PCM1808 MCLK
#define I2S_SD_IN         32     // D32 <- PCM1808 SD
#define I2S_BCLK          27     // D27 -> PCM1808 BCLK + PCM5102A BCK
#define I2S_LRCLK         26     // D26 -> PCM1808 LR   + PCM5102A LRCK
#define I2S_DIN_OUT       25     // D25 -> PCM5102A DIN

#define ELAST_PIN         34     // Локальный эластомер (ADC1)

#define ENC1_CLK          19
#define ENC1_DT           21
#define ENC1_SW           22

#define ENC2_CLK          33
#define ENC2_DT           14
#define ENC2_SW           13

// =====================================================================
// 3. СТРУКТУРЫ ДАННЫХ, ЭКРАН И СОСТОЯНИЕ
// =====================================================================
typedef struct __attribute__((packed)) {
  uint32_t magic;
  float tension;
  uint16_t rawMv;
} ElastPacket;

TFT_eSPI tft = TFT_eSPI(320, 240);

#define COL_BG       0x0841
#define COL_CARD     0x10A3
#define COL_BORDER   0x31A6
#define COL_CYAN     0x06BF
#define COL_PINK     0xF8B2
#define COL_AMBER    0xD302
#define COL_GREEN    0x07E0
#define COL_TEXT_DIM 0x8410

const char* FX_NAMES[] = {"BYPASS", "FUZZ", "CHORUS", "TREM", "METAL", "WAH"};
const int FX_COUNT = 6;

// elastMode: 0 = OFF, 1 = ON, 2 = INVERTED
struct Slot {
  volatile int fxIndex;
  volatile int baseLevel;
  volatile int elastMode;
};

Slot slots[4] = {
  {0, 30, 1},
  {0, 30, 0},
  {0, 30, 1},
  {0, 30, 0}
};

int selectedSlot = 0;
int viewOffset = 0;
bool editMode = false;

// --- Энкодеры ---
const int8_t ENC_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};
uint8_t enc1State = 0, enc2State = 0;
int enc1Acc = 0, enc2Acc = 0;
const int STEPS_PER_CLICK = 4;

bool lastBtn1 = HIGH, lastBtn2 = HIGH;
unsigned long lastBtn1Time = 0, lastBtn2Time = 0;

// --- Эластомер (Локальный + ESP-NOW) ---
volatile float elastTension = 0.0f;
volatile float remoteTension = 0.0f;
volatile uint16_t remoteRawMv = 0;
volatile uint32_t rxPacketCount = 0;
volatile unsigned long lastRemoteMs = 0;

bool  localConnected = false;
float localRestMv = 0.0f;
float localSmoothMv = 0.0f;
int   localOnTicks = 0;
int   localOffTicks = 0;

int lastDrawnTension = -1;
int lastDrawnSource = -1;

// Быстрые и безопасные мат. функции для FPU ESP32
static inline float clamp01Safe(float v) {
  if (!isfinite(v) || v < 0.0f) return 0.0f;
  if (v > 1.0f) return 1.0f;
  return v;
}

static inline float fastTanh(float x) {
  if (x <= -3.0f) return -1.0f;
  if (x >=  3.0f) return  1.0f;
  float x2 = x * x;
  return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

static inline float fastSin(float x) {
  const float B = 1.27323954f;   // 4 / PI
  const float C = -0.40528473f;  // -4 / PI^2
  float y = B * x + C * x * fabsf(x);
  return 0.225f * (y * fabsf(y) - y) + y;
}

// Колбэк приёма ESP-NOW (совместим с ESP32 Core 2.x и 3.x)
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void onEspNowRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
#else
void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int len) {
#endif
  if (len == sizeof(ElastPacket)) {
    ElastPacket pkt;
    memcpy(&pkt, data, sizeof(pkt));
    if (pkt.magic == PACKET_MAGIC) {
      remoteTension = clamp01Safe(pkt.tension);
      remoteRawMv   = pkt.rawMv;
      lastRemoteMs  = millis();
      rxPacketCount++;
    }
  }
}

// =====================================================================
// 4. ОПТИМИЗИРОВАННЫЙ АУДИО DSP-ДВИЖОК (ЯДРО 1)
// =====================================================================
#define SAMPLE_RATE      44100
#define BUF_LEN          64
#define DELAY_SAMPLES    ((SAMPLE_RATE * DELAY_MS) / 1000)
#define CHORUS_BUF_SIZE  2048
#define TWO_PI_F         6.2831853f
#define PI_F             3.14159265f

static int16_t delayBuf[DELAY_SAMPLES];
static int delayIdx = 0;
static float delayLpState = 0.0f; // Тёплый фильтр повторов дилея

static int16_t chorusBuf[CHORUS_BUF_SIZE];
static int chorusIdx = 0;
static float chorusPhase = -PI_F;

static float dcPrevIn = 0.0f, dcPrevOut = 0.0f;
static float smoothTension = 0.0f;

// Состояния фильтров на 4 слота
static float fuzzEnv[4]   = {0};
static float fuzzDcIn[4]  = {0};
static float fuzzDcOut[4] = {0};
static float fuzzLp[4]    = {0};

static float tremPhase[4] = {-PI_F, -PI_F, -PI_F, -PI_F};

static float metalEnv[4]      = {0};
static float metalPreHpIn[4]  = {0};
static float metalPreHpOut[4] = {0};
static float metalPreMidLp[4] = {0};
static float metalSt2HpIn[4]  = {0};
static float metalSt2HpOut[4] = {0};
static float metalCabLp1[4]   = {0};
static float metalCabLp2[4]   = {0};
static float metalLowLp[4]    = {0};
static float metalMidLp[4]    = {0};

static float wahLp[4] = {0};
static float wahBp[4] = {0};

static int32_t i2sInBuf[BUF_LEN * 2];
static int32_t i2sOutBuf[BUF_LEN * 2];

// Предрасчитанные параметры слотов (обновляются 1 раз на блок из 64 сэмплов)
struct BlockParams {
  int   fx;
  bool  active;
  float mix;
  float p1, p2, p3, p4, p5, p6, p7, p8, p9, p10, p11, p12;
};

static BlockParams gBp[4];

static inline void prepareBlockParams(int s, int fx, float amt) {
  BlockParams &bp = gBp[s];
  bp.fx = fx;
  amt = clamp01Safe(amt);

  // CHORUS/DELAY (2) и WAH (5) работают всегда, чтобы хвост эха не рвался при LVL=0%
  bp.active = (fx != 0) && (fx == 2 || fx == 5 || amt > 0.005f);
  if (!bp.active) return;

  bp.mix = fminf(1.0f, amt / 0.30f);
  float amt2 = amt * amt;

  switch (fx) {
    case 1: { // FUZZ
      float drive = 0.60f + amt * 3.0f + (amt2 * amt) * 34.0f;
      float bias  = amt2 * 0.55f;
      float crushDrive = 0.85f + amt * 1.15f;
      bp.p1 = drive;
      bp.p2 = bias;
      bp.p3 = fastTanh(bias);
      bp.p4 = 1.0f / fastTanh(drive);
      bp.p5 = amt2 * 0.55f;                                   // filth
      bp.p6 = crushDrive;
      bp.p7 = 1.0f / fastTanh(crushDrive);
      bp.p8 = 0.16f + amt * 0.34f;                            // lpAlpha
      bp.p9 = (0.94f / (1.0f + 0.45f * amt)) * FX_NORM_FUZZ;  // levelComp
      break;
    }
    case 2: { // DELAY + МЯГКИЙ CHORUS
      // Хорус мягкий и ненавязчивый (не перебивает дилей и не «уводит» строй)
      float chRate    = 0.35f + amt * 0.55f;                  // 0.35 .. 0.90 Гц
      float chorusMix = amt * 0.32f;                          // 0 .. 32%
      // Дилей хорошо заметный по громкости и длительности хвоста, но тёплый
      float delayMix  = amt * 0.95f;                          // 0 .. 95%
      bp.p1 = (TWO_PI_F * chRate) / SAMPLE_RATE;              // phaseInc
      bp.p2 = 35.0f + amt * 65.0f;                            // chDepth (~0.8 .. 2.3 мс)
      bp.p3 = chorusMix;
      bp.p4 = 1.0f / sqrtf(1.0f + chorusMix * chorusMix);     // invChNorm
      bp.p5 = 0.15f + amt * 0.55f;                            // feedback (0.15 .. 0.70)
      bp.p6 = delayMix;
      bp.p7 = (1.0f / sqrtf(1.0f + 0.30f * delayMix * delayMix)) * FX_NORM_CHORUS;
      break;
    }
    case 3: { // TREMOLO
      float freq  = 2.5f + amt * 8.5f;
      float depth = amt * 0.90f;
      float denom = 1.0f - depth + 0.375f * depth * depth;
      float rmsComp = (denom > 0.1f) ? (1.0f / sqrtf(denom)) : 1.48f;
      if (rmsComp > 1.48f) rmsComp = 1.48f;
      bp.p1 = (TWO_PI_F * freq) / SAMPLE_RATE;                // phaseInc
      bp.p2 = depth;
      bp.p3 = rmsComp * FX_NORM_TREM;
      break;
    }
    case 4: { // METAL
      float drive1 = 0.55f + amt * 1.80f + amt2 * 6.85f;
      float bias1  = 0.10f * amt;
      float drive2 = 0.50f + amt2 * 8.00f;
      bp.p1  = 0.20f + amt * 0.90f;                           // preBoost
      bp.p2  = drive1;
      bp.p3  = bias1;
      bp.p4  = fastTanh(bias1);
      bp.p5  = 1.0f / fastTanh(drive1);
      bp.p6  = drive2;
      bp.p7  = 1.0f / fastTanh(drive2);
      bp.p8  = 0.28f + amt * 0.24f;                           // cabAlpha
      bp.p9  = 1.05f + amt * 0.30f;                           // gLow
      bp.p10 = 1.00f - amt * 0.32f;                           // gMid
      bp.p11 = 1.05f + amt * 0.45f;                           // gHigh
      bp.p12 = (0.92f / (1.0f + 0.45f * amt)) * FX_NORM_METAL;// levelComp
      break;
    }
    case 5: { // WAH
      float fc = 350.0f + amt * 750.0f + amt2 * 1150.0f;
      bp.p1 = (TWO_PI_F * fc) / (SAMPLE_RATE * 2.0f);         // f (2x oversamp)
      bp.p2 = 0.21f;                                          // q
      bp.p3 = (0.21f * 1.22f) * FX_NORM_WAH;                  // bpGain
      bp.p4 = 0.22f * FX_NORM_WAH;                            // dryGain
      break;
    }
  }
}

static inline float processEffectFast(int s, float x) {
  const BlockParams &bp = gBp[s];

  switch (bp.fx) {
    case 1: { // FUZZ
      float ax = fabsf(x);
      float env = fuzzEnv[s];
      env += (ax > env ? 0.025f : 0.00005f) * (ax - env);
      fuzzEnv[s] = env;

      float xNorm = x / (env + 0.008f);
      float st = (fastTanh(xNorm * bp.p1 + bp.p2) - bp.p3) * bp.p4;
      float dirty = st + bp.p5 * (fabsf(st) - 0.50f);
      dirty = fastTanh(dirty * bp.p6) * bp.p7;

      float ac = dirty - fuzzDcIn[s] + 0.994f * fuzzDcOut[s];
      fuzzDcIn[s]  = dirty;
      fuzzDcOut[s] = ac;

      fuzzLp[s] += bp.p8 * (ac - fuzzLp[s]);

      float gate = env * (1.0f / GATE_THRESH);
      if (gate > 1.0f) gate = 1.0f;
      float wetOut = fuzzLp[s] * env * bp.p9 * (gate * gate);
      return x + (wetOut - x) * bp.mix;
    }

    case 2: { // DELAY + МЯГКИЙ CHORUS
      chorusPhase += bp.p1;
      if (chorusPhase > PI_F) chorusPhase -= TWO_PI_F;

      float chDelay = 450.0f + fastSin(chorusPhase) * bp.p2;
      float readPos = (float)chorusIdx - chDelay;
      if (readPos < 0.0f) readPos += CHORUS_BUF_SIZE;
      int idx0 = ((int)readPos) & (CHORUS_BUF_SIZE - 1);
      int idx1 = (idx0 + 1) & (CHORUS_BUF_SIZE - 1);
      float frac = readPos - (float)((int)readPos);

      float chSample = (chorusBuf[idx0] + (chorusBuf[idx1] - chorusBuf[idx0]) * frac) * (1.0f / 32767.0f);

      float clampedX = x;
      if (clampedX >  1.0f) clampedX =  1.0f;
      if (clampedX < -1.0f) clampedX = -1.0f;
      chorusBuf[chorusIdx] = (int16_t)(clampedX * 32767.0f);
      chorusIdx = (chorusIdx + 1) & (CHORUS_BUF_SIZE - 1);

      float afterChorus = (x + chSample * bp.p3) * bp.p4;

      // Тёплый аналоговый фильтр в цепи повторов (убирает резкость/агрессию)
      float delayedRaw = delayBuf[delayIdx] * (1.0f / 32767.0f);
      delayLpState += 0.35f * (delayedRaw - delayLpState);

      float toStore = fastTanh(afterChorus * 0.78f + delayLpState * bp.p5);
      delayBuf[delayIdx] = (int16_t)(toStore * 32767.0f);
      if (++delayIdx >= DELAY_SAMPLES) delayIdx = 0;

      return (afterChorus + delayLpState * bp.p6) * bp.p7;
    }

    case 3: { // TREMOLO
      tremPhase[s] += bp.p1;
      if (tremPhase[s] > PI_F) tremPhase[s] -= TWO_PI_F;
      float lfo = 0.5f * (1.0f + fastSin(tremPhase[s]));
      return x * (1.0f - bp.p2 * (1.0f - lfo)) * bp.p3;
    }

    case 4: { // METAL
      float ax = fabsf(x);
      float env = metalEnv[s];
      env += (ax > env ? 0.030f : 0.00007f) * (ax - env);
      metalEnv[s] = env;

      float xNorm = x / (env + 0.008f);
      float tight = xNorm - metalPreHpIn[s] + 0.966f * metalPreHpOut[s];
      metalPreHpIn[s]  = xNorm;
      metalPreHpOut[s] = tight;

      metalPreMidLp[s] += 0.16f * (tight - metalPreMidLp[s]);
      float preBoosted = tight + (tight - metalPreMidLp[s]) * bp.p1;

      float st1 = (fastTanh(preBoosted * bp.p2 + bp.p3) - bp.p4) * bp.p5;
      float st1Ac = st1 - metalSt2HpIn[s] + 0.981f * metalSt2HpOut[s];
      metalSt2HpIn[s]  = st1;
      metalSt2HpOut[s] = st1Ac;

      float st2 = fastTanh(st1Ac * bp.p6) * bp.p7;

      metalCabLp1[s] += bp.p8 * (st2 - metalCabLp1[s]);
      metalCabLp2[s] += bp.p8 * (metalCabLp1[s] - metalCabLp2[s]);
      float cab = metalCabLp2[s];

      metalLowLp[s] += 0.026f * (cab - metalLowLp[s]);
      metalMidLp[s] += 0.21f  * (cab - metalMidLp[s]);
      float low  = metalLowLp[s];
      float mid  = metalMidLp[s] - low;
      float high = cab - metalMidLp[s];

      float shaped = low * bp.p9 + mid * bp.p10 + high * bp.p11;

      float gate = env * (1.0f / (GATE_THRESH * 1.25f));
      if (gate > 1.0f) gate = 1.0f;
      float wetOut = shaped * env * bp.p12 * (gate * gate);
      return x + (wetOut - x) * bp.mix;
    }

    case 5: { // WAH
      float f = bp.p1;
      float q = bp.p2;
      float lp = wahLp[s];
      float bpv = wahBp[s];

      float hp = x - lp - q * bpv;
      bpv += f * hp;
      lp  += f * bpv;

      hp = x - lp - q * bpv;
      bpv += f * hp;
      lp  += f * bpv;

      wahLp[s] = lp;
      wahBp[s] = bpv;
      return bpv * bp.p3 + x * bp.p4;
    }
  }
  return x;
}

void audioTask(void* param) {
  memset(delayBuf, 0, sizeof(delayBuf));
  memset(chorusBuf, 0, sizeof(chorusBuf));
  delayLpState = 0.0f;

  i2s_config_t i2s_config = {};
  i2s_config.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX | I2S_MODE_RX);
  i2s_config.sample_rate = SAMPLE_RATE;
  i2s_config.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  i2s_config.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  i2s_config.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  i2s_config.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  i2s_config.dma_buf_count = 4;
  i2s_config.dma_buf_len = BUF_LEN;
  i2s_config.use_apll = true;
  i2s_config.tx_desc_auto_clear = true;
  i2s_config.fixed_mclk = 0;

  i2s_pin_config_t pin_config = {};
  pin_config.mck_io_num   = I2S_MCLK;
  pin_config.bck_io_num   = I2S_BCLK;
  pin_config.ws_io_num    = I2S_LRCLK;
  pin_config.data_out_num = I2S_DIN_OUT;
  pin_config.data_in_num  = I2S_SD_IN;

  i2s_driver_install(I2S_NUM_0, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &pin_config);
  i2s_zero_dma_buffer(I2S_NUM_0);

  size_t bytesRead = 0, bytesWritten = 0;

  while (true) {
    i2s_read(I2S_NUM_0, i2sInBuf, sizeof(i2sInBuf), &bytesRead, portMAX_DELAY);
    int samples = bytesRead / (sizeof(int32_t) * 2);

    // Плавное сглаживание натяжения от эластомера (~12 мс)
    float targetT = clamp01Safe(elastTension);
    smoothTension = clamp01Safe(smoothTension + 0.12f * (targetT - smoothTension));

    // Пересчёт параметров всех 4 слотов с учётом LVL и эластомера (ON / INVERTED)
    for (int s = 0; s < 4; s++) {
      int fx = slots[s].fxIndex;
      float base = clamp01Safe(slots[s].baseLevel * 0.01f);
      int elMode = slots[s].elastMode;

      float curAmt = base;
      if (elMode == 1)      curAmt = base + (1.0f - base) * smoothTension;
      else if (elMode == 2) curAmt = base - base * smoothTension;
      curAmt = clamp01Safe(curAmt);

      prepareBlockParams(s, fx, curAmt);
    }

    for (int i = 0; i < samples; i++) {
      float raw = (float)i2sInBuf[i * 2] * (1.0f / 2147483648.0f);
      float x = raw - dcPrevIn + 0.995f * dcPrevOut;
      dcPrevIn = raw;
      dcPrevOut = x;

      x *= INPUT_GAIN;

      for (int s = 0; s < 4; s++) {
        if (gBp[s].active) {
          x = processEffectFast(s, x);
        }
      }

      if (!isfinite(x)) x = 0.0f;
      float out = fastTanh(x * MASTER_VOL);
      int32_t outSample = (int32_t)(out * 2147483000.0f);
      i2sOutBuf[i * 2]     = outSample;
      i2sOutBuf[i * 2 + 1] = outSample;
    }

    i2s_write(I2S_NUM_0, i2sOutBuf, bytesRead, &bytesWritten, portMAX_DELAY);
  }
}

// =====================================================================
// 5. ГРАФИКА (БЕЗ String -> НОЛЬ ФРАГМЕНТАЦИИ КУЧИ)
// =====================================================================
void drawTensionBar(int percent, int source) {
  int safePct = constrain(percent, 0, 100);
  int barW = 290;
  tft.fillRoundRect(6, 6, barW, 16, 4, COL_CARD);
  tft.drawRoundRect(6, 6, barW, 16, 4, COL_BORDER);

  int fillW = constrain((safePct * (barW - 4)) / 100, 0, barW - 4);
  if (fillW > 0) {
    uint16_t fillCol = (source == 2) ? COL_GREEN : COL_CYAN;
    if (fillW < 6) tft.fillRect(8, 8, fillW, 12, fillCol);
    else           tft.fillRoundRect(8, 8, fillW, 12, 3, fillCol);
  }

  uint16_t dotCol = COL_BORDER;
  if (source == 1) dotCol = COL_CYAN;
  else if (source == 2) dotCol = COL_GREEN;
  tft.fillCircle(306, 14, 5, dotCol);
}

void drawSlotAt(int slotIdx, int screenPos) {
  int cardW = 151;
  int cardH = 206;
  int x = 6 + screenPos * (cardW + 6);
  int y = 28;
  char txtBuf[16];

  uint16_t borderCol = COL_BORDER;
  if (slotIdx == selectedSlot) {
    borderCol = editMode ? COL_PINK : COL_CYAN;
  }

  tft.fillRoundRect(x, y, cardW, cardH, 8, COL_CARD);
  tft.drawRoundRect(x, y, cardW, cardH, 8, borderCol);
  if (slotIdx == selectedSlot) {
    tft.drawRoundRect(x + 1, y + 1, cardW - 2, cardH - 2, 7, borderCol);
  }

  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(slotIdx == selectedSlot ? borderCol : COL_TEXT_DIM, COL_CARD);
  snprintf(txtBuf, sizeof(txtBuf), "0%d", slotIdx + 1);
  tft.drawString(txtBuf, x + 12, y + 10, 4);

  int idx = constrain(slots[slotIdx].fxIndex, 0, FX_COUNT - 1);
  bool isBypass = (idx == 0);
  uint16_t fxBg  = isBypass ? 0x18E4 : 0x2146;
  uint16_t fxTxt = isBypass ? COL_TEXT_DIM : TFT_WHITE;
  tft.fillRoundRect(x + 10, y + 44, cardW - 20, 44, 6, fxBg);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(fxTxt, fxBg);

  int fxFont = (tft.textWidth(FX_NAMES[idx], 4) > (cardW - 26)) ? 2 : 4;
  tft.drawString(FX_NAMES[idx], x + cardW / 2, y + 66, fxFont);

  int lvl = constrain(slots[slotIdx].baseLevel, 0, 100);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(COL_TEXT_DIM, COL_CARD);
  tft.drawString("LVL", x + 12, y + 100, 2);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(TFT_WHITE, COL_CARD);
  snprintf(txtBuf, sizeof(txtBuf), "%d%%", lvl);
  tft.drawString(txtBuf, x + cardW - 12, y + 100, 2);

  int barX = x + 12, barY = y + 122, barW = cardW - 24, barH = 14;
  tft.fillRoundRect(barX, barY, barW, barH, 4, COL_BG);
  int fillW = constrain((lvl * barW) / 100, 0, barW);
  if (fillW > 0) {
    if (fillW < 8) tft.fillRect(barX, barY, fillW, barH, COL_CYAN);
    else           tft.fillRoundRect(barX, barY, fillW, barH, 4, COL_CYAN);
  }

  int elMode = constrain(slots[slotIdx].elastMode, 0, 2);
  int pillY = y + 150;
  int pillH = 42;
  uint16_t pillBg = COL_BG;
  uint16_t pillTxt = COL_TEXT_DIM;
  const char* pillLabel = "ELAST OFF";

  if (elMode == 1) {
    pillBg = COL_PINK;
    pillTxt = TFT_WHITE;
    pillLabel = "ELAST ON";
  } else if (elMode == 2) {
    pillBg = COL_AMBER;
    pillTxt = TFT_WHITE;
    pillLabel = "INVERTED";
  }

  tft.fillRoundRect(x + 10, pillY, cardW - 20, pillH, 6, pillBg);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(pillTxt, pillBg);
  tft.drawString(pillLabel, x + cardW / 2, pillY + pillH / 2, 2);
}

void drawVisibleSlots() {
  drawSlotAt(viewOffset, 0);
  drawSlotAt(viewOffset + 1, 1);
}

float readLocalElastMv(int samples = 16) {
  long sum = 0;
  for (int i = 0; i < samples; i++) {
    sum += analogReadMilliVolts(ELAST_PIN);
  }
  return (float)sum / samples;
}

// =====================================================================
// 6. SETUP И ОСНОВНОЙ ЦИКЛ UI
// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(200);

  analogReadResolution(12);
  analogSetPinAttenuation(ELAST_PIN, ADC_11db);
  float initMv = readLocalElastMv(32);
  if (initMv > CORD_ON_MV) {
    localConnected = true;
    localRestMv = initMv;
    localSmoothMv = initMv;
  }

  // ESP-NOW (канал 1, без сна — сопряжение с передатчиком не меняется)
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(50);
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onEspNowRecv);
    Serial.println("ESP-NOW RX READY (CH 1, PS_NONE)");
  } else {
    Serial.println("ESP-NOW init FAILED!");
  }

  pinMode(ENC1_CLK, INPUT_PULLUP);
  pinMode(ENC1_DT,  INPUT_PULLUP);
  pinMode(ENC1_SW,  INPUT_PULLUP);
  pinMode(ENC2_CLK, INPUT_PULLUP);
  pinMode(ENC2_DT,  INPUT_PULLUP);
  pinMode(ENC2_SW,  INPUT_PULLUP);

  enc1State = (digitalRead(ENC1_CLK) << 1) | digitalRead(ENC1_DT);
  enc2State = (digitalRead(ENC2_CLK) << 1) | digitalRead(ENC2_DT);

  tft.init();
  tft.setRotation(2);
  tft.fillScreen(COL_BG);
  drawTensionBar(0, localConnected ? 1 : 0);
  drawVisibleSlots();

  xTaskCreatePinnedToCore(audioTask, "AudioDSP", 4096, NULL, 5, NULL, 1);
}

void loop() {
  // 1. Левый энкодер
  uint8_t s1 = (digitalRead(ENC1_CLK) << 1) | digitalRead(ENC1_DT);
  if (s1 != (enc1State & 0x03)) {
    enc1State = ((enc1State << 2) | s1) & 0x0F;
    enc1Acc += ENC_TABLE[enc1State];
    if (enc1Acc >= STEPS_PER_CLICK || enc1Acc <= -STEPS_PER_CLICK) {
      int dir = (enc1Acc > 0) ? 1 : -1;
      enc1Acc = 0;
      if (!editMode) {
        int prevSlot = selectedSlot;
        selectedSlot = (selectedSlot + dir + 4) % 4;
        int prevOffset = viewOffset;
        if (selectedSlot < viewOffset) viewOffset = selectedSlot;
        else if (selectedSlot > viewOffset + 1) viewOffset = selectedSlot - 1;

        if (viewOffset != prevOffset) drawVisibleSlots();
        else {
          drawSlotAt(prevSlot, prevSlot - viewOffset);
          drawSlotAt(selectedSlot, selectedSlot - viewOffset);
        }
      } else {
        slots[selectedSlot].fxIndex = (slots[selectedSlot].fxIndex + dir + FX_COUNT) % FX_COUNT;
        drawSlotAt(selectedSlot, selectedSlot - viewOffset);
      }
    }
  }

  // 2. Правый энкодер
  uint8_t s2 = (digitalRead(ENC2_CLK) << 1) | digitalRead(ENC2_DT);
  if (s2 != (enc2State & 0x03)) {
    enc2State = ((enc2State << 2) | s2) & 0x0F;
    enc2Acc += ENC_TABLE[enc2State];
    if (enc2Acc >= STEPS_PER_CLICK || enc2Acc <= -STEPS_PER_CLICK) {
      int dir = (enc2Acc > 0) ? 1 : -1;
      enc2Acc = 0;
      if (editMode) {
        slots[selectedSlot].baseLevel = constrain(slots[selectedSlot].baseLevel + dir * 5, 0, 100);
        drawSlotAt(selectedSlot, selectedSlot - viewOffset);
      }
    }
  }

  // 3. Кнопки энкодеров
  bool btn1 = digitalRead(ENC1_SW);
  if (btn1 == LOW && lastBtn1 == HIGH && (millis() - lastBtn1Time > 200)) {
    editMode = !editMode;
    drawSlotAt(selectedSlot, selectedSlot - viewOffset);
    lastBtn1Time = millis();
  }
  lastBtn1 = btn1;

  bool btn2 = digitalRead(ENC2_SW);
  if (btn2 == LOW && lastBtn2 == HIGH && (millis() - lastBtn2Time > 200)) {
    if (editMode) {
      slots[selectedSlot].elastMode = (slots[selectedSlot].elastMode + 1) % 3;
      drawSlotAt(selectedSlot, selectedSlot - viewOffset);
    }
    lastBtn2Time = millis();
  }
  lastBtn2 = btn2;

  // 4. Опрос датчика (ESP-NOW -> Провод -> Нет)
  static unsigned long lastElastMs = 0;
  static unsigned long lastLogMs   = 0;
  unsigned long now = millis();

  if (now - lastElastMs >= 35) {
    lastElastMs = now;

    float mv = readLocalElastMv(16);
    if (!localConnected) {
      if (mv > CORD_ON_MV) {
        if (++localOnTicks >= 8) {
          localConnected = true;
          localOnTicks = 0;
          localOffTicks = 0;
          localRestMv = readLocalElastMv(32);
          localSmoothMv = localRestMv;
        }
      } else {
        localOnTicks = 0;
      }
    } else {
      if (mv < CORD_OFF_MV) {
        if (++localOffTicks >= 20) {
          localConnected = false;
          localOffTicks = 0;
        }
      } else {
        localOffTicks = 0;
        localSmoothMv += 0.35f * (mv - localSmoothMv);
        if (!ELAST_INVERT && localSmoothMv > localRestMv) localRestMv += 0.02f * (localSmoothMv - localRestMv);
        else if (ELAST_INVERT && localSmoothMv < localRestMv) localRestMv += 0.02f * (localSmoothMv - localRestMv);
      }
    }

    unsigned long lastRf = lastRemoteMs;
    bool rfAlive = (lastRf > 0) && ((long)(now - lastRf) < RF_TIMEOUT_MS);

    int source = 0;
    float rawT = 0.0f;

    if (rfAlive) {
      source = 2;
      rawT = clamp01Safe(remoteTension);
    } else if (localConnected) {
      source = 1;
      float delta = ELAST_INVERT ? (localSmoothMv - localRestMv) : (localRestMv - localSmoothMv);
      float t = clamp01Safe(delta / ELAST_DROP_MV);
      if (t >= ELAST_DEADZONE) {
        rawT = clamp01Safe((t - ELAST_DEADZONE) / (1.0f - ELAST_DEADZONE));
      }
    }

    float offset = constrain(ELAST_ZERO_OFFSET, 0.0f, 0.90f);
    float curT = 0.0f;
    if (rawT > offset) {
      curT = clamp01Safe((rawT - offset) / (1.0f - offset));
    }

    elastTension = curT;
    int pct = constrain((int)(curT * 100.0f + 0.5f), 0, 100);

    if (source != lastDrawnSource || abs(pct - lastDrawnTension) >= 2 || (pct == 0 && lastDrawnTension != 0)) {
      drawTensionBar(pct, source);
      lastDrawnTension = pct;
      lastDrawnSource = source;
    }

    if (now - lastLogMs >= 500) {
      lastLogMs = now;
      const char* srcName = (source == 2) ? "ESP-NOW" : ((source == 1) ? "LOCAL" : "NONE");
      Serial.printf("[%s] T:%d%% | RF:%lu | FreeHeap:%u\n",
                    srcName, pct, (unsigned long)rxPacketCount, (unsigned)ESP.getFreeHeap());
    }
  }
}
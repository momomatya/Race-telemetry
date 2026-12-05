/**
 * 38Racing - M5Stack Tab5 Racing & Road Dashboard (Rev.6.9 G-Ball Invert Fix + Steer 1deg Step)
 * ----------------------------------------------------------------------------------
 * [Target Hardware]
 * - M5Stack Tab5 (ESP32-P4, 1280x720 IPS, 32MB PSRAM), fixed setRotation(3)
 * - Stack  : loopTask stack expanded to 112KB (required for 150/200px VLW glyph buffer)
 * - Boot   : Auto RGB565 Splash Cache (/_splash_v1.bin) + Deferred BLE Init
 * - Display: Safe LovyanGFX default + Optional ESP32-P4 PPA hardware 90deg rotation
 *            (Serial 'F': PPA ON/OFF, 'O': 90/270deg, 'B': byte_swap ON/OFF)
 * - SD     : Fast 3-stage auto mount + 11-Slot VLW Loader with per-canvas Font Cache
 *            /fonts/Barlow-BlackItalic-{12,14,18,28,44,68,80,96,120,150,200}.vlw
 * - CAN Bus: TWAI 1Mbps Normal Mode (ACK ON / No TX, TX=53, RX=54) on dedicated Core 0 Task
 *            + Verified AiM SmartyCam 3/4 & 2 Stream Mapping (0x420..0x424, 50Hz)
 *            + Auto SD CAN Diagnostic Logger (/can_log.txt, 120sec on CAN mode)
 * - BLE NUS: "M5-38RACING-TELEM" (25Hz JSON TX + 4-Stage Status Indicator RX)
 * - Audio  : M5.Speaker touch feedback tones
 */

#include <SPI.h>
#include <SD.h>
#include <SD_MMC.h>
#include <M5Unified.h>
#include <Preferences.h>
#include <driver/twai.h>
#include <esp_system.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// LovyanGFX の大型VLWフォント(120/150/200px)描画のため loopTask スタックを112KBへ拡張
#ifdef SET_LOOP_TASK_STACK_SIZE
SET_LOOP_TASK_STACK_SIZE(112 * 1024);
#else
extern "C" size_t getArduinoLoopTaskStackSize(void) { return 112 * 1024; }
#endif

// PPA ハードウェア回転の起動時デフォルト設定（'F' テストで向き・色が正常なら 1 に変更可）
#define PPA_DEFAULT_ON 0

// ESP32-P4 ハードウェアPPA
#if __has_include(<driver/ppa.h>) && __has_include(<lgfx/v1/platforms/esp32p4/Panel_DSI.hpp>)
  #define USE_ESP32P4_PPA 1
  #include <driver/ppa.h>
  #include <esp_heap_caps.h>
  #include <lgfx/v1/platforms/esp32p4/Panel_DSI.hpp>
  #if __has_include(<esp_cache.h>)
    #include <esp_cache.h>
    #define HAS_ESP_CACHE_MSYNC 1
  #else
    #define HAS_ESP_CACHE_MSYNC 0
  #endif
#else
  #define USE_ESP32P4_PPA 0
  #define HAS_ESP_CACHE_MSYNC 0
#endif

// Solo 2 DL EXPポートと 1対1直結時は必ず 1（ACK正常応答・Tab5からフレーム送信は一切なし）
// ※SmartyCam実機と並列接続してスニファ運用する場合のみ 0 (LISTEN_ONLY)
#define CAN_USE_NORMAL_MODE 1

// SmartyCam ストリーム運用時：CC09(0x422 Byte0-1)に LIGHT_BITS を乗せる場合は 1
#define SC2_LIGHT_ON_0x422_CC09 1
// RS3 計算チャンネル LIGHT_BITS で f1=TURN_L(bit0), f2=TURN_R(bit1) を直接割り当てるためスワップOFF
#define SC2_SWAP_TURN_LR 0
// SmartyCam ギア受信スケール除数（1=そのまま, 10=x10受信時）
#define SC2_GEAR_DIV 1
// Gセンサー符号反転（実走でGボールの前後・左右が逆だったため両方反転）
#define CAN_INVERT_LAT_G 1
#define CAN_INVERT_LON_G 1
// ステアリング舵角の符号反転（左右が逆だったため 1 に設定／もし逆になる場合は 0 に変更）
#define CAN_INVERT_STEER 1
// ステアリング舵角の倍率補正（AiM 0x423 W0 は 1 deg/LSB 正式仕様のため 1.0f）
#define CAN_STEER_SCALE 1.0f

// =========================================================================
// バックライト PWM 200Hz 化 ＆ 輝度 4 段階設定（NIGHT / 45% / 80% / 100%）
// =========================================================================
#define TAB5_BL_PWM_FREQ_HZ  1000   // Tab5 低輝度頭打ち対策（推奨: 200Hz）
#define TAB5_BL_NIGHT_PWM    12    // NIGHT時のPWM値 (1〜255、約5%相当。暗すぎ/明るすぎなら 6〜25 で調整)

static constexpr int     BRT_COUNT          = 4;
static constexpr uint8_t BRT_PWM[BRT_COUNT] = { TAB5_BL_NIGHT_PWM, 115, 204, 255 }; // NIGHT, 45%, 80%, 100%
static constexpr const char* BRT_LABEL[BRT_COUNT] = { "NIGHT", "45%", "80%", "100%" };

// M5GFX のバックライト (Light_PWM) を 200Hz・オフセット0 で再初期化する関数
static void initTab5BacklightPwm200Hz(uint8_t initialPwm) {
  auto* panel = static_cast<lgfx::Panel_Device*>(M5.Display.getPanel());
  if (panel && panel->getLight()) {
    auto* bl = static_cast<lgfx::Light_PWM*>(panel->getLight());
    auto cfg = bl->config();
    uint32_t oldFreq   = cfg.freq;
    uint8_t  oldOffset = cfg.offset;
    cfg.freq   = TAB5_BL_PWM_FREQ_HZ;
    cfg.offset = 0; // 下限かさ上げを解除して超低輝度を有効化
    bl->config(cfg);
    bl->init(initialPwm);
    Serial.printf("[BL] pin=%d ch=%u freq:%lu->%luHz offset:%u->%u pwm=%u\n",
                  (int)cfg.pin_bl, (unsigned)cfg.pwm_channel,
                  (unsigned long)oldFreq, (unsigned long)cfg.freq,
                  (unsigned)oldOffset, (unsigned)cfg.offset,
                  (unsigned)initialPwm);
  }
  M5.Display.setBrightness(initialPwm);
}

// =========================================================================
// ハードウェア・画面・通信・カラー定数
// =========================================================================
static constexpr int SCR_W     = 1280;
static constexpr int SCR_H     = 720;
static constexpr int NUM_PAGES = 4;

// P2: RACE+ 専用インジケーターバー位置・高さ
static constexpr int P2_IND_Y  = 88;
static constexpr int P2_IND_H  = 70;

// M5Stack Tab5 SDIO / CAN ピン定義
static constexpr int SD_PIN_CLK = 43;
static constexpr int SD_PIN_CMD = 44;
static constexpr int SD_PIN_D0  = 39;
static constexpr int SD_PIN_D1  = 40;
static constexpr int SD_PIN_D2  = 41;
static constexpr int SD_PIN_D3  = 42;

static constexpr gpio_num_t CAN_TX_PIN = GPIO_NUM_53;
static constexpr gpio_num_t CAN_RX_PIN = GPIO_NUM_54;

// CAN 自動診断ログ（SDカード保存：MODE:CAN 中に 120 秒間自動記録）
static const char*        CAN_LOG_PATH    = "/can_log.txt";
static constexpr uint32_t CAN_LOG_MAX_SEC = 120;
static constexpr size_t   CAN_LOG_MAX_SZ  = 512 * 1024;
static constexpr uint16_t AIM_NA_WORD     = 0xCFFE; // Little-Endian [FE CF] = 未割当/未計測(N/A)

// BLE Nordic UART Service (NUS)
static const char* BLE_DEV_NAME = "M5-38RACING-TELEM";
static const char* NUS_SVC_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
static const char* NUS_RX_UUID  = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";
static const char* NUS_TX_UUID  = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";

// 起動画面高速RGB565キャッシュ
static const char*        SPLASH_CACHE_PATH  = "/_splash_v1.bin";
static constexpr uint32_t SPLASH_CACHE_MAGIC = 0x38535031UL; // "8SP1"
struct SplashCacheHeader {
  uint32_t magic;
  uint32_t srcSize;
  uint32_t width;
  uint32_t height;
};
// 輝度ステップ・サーキット名・セッションタイマープリセット
//static const uint8_t BRT_LEVELS[7]         = { 40, 75, 115, 155, 190, 220, 255 };
//static const char*   BRT_NAMES[7]          = { "15%", "30%", "45%", "60%", "75%", "85%", "100%" };
static const char*   CIRCUIT_NAMES[4]      = { "SODEGAURA", "TSUKUBA", "FUJI", "NIKKO" };
static const char*   CIRCUIT_BLE_CODES[4]  = { "SODEGAURA", "TC2000",  "FSW",  "NIKKO" };
static const int     SESSION_PRESET_MIN[4] = { 10, 15, 20, 30 };

// 水温・燃料カラー警告しきい値
static constexpr float WATER_COLD_C = 55.0f;
static constexpr float WATER_HOT_C  = 105.0f;
static constexpr float FUEL_LOW_PCT = 15.0f;

// 灯火ビット (LIGHT_BITS)
static constexpr uint16_t LBIT_TURN_L  = (1u << 0);
static constexpr uint16_t LBIT_TURN_R  = (1u << 1);
static constexpr uint16_t LBIT_LOW_SML = (1u << 2);
static constexpr uint16_t LBIT_HIGH    = (1u << 3);
static constexpr uint16_t LBIT_PARKBK  = (1u << 4);

// 警告灯ビット (WARN_BITS)
static constexpr uint16_t WBIT_OIL     = (1u << 0);
static constexpr uint16_t WBIT_DSC_OFF = (1u << 1);
static constexpr uint16_t WBIT_DSC_ACT = (1u << 2);
static constexpr uint16_t WBIT_MIL     = (1u << 3);
static constexpr uint16_t WBIT_ABS     = (1u << 4);
static constexpr uint16_t WBIT_BATT    = (1u << 5);
static constexpr uint16_t WBIT_EPS     = (1u << 6);

// LovyanGFX テキスト配置エイリアス
static constexpr lgfx::textdatum_t DATUM_TL = lgfx::top_left;
static constexpr lgfx::textdatum_t DATUM_ML = lgfx::middle_left;
static constexpr lgfx::textdatum_t DATUM_MC = lgfx::middle_center;
static constexpr lgfx::textdatum_t DATUM_MR = lgfx::middle_right;

// RGB565 カラーパレット
static constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

// ナイトカラー減光率（好みで調整OK：小さいほど暗くなる）
// 目安：0.35f = 夜間ちょうど良い暗さ / 0.25f = 超暗め / 0.45f = やや明るめ
static constexpr float NIGHT_FG_GAIN  = 0.35f; // 文字・数値・ゲージ・枠線
static constexpr float NIGHT_BG_GAIN  = 0.16f; // 背景・カード・P4青パネル（ほぼ黒へ）
static constexpr float NIGHT_BLUE_CUT = 0.78f; // 青成分を少し抑えて目に優しい色味へ

static bool isNightPalette = false;

static uint16_t rgb565Mode(uint8_t r, uint8_t g, uint8_t b, bool night, float gain) {
  if (!night) return rgb565(r, g, b);
  float rr = r * gain;
  float gg = g * gain;
  float bb = b * gain * NIGHT_BLUE_CUT;
  return rgb565((uint8_t)(rr > 255.0f ? 255 : rr),
                (uint8_t)(gg > 255.0f ? 255 : gg),
                (uint8_t)(bb > 255.0f ? 255 : bb));
}

static uint16_t COL_BLACK      = rgb565(0, 0, 0);
static uint16_t COL_WHITE      = rgb565(255, 255, 255);
static uint16_t COL_BG         = rgb565(6, 12, 24);
static uint16_t COL_CARD_DARK  = rgb565(10, 20, 42);
static uint16_t COL_CARD_TOP   = rgb565(16, 32, 66);
static uint16_t COL_BORDER     = rgb565(48, 86, 148);
static uint16_t COL_CYAN       = rgb565(34, 211, 238);
static uint16_t COL_BLUE       = rgb565(59, 130, 246);
static uint16_t COL_BLUE_DARK  = rgb565(12, 34, 68);
static uint16_t COL_GREEN      = rgb565(34, 197, 94);
static uint16_t COL_GREEN_DIM  = rgb565(14, 92, 68);
static uint16_t COL_GREEN_CARD = rgb565(12, 138, 72);
static uint16_t COL_YELLOW     = rgb565(250, 204, 21);
static uint16_t COL_AMBER      = rgb565(245, 158, 11);
static uint16_t COL_RED        = rgb565(220, 38, 38);
static uint16_t COL_RED_BRIGHT = rgb565(244, 42, 66);
static uint16_t COL_RED_DARK   = rgb565(76, 12, 20);
static uint16_t COL_PINK_CARD  = rgb565(225, 29, 96);
static uint16_t COL_OPT_BG     = rgb565(8, 128, 198);
static uint16_t COL_SLATE_200  = rgb565(203, 213, 225);
static uint16_t COL_SLATE_400  = rgb565(148, 163, 184);
static uint16_t COL_SLATE_600  = rgb565(71, 85, 105);
static uint16_t COL_SLATE_700  = rgb565(51, 65, 85);
static uint16_t COL_IND_BG     = rgb565(12, 22, 44);
static uint16_t COL_ICON_OFF   = rgb565(42, 54, 76);
static uint16_t COL_ROAD_BG    = rgb565(36, 54, 92);
static uint16_t COL_ROAD_FTR   = rgb565(52, 72, 110);
static uint16_t COL_LEATHER_DK = rgb565(22, 26, 34);
static uint16_t COL_LEATHER_MD = rgb565(46, 52, 64);
static uint16_t COL_LEATHER_GR = rgb565(72, 80, 96);
static uint16_t COL_ALUM_LITE  = rgb565(176, 188, 206);

static void applyColorPalette(bool night) {
  isNightPalette = night;
  COL_BLACK      = rgb565(0, 0, 0);
  COL_WHITE      = rgb565Mode(255, 255, 255, night, NIGHT_FG_GAIN);
  COL_BG         = rgb565Mode(6,   12,  24,  night, NIGHT_BG_GAIN);
  COL_CARD_DARK  = rgb565Mode(10,  20,  42,  night, NIGHT_BG_GAIN);
  COL_CARD_TOP   = rgb565Mode(16,  32,  66,  night, NIGHT_BG_GAIN);
  COL_BORDER     = rgb565Mode(48,  86,  148, night, NIGHT_FG_GAIN);
  COL_CYAN       = rgb565Mode(34,  211, 238, night, NIGHT_FG_GAIN);
  COL_BLUE       = rgb565Mode(59,  130, 246, night, NIGHT_FG_GAIN);
  COL_BLUE_DARK  = rgb565Mode(12,  34,  68,  night, NIGHT_BG_GAIN);
  COL_GREEN      = rgb565Mode(34,  197, 94,  night, NIGHT_FG_GAIN);
  COL_GREEN_DIM  = rgb565Mode(14,  92,  68,  night, NIGHT_BG_GAIN);
  COL_GREEN_CARD = rgb565Mode(12,  138, 72,  night, NIGHT_FG_GAIN);
  COL_YELLOW     = rgb565Mode(250, 204, 21,  night, NIGHT_FG_GAIN);
  COL_AMBER      = rgb565Mode(245, 158, 11,  night, NIGHT_FG_GAIN);
  COL_RED        = rgb565Mode(220, 38,  38,  night, NIGHT_FG_GAIN);
  COL_RED_BRIGHT = rgb565Mode(244, 42,  66,  night, NIGHT_FG_GAIN);
  COL_RED_DARK   = rgb565Mode(76,  12,  20,  night, NIGHT_BG_GAIN);
  COL_PINK_CARD  = rgb565Mode(225, 29,  96,  night, NIGHT_FG_GAIN);
  COL_OPT_BG     = rgb565Mode(8,   128, 198, night, NIGHT_FG_GAIN);
  COL_SLATE_200  = rgb565Mode(203, 213, 225, night, NIGHT_FG_GAIN);
  COL_SLATE_400  = rgb565Mode(148, 163, 184, night, NIGHT_FG_GAIN);
  COL_SLATE_600  = rgb565Mode(71,  85,  105, night, NIGHT_FG_GAIN);
  COL_SLATE_700  = rgb565Mode(51,  65,  85,  night, NIGHT_BG_GAIN);
  COL_IND_BG     = rgb565Mode(12,  22,  44,  night, NIGHT_BG_GAIN);
  COL_ICON_OFF   = rgb565Mode(42,  54,  76,  night, NIGHT_BG_GAIN);
  COL_ROAD_BG    = rgb565Mode(36,  54,  92,  night, NIGHT_BG_GAIN);
  COL_ROAD_FTR   = rgb565Mode(52,  72,  110, night, NIGHT_BG_GAIN);
  COL_LEATHER_DK = rgb565Mode(22,  26,  34,  night, NIGHT_BG_GAIN);
  COL_LEATHER_MD = rgb565Mode(46,  52,  64,  night, NIGHT_BG_GAIN);
  COL_LEATHER_GR = rgb565Mode(72,  80,  96,  night, NIGHT_FG_GAIN);
  COL_ALUM_LITE  = rgb565Mode(176, 188, 206, night, NIGHT_FG_GAIN);
}

// =========================================================================
// VLW 11スロット自動ローダー（12 / 14 / 18 / 28 / 44 / 68 / 80 / 96 / 120 / 150 / 200）
// =========================================================================
struct RamVlwFont {
  uint8_t* data     = nullptr;
  size_t   len      = 0;
  int      pxSize   = 0;
  int      digitW   = 0;
  int      avgCharW = 0;
  int      lineH    = 0;
  bool     loaded   = false;
};

static constexpr int NUM_VLW_SLOTS = 11;
static RamVlwFont vlwFonts[NUM_VLW_SLOTS];
static const int  VLW_TARGET_SIZES[NUM_VLW_SLOTS] = { 12, 14, 18, 28, 44, 68, 80, 96, 120, 150, 200 };
static const char* VLW_PATHS[NUM_VLW_SLOTS] = {
  "/fonts/Barlow-BlackItalic-12.vlw",
  "/fonts/Barlow-BlackItalic-14.vlw",
  "/fonts/Barlow-BlackItalic-18.vlw",
  "/fonts/Barlow-BlackItalic-28.vlw",
  "/fonts/Barlow-BlackItalic-44.vlw",
  "/fonts/Barlow-BlackItalic-68.vlw",
  "/fonts/Barlow-BlackItalic-80.vlw",
  "/fonts/Barlow-BlackItalic-96.vlw",
  "/fonts/Barlow-BlackItalic-120.vlw",
  "/fonts/Barlow-BlackItalic-150.vlw",
  "/fonts/Barlow-BlackItalic-200.vlw"
};

struct CanvasFontState {
  const M5Canvas* canvas = nullptr;
  int             slot   = -1;
};
static constexpr int MAX_CANVAS_FONT_STATES = 10;
static CanvasFontState canvasFontStates[MAX_CANVAS_FONT_STATES];

// =========================================================================
// データ構造・CAN Core 0 専用タスク共有ステート・グローバル状態
// =========================================================================
struct GPoint { float gx; float gy; };

struct TelemetryData {
  int      rpm          = 0;
  float    speedKmh     = 0.0f;
  int      gear         = 0;      // 0=N, 1..6=1..6, 7=R
  float    throttlePct  = 0.0f;
  float    brakePct     = 0.0f;
  float    brakePeakPct = 0.0f;
  uint32_t brakePeakMs  = 0;
  float    steerDeg     = 0.0f;
  float    latG         = 0.0f;
  float    lonG         = 0.0f;
  float    waterTempC   = 85.0f;
  float    ambientTempC = 18.0f;
  float    battVolt     = 14.2f;
  float    fuelRawPct   = 72.0f;
  float    fuelPct      = 72.0f;
  int      lapCount     = 6;
  float    lapTimeSec   = 2.60f;
  float    lastLapSec   = 75.58f;
  float    bestLapSec   = 73.94f;
  float    optLapSec    = 73.62f;
  float    deltaSec     = +0.24f;
  float    s1Sec        = 24.68f;
  float    s1Delta      = -0.24f;
  float    s2Sec        = 26.42f;
  float    s2Delta      = +0.12f;
  float    s3Sec        = 23.18f;
  float    s3Delta      = -0.18f;
  float    lastDelta    = +0.24f;
  float    sessionSec   = 1200.0f; // 初期値 20:00（loadSettings で NVS プリセット反映）
  float    lapDistM     = 1380.0f;
  float    tripKm       = 12.4f;
  double   lat          = 35.4245;
  double   lon          = 140.0298;

  // 灯火・警告状態
  uint16_t lightBits    = 0;
  uint16_t warnBits     = 0;

  // 通信状態
  bool     canAlive     = false;
  uint32_t lastCanMs    = 0;
  uint32_t canRxCount   = 0;
};

TelemetryData telem;

// Core 0 CAN 受信スナップショット＆共有データ
static constexpr int MAX_CAN_TRACK_IDS = 16;
struct CanIdSnap {
  uint32_t id          = 0;
  uint8_t  dlc         = 0;
  uint8_t  data[8]     = {0};
  uint32_t totalCnt    = 0;
  uint32_t prevSecCnt  = 0;
  uint16_t hz          = 0;
  uint32_t lastMs      = 0;
  bool     used        = false;
};

struct CanLiveState {
  bool     has0x420     = false;
  bool     has0x422     = false;
  bool     has0x423     = false;
  bool     has0x424     = false;
  bool     hasFuel      = false;
  bool     hasBatt      = false;
  bool     fuelSnapped  = false;
  int      rpm          = 0;
  float    speedKmh     = 0.0f;
  int      gear         = 0;
  float    waterTempC   = 85.0f;
  float    throttlePct  = 0.0f;
  float    brakePct     = 0.0f;
  uint16_t lightBits    = 0;
  float    steerDeg     = 0.0f;
  float    ambientTempC = 18.0f;
  float    latG         = 0.0f;
  float    lonG         = 0.0f;
  float    battVolt     = 14.2f;
  float    fuelRawPct   = 72.0f;
  uint32_t rxCount      = 0;
  uint32_t rx420Count   = 0;
  uint32_t lastRxMs     = 0;
  uint32_t busOffCount  = 0;
  uint32_t rxFullCount  = 0;
};

portMUX_TYPE canMux        = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t canTaskHandle = nullptr;
bool         canStarted    = false;
CanIdSnap    canSnaps[MAX_CAN_TRACK_IDS];
CanLiveState canLive;

// CAN 統計・SD自動ログ状態
uint32_t canLastSecRx     = 0;
uint32_t canLastSec420Rx  = 0;
uint16_t canTotalHz       = 0;
uint16_t can420Hz         = 0;
uint16_t lastShownCanHz   = 0xFFFF;
uint32_t canLogSecWritten = 0;
bool     canLogHeaderDone = false;
bool     canHasFuelData   = false;

// 燃料残量 5秒ごとの中央値（メディアン）フィルタ（100msサンプリング × 5秒 = 最大50点）
static constexpr int      FUEL_MED_MAX_SAMPLES = 64;
static constexpr uint32_t FUEL_MED_SAMPLE_MS   = 100;
static constexpr uint32_t FUEL_MED_WINDOW_MS   = 5000;
float    fuelMedBuf[FUEL_MED_MAX_SAMPLES];
int      fuelMedCount      = 0;
uint32_t fuelMedWindowMs   = 0;
uint32_t fuelMedLastSampMs = 0;

// G-BALL 軌跡リングバッファ
static constexpr int G_TRAIL_LEN = 22;
GPoint gTrail[G_TRAIL_LEN];
int    gTrailHead = 0;

// 画面・設定状態
Preferences prefs;
int  currentPage         = 0;     // 0:P1, 1:P2, 2:P3, 3:P4
int  shiftLimitRpm       = 7200;
int  brtIdx              = 5;
int  circuitIdx          = 0;
int  sessionPresetIdx    = 2;     // 0:10分, 1:15分, 2:20分(初期), 3:30分
bool demoMode            = false; // 本番デフォルト：CAN モード起動（右上ボタンまたは 'D' で DEMO 切替）
bool sessionTimerRunning = false; // デフォルトOFF：タップでカウントダウン開始/停止、右上ピルで時間切替、長押しでリセット
// 4段階安心ランプ状態 (0=BLE WAIT, 1=PC WAIT, 2=ALL OK, 3=REC ON)
volatile bool bleConnected  = false;
volatile bool pcConnected   = false;
volatile bool recActive     = false;
int           demoLampStep  = 2;

// SD / フォント状態
fs::FS* sdFs         = nullptr;
String  sdMountInfo  = "NONE";
int     vlwFontCount = 0;

// ESP32-P4 PPA ハードウェア回転状態
#if USE_ESP32P4_PPA
ppa_client_handle_t ppaSrmClient    = nullptr;
void*               dsiFrameBuf     = nullptr;
uint16_t*           ppaAlignedInBuf = nullptr;
#endif
bool ppaReady     = false;
bool ppaEnabled   = false;
bool ppaRot270    = false;  // シリアル 'O' で 90°/270° 切替テスト
bool ppaByteSwap  = true;   // シリアル 'B' で byte_swap 切替テスト

// 画面スプライト (PSRAM)
M5Canvas sprFrame(&M5.Display);
M5Canvas sprPageCache[NUM_PAGES] = {
  M5Canvas(&M5.Display), M5Canvas(&M5.Display),
  M5Canvas(&M5.Display), M5Canvas(&M5.Display)
};
M5Canvas sprLedBar(&M5.Display);
M5Canvas sprIndBar(&M5.Display);
M5Canvas sprWidget(&M5.Display);

// 部分転送用連続パックバッファ (PSRAM)
uint16_t* blitPackBuf = nullptr;

// キャッシュ状態
bool pageCacheDirty[NUM_PAGES] = {true, true, true, true};

// レブリミット案A：スリム赤枠(14px)＋LED帯＋中央バナー(520x136・1発転送)の高速パカパカ
static constexpr uint32_t REV_FLASH_PPA_MS  = 90;
static constexpr uint32_t REV_FLASH_SOFT_ON = 140;
static constexpr uint32_t REV_FLASH_SOFT_OF = 110;
static constexpr int      REV_BORDER_T      = 14;
static constexpr int      REV_BANNER_X      = 380;
static constexpr int      REV_BANNER_Y      = 322;
static constexpr int      REV_BANNER_W      = 520;
static constexpr int      REV_BANNER_H      = 136;
bool     revFlashActive  = false;
bool     revFlashOn      = false;
uint32_t lastRevToggleMs = 0;

// 遅延NVS保存タイマー
bool     nvsSaveDue = false;
uint32_t nvsSaveMs  = 0;

// 部分更新差分キャッシュ
int      lastLedLitCount  = -1;
int      lastSpeedInt     = -999;
int      lastRpmInt       = -999;
int      lastRoadTachoRpm = -999;
int      lastGearInt      = -999;
int      lastLapCount     = -999;
int      lastWaterInt     = -999;
int      lastFuelInt      = -999;
int      lastLapTimeCs    = -999;
int      lastDeltaCs      = -999;
int      lastDeltaFaster  = -1;
int      lastSessionSec   = -999;
int      lastSessionState = -1;
int      lastThrInt       = -999;
int      lastBrkInt       = -999;
int      lastBrkPeakInt   = -999;
int      lastSteerInt     = -999;
int      lastSteerDrawDeg = -9999;
int      lastLampState    = -1;
uint16_t lastLightBits    = 0xFFFF;
uint16_t lastWarnBits     = 0xFFFF;
int      lastBattTenth    = -999;
int      lastAmbInt       = -999;
uint32_t lastGBallMs      = 0;

// ループ・タイマー管理
uint32_t lastLoopMs     = 0;
uint32_t lastRenderMs   = 0;
uint32_t lastBleTxMs    = 0;
uint32_t lastCanDumpMs  = 0;
uint32_t lastTrailMs    = 0;

// タッチスワイプ／長押し検出
bool     touchTracking  = false;
int      touchStartX    = 0;
int      touchStartY    = 0;
int      touchLastX     = 0;
int      touchLastY     = 0;
uint32_t touchStartMs   = 0;

// BLE NUS オブジェクト
BLEServer*         pBleServer  = nullptr;
BLECharacteristic* pBleTxChar  = nullptr;
BLECharacteristic* pBleRxChar  = nullptr;
String             bleRxBuf    = "";

// シリアル入力バッファ
String serialRxBuf = "";

// =========================================================================
// 基本ユーティリティ・カラー判定・効果音・NVS設定管理
// =========================================================================
static inline float clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline int clampi(int v, int lo, int hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline const char* gearToStr(int g) {
  switch (g) {
    case 0:  return "N";
    case 1:  return "1";
    case 2:  return "2";
    case 3:  return "3";
    case 4:  return "4";
    case 5:  return "5";
    case 6:  return "6";
    default: return "R";
  }
}

static void formatLapTimePrime(float sec, char* out, size_t outSz) {
  if (!out || outSz == 0) return;
  if (sec < 0.0f) sec = 0.0f;
  int totalCs = (int)roundf(sec * 100.0f);
  int mins    = totalCs / 6000;
  int secs    = (totalCs / 100) % 60;
  int cs      = totalCs % 100;
  snprintf(out, outSz, "%d'%02d.%02d", mins, secs, cs);
}

static inline int getEffectiveLampState() {
  if (bleConnected) {
    if (recActive)   return 3; // REC ON
    if (pcConnected) return 2; // ALL OK
    return 1;                  // PC WAIT
  }
  return demoMode ? demoLampStep : 0; // BLE WAIT
}

static inline uint16_t getWaterColor(float tempC, bool enableAlert) {
  if (!enableAlert) return COL_CYAN;
  if (tempC >= WATER_HOT_C) return COL_RED_BRIGHT;
  if (tempC < WATER_COLD_C) return COL_CYAN;
  return COL_GREEN;
}

static inline uint16_t getFuelColor(float pct, bool enableAlert) {
  if (!enableAlert) return COL_CYAN;
  if (pct <= FUEL_LOW_PCT) return COL_AMBER;
  return COL_GREEN;
}

static void playToneTap()  { M5.Speaker.tone(1800, 22); }
static void playToneUp()   { M5.Speaker.tone(2400, 32); }
static void playToneDown() { M5.Speaker.tone(1400, 32); }
static void playToneMode() { M5.Speaker.tone(2000, 55); }

// 燃料残量 5秒中央値フィルタの初期化・計算ヘルパー
static void resetFuelMedianFilter(uint32_t nowMs) {
  fuelMedCount      = 0;
  fuelMedWindowMs   = nowMs;
  fuelMedLastSampMs = nowMs;
}

static float computeFuelMedian(const float* src, int count) {
  if (count <= 0) return telem.fuelPct;
  float tmp[FUEL_MED_MAX_SAMPLES];
  int n = clampi(count, 1, FUEL_MED_MAX_SAMPLES);
  memcpy(tmp, src, (size_t)n * sizeof(float));
  // 挿入ソート（n <= 64 なので数usで完了）
  for (int i = 1; i < n; i++) {
    float key = tmp[i];
    int j = i - 1;
    while (j >= 0 && tmp[j] > key) {
      tmp[j + 1] = tmp[j];
      j--;
    }
    tmp[j + 1] = key;
  }
  if (n & 1) return tmp[n / 2];
  return (tmp[n / 2 - 1] + tmp[n / 2]) * 0.5f;
}

static void resetPartialCaches() {
  lastLedLitCount  = -1;
  lastSpeedInt     = -999;
  lastRpmInt       = -999;
  lastRoadTachoRpm = -999;
  lastGearInt      = -999;
  lastLapCount     = -999;
  lastWaterInt     = -999;
  lastFuelInt      = -999;
  lastLapTimeCs    = -999;
  lastDeltaCs      = -999;
  lastDeltaFaster  = -1;
  lastSessionSec   = -999;
  lastSessionState = -1;
  lastThrInt       = -999;
  lastBrkInt       = -999;
  lastBrkPeakInt   = -999;
  lastSteerInt     = -999;
  lastSteerDrawDeg = -9999;
  lastLampState    = -1;
  lastLightBits    = 0xFFFF;
  lastWarnBits     = 0xFFFF;
  lastBattTenth    = -999;
  lastAmbInt       = -999;
  lastGBallMs      = 0;
}

static void resetBodyWidgetCachesOnly() {
  lastSpeedInt     = -999;
  lastRpmInt       = -999;
  lastRoadTachoRpm = -999;
  lastGearInt      = -999;
  lastLapCount     = -999;
  lastWaterInt     = -999;
  lastFuelInt      = -999;
  lastLapTimeCs    = -999;
  lastDeltaCs      = -999;
  lastDeltaFaster  = -1;
  lastSessionSec   = -999;
  lastSessionState = -1;
  lastThrInt       = -999;
  lastBrkInt       = -999;
  lastBrkPeakInt   = -999;
  lastSteerInt     = -999;
  lastSteerDrawDeg = -9999;
  lastBattTenth    = -999;
  lastAmbInt       = -999;
  lastGBallMs      = 0;
}

static void loadSettings() {
  if (prefs.begin("38dash", true)) {
    currentPage      = clampi(prefs.getInt("page",  0),    0, NUM_PAGES - 1);
    shiftLimitRpm    = clampi(prefs.getInt("shift", 7200), 5000, 8600);
    brtIdx = clampi(prefs.getInt("brt", 2), 0, BRT_COUNT - 1);
    circuitIdx       = clampi(prefs.getInt("trk",   0),    0, 3);
    sessionPresetIdx = clampi(prefs.getInt("stmr",  2),    0, 3);
    prefs.end();
  }
  telem.sessionSec = (float)(SESSION_PRESET_MIN[sessionPresetIdx] * 60);
}

static void scheduleNvsSave() {
  nvsSaveDue = true;
  nvsSaveMs  = millis() + 2000;
}

static void processDeferredTasks(uint32_t nowMs) {
  if (nvsSaveDue && (int32_t)(nowMs - nvsSaveMs) >= 0) {
    nvsSaveDue = false;
    if (prefs.begin("38dash", false)) {
      prefs.putInt("page",  currentPage);
      prefs.putInt("shift", shiftLimitRpm);
      prefs.putInt("brt",   brtIdx);
      prefs.putInt("trk",   circuitIdx);
      prefs.putInt("stmr",  sessionPresetIdx);
      prefs.end();
    }
  }
}

// =========================================================================
// ESP32-P4 PPA ハードウェア90度回転ブリッジ（安全64Bアラインバッファ経由）
// =========================================================================
static bool initPpaDisplayBridge() {
  ppaReady = false;
#if USE_ESP32P4_PPA
  auto* panel = static_cast<lgfx::Panel_DSI*>(M5.Display.getPanel());
  if (!panel) {
    Serial.println("[PPA] Panel_DSI pointer is null");
    return false;
  }
  dsiFrameBuf = panel->config_detail().buffer;
  if (!dsiFrameBuf) {
    Serial.println("[PPA] DSI frame buffer is null");
    return false;
  }

  const size_t frameBytes = (size_t)SCR_W * SCR_H * sizeof(uint16_t);
  if (!ppaAlignedInBuf) {
    ppaAlignedInBuf = (uint16_t*)heap_caps_aligned_alloc(64, frameBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  }
  if (!ppaAlignedInBuf) {
    Serial.println("[PPA] Failed to alloc 64B-aligned input buffer");
    return false;
  }

  if (!ppaSrmClient) {
    ppa_client_config_t cfg = {};
    cfg.oper_type             = PPA_OPERATION_SRM;
    cfg.max_pending_trans_num = 1;
    cfg.data_burst_length     = PPA_DATA_BURST_LENGTH_128;
    esp_err_t err = ppa_register_client(&cfg, &ppaSrmClient);
    if (err != ESP_OK) {
      Serial.printf("[PPA] ppa_register_client failed: %d\n", (int)err);
      ppaSrmClient = nullptr;
      return false;
    }
  }

  ppaReady = true;
  Serial.printf("[PPA] Hardware 90deg Rotation Ready! fb=%p in=%p (cache_msync=%d)\n",
                dsiFrameBuf, ppaAlignedInBuf, HAS_ESP_CACHE_MSYNC);
  return true;
#else
  Serial.println("[PPA] Not available in this build environment");
  return false;
#endif
}

static void pushFullFrameFast(M5Canvas& src) {
#if USE_ESP32P4_PPA
  if (ppaReady && ppaEnabled && ppaSrmClient && dsiFrameBuf && ppaAlignedInBuf) {
    void* rawSrc = src.getBuffer();
    if (rawSrc) {
      const size_t frameBytes = (size_t)SCR_W * SCR_H * sizeof(uint16_t);
      memcpy(ppaAlignedInBuf, rawSrc, frameBytes);
#if HAS_ESP_CACHE_MSYNC
      esp_cache_msync(ppaAlignedInBuf, frameBytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
#endif
      ppa_srm_oper_config_t srm = {};
      srm.in.buffer         = ppaAlignedInBuf;
      srm.in.pic_w          = SCR_W;
      srm.in.pic_h          = SCR_H;
      srm.in.block_w        = SCR_W;
      srm.in.block_h        = SCR_H;
      srm.in.block_offset_x = 0;
      srm.in.block_offset_y = 0;
      srm.in.srm_cm         = PPA_SRM_COLOR_MODE_RGB565;

      srm.out.buffer         = dsiFrameBuf;
      srm.out.buffer_size    = frameBytes;
      srm.out.pic_w          = SCR_H; // 物理縦向き 720
      srm.out.pic_h          = SCR_W; // 物理縦向き 1280
      srm.out.block_offset_x = 0;
      srm.out.block_offset_y = 0;
      srm.out.srm_cm         = PPA_SRM_COLOR_MODE_RGB565;

      srm.rotation_angle = ppaRot270 ? PPA_SRM_ROTATION_ANGLE_270 : PPA_SRM_ROTATION_ANGLE_90;
      srm.scale_x        = 1.0f;
      srm.scale_y        = 1.0f;
      srm.rgb_swap       = false;
      srm.byte_swap      = ppaByteSwap;
      srm.mode           = PPA_TRANS_MODE_BLOCKING;

      if (ppa_do_scale_rotate_mirror(ppaSrmClient, &srm) == ESP_OK) {
        return;
      }
    }
  }
#endif
  M5.Display.waitDMA();
  src.pushSprite(0, 0);
  M5.Display.waitDMA();
}

// =========================================================================
// VLW 11スロットロード ＆ キャンバス別キャッシュ付き高速描画（桁変動サイズ固定対応）
// =========================================================================
static int getCanvasFontStateIdx(M5Canvas& c) {
  for (int i = 0; i < MAX_CANVAS_FONT_STATES; i++) {
    if (canvasFontStates[i].canvas == &c) return i;
  }
  for (int i = 0; i < MAX_CANVAS_FONT_STATES; i++) {
    if (canvasFontStates[i].canvas == nullptr) {
      canvasFontStates[i].canvas = &c;
      canvasFontStates[i].slot   = -1;
      return i;
    }
  }
  return 0;
}

static void ensureCanvasVlwSlot(M5Canvas& c, int slot) {
  int idx = getCanvasFontStateIdx(c);
  if (canvasFontStates[idx].slot == slot) return;
  if (canvasFontStates[idx].slot >= 0) {
    c.unloadFont();
    canvasFontStates[idx].slot = -1;
  }
  if (slot >= 0 && slot < NUM_VLW_SLOTS && vlwFonts[slot].loaded) {
    c.loadFont(vlwFonts[slot].data);
    canvasFontStates[idx].slot = slot;
  }
}

static void loadPinpointVlwFonts() {
  vlwFontCount = 0;
  if (!sdFs) return;
  for (int i = 0; i < NUM_VLW_SLOTS; i++) {
    vlwFonts[i].pxSize = VLW_TARGET_SIZES[i];
    if (!sdFs->exists(VLW_PATHS[i])) continue;
    File f = sdFs->open(VLW_PATHS[i], FILE_READ);
    if (!f) continue;
    size_t sz = f.size();
    if (sz > 1024 && sz < 4 * 1024 * 1024) {
      uint8_t* buf = (uint8_t*)ps_malloc(sz);
      if (buf) {
        size_t rd = f.read(buf, sz);
        if (rd == sz) {
          vlwFonts[i].data   = buf;
          vlwFonts[i].len    = sz;
          vlwFonts[i].loaded = true;
          vlwFontCount++;

          sprFrame.loadFont(buf);
          sprFrame.setTextSize(1.0f, 1.0f);
          vlwFonts[i].digitW   = sprFrame.textWidth("8");
          vlwFonts[i].avgCharW = sprFrame.textWidth("0123456789") / 10;
          if (vlwFonts[i].avgCharW < 4) vlwFonts[i].avgCharW = vlwFonts[i].digitW;
          vlwFonts[i].lineH    = sprFrame.fontHeight();
          sprFrame.unloadFont();

          Serial.printf("[FONT] Loaded %s (%uB, digitW=%d, h=%d)\n",
                        VLW_PATHS[i], (unsigned)sz, vlwFonts[i].digitW, vlwFonts[i].lineH);
        } else {
          free(buf);
        }
      }
    }
    f.close();
  }
}

static void drawFittedItalicText(M5Canvas& c, const char* txt, int x, int y,
                                 float maxPx, int maxW, uint16_t col, lgfx::textdatum_t datum,
                                 int maxH = 0, const char* refTxt = nullptr) {
  if (!txt || !txt[0]) return;
  const char* measureTxt = (refTxt && refTxt[0]) ? refTxt : txt;
  int mLen = (int)strlen(measureTxt);

  int bestIdx = -1;
  for (int i = NUM_VLW_SLOTS - 1; i >= 0; i--) {
    if (vlwFonts[i].loaded && (float)vlwFonts[i].pxSize <= maxPx + 2.0f) {
      bestIdx = i;
      break;
    }
  }

  for (int i = bestIdx; i >= 0; i--) {
    if (!vlwFonts[i].loaded) continue;
    if (maxH > 0 && vlwFonts[i].lineH > maxH) continue;
    if (maxW > 0 && vlwFonts[i].avgCharW > 0 && (mLen * vlwFonts[i].avgCharW) > (int)(maxW * 1.25f)) continue;

    ensureCanvasVlwSlot(c, i);
    c.setTextSize(1.0f, 1.0f);
    int tw = (maxW > 0) ? c.textWidth(measureTxt) : 0;
    if (maxW <= 0 || tw <= maxW) {
      c.setTextDatum(datum);
      c.setTextColor(col);
      c.drawString(txt, x, y);
      return;
    }
  }

  ensureCanvasVlwSlot(c, -1);
  const lgfx::IFont* font = &fonts::FreeSansBoldOblique12pt7b;
  float baseH = 22.0f;
  if (maxPx <= 16.0f) {
    font  = &fonts::FreeSansBoldOblique9pt7b;
    baseH = 16.0f;
  } else if (maxPx <= 26.0f) {
    font  = &fonts::FreeSansBoldOblique12pt7b;
    baseH = 22.0f;
  } else if (maxPx <= 40.0f) {
    font  = &fonts::FreeSansBoldOblique18pt7b;
    baseH = 33.0f;
  } else {
    font  = &fonts::FreeSansBoldOblique24pt7b;
    baseH = 44.0f;
  }

  float scale = clampf(maxPx / baseH, 0.50f, 4.2f);
  c.setFont(font);
  c.setTextSize(scale, scale);
  if (maxW > 0) {
    int tw = c.textWidth(measureTxt);
    if (tw > maxW && tw > 0) {
      float shrink = (float)maxW / (float)tw;
      scale = clampf(scale * shrink, 0.42f, 4.2f);
      c.setTextSize(scale, scale);
    }
  }
  if (maxH > 0) {
    int th = c.fontHeight();
    if (th > maxH && th > 0) {
      float shrink = (float)maxH / (float)th;
      scale = clampf(scale * shrink, 0.42f, 4.2f);
      c.setTextSize(scale, scale);
    }
  }
  c.setTextDatum(datum);
  c.setTextColor(col);
  c.drawString(txt, x, y);
  c.setTextSize(1.0f, 1.0f);
}

static inline void drawItalicText(M5Canvas& c, const char* txt, int x, int y,
                                  float pxSize, uint16_t col, lgfx::textdatum_t datum) {
  drawFittedItalicText(c, txt, x, y, pxSize, 0, col, datum);
}

static void drawCardSolid(M5Canvas& c, int x, int y, int w, int h,
                          uint16_t bgCol, uint16_t borderCol, int r, bool revFlash) {
  uint16_t fill = revFlash ? COL_RED_DARK : bgCol;
  uint16_t bd   = revFlash ? COL_RED_BRIGHT : borderCol;
  c.fillRoundRect(x, y, w, h, r, fill);
  c.drawRoundRect(x, y, w, h, r, bd);
}

static void drawSafeThickStroke(M5Canvas& c, int x0, int y0, int x1, int y1, int rad, uint16_t col) {
  int maxX = c.width()  - 1;
  int maxY = c.height() - 1;
  if (maxX <= 0 || maxY <= 0) return;

  x0 = clampi(x0, 0, maxX); y0 = clampi(y0, 0, maxY);
  x1 = clampi(x1, 0, maxX); y1 = clampi(y1, 0, maxY);
  rad = clampi(rad, 1, 40);

  c.fillCircle(x0, y0, rad, col);
  c.fillCircle(x1, y1, rad, col);
  float dx = (float)(x1 - x0);
  float dy = (float)(y1 - y0);
  float len = sqrtf(dx * dx + dy * dy);
  if (len < 1.0f) return;
  float nx = -dy / len * (float)rad;
  float ny =  dx / len * (float)rad;
  int ax = clampi((int)roundf(x0 + nx), 0, maxX), ay = clampi((int)roundf(y0 + ny), 0, maxY);
  int bx = clampi((int)roundf(x0 - nx), 0, maxX), by = clampi((int)roundf(y0 - ny), 0, maxY);
  int cx = clampi((int)roundf(x1 - nx), 0, maxX), cy = clampi((int)roundf(y1 - ny), 0, maxY);
  int ex = clampi((int)roundf(x1 + nx), 0, maxX), ey = clampi((int)roundf(y1 + ny), 0, maxY);
  c.fillTriangle(ax, ay, bx, by, cx, cy, col);
  c.fillTriangle(ax, ay, cx, cy, ex, ey, col);
}

static void drawTaperedBand(M5Canvas& c, int cx, int cy, float angRad,
                            float rInner, float rOuter, float halfWInner, float halfWOuter,
                            uint16_t col) {
  float ca = cosf(angRad), sa = sinf(angRad);
  float nx = -sa, ny = ca;
  int x0 = cx + (int)roundf(ca * rInner + nx * halfWInner);
  int y0 = cy + (int)roundf(sa * rInner + ny * halfWInner);
  int x1 = cx + (int)roundf(ca * rInner - nx * halfWInner);
  int y1 = cy + (int)roundf(sa * rInner - ny * halfWInner);
  int x2 = cx + (int)roundf(ca * rOuter - nx * halfWOuter);
  int y2 = cy + (int)roundf(sa * rOuter - ny * halfWOuter);
  int x3 = cx + (int)roundf(ca * rOuter + nx * halfWOuter);
  int y3 = cy + (int)roundf(sa * rOuter + ny * halfWOuter);
  c.fillTriangle(x0, y0, x1, y1, x2, y2, col);
  c.fillTriangle(x0, y0, x2, y2, x3, y3, col);
}

// =========================================================================
// 共通トップバー・シフトLED・4段階安心ランプ
// =========================================================================
static int calcLedLitCount(int rpm) {
  const int startRpm = shiftLimitRpm - 2600;
  if (rpm < startRpm) return 0;
  if (rpm >= shiftLimitRpm) return 15;
  float ratio = (float)(rpm - startRpm) / (float)(shiftLimitRpm - startRpm);
  return clampi((int)(ratio * 15.0f + 0.5f), 0, 15);
}

static void drawShiftLedBar(M5Canvas& c, int yOff, int litCount, bool revFlash) {
  c.fillRect(0, yOff, SCR_W, 40, revFlash ? COL_RED_BRIGHT : COL_BG);
  const int nLed = 15;
  const int gap  = 10;
  const int padX = 16;
  const int ledW = (SCR_W - padX * 2 - gap * (nLed - 1)) / nLed;

  for (int i = 0; i < nLed; i++) {
    int lx = padX + i * (ledW + gap);
    bool isOn = revFlash || (i < litCount);
    uint16_t col = COL_CARD_DARK;
    if (isOn) {
      if (revFlash)   col = COL_WHITE;
      else if (i < 5) col = COL_GREEN;
      else if (i < 10) col = COL_YELLOW;
      else            col = COL_RED_BRIGHT;
    }
    c.fillRoundRect(lx, yOff + 7, ledW, 26, 6, col);
    if (!isOn) {
      c.drawRoundRect(lx, yOff + 7, ledW, 26, 6, COL_BORDER);
    }
  }
}

static void drawStatusLampPill(M5Canvas& c, int x, int y, int w, int h, int lampState) {
  uint16_t bgCol  = COL_CARD_DARK;
  uint16_t bdCol  = COL_SLATE_600;
  uint16_t dotCol = COL_AMBER;
  const char* txt = "BLE WAIT";

  switch (lampState) {
    case 0:
      bgCol = rgb565(34, 30, 18); bdCol = COL_AMBER; dotCol = COL_AMBER; txt = "BLE WAIT";
      break;
    case 1:
      bgCol = rgb565(16, 36, 72); bdCol = COL_CYAN; dotCol = COL_CYAN; txt = "PC WAIT";
      break;
    case 2:
      bgCol = rgb565(12, 62, 36); bdCol = COL_GREEN; dotCol = COL_GREEN; txt = "ALL OK";
      break;
    case 3:
    default:
      bgCol = rgb565(88, 16, 26); bdCol = COL_RED_BRIGHT; dotCol = COL_RED_BRIGHT; txt = "REC ON";
      break;
  }

  c.fillRoundRect(x, y, w, h, 8, bgCol);
  c.drawRoundRect(x, y, w, h, 8, bdCol);
  c.fillCircle(x + 16, y + h / 2, 6, dotCol);
  drawFittedItalicText(c, txt, x + 28, y + h / 2 + 1, 14.0f, w - 36, COL_WHITE, DATUM_ML);
}

static void formatModeButtonLabel(char* out, size_t outSz) {
  if (demoMode) {
    snprintf(out, outSz, "MODE:DEMO");
  } else if (telem.canAlive) {
    uint16_t showHz = (can420Hz > 0) ? can420Hz : canTotalHz;
    if (showHz > 0) snprintf(out, outSz, "CAN %uHz", (unsigned)showHz);
    else            snprintf(out, outSz, "MODE:CAN");
  } else {
    snprintf(out, outSz, "CAN WAIT");
  }
}

// 共通トップバー座標定数
static constexpr int HDR_Y      = 44;
static constexpr int HDR_H      = 40;
static constexpr int HDR_TAB_X0 = 10;
static constexpr int HDR_TAB_W  = 144;
static constexpr int HDR_TAB_SP = 6;
static constexpr int HDR_SHF_X  = 614;
static constexpr int HDR_SHF_W  = 176;
static constexpr int HDR_BRT_X  = 798;
static constexpr int HDR_BRT_W  = 124;
static constexpr int HDR_LMP_X  = 930;
static constexpr int HDR_LMP_W  = 158;
static constexpr int HDR_MOD_X  = 1096;
static constexpr int HDR_MOD_W  = 174;

static void drawUnifiedTopBar(M5Canvas& c, int activePage, bool revFlash) {
  drawShiftLedBar(c, 0, calcLedLitCount(telem.rpm), revFlash);
  c.fillRect(0, 40, SCR_W, 48, COL_BG);

  static const char* TAB_NAMES[4] = { "P1:RACE", "P2:RACE+", "P3:PEDAL", "P4:ROAD" };
  for (int i = 0; i < 4; i++) {
    int tx = HDR_TAB_X0 + i * (HDR_TAB_W + HDR_TAB_SP);
    bool act = (i == activePage);
    uint16_t bg = act ? COL_PINK_CARD : COL_CARD_TOP;
    uint16_t bd = act ? COL_WHITE     : COL_BORDER;
    c.fillRoundRect(tx, HDR_Y, HDR_TAB_W, HDR_H, 8, bg);
    c.drawRoundRect(tx, HDR_Y, HDR_TAB_W, HDR_H, 8, bd);
    drawFittedItalicText(c, TAB_NAMES[i], tx + HDR_TAB_W / 2, HDR_Y + HDR_H / 2 + 1,
                         14.0f, HDR_TAB_W - 14, act ? COL_WHITE : COL_SLATE_200, DATUM_MC);
  }

  char buf[32];
  c.fillRoundRect(HDR_SHF_X, HDR_Y, HDR_SHF_W, HDR_H, 8, COL_CARD_TOP);
  c.drawRoundRect(HDR_SHF_X, HDR_Y, HDR_SHF_W, HDR_H, 8, COL_BORDER);
  snprintf(buf, sizeof(buf), "SHIFT:%d", shiftLimitRpm);
  drawFittedItalicText(c, buf, HDR_SHF_X + HDR_SHF_W / 2, HDR_Y + HDR_H / 2 + 1,
                       14.0f, HDR_SHF_W - 16, COL_CYAN, DATUM_MC);

  c.fillRoundRect(HDR_BRT_X, HDR_Y, HDR_BRT_W, HDR_H, 8, COL_CARD_TOP);
  c.drawRoundRect(HDR_BRT_X, HDR_Y, HDR_BRT_W, HDR_H, 8, COL_BORDER);
  snprintf(buf, sizeof(buf), "BRT %s", BRT_LABEL[brtIdx]);
  drawFittedItalicText(c, buf, HDR_BRT_X + HDR_BRT_W / 2, HDR_Y + HDR_H / 2 + 1,
                       14.0f, HDR_BRT_W - 14, COL_YELLOW, DATUM_MC);

  drawStatusLampPill(c, HDR_LMP_X, HDR_Y, HDR_LMP_W, HDR_H, getEffectiveLampState());

  uint16_t mBg = demoMode ? rgb565(18, 42, 78) : (telem.canAlive ? rgb565(12, 64, 34) : rgb565(64, 18, 22));
  uint16_t mBd = demoMode ? COL_BLUE : (telem.canAlive ? COL_GREEN : COL_RED);
  c.fillRoundRect(HDR_MOD_X, HDR_Y, HDR_MOD_W, HDR_H, 8, mBg);
  c.drawRoundRect(HDR_MOD_X, HDR_Y, HDR_MOD_W, HDR_H, 8, mBd);
  formatModeButtonLabel(buf, sizeof(buf));
  drawFittedItalicText(c, buf,
                       HDR_MOD_X + HDR_MOD_W / 2, HDR_Y + HDR_H / 2 + 1,
                       14.0f, HDR_MOD_W - 16, COL_WHITE, DATUM_MC);
}

// =========================================================================
// 灯火アイコン（左右ウィンカー・スモール/ロー・ハイビーム・サイドブレーキ）
// =========================================================================
static void drawTurnArrowIcon(M5Canvas& c, int cx, int cy, bool rightDir, bool on) {
  uint16_t col = on ? COL_GREEN : COL_ICON_OFF;
  if (!rightDir) {
    c.fillTriangle(cx - 26, cy, cx - 2, cy - 20, cx - 2, cy + 20, col);
    c.fillRect(cx - 4, cy - 9, 26, 18, col);
  } else {
    c.fillTriangle(cx + 26, cy, cx + 2, cy - 20, cx + 2, cy + 20, col);
    c.fillRect(cx - 22, cy - 9, 26, 18, col);
  }
}

static void drawLowBeamIcon(M5Canvas& c, int cx, int cy, bool on, uint16_t bgCol) {
  uint16_t col = on ? COL_GREEN : COL_ICON_OFF;
  c.fillCircle(cx + 8, cy, 16, col);
  c.fillRect(cx - 12, cy - 17, 20, 34, bgCol);
  c.fillRect(cx + 5, cy - 15, 4, 30, col);
  c.fillCircle(cx + 9, cy, 11, bgCol);
  c.fillRect(cx + 5, cy - 14, 4, 28, col);
  for (int i = -1; i <= 1; i++) {
    int y0 = cy + i * 10;
    drawSafeThickStroke(c, cx - 4, y0, cx - 23, y0 + 7, 2, col);
  }
}

static void drawHighBeamIcon(M5Canvas& c, int cx, int cy, bool on, uint16_t bgCol) {
  uint16_t col = on ? COL_CYAN : COL_ICON_OFF;
  c.fillCircle(cx + 8, cy, 16, col);
  c.fillRect(cx - 12, cy - 17, 20, 34, bgCol);
  c.fillRect(cx + 5, cy - 15, 4, 30, col);
  c.fillCircle(cx + 9, cy, 11, bgCol);
  c.fillRect(cx + 5, cy - 14, 4, 28, col);
  for (int i = -1; i <= 1; i++) {
    int y0 = cy + i * 10;
    drawSafeThickStroke(c, cx - 4, y0, cx - 24, y0, 2, col);
  }
}

static void drawParkBrakeIcon(M5Canvas& c, int cx, int cy, bool on) {
  uint16_t col = on ? COL_RED_BRIGHT : COL_ICON_OFF;
  c.drawCircle(cx, cy, 17, col);
  c.drawCircle(cx, cy, 16, col);
  c.drawCircle(cx, cy, 15, col);
  c.drawArc(cx, cy, 23, 20, 140, 220, col);
  c.drawArc(cx, cy, 23, 20, 320, 40, col);
  drawFittedItalicText(c, "P", cx, cy + 1, 18.0f, 22, col, DATUM_MC);
}

// =========================================================================
// P2: RACE+ 専用 70px インジケーターバー＆共有警告スロット
// =========================================================================
static void drawP2IndicatorBar(M5Canvas& c, int yOff, uint16_t lightBits, uint16_t warnBits) {
  c.fillRect(0, yOff, SCR_W, P2_IND_H, COL_BG);
  c.fillRoundRect(10, yOff + 3, SCR_W - 20, P2_IND_H - 6, 10, COL_IND_BG);
  c.drawRoundRect(10, yOff + 3, SCR_W - 20, P2_IND_H - 6, 10, COL_BORDER);

  int cy = yOff + P2_IND_H / 2;
  drawTurnArrowIcon(c, 58,  cy, false, (lightBits & LBIT_TURN_L)  != 0);
  drawLowBeamIcon(c,   138, cy, (lightBits & LBIT_LOW_SML) != 0, COL_IND_BG);
  drawHighBeamIcon(c,  218, cy, (lightBits & LBIT_HIGH)    != 0, COL_IND_BG);
  drawParkBrakeIcon(c, 298, cy, (lightBits & LBIT_PARKBK)  != 0);

  c.drawFastVLine(344,  yOff + 10, P2_IND_H - 20, COL_BORDER);
  c.drawFastVLine(1176, yOff + 10, P2_IND_H - 20, COL_BORDER);

  drawTurnArrowIcon(c, 1222, cy, true, (lightBits & LBIT_TURN_R) != 0);

  struct WarnSpec { uint16_t mask; const char* label; uint16_t bg; uint16_t bd; };
  static const WarnSpec SPECS[7] = {
    { WBIT_OIL,     "OIL P",   rgb565(135, 16, 24), COL_RED_BRIGHT },
    { WBIT_DSC_OFF, "DSC OFF", rgb565(120, 68, 8),  COL_AMBER      },
    { WBIT_DSC_ACT, "DSC ACT", rgb565(120, 68, 8),  COL_YELLOW     },
    { WBIT_MIL,     "CHECK",   rgb565(120, 68, 8),  COL_AMBER      },
    { WBIT_ABS,     "ABS",     rgb565(120, 68, 8),  COL_AMBER      },
    { WBIT_BATT,    "BATT",    rgb565(135, 16, 24), COL_RED_BRIGHT },
    { WBIT_EPS,     "EPS",     rgb565(135, 16, 24), COL_RED_BRIGHT }
  };

  int activeIdx[7];
  int activeCnt = 0;
  for (int i = 0; i < 7; i++) {
    if (warnBits & SPECS[i].mask) activeIdx[activeCnt++] = i;
  }

  if (activeCnt > 0) {
    int slotW = (activeCnt <= 5) ? 148 : 112;
    int gap   = 10;
    int totalW = activeCnt * slotW + (activeCnt - 1) * gap;
    int sx = 354 + ((1166 - 354) - totalW) / 2;
    for (int i = 0; i < activeCnt; i++) {
      const auto& sp = SPECS[activeIdx[i]];
      int tx = sx + i * (slotW + gap);
      c.fillRoundRect(tx, yOff + 11, slotW, P2_IND_H - 22, 8, sp.bg);
      c.drawRoundRect(tx, yOff + 11, slotW, P2_IND_H - 22, 8, sp.bd);
      drawFittedItalicText(c, sp.label, tx + slotW / 2, cy + 1, 18.0f, slotW - 14, COL_WHITE, DATUM_MC);
    }
  }
}

// =========================================================================
// P1 / P2 セクタボード（68px大型セクタタイム＋クリップ保護）
// =========================================================================
static void drawSectorRow(M5Canvas& c, int x, int y, int w, int h,
                          const char* title, const char* timeStr,
                          float deltaVal, bool isBadgeMode, const char* badgeText,
                          uint16_t rowBg, uint16_t rowBd, uint16_t timeCol) {
  c.fillRoundRect(x, y, w, h, 10, rowBg);
  c.drawRoundRect(x, y, w, h, 10, rowBd);

  int cy    = y + h / 2;
  int pillW = 178;
  int pillH = h - 12;
  int pillX = x + w - pillW - 8;
  int pillY = y + 6;

  uint16_t titleCol = (rowBg == COL_CARD_TOP) ? COL_SLATE_200 : COL_WHITE;
  drawFittedItalicText(c, title, x + 14, cy, 28.0f, 92, titleCol, DATUM_ML);

  int timeAreaX = x + 108;
  int timeAreaW = pillX - timeAreaX - 10;
  c.setClipRect(timeAreaX, y + 3, timeAreaW, h - 6);
  drawFittedItalicText(c, timeStr, timeAreaX + timeAreaW / 2, cy + 2, 68.0f, timeAreaW - 4,
                       timeCol, DATUM_MC, 0, "1'88.88");
  c.clearClipRect();

  if (isBadgeMode) {
    uint16_t bBg = (rowBg == COL_OPT_BG) ? rgb565(8, 78, 122) : rgb565(12, 92, 54);
    uint16_t bBd = (rowBg == COL_OPT_BG) ? COL_CYAN : COL_GREEN;
    c.fillRoundRect(pillX, pillY, pillW, pillH, 8, bBg);
    c.drawRoundRect(pillX, pillY, pillW, pillH, 8, bBd);
    drawFittedItalicText(c, badgeText, pillX + pillW / 2, cy, 14.0f, pillW - 14, COL_WHITE, DATUM_MC);
  } else {
    bool faster = (deltaVal <= 0.0f);
    uint16_t pBg = faster ? COL_OPT_BG : COL_PINK_CARD;
    uint16_t pBd = faster ? COL_CYAN   : COL_RED_BRIGHT;
    c.fillRoundRect(pillX, pillY, pillW, pillH, 8, pBg);
    c.drawRoundRect(pillX, pillY, pillW, pillH, 8, pBd);
    char dBuf[16];
    snprintf(dBuf, sizeof(dBuf), "%+.2f", deltaVal);
    drawFittedItalicText(c, dBuf, pillX + pillW / 2, cy, 28.0f, pillW - 16, COL_WHITE, DATUM_MC);
  }
}

static void drawSectorBoard(M5Canvas& c, int x, int y, int w, int h, bool revFlash) {
  drawCardSolid(c, x, y, w, h, COL_CARD_DARK, COL_BORDER, 12, revFlash);

  c.fillRect(x + 14, y + 12, 6, 26, COL_CYAN);
  drawFittedItalicText(c, "SECTOR BOARD", x + 28, y + 25, 18.0f, 320, COL_WHITE, DATUM_ML);

  char trkBuf[36];
  snprintf(trkBuf, sizeof(trkBuf), "CIRCUIT: %s", CIRCUIT_NAMES[circuitIdx]);
  c.fillRoundRect(x + w - 274, y + 8, 262, 34, 6, COL_BLUE_DARK);
  c.drawRoundRect(x + w - 274, y + 8, 262, 34, 6, COL_CYAN);
  drawFittedItalicText(c, trkBuf, x + w - 143, y + 25, 14.0f, 246, COL_CYAN, DATUM_MC);

  int innerTop = y + 48;
  int innerH   = h - 56;
  int gap      = 6;
  int rowH     = (innerH - gap * 5) / 6;
  int rx       = x + 12;
  int rw       = w - 24;

  char tBuf[24];
  formatLapTimePrime(telem.s3Sec, tBuf, sizeof(tBuf));
  drawSectorRow(c, rx, innerTop + 0 * (rowH + gap), rw, rowH,
                "S3", tBuf, telem.s3Delta, false, nullptr, COL_CARD_TOP, COL_BORDER, COL_WHITE);

  formatLapTimePrime(telem.s2Sec, tBuf, sizeof(tBuf));
  drawSectorRow(c, rx, innerTop + 1 * (rowH + gap), rw, rowH,
                "S2", tBuf, telem.s2Delta, false, nullptr, COL_CARD_TOP, COL_BORDER, COL_WHITE);

  formatLapTimePrime(telem.s1Sec, tBuf, sizeof(tBuf));
  drawSectorRow(c, rx, innerTop + 2 * (rowH + gap), rw, rowH,
                "S1", tBuf, telem.s1Delta, false, nullptr, COL_CARD_TOP, COL_BORDER, COL_WHITE);

  formatLapTimePrime(telem.lastLapSec, tBuf, sizeof(tBuf));
  drawSectorRow(c, rx, innerTop + 3 * (rowH + gap), rw, rowH,
                "LAST", tBuf, telem.lastDelta, false, nullptr, COL_CARD_TOP, COL_BORDER, COL_YELLOW);

  formatLapTimePrime(telem.bestLapSec, tBuf, sizeof(tBuf));
  drawSectorRow(c, rx, innerTop + 4 * (rowH + gap), rw, rowH,
                "BEST", tBuf, 0.0f, true, "SESSION BEST", COL_GREEN_CARD, COL_GREEN, COL_WHITE);

  formatLapTimePrime(telem.optLapSec, tBuf, sizeof(tBuf));
  drawSectorRow(c, rx, innerTop + 5 * (rowH + gap), rw, rowH,
                "OPT.", tBuf, 0.0f, true, "IDEAL LAP", COL_OPT_BG, COL_CYAN, COL_WHITE);
}

static void getP12RowMetrics(bool isPlus, int& topY,
                             int& r1Y, int& r1H,
                             int& r2Y, int& r2H,
                             int& r3Y, int& r3H) {
  const int gap = 8;
  if (!isPlus) {
    topY = 94;
    r1Y  = topY;
    r1H  = 200;
    r2Y  = r1Y + r1H + gap;
    r2H  = 200;
    r3Y  = r2Y + r2H + gap;
    r3H  = SCR_H - 10 - r3Y;
  } else {
    topY = P2_IND_Y + P2_IND_H + 6;
    r1Y  = topY;
    r1H  = 176;
    r2Y  = r1Y + r1H + gap;
    r2H  = 178;
    r3Y  = r2Y + r2H + gap;
    r3H  = SCR_H - 10 - r3Y;
  }
}

static inline int getSessionDisplaySec() {
  if (telem.sessionSec <= 0.0f) return 0;
  return (int)ceilf(telem.sessionSec - 0.001f);
}

static inline int getSessionTimerStateCode() {
  int dispSec   = getSessionDisplaySec();
  int presetSec = SESSION_PRESET_MIN[sessionPresetIdx] * 60;
  if (dispSec <= 0) return 4;                        // TIME UP
  if (sessionTimerRunning) {
    return (dispSec <= 60) ? 3 : 2;                  // 3:残り1分警告 / 2:カウントダウン中
  }
  return (dispSec < presetSec) ? 1 : 0;              // 1:一時停止 / 0:待機
}

static void drawSessionTimerCardContent(M5Canvas& c, int x, int y, int w, int h, bool revFlash) {
  int st = getSessionTimerStateCode();
  uint16_t bdCol  = COL_BORDER;
  uint16_t numCol = COL_SLATE_200;
  uint16_t subCol = COL_CYAN;
  const char* subTxt = "TAP TO START";

  switch (st) {
    case 4: // TIME UP
      bdCol = COL_RED_BRIGHT; numCol = COL_RED_BRIGHT; subCol = COL_RED_BRIGHT; subTxt = "TIME UP!";
      break;
    case 3: // 残り1分以内
      bdCol = COL_AMBER; numCol = COL_YELLOW; subCol = COL_AMBER; subTxt = "LAST 1 MIN!";
      break;
    case 2: // カウントダウン中
      bdCol = COL_CYAN; numCol = COL_WHITE; subCol = COL_GREEN; subTxt = "COUNTDOWN";
      break;
    case 1: // 一時停止中
      bdCol = COL_AMBER; numCol = COL_YELLOW; subCol = COL_AMBER; subTxt = "PAUSED (HOLD RST)";
      break;
    case 0: // 待機
    default:
      bdCol = COL_BORDER; numCol = COL_SLATE_200; subCol = COL_CYAN; subTxt = "TAP TO START";
      break;
  }

  drawCardSolid(c, x, y, w, h, COL_CARD_TOP, bdCol, 12, revFlash);
  drawFittedItalicText(c, "SESSION", x + 12, y + 19, 12.0f, w - 92, COL_SLATE_400, DATUM_ML);

  // 右上プリセット切替バッジ（10m / 15m / 20m / 30m）
  char pBuf[12];
  snprintf(pBuf, sizeof(pBuf), "%dm", SESSION_PRESET_MIN[sessionPresetIdx]);
  int pillW = 64, pillH = 26;
  int pillX = x + w - pillW - 8;
  int pillY = y + 6;
  c.fillRoundRect(pillX, pillY, pillW, pillH, 6, COL_BLUE_DARK);
  c.drawRoundRect(pillX, pillY, pillW, pillH, 6, COL_CYAN);
  drawFittedItalicText(c, pBuf, pillX + pillW / 2, pillY + pillH / 2 + 1, 14.0f, pillW - 10, COL_CYAN, DATUM_MC);

  char buf[16];
  int sSec = getSessionDisplaySec();
  snprintf(buf, sizeof(buf), "%02d:%02d", sSec / 60, sSec % 60);
  drawFittedItalicText(c, buf, x + w / 2, y + h / 2 + 6, 44.0f, w - 24, numCol, DATUM_MC);
  drawFittedItalicText(c, subTxt, x + w / 2, y + h - 18, 12.0f, w - 20, subCol, DATUM_MC);
}

static void drawPage1Or2(M5Canvas& c, bool isPlus, bool revFlash) {
  c.fillScreen(COL_BG);
  drawUnifiedTopBar(c, isPlus ? 1 : 0, revFlash);

  if (isPlus) {
    drawP2IndicatorBar(c, P2_IND_Y, telem.lightBits, telem.warnBits);
  }

  int topY, r1Y, r1H, r2Y, r2H, r3Y, r3H;
  getP12RowMetrics(isPlus, topY, r1Y, r1H, r2Y, r2H, r3Y, r3H);

  char buf[32];

  // --- Row 1 Left: LAP ---
  drawCardSolid(c, 10, r1Y, 168, r1H, COL_CARD_TOP, COL_YELLOW, 12, revFlash);
  drawFittedItalicText(c, "LAP", 20, r1Y + 18, 14.0f, 80, COL_YELLOW, DATUM_ML);
  int lapBoxTop = r1Y + 34;
  int lapBoxH   = r1H - 64;
  c.setClipRect(16, lapBoxTop, 156, lapBoxH);
  snprintf(buf, sizeof(buf), "%d", telem.lapCount);
  drawFittedItalicText(c, buf, 94, lapBoxTop + lapBoxH / 2 + 8, 68.0f, 148, COL_YELLOW, DATUM_MC);
  c.clearClipRect();
  snprintf(buf, sizeof(buf), "TRP %.0f", telem.tripKm);
  drawFittedItalicText(c, buf, 168, r1Y + r1H - 16, 12.0f, 140, COL_SLATE_400, DATUM_MR);

  // --- Row 1 Right: SPEED (VLWディセント分の視覚上ズレを +12px 補正＆上余白拡張) ---
  drawCardSolid(c, 186, r1Y, 422, r1H, COL_CARD_TOP, COL_BORDER, 12, revFlash);
  drawFittedItalicText(c, "SPEED km/h", 200, r1Y + 14, 14.0f, 200, COL_CYAN, DATUM_ML);
  snprintf(buf, sizeof(buf), "%d", telem.rpm);
  drawFittedItalicText(c, buf, 594, r1Y + 14, 18.0f, 140, COL_GREEN, DATUM_MR);
  int spdBoxTop = r1Y + 26;
  int spdBoxH   = r1H - 30;
  c.setClipRect(194, spdBoxTop, 406, spdBoxH);
  snprintf(buf, sizeof(buf), "%d", (int)(telem.speedKmh + 0.5f));
  drawFittedItalicText(c, buf, 397, spdBoxTop + spdBoxH / 2 + 12, 80.0f, 372, COL_WHITE, DATUM_MC, 0, "888");
  c.clearClipRect();

  // --- Row 2 Left: LAP TIMER ---
  drawCardSolid(c, 10, r2Y, 378, r2H, COL_CARD_TOP, COL_BORDER, 12, revFlash);
  drawFittedItalicText(c, "LAP TIMER", 22, r2Y + 20, 14.0f, 220, COL_CYAN, DATUM_ML);
  snprintf(buf, sizeof(buf), "%dm", (int)telem.lapDistM);
  c.fillRoundRect(284, r2Y + 8, 92, 26, 6, COL_CARD_DARK);
  drawFittedItalicText(c, buf, 330, r2Y + 21, 12.0f, 84, COL_SLATE_200, DATUM_MC);
  c.setClipRect(18, r2Y + 40, 362, r2H - 76);
  formatLapTimePrime(telem.lapTimeSec, buf, sizeof(buf));
  drawFittedItalicText(c, buf, 199, r2Y + r2H / 2 + 2, 68.0f, 354, COL_WHITE, DATUM_MC);
  c.clearClipRect();
  drawFittedItalicText(c, "TARGET: 1'13.50", 22, r2Y + r2H - 18, 12.0f, 210, COL_CYAN, DATUM_ML);
  drawFittedItalicText(c, "SECTOR 3", 376, r2Y + r2H - 18, 12.0f, 130, COL_SLATE_400, DATUM_MR);

  // --- Row 2 Right: BEST D ---
  bool isFaster  = (telem.deltaSec <= 0.0f);
  uint16_t bdBg  = isFaster ? COL_OPT_BG : COL_PINK_CARD;
  uint16_t bdFrm = isFaster ? COL_CYAN   : COL_RED_BRIGHT;
  c.fillRoundRect(396, r2Y, 212, r2H, 10, bdBg);
  c.drawRoundRect(396, r2Y, 212, r2H, 10, bdFrm);
  drawFittedItalicText(c, "BEST D", 408, r2Y + 20, 14.0f, 86, COL_WHITE, DATUM_ML);
  drawFittedItalicText(c, "REF:BEST", 598, r2Y + 20, 12.0f, 88, COL_SLATE_200, DATUM_MR);
  snprintf(buf, sizeof(buf), "%+.2f", telem.deltaSec);
  drawFittedItalicText(c, buf, 502, r2Y + r2H / 2 + 2, 44.0f, 188, COL_WHITE, DATUM_MC);
  drawFittedItalicText(c, isFaster ? "FASTER TIME" : "SLOWER TIME", 502, r2Y + r2H - 20,
                       12.0f, 188, COL_WHITE, DATUM_MC);

  // --- Row 3 Left: WATER TEMP ---
  drawCardSolid(c, 10, r3Y, 194, r3H, COL_CARD_TOP, COL_BORDER, 12, revFlash);
  drawFittedItalicText(c, "WATER TEMP", 22, r3Y + 18, 12.0f, 172, COL_SLATE_400, DATUM_ML);
  snprintf(buf, sizeof(buf), "%d C", (int)(telem.waterTempC + 0.5f));
  drawFittedItalicText(c, buf, 107, r3Y + r3H / 2 + 8, 44.0f, 168,
                       getWaterColor(telem.waterTempC, isPlus), DATUM_MC);

  // --- Row 3 Mid: SESSION TIMER ---
  drawSessionTimerCardContent(c, 212, r3Y, 194, r3H, revFlash);

  // --- Row 3 Right: CLOCK / FUEL ---
  drawCardSolid(c, 414, r3Y, 194, r3H, COL_CARD_TOP, COL_BORDER, 12, revFlash);
  drawFittedItalicText(c, "CLOCK", 424, r3Y + 18, 12.0f, 76, COL_SLATE_400, DATUM_ML);
  drawFittedItalicText(c, "14:25", 598, r3Y + 18, 14.0f, 88, COL_SLATE_200, DATUM_MR);
  drawFittedItalicText(c, "FUEL", 424, r3Y + r3H - 68, 14.0f, 60, COL_SLATE_400, DATUM_ML);
  uint16_t fCol = getFuelColor(telem.fuelPct, isPlus);
  snprintf(buf, sizeof(buf), "%d%%", (int)(telem.fuelPct + 0.5f));
  drawFittedItalicText(c, buf, 598, r3Y + r3H - 68, 44.0f, 108, fCol, DATUM_MR);
  c.fillRoundRect(424, r3Y + r3H - 24, 172, 12, 4, COL_CARD_DARK);
  int fFill = (int)(clampf(telem.fuelPct, 0.0f, 100.0f) * 0.01f * 172);
  if (fFill > 0) c.fillRoundRect(424, r3Y + r3H - 24, fFill, 12, 4, fCol);

  // --- Right Column: SECTOR BOARD ---
  drawSectorBoard(c, 618, topY, 652, SCR_H - topY - 10, revFlash);
}

// =========================================================================
// P3: PEDAL ウィジェット（リアルスポーツステアリング内蔵G-BALL＋80px固定速度）
// =========================================================================
static constexpr int P3_SG_CX       = 597;
static constexpr int P3_SG_CY       = 404;
static constexpr int P3_SG_STEER_R  = 244;
static constexpr int P3_SG_GBALL_R  = 152;
static constexpr int P3_SG_BOX_X    = 343;
static constexpr int P3_SG_BOX_Y    = 150;
static constexpr int P3_SG_BOX_W    = 508;
static constexpr int P3_SG_BOX_H    = 508;

static void drawGBallWidget(M5Canvas& c, int cx, int cy, int rad) {
  c.fillCircle(cx, cy, rad, COL_CARD_DARK);
  c.drawCircle(cx, cy, rad, COL_BORDER);
  c.drawCircle(cx, cy, (int)(rad * 0.667f), COL_SLATE_600);
  c.drawCircle(cx, cy, (int)(rad * 0.333f), COL_SLATE_600);
  c.drawFastHLine(cx - rad, cy, rad * 2, COL_SLATE_600);
  c.drawFastVLine(cx, cy - rad, rad * 2, COL_SLATE_600);

  drawFittedItalicText(c, "0.5G", cx + (int)(rad * 0.333f) - 2, cy - 11, 12.0f, 44, COL_SLATE_400, DATUM_MR);
  drawFittedItalicText(c, "1.0G", cx + (int)(rad * 0.667f) - 2, cy - 11, 12.0f, 44, COL_SLATE_400, DATUM_MR);
  drawFittedItalicText(c, "1.5G", cx + rad - 4, cy - 11, 12.0f, 44, COL_SLATE_400, DATUM_MR);

  const float maxG = 1.5f;
  for (int i = 0; i < G_TRAIL_LEN; i++) {
    int idx = (gTrailHead + i) % G_TRAIL_LEN;
    float px = clampf(gTrail[idx].gx / maxG, -1.0f, 1.0f);
    float py = clampf(-gTrail[idx].gy / maxG, -1.0f, 1.0f);
    int gx = cx + (int)(px * (rad - 12));
    int gy = cy + (int)(py * (rad - 12));
    uint8_t k = (uint8_t)(40 + i * 9);
    c.fillCircle(gx, gy, 4, rgb565(0, k, 220));
  }

  float lx = clampf(telem.latG / maxG, -1.0f, 1.0f);
  float ly = clampf(-telem.lonG / maxG, -1.0f, 1.0f);
  int dx = cx + (int)(lx * (rad - 12));
  int dy = cy + (int)(ly * (rad - 12));
  c.fillCircle(dx, dy, 14, COL_CYAN);
  c.fillCircle(dx, dy, 7, COL_WHITE);
}

static void drawSteerWithGBallWidget(M5Canvas& c, int cx, int cy,
                                     int steerRad, int gBallRad, float deg) {
  static constexpr float PI_F = 3.14159265f;
  float rotRad = deg * PI_F / 180.0f;

  const int rimThick = 28;
  const int rimIn    = steerRad - rimThick;
  const int hubR     = gBallRad + 16;

  c.fillCircle(cx, cy, steerRad,      COL_LEATHER_DK);
  c.fillCircle(cx, cy, steerRad - 5,  COL_LEATHER_MD);
  c.fillCircle(cx, cy, steerRad - 11, COL_LEATHER_GR);
  c.fillCircle(cx, cy, steerRad - 19, COL_LEATHER_DK);
  c.fillCircle(cx, cy, rimIn,         COL_CARD_TOP);
  c.drawCircle(cx, cy, steerRad - 1,  COL_SLATE_600);
  c.drawCircle(cx, cy, rimIn,         COL_SLATE_700);

  const float gripAngles[2] = { rotRad - 2.68f, rotRad - 0.46f };
  for (int g = 0; g < 2; g++) {
    int tx = cx + (int)roundf(cosf(gripAngles[g]) * (rimIn - 2));
    int ty = cy + (int)roundf(sinf(gripAngles[g]) * (rimIn - 2));
    c.fillCircle(tx, ty, 15, COL_LEATHER_DK);
    c.fillCircle(tx, ty, 10, COL_LEATHER_MD);
    c.drawCircle(tx, ty, 15, COL_SLATE_600);
    for (int k = -2; k <= 2; k++) {
      float da = gripAngles[g] + k * 0.09f;
      int px = cx + (int)roundf(cosf(da) * (steerRad - 14));
      int py = cy + (int)roundf(sinf(da) * (steerRad - 14));
      c.fillCircle(px, py, 2, COL_BLACK);
    }
  }

  const float spokeAngs[3] = {
    rotRad + PI_F - 0.08f,
    rotRad + 0.08f,
    rotRad + PI_F * 0.5f
  };
  for (int i = 0; i < 3; i++) {
    float sa = spokeAngs[i];
    bool isBottom = (i == 2);
    float wIn  = isBottom ? 34.0f : 30.0f;
    float wOut = isBottom ? 24.0f : 22.0f;
    drawTaperedBand(c, cx, cy, sa, (float)(hubR - 8), (float)(rimIn + 10), wIn + 3.0f, wOut + 2.0f, COL_LEATHER_DK);
    drawTaperedBand(c, cx, cy, sa, (float)(hubR - 1), (float)(rimIn + 1),  wIn - 5.0f, wOut - 7.0f, COL_ALUM_LITE);
    drawTaperedBand(c, cx, cy, sa, (float)(hubR + 10), (float)(rimIn - 10), isBottom ? 9.0f : 7.0f, isBottom ? 6.0f : 5.0f, COL_CARD_TOP);
    drawTaperedBand(c, cx, cy, sa, (float)(rimIn - 4), (float)(rimIn + 14), wOut + 4.0f, wOut + 6.0f, COL_LEATHER_MD);
  }

  float topA = rotRad - PI_F * 0.5f;
  drawTaperedBand(c, cx, cy, topA, (float)(rimIn + 1), (float)(steerRad - 1), 11.5f, 13.0f, COL_WHITE);
  drawTaperedBand(c, cx, cy, topA, (float)(rimIn + 1), (float)(steerRad - 1),  8.5f, 10.0f, COL_RED_BRIGHT);

  c.fillCircle(cx, cy, hubR,     COL_LEATHER_DK);
  c.drawCircle(cx, cy, hubR,     COL_ALUM_LITE);
  c.fillCircle(cx, cy, gBallRad + 6, COL_SLATE_700);
  c.drawCircle(cx, cy, gBallRad + 6, COL_CYAN);

  const float boltR = (float)(gBallRad + 11);
  for (int b = 0; b < 6; b++) {
    float ba = rotRad + b * (PI_F / 3.0f) + (PI_F / 6.0f);
    int bx = cx + (int)roundf(cosf(ba) * boltR);
    int by = cy + (int)roundf(sinf(ba) * boltR);
    c.fillCircle(bx, by, 4, COL_ALUM_LITE);
    c.fillCircle(bx, by, 2, COL_BLACK);
  }

  drawGBallWidget(c, cx, cy, gBallRad);
}

static void drawVerticalBar(M5Canvas& c, int x, int y, int w, int h,
                            float pct, float peakPct, uint16_t fillCol, const char* label) {
  c.fillRoundRect(x, y, w, h, 10, COL_CARD_DARK);
  c.drawRoundRect(x, y, w, h, 10, COL_BORDER);

  int fillH = (int)(clampf(pct, 0.0f, 100.0f) * 0.01f * (h - 8));
  if (fillH > 0) {
    c.fillRoundRect(x + 4, y + h - 4 - fillH, w - 8, fillH, 6, fillCol);
  }
  if (peakPct > 2.0f) {
    int peakY = y + h - 4 - (int)(clampf(peakPct, 0.0f, 100.0f) * 0.01f * (h - 8));
    c.fillRect(x + 4, peakY - 3, w - 8, 6, COL_YELLOW);
  }

  char pBuf[16];
  snprintf(pBuf, sizeof(pBuf), "%d%%", (int)(pct + 0.5f));
  drawFittedItalicText(c, pBuf, x + w / 2, y - 16, 18.0f, w + 16, COL_WHITE, DATUM_MC);
  drawFittedItalicText(c, label, x + w / 2, y + h + 24, 18.0f, w + 24, fillCol, DATUM_MC);
}

static void drawPage3Pedal(M5Canvas& c, bool revFlash) {
  c.fillScreen(COL_BG);
  drawUnifiedTopBar(c, 2, revFlash);
  char buf[40];

  drawCardSolid(c, 10, 94, 286, 616, COL_CARD_TOP, COL_BORDER, 12, revFlash);
  drawFittedItalicText(c, "GEAR", 24, 112, 14.0f, 160, COL_SLATE_400, DATUM_ML);
  c.setClipRect(20, 124, 266, 104);
  drawFittedItalicText(c, gearToStr(telem.gear), 153, 182, 68.0f, 240,
                       (telem.gear == 7) ? COL_RED_BRIGHT : ((telem.gear == 0) ? COL_GREEN : COL_WHITE),
                       DATUM_MC);
  c.clearClipRect();

  c.drawFastHLine(24, 232, 258, COL_BORDER);
  drawFittedItalicText(c, "SPEED km/h", 24, 244, 14.0f, 200, COL_CYAN, DATUM_ML);
  c.setClipRect(20, 254, 266, 112);
  snprintf(buf, sizeof(buf), "%d", (int)(telem.speedKmh + 0.5f));
  drawFittedItalicText(c, buf, 153, 320, 80.0f, 254, COL_WHITE, DATUM_MC, 0, "888");
  c.clearClipRect();

  c.drawFastHLine(24, 368, 258, COL_BORDER);
  drawFittedItalicText(c, "STEER ANGLE", 24, 386, 14.0f, 200, COL_CYAN, DATUM_ML);
  snprintf(buf, sizeof(buf), "%+d deg", (int)roundf(telem.steerDeg));
  drawFittedItalicText(c, buf, 153, 440, 44.0f, 254, COL_SLATE_200, DATUM_MC);

  c.drawFastHLine(24, 492, 258, COL_BORDER);
  drawFittedItalicText(c, "LAP / DELTA", 24, 512, 14.0f, 200, COL_SLATE_400, DATUM_ML);
  formatLapTimePrime(telem.lapTimeSec, buf, sizeof(buf));
  drawFittedItalicText(c, buf, 153, 562, 28.0f, 254, COL_WHITE, DATUM_MC);
  snprintf(buf, sizeof(buf), "%+.2f", telem.deltaSec);
  drawFittedItalicText(c, buf, 153, 634, 44.0f, 254,
                       (telem.deltaSec <= 0.0f) ? COL_GREEN : COL_RED_BRIGHT, DATUM_MC);

  drawCardSolid(c, 306, 94, 582, 616, COL_CARD_TOP, COL_BORDER, 12, revFlash);
  drawFittedItalicText(c, "STEER & G-FORCE", 324, 118, 18.0f, 320, COL_CYAN, DATUM_ML);
  float totalG = sqrtf(telem.latG * telem.latG + telem.lonG * telem.lonG);
  snprintf(buf, sizeof(buf), "%.2f G", totalG);
  drawFittedItalicText(c, buf, 870, 118, 28.0f, 160, COL_CYAN, DATUM_MR);
  drawSteerWithGBallWidget(c, P3_SG_CX, P3_SG_CY, P3_SG_STEER_R, P3_SG_GBALL_R, telem.steerDeg);
  snprintf(buf, sizeof(buf), "LAT %+.2fG   LON %+.2fG", telem.latG, telem.lonG);
  drawFittedItalicText(c, buf, P3_SG_CX, 678, 18.0f, 520, COL_SLATE_200, DATUM_MC);

  drawCardSolid(c, 898, 94, 372, 616, COL_CARD_TOP, COL_BORDER, 12, revFlash);
  drawFittedItalicText(c, "PEDAL TELEMETRY", 916, 118, 18.0f, 330, COL_CYAN, DATUM_ML);
  drawVerticalBar(c, 944,  178, 120, 448, telem.brakePct, telem.brakePeakPct, COL_RED_BRIGHT, "BRAKE");
  drawVerticalBar(c, 1104, 178, 120, 448, telem.throttlePct, 0.0f, COL_GREEN, "THROTTLE");
}

// =========================================================================
// P4: ROAD ウィジェット（150px適正ギア＋上切れ完全防止＋80px固定幅SPEED）
// =========================================================================
static constexpr int ROAD_FTR_Y      = 646;
static constexpr int ROAD_GEAR_BOX_X = 500;
static constexpr int ROAD_GEAR_BOX_Y = 236;
static constexpr int ROAD_GEAR_BOX_W = 280;
static constexpr int ROAD_GEAR_BOX_H = 380;
static constexpr int ROAD_GEAR_CX    = 640;
static constexpr int ROAD_GEAR_CY    = 446;

static void drawRoadWhiteTachoBar(M5Canvas& c, int x, int y, int w, int h, int rpm, bool revFlash) {
  c.fillRect(x, y, w, h, COL_WHITE);

  const float maxRpm = 9000.0f;
  float ratio = clampf((float)rpm / maxRpm, 0.0f, 1.0f);
  int fillW   = (int)(ratio * w);

  uint16_t barCol = (revFlash || rpm >= shiftLimitRpm) ? COL_RED_BRIGHT : COL_AMBER;
  if (fillW > 0) {
    c.fillRect(x, y, fillW, h, barCol);
  }

  int revX = x + (int)(clampf((float)shiftLimitRpm / maxRpm, 0.0f, 1.0f) * w);
  if (revX < x + w) {
    c.fillRect(revX, y, (x + w) - revX, 9, COL_RED_BRIGHT);
  }

  const int padL = 36;
  const int spanW = w - padL * 2;
  for (int k = 0; k <= 90; k++) {
    int tx = x + padL + (int)((float)k / 90.0f * spanW);
    bool isMajor = (k % 10 == 0);
    bool isHalf  = (k % 5 == 0);
    int tickH    = isMajor ? 24 : (isHalf ? 16 : 9);
    uint16_t tCol = (k * 100 >= shiftLimitRpm) ? COL_RED : COL_ROAD_BG;
    c.drawFastVLine(tx, y + 4, tickH, tCol);
    if (isMajor) {
      c.drawFastVLine(tx + 1, y + 4, tickH, tCol);
      char nBuf[4];
      snprintf(nBuf, sizeof(nBuf), "%d", k / 10);
      drawFittedItalicText(c, nBuf, tx, y + 58, 28.0f, 36, COL_ROAD_BG, DATUM_MC);
    }
  }
}

static void drawRoadGiantGear(M5Canvas& c, int cx, int cy, int gear) {
  const char* gs = gearToStr(gear);
  uint16_t txtCol = COL_WHITE;
  uint16_t outCol = COL_GREEN;
  if (gear == 0) {
    txtCol = rgb565(160, 255, 160);
    outCol = COL_GREEN;
  } else if (gear == 7 || gear < 0) {
    txtCol = COL_RED_BRIGHT;
    outCol = COL_RED_BRIGHT;
  }

  const int ox[4] = { -3, 3, 0, 0 };
  const int oy[4] = { 0, 0, -3, 3 };
  for (int i = 0; i < 4; i++) {
    drawItalicText(c, gs, cx + ox[i], cy + oy[i], 150.0f, outCol, DATUM_MC);
  }
  drawItalicText(c, gs, cx, cy, 150.0f, txtCol, DATUM_MC);
}

static void drawRoadFooterBar(M5Canvas& c, int y, bool revFlash) {
  int h = SCR_H - y;
  c.fillRect(0, y, SCR_W, h, revFlash ? COL_RED_DARK : COL_ROAD_FTR);
  c.drawFastHLine(0, y, SCR_W, COL_SLATE_400);

  char buf[32];
  drawFittedItalicText(c, "FUEL", 24, y + 18, 14.0f, 90, COL_WHITE, DATUM_ML);
  snprintf(buf, sizeof(buf), "%.1f%%", telem.fuelPct);
  drawFittedItalicText(c, buf, 290, y + 18, 14.0f, 110, COL_SLATE_200, DATUM_MR);
  c.fillRect(24, y + 36, 266, 24, COL_ROAD_BG);
  int fW = (int)(clampf(telem.fuelPct, 0.0f, 100.0f) * 0.01f * 262);
  if (fW > 0) {
    c.fillRect(26, y + 38, fW, 20, (telem.fuelPct <= FUEL_LOW_PCT) ? COL_AMBER : COL_WHITE);
  }

  int barX = 360, barW = 460, midX = barX + barW / 2;
  drawFittedItalicText(c, "BRAKE", midX - 95, y + 18, 14.0f, 120, COL_WHITE, DATUM_MC);
  drawFittedItalicText(c, "ACCEL", midX + 95, y + 18, 14.0f, 120, COL_WHITE, DATUM_MC);
  c.fillRect(barX, y + 36, barW, 24, COL_ROAD_BG);
  int brkW = (int)(clampf(telem.brakePct, 0.0f, 100.0f) * 0.01f * (barW / 2 - 4));
  int accW = (int)(clampf(telem.throttlePct, 0.0f, 100.0f) * 0.01f * (barW / 2 - 4));
  if (brkW > 0) c.fillRect(midX - 2 - brkW, y + 38, brkW, 20, COL_RED_BRIGHT);
  if (accW > 0) c.fillRect(midX + 2, y + 38, accW, 20, COL_GREEN);
  c.drawFastVLine(midX, y + 34, 28, COL_WHITE);

  drawFittedItalicText(c, "BATT", 884, y + 17, 14.0f, 150, COL_SLATE_200, DATUM_ML);
  snprintf(buf, sizeof(buf), "%.1f V", telem.battVolt);
  drawFittedItalicText(c, buf, 884, y + 50, 28.0f, 165, COL_WHITE, DATUM_ML);

  drawFittedItalicText(c, "tAmb", 1094, y + 17, 14.0f, 150, COL_SLATE_200, DATUM_ML);
  snprintf(buf, sizeof(buf), "%d C", (int)roundf(telem.ambientTempC));
  drawFittedItalicText(c, buf, 1094, y + 50, 28.0f, 150, COL_WHITE, DATUM_ML);
}

static void drawRoadLabeledBox(M5Canvas& c, int x, int y, int w, int h, const char* label) {
  c.drawRect(x, y, w, h, COL_WHITE);
  c.drawRect(x + 1, y + 1, w - 2, h - 2, COL_WHITE);
  c.fillRect(x + w / 2 - 58, y - 10, 116, 22, COL_ROAD_BG);
  drawFittedItalicText(c, label, x + w / 2, y + 1, 18.0f, 108, COL_WHITE, DATUM_MC);
}

static void drawPage4Road(M5Canvas& c, bool revFlash) {
  c.fillScreen(COL_ROAD_BG);
  drawUnifiedTopBar(c, 3, revFlash);
  char buf[32];

  drawFittedItalicText(c, "ROAD", 28, 104, 18.0f, 160, COL_WHITE, DATUM_ML);
  drawFittedItalicText(c, "RPM X1000", SCR_W - 28, 104, 14.0f, 200, COL_SLATE_200, DATUM_MR);

  drawRoadWhiteTachoBar(c, 24, 120, SCR_W - 48, 88, telem.rpm, revFlash);

  drawTurnArrowIcon(c, 92,  256, false, (telem.lightBits & LBIT_TURN_L)  != 0);
  drawLowBeamIcon(c,   92,  334, (telem.lightBits & LBIT_LOW_SML) != 0, COL_ROAD_BG);
  drawParkBrakeIcon(c, 198, 334, (telem.lightBits & LBIT_PARKBK)  != 0);
  drawHighBeamIcon(c,  92,  410, (telem.lightBits & LBIT_HIGH)    != 0, COL_ROAD_BG);
  drawTurnArrowIcon(c, 1188, 256, true, (telem.lightBits & LBIT_TURN_R) != 0);

  drawFittedItalicText(c, "APS", 336, 244, 18.0f, 130, COL_SLATE_200, DATUM_MC);
  snprintf(buf, sizeof(buf), "%d", (int)(telem.throttlePct + 0.5f));
  drawFittedItalicText(c, buf, 336, 294, 44.0f, 130, COL_WHITE, DATUM_MC);

  drawFittedItalicText(c, "BRAKE", 336, 360, 18.0f, 130, COL_SLATE_200, DATUM_MC);
  snprintf(buf, sizeof(buf), "%d", (int)(telem.brakePct + 0.5f));
  drawFittedItalicText(c, buf, 336, 410, 44.0f, 130, COL_WHITE, DATUM_MC);

  drawRoadGiantGear(c, ROAD_GEAR_CX, ROAD_GEAR_CY, telem.gear);

  drawRoadLabeledBox(c, 840, 234, 270, 108, "SPEED");
  c.setClipRect(848, 246, 254, 92);
  snprintf(buf, sizeof(buf), "%d", (int)(telem.speedKmh + 0.5f));
  drawFittedItalicText(c, buf, 1094, 298, 80.0f, 244, COL_WHITE, DATUM_MR, 0, "888");
  c.clearClipRect();

  drawRoadLabeledBox(c, 840, 364, 270, 108, "RPM");
  snprintf(buf, sizeof(buf), "%d", telem.rpm);
  drawFittedItalicText(c, buf, 1094, 424, 68.0f, 240, COL_WHITE, DATUM_MR);

  drawFittedItalicText(c, "ECT", 220, 514, 18.0f, 160, COL_SLATE_200, DATUM_MC);
  snprintf(buf, sizeof(buf), "%d", (int)(telem.waterTempC + 0.5f));
  drawFittedItalicText(c, buf, 220, 582, 68.0f, 180,
                       getWaterColor(telem.waterTempC, true) == COL_RED_BRIGHT ? COL_RED_BRIGHT : COL_WHITE, DATUM_MC);

  drawFittedItalicText(c, "FUEL %", 975, 514, 18.0f, 160, COL_SLATE_200, DATUM_MC);
  snprintf(buf, sizeof(buf), "%d", (int)(telem.fuelPct + 0.5f));
  drawFittedItalicText(c, buf, 975, 582, 68.0f, 180,
                       getFuelColor(telem.fuelPct, true) == COL_AMBER ? COL_AMBER : COL_WHITE, DATUM_MC);

  drawRoadFooterBar(c, ROAD_FTR_Y, revFlash);
}

static void renderPageToCanvas(M5Canvas& c, int page, bool isRev, bool revFlash) {
  (void)isRev;
  switch (page) {
    case 0: drawPage1Or2(c, false, revFlash); break;
    case 1: drawPage1Or2(c, true,  revFlash); break;
    case 2: drawPage3Pedal(c, revFlash);      break;
    case 3:
    default: drawPage4Road(c, revFlash);      break;
  }
}

// 前方宣言
static void renderPartialWidgets(bool revFlash, uint32_t nowMs);
static void dumpCanDiagnosticToSerial();

// =========================================================================
// 画面転送・PPAハードウェア回転トランジション
// =========================================================================
static void pushSubCanvas(M5Canvas& src, int sx, int sy, int w, int h, int dx, int dy) {
  uint16_t* sBuf = (uint16_t*)src.getBuffer();
  if (!sBuf) return;
  int sw = src.width();
  int sh = src.height();
  if (dx < 0) { sx -= dx; w += dx; dx = 0; }
  if (dy < 0) { sy -= dy; h += dy; dy = 0; }
  if (sx < 0) { dx -= sx; w += sx; sx = 0; }
  if (sy < 0) { dy -= sy; h += sy; sy = 0; }
  if (dx >= SCR_W || dy >= SCR_H || sx >= sw || sy >= sh) return;
  if (dx + w > SCR_W) w = SCR_W - dx;
  if (dy + h > SCR_H) h = SCR_H - dy;
  if (sx + w > sw)    w = sw - sx;
  if (sy + h > sh)    h = sh - sy;
  if (w <= 0 || h <= 0) return;

  if (blitPackBuf) {
    M5.Display.waitDMA();
    if (sx == 0 && w == sw) {
      M5.Display.pushImage(dx, dy, w, h, (const lgfx::swap565_t*)(sBuf + (size_t)sy * sw));
    } else {
      for (int r = 0; r < h; r++) {
        memcpy(blitPackBuf + (size_t)r * w, sBuf + (size_t)(sy + r) * sw + sx, (size_t)w * sizeof(uint16_t));
      }
      M5.Display.pushImage(dx, dy, w, h, (const lgfx::swap565_t*)blitPackBuf);
    }
    M5.Display.waitDMA();
  } else {
    for (int r = 0; r < h; r++) {
      M5.Display.pushImage(dx, dy + r, w, 1, (const lgfx::swap565_t*)(sBuf + (size_t)(sy + r) * sw + sx));
    }
  }
}

static void blitWidgetNoTx(int dstX, int dstY, int w, int h) {
  pushSubCanvas(sprWidget, 0, 0, w, h, dstX, dstY);
}

static void blitCanvasRect(M5Canvas& src, M5Canvas& dst,
                           int sx, int sy, int w, int h, int dx, int dy) {
  uint16_t* sBuf = (uint16_t*)src.getBuffer();
  uint16_t* dBuf = (uint16_t*)dst.getBuffer();
  if (!sBuf || !dBuf) return;
  if (dx < 0) { sx -= dx; w += dx; dx = 0; }
  if (dy < 0) { sy -= dy; h += dy; dy = 0; }
  if (sx < 0) { dx -= sx; w += sx; sx = 0; }
  if (sy < 0) { dy -= sy; h += sy; sy = 0; }
  if (dx >= SCR_W || dy >= SCR_H || sx >= SCR_W || sy >= SCR_H) return;
  if (dx + w > SCR_W) w = SCR_W - dx;
  if (dy + h > SCR_H) h = SCR_H - dy;
  if (sx + w > SCR_W) w = SCR_W - sx;
  if (sy + h > SCR_H) h = SCR_H - sy;
  if (w <= 0 || h <= 0) return;

  for (int row = 0; row < h; row++) {
    memcpy(dBuf + (size_t)(dy + row) * SCR_W + dx,
           sBuf + (size_t)(sy + row) * SCR_W + sx,
           (size_t)w * sizeof(uint16_t));
  }
}

#if USE_ESP32P4_PPA
// PPA ハードウェア SRM による中央スケーリング＋90度回転（毎フレームの CPU memcpy ゼロ！）
static bool ppaPushAlignedScaledCentered(float scale) {
  if (!(ppaReady && ppaEnabled && ppaSrmClient && dsiFrameBuf && ppaAlignedInBuf)) return false;

  const size_t frameBytes = (size_t)SCR_W * SCR_H * sizeof(uint16_t);
  int outW = clampi((int)floorf((float)SCR_H * scale), 16, SCR_H);
  int outH = clampi((int)floorf((float)SCR_W * scale), 16, SCR_W);
  int offX = ((SCR_H - outW) / 2) & ~1;
  int offY = ((SCR_W - outH) / 2) & ~1;
  if (offX + outW > SCR_H) offX = max(0, SCR_H - outW);
  if (offY + outH > SCR_W) offY = max(0, SCR_W - outH);

  ppa_srm_oper_config_t srm = {};
  srm.in.buffer         = ppaAlignedInBuf;
  srm.in.pic_w          = SCR_W;
  srm.in.pic_h          = SCR_H;
  srm.in.block_w        = SCR_W;
  srm.in.block_h        = SCR_H;
  srm.in.block_offset_x = 0;
  srm.in.block_offset_y = 0;
  srm.in.srm_cm         = PPA_SRM_COLOR_MODE_RGB565;

  srm.out.buffer         = dsiFrameBuf;
  srm.out.buffer_size    = frameBytes;
  srm.out.pic_w          = SCR_H;
  srm.out.pic_h          = SCR_W;
  srm.out.block_offset_x = offX;
  srm.out.block_offset_y = offY;
  srm.out.srm_cm         = PPA_SRM_COLOR_MODE_RGB565;

  srm.rotation_angle = ppaRot270 ? PPA_SRM_ROTATION_ANGLE_270 : PPA_SRM_ROTATION_ANGLE_90;
  srm.scale_x        = scale;
  srm.scale_y        = scale;
  srm.rgb_swap       = false;
  srm.byte_swap      = ppaByteSwap;
  srm.mode           = PPA_TRANS_MODE_BLOCKING;

  return (ppa_do_scale_rotate_mirror(ppaSrmClient, &srm) == ESP_OK);
}
#endif

// 中央へ閉じて戻り → 新ページが中央から広がるトランジション
// ・ppa=1: ESP32-P4 PPA ハードウェア縮小＆拡大（絵そのものが中央へ縮んで広がる超高速ズーム）
// ・ppa=0: 高速黒カーテン収束＋差分リング展開（追加待ち時間ほぼゼロで中央から広がる）
static void playCenterCollapseExpandTransition(int prevPage, int nextPage) {
  bool isRev = (telem.rpm >= shiftLimitRpm);
  renderPageToCanvas(sprPageCache[nextPage], nextPage, isRev, false);
  pageCacheDirty[nextPage] = false;

  uint32_t t0 = millis();

#if USE_ESP32P4_PPA
  if (ppaReady && ppaEnabled && ppaSrmClient && dsiFrameBuf && ppaAlignedInBuf) {
    const size_t frameBytes = (size_t)SCR_W * SCR_H * sizeof(uint16_t);
    bool ok = true;

    // 1) 旧ページを中央へハードウェア縮小（1回だけ入力コピー＆キャッシュ同期）
    if (prevPage >= 0 && prevPage < NUM_PAGES && sprPageCache[prevPage].getBuffer()) {
      memcpy(ppaAlignedInBuf, sprPageCache[prevPage].getBuffer(), frameBytes);
#if HAS_ESP_CACHE_MSYNC
      esp_cache_msync(ppaAlignedInBuf, frameBytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
#endif
      static const float SHRINK_SCALES[4] = { 0.875f, 0.6875f, 0.50f, 0.25f };
      int px0 = 0, py0 = 0, px1 = SCR_W, py1 = SCR_H;
      for (int i = 0; i < 4; i++) {
        float sc = SHRINK_SCALES[i];
        int w  = (int)floorf((float)SCR_W * sc);
        int h  = (int)floorf((float)SCR_H * sc);
        int x0 = (SCR_W - w) / 2;
        int y0 = (SCR_H - h) / 2;
        int x1 = x0 + w;
        int y1 = y0 + h;

        // 前フレーム枠と今フレーム枠の差分外周4辺のみ黒クリア（チラつきゼロ）
        M5.Display.waitDMA();
        if (y0 > py0) M5.Display.fillRect(px0, py0, px1 - px0, y0 - py0 + 2, COL_BLACK);
        if (y1 < py1) M5.Display.fillRect(px0, y1 - 2, px1 - px0, py1 - y1 + 2, COL_BLACK);
        if (x0 > px0) M5.Display.fillRect(px0, y0, x0 - px0 + 2, y1 - y0, COL_BLACK);
        if (x1 < px1) M5.Display.fillRect(x1 - 2, y0, px1 - x1 + 2, y1 - y0, COL_BLACK);
        M5.Display.waitDMA();
#if HAS_ESP_CACHE_MSYNC
        esp_cache_msync(dsiFrameBuf, frameBytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
#endif
        if (!ppaPushAlignedScaledCentered(sc)) { ok = false; break; }
        px0 = x0; py0 = y0; px1 = x1; py1 = y1;
        yield();
      }
    }

    // 2) 新ページを中央からハードウェア拡大展開
    if (ok && sprPageCache[nextPage].getBuffer()) {
      M5.Display.waitDMA();
      M5.Display.fillScreen(COL_BLACK);
      M5.Display.waitDMA();
      memcpy(ppaAlignedInBuf, sprPageCache[nextPage].getBuffer(), frameBytes);
#if HAS_ESP_CACHE_MSYNC
      esp_cache_msync(dsiFrameBuf, frameBytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
      esp_cache_msync(ppaAlignedInBuf, frameBytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
#endif
      static const float EXPAND_SCALES[7] = { 0.25f, 0.375f, 0.50f, 0.625f, 0.75f, 0.875f, 1.00f };
      for (int i = 0; i < 7; i++) {
        if (!ppaPushAlignedScaledCentered(EXPAND_SCALES[i])) { ok = false; break; }
        yield();
      }
    }

    if (ok) {
      uint32_t elapsed = millis() - t0;
      Serial.printf("[TRANS] P%d PPA Center-Zoom (11 frames) in %lums (%.1f ms/frame, ppa=1)\n",
                    nextPage + 1, (unsigned long)elapsed, (float)elapsed / 11.0f);
      return;
    }
    // 万が一PPA縮小拡大で失敗した場合はフル画面転送へ安全フォールバック
    pushFullFrameFast(sprPageCache[nextPage]);
    Serial.printf("[TRANS] P%d PPA fallback direct in %lums\n",
                  nextPage + 1, (unsigned long)(millis() - t0));
    return;
  }
#endif

  // ソフト回転（ppa=0）時：高速黒カーテン中央収束 → 差分リング中央展開（重複転送ゼロ）
  static const float CLOSE_STEPS[4] = { 0.75f, 0.48f, 0.22f, 0.0f };
  int px0 = 0, py0 = 0, px1 = SCR_W, py1 = SCR_H;
  for (int i = 0; i < 4; i++) {
    int w  = (int)(SCR_W * CLOSE_STEPS[i]);
    int h  = (int)(SCR_H * CLOSE_STEPS[i]);
    int x0 = (SCR_W - w) / 2;
    int y0 = (SCR_H - h) / 2;
    int x1 = x0 + w;
    int y1 = y0 + h;
    M5.Display.waitDMA();
    if (w == 0 || h == 0) {
      M5.Display.fillRect(px0, py0, px1 - px0, py1 - py0, COL_BLACK);
    } else {
      if (y0 > py0) M5.Display.fillRect(px0, py0, px1 - px0, y0 - py0, COL_BLACK);
      if (y1 < py1) M5.Display.fillRect(px0, y1,  px1 - px0, py1 - y1, COL_BLACK);
      if (x0 > px0) M5.Display.fillRect(px0, y0,  x0 - px0,  y1 - y0,  COL_BLACK);
      if (x1 < px1) M5.Display.fillRect(x1,  y0,  px1 - x1,  y1 - y0,  COL_BLACK);
    }
    M5.Display.waitDMA();
    px0 = x0; py0 = y0; px1 = x1; py1 = y1;
    yield();
  }

  // 中央から外側へ差分リングだけ転送（合計転送面積 = ちょうど1画面分）
  static const float OPEN_STEPS[6] = { 0.24f, 0.42f, 0.60f, 0.76f, 0.90f, 1.00f };
  M5Canvas& dstPage = sprPageCache[nextPage];
  int ox0 = SCR_W / 2, oy0 = SCR_H / 2, ox1 = SCR_W / 2, oy1 = SCR_H / 2;
  for (int i = 0; i < 6; i++) {
    int w  = (i == 5) ? SCR_W : ((int)(SCR_W * OPEN_STEPS[i]) & ~1);
    int h  = (i == 5) ? SCR_H : ((int)(SCR_H * OPEN_STEPS[i]) & ~1);
    int x0 = (SCR_W - w) / 2;
    int y0 = (SCR_H - h) / 2;
    int x1 = x0 + w;
    int y1 = y0 + h;

    if (i == 0) {
      pushSubCanvas(dstPage, x0, y0, w, h, x0, y0);
    } else {
      if (y0 < oy0) pushSubCanvas(dstPage, x0,  y0,  x1 - x0,  oy0 - y0, x0,  y0);
      if (y1 > oy1) pushSubCanvas(dstPage, x0,  oy1, x1 - x0,  y1 - oy1, x0,  oy1);
      if (x0 < ox0) pushSubCanvas(dstPage, x0,  oy0, ox0 - x0, oy1 - oy0, x0, oy0);
      if (x1 > ox1) pushSubCanvas(dstPage, ox1, oy0, x1 - ox1, oy1 - oy0, ox1, oy0);
    }
    ox0 = x0; oy0 = y0; ox1 = x1; oy1 = y1;
    yield();
  }

  Serial.printf("[TRANS] P%d Soft Center-Iris in %lums (ppa=0)\n",
                nextPage + 1, (unsigned long)(millis() - t0));
}

static void switchPage(int nextPage) {
  if (nextPage < 0) nextPage = NUM_PAGES - 1;
  if (nextPage >= NUM_PAGES) nextPage = 0;
  if (nextPage == currentPage) return;
  int prevPage = currentPage;
  int dir = (nextPage > currentPage) ? 1 : -1;
  if (dir > 0) playToneUp(); else playToneDown();

  currentPage    = nextPage;
  revFlashActive = false;
  revFlashOn     = false;

  playCenterCollapseExpandTransition(prevPage, currentPage);
  resetPartialCaches();
  scheduleNvsSave();
}

// =========================================================================
// レブリミット案A：文字崩れゼロ復元＋1発転送バナーの高速パカパカ
// =========================================================================
static void drawRevBorderAndBannerOn() {
  drawShiftLedBar(sprLedBar, 0, 15, true);
  pushSubCanvas(sprLedBar, 0, 0, SCR_W, 40, 0, 0);

  M5.Display.waitDMA();
  const int T = REV_BORDER_T;
  M5.Display.fillRect(0,         90,        SCR_W, T,                 COL_RED_BRIGHT);
  M5.Display.fillRect(0,         SCR_H - T, SCR_W, T,                 COL_RED_BRIGHT);
  M5.Display.fillRect(0,         90 + T,    T,     SCR_H - 90 - 2*T,  COL_RED_BRIGHT);
  M5.Display.fillRect(SCR_W - T, 90 + T,    T,     SCR_H - 90 - 2*T,  COL_RED_BRIGHT);
  M5.Display.waitDMA();

  sprWidget.fillRect(0, 0, REV_BANNER_W, REV_BANNER_H, COL_RED_BRIGHT);
  sprWidget.drawRoundRect(0, 0, REV_BANNER_W, REV_BANNER_H, 14, COL_WHITE);
  sprWidget.drawRoundRect(3, 3, REV_BANNER_W - 6, REV_BANNER_H - 6, 12, COL_WHITE);
  sprWidget.drawRoundRect(6, 6, REV_BANNER_W - 12, REV_BANNER_H - 12, 10, COL_YELLOW);

  drawFittedItalicText(sprWidget, "SHIFT UP!", REV_BANNER_W / 2, 50,
                       68.0f, REV_BANNER_W - 36, COL_WHITE, DATUM_MC);

  char sub[40];
  snprintf(sub, sizeof(sub), "GEAR %s   |   %d RPM", gearToStr(telem.gear), telem.rpm);
  drawFittedItalicText(sprWidget, sub, REV_BANNER_W / 2, 106,
                       28.0f, REV_BANNER_W - 40, COL_YELLOW, DATUM_MC);

  blitWidgetNoTx(REV_BANNER_X, REV_BANNER_Y, REV_BANNER_W, REV_BANNER_H);
}

static void restoreRevBorderAndBannerOff(bool syncOuterWidgets) {
  renderPageToCanvas(sprPageCache[currentPage], currentPage, false, false);
  pageCacheDirty[currentPage] = false;

  int lit = calcLedLitCount(telem.rpm);
  drawShiftLedBar(sprLedBar, 0, lit, false);
  pushSubCanvas(sprLedBar, 0, 0, SCR_W, 40, 0, 0);
  lastLedLitCount = lit;

  const int T = REV_BORDER_T;
  M5Canvas& src = sprPageCache[currentPage];
  pushSubCanvas(src, 0,            90,           SCR_W,        T,                 0,            90);
  pushSubCanvas(src, 0,            SCR_H - T,    SCR_W,        T,                 0,            SCR_H - T);
  pushSubCanvas(src, 0,            90 + T,       T,            SCR_H - 90 - 2*T,  0,            90 + T);
  pushSubCanvas(src, SCR_W - T,    90 + T,       T,            SCR_H - 90 - 2*T,  SCR_W - T,    90 + T);
  pushSubCanvas(src, REV_BANNER_X, REV_BANNER_Y, REV_BANNER_W, REV_BANNER_H,
                REV_BANNER_X, REV_BANNER_Y);

  resetBodyWidgetCachesOnly();
  if (syncOuterWidgets) {
    renderPartialWidgets(false, millis());
  }
}

static void renderFullFrame() {
  bool isRev = (telem.rpm >= shiftLimitRpm);
  renderPageToCanvas(sprPageCache[currentPage], currentPage, isRev, false);
  pageCacheDirty[currentPage] = false;
  pushFullFrameFast(sprPageCache[currentPage]);
  resetPartialCaches();
}

static void updateHeaderBtnImmediate(bool updRev, bool updBrt, bool updMode) {
  char buf[28];
  if (updRev) {
    sprWidget.fillRect(0, 0, HDR_SHF_W, HDR_H, COL_BG);
    sprWidget.fillRoundRect(0, 0, HDR_SHF_W, HDR_H, 8, COL_CARD_TOP);
    sprWidget.drawRoundRect(0, 0, HDR_SHF_W, HDR_H, 8, COL_BORDER);
    snprintf(buf, sizeof(buf), "SHIFT:%d", shiftLimitRpm);
    drawFittedItalicText(sprWidget, buf, HDR_SHF_W / 2, HDR_H / 2 + 1, 14.0f, HDR_SHF_W - 16, COL_CYAN, DATUM_MC);
    blitWidgetNoTx(HDR_SHF_X, HDR_Y, HDR_SHF_W, HDR_H);
    if (currentPage == 3 && !revFlashOn) {
      drawRoadWhiteTachoBar(sprFrame, 24, 120, SCR_W - 48, 88, telem.rpm, false);
      pushSubCanvas(sprFrame, 24, 120, SCR_W - 48, 88, 24, 120);
      lastRoadTachoRpm = telem.rpm;
    }
  }
  if (updBrt) {
    sprWidget.fillRect(0, 0, HDR_BRT_W, HDR_H, COL_BG);
    sprWidget.fillRoundRect(0, 0, HDR_BRT_W, HDR_H, 8, COL_CARD_TOP);
    sprWidget.drawRoundRect(0, 0, HDR_BRT_W, HDR_H, 8, COL_BORDER);
    snprintf(buf, sizeof(buf), "BRT %s", BRT_LABEL[brtIdx]);
    drawFittedItalicText(sprWidget, buf, HDR_BRT_W / 2, HDR_H / 2 + 1, 14.0f, HDR_BRT_W - 14, COL_YELLOW, DATUM_MC);
    blitWidgetNoTx(HDR_BRT_X, HDR_Y, HDR_BRT_W, HDR_H);
  }
  if (updMode) {
    uint16_t mBg = demoMode ? rgb565(18, 42, 78) : (telem.canAlive ? rgb565(12, 64, 34) : rgb565(64, 18, 22));
    uint16_t mBd = demoMode ? COL_BLUE : (telem.canAlive ? COL_GREEN : COL_RED);
    sprWidget.fillRect(0, 0, HDR_MOD_W, HDR_H, COL_BG);
    sprWidget.fillRoundRect(0, 0, HDR_MOD_W, HDR_H, 8, mBg);
    sprWidget.drawRoundRect(0, 0, HDR_MOD_W, HDR_H, 8, mBd);
    formatModeButtonLabel(buf, sizeof(buf));
    drawFittedItalicText(sprWidget, buf,
                         HDR_MOD_W / 2, HDR_H / 2 + 1, 14.0f, HDR_MOD_W - 16, COL_WHITE, DATUM_MC);
    blitWidgetNoTx(HDR_MOD_X, HDR_Y, HDR_MOD_W, HDR_H);
    lastShownCanHz = (can420Hz > 0) ? can420Hz : canTotalHz;
  }
}

static void updateLampImmediate() {
  int st = getEffectiveLampState();
  lastLampState = st;
  sprWidget.fillRect(0, 0, HDR_LMP_W, HDR_H, COL_BG);
  drawStatusLampPill(sprWidget, 0, 0, HDR_LMP_W, HDR_H, st);
  blitWidgetNoTx(HDR_LMP_X, HDR_Y, HDR_LMP_W, HDR_H);
}

static void updateSessionTimerCardImmediate() {
  if (currentPage != 0 && currentPage != 1) return;
  bool isPlus = (currentPage == 1);
  int topY, r1Y, r1H, r2Y, r2H, r3Y, r3H;
  getP12RowMetrics(isPlus, topY, r1Y, r1H, r2Y, r2H, r3Y, r3H);

  sprWidget.fillRect(0, 0, 194, r3H, COL_BG);
  drawSessionTimerCardContent(sprWidget, 0, 0, 194, r3H, false);
  blitWidgetNoTx(212, r3Y, 194, r3H);
  lastSessionSec   = getSessionDisplaySec();
  lastSessionState = getSessionTimerStateCode();
}

static void renderPartialWidgets(bool revFlash, uint32_t nowMs) {
  char buf[32];

  // 全ページ共通：上部シフトLEDバー＋4段階ランプ更新
  int lit = calcLedLitCount(telem.rpm);
  if (lit != lastLedLitCount) {
    drawShiftLedBar(sprLedBar, 0, lit, revFlash);
    pushSubCanvas(sprLedBar, 0, 0, SCR_W, 40, 0, 0);
    lastLedLitCount = lit;
  }

  int effLamp = getEffectiveLampState();
  if (effLamp != lastLampState) {
    updateLampImmediate();
  }

  // P1 / P2 部分更新
  if (currentPage == 0 || currentPage == 1) {
    bool isPlus = (currentPage == 1);
    int topY, r1Y, r1H, r2Y, r2H, r3Y, r3H;
    getP12RowMetrics(isPlus, topY, r1Y, r1H, r2Y, r2H, r3Y, r3H);

    if (isPlus && (telem.lightBits != lastLightBits || telem.warnBits != lastWarnBits)) {
      drawP2IndicatorBar(sprIndBar, 0, telem.lightBits, telem.warnBits);
      pushSubCanvas(sprIndBar, 0, 0, SCR_W, P2_IND_H, 0, P2_IND_Y);
      lastLightBits = telem.lightBits;
      lastWarnBits  = telem.warnBits;
    }

    int spdInt = (int)(telem.speedKmh + 0.5f);
    if (spdInt != lastSpeedInt) {
      int spdBoxTop = r1Y + 26;
      int spdBoxH   = r1H - 30;
      int subW      = 380;
      int subH      = spdBoxH;
      int subX      = 397 - subW / 2;
      int subY      = spdBoxTop;
      sprWidget.fillRect(0, 0, subW, subH, COL_CARD_TOP);
      sprWidget.setClipRect(0, 0, subW, subH);
      snprintf(buf, sizeof(buf), "%d", spdInt);
      drawFittedItalicText(sprWidget, buf, subW / 2, subH / 2 + 12, 80.0f, 372, COL_WHITE, DATUM_MC, 0, "888");
      sprWidget.clearClipRect();
      blitWidgetNoTx(subX, subY, subW, subH);
      lastSpeedInt = spdInt;
    }

    if (abs(telem.rpm - lastRpmInt) >= 40) {
      sprWidget.fillRect(0, 0, 128, 22, COL_CARD_TOP);
      snprintf(buf, sizeof(buf), "%d", telem.rpm);
      drawFittedItalicText(sprWidget, buf, 124, 10, 18.0f, 120, COL_GREEN, DATUM_MR);
      blitWidgetNoTx(470, r1Y + 4, 128, 22);
      lastRpmInt = telem.rpm;
    }

    if (telem.lapCount != lastLapCount) {
      int lapBoxTop = r1Y + 34;
      int lapBoxH   = r1H - 64;
      sprWidget.fillRect(0, 0, 156, lapBoxH, COL_CARD_TOP);
      sprWidget.setClipRect(0, 0, 156, lapBoxH);
      snprintf(buf, sizeof(buf), "%d", telem.lapCount);
      drawFittedItalicText(sprWidget, buf, 78, lapBoxH / 2 + 8, 68.0f, 148, COL_YELLOW, DATUM_MC);
      sprWidget.clearClipRect();
      blitWidgetNoTx(16, lapBoxTop, 156, lapBoxH);
      lastLapCount = telem.lapCount;
    }

    int lapStep = (int)(telem.lapTimeSec * 12.5f);
    if (lapStep != lastLapTimeCs) {
      int subW = 316;
      int subH = 80;
      int subX = 199 - subW / 2;
      int subY = (r2Y + r2H / 2 + 2) - subH / 2;
      sprWidget.fillRect(0, 0, subW, subH, COL_CARD_TOP);
      sprWidget.setClipRect(0, 0, subW, subH);
      formatLapTimePrime(telem.lapTimeSec, buf, sizeof(buf));
      drawFittedItalicText(sprWidget, buf, subW / 2, subH / 2, 68.0f, 310, COL_WHITE, DATUM_MC);
      sprWidget.clearClipRect();
      blitWidgetNoTx(subX, subY, subW, subH);
      lastLapTimeCs = lapStep;
    }

    int dCs      = (int)(telem.deltaSec * 50.0f);
    int isFaster = (telem.deltaSec <= 0.0f) ? 1 : 0;
    if (dCs != lastDeltaCs || isFaster != lastDeltaFaster) {
      uint16_t bdBg  = isFaster ? COL_OPT_BG : COL_PINK_CARD;
      uint16_t bdFrm = isFaster ? COL_CYAN   : COL_RED_BRIGHT;
      snprintf(buf, sizeof(buf), "%+.2f", telem.deltaSec);
      if (isFaster != lastDeltaFaster) {
        sprWidget.fillRect(0, 0, 212, r2H, COL_BG);
        sprWidget.fillRoundRect(0, 0, 212, r2H, 10, bdBg);
        sprWidget.drawRoundRect(0, 0, 212, r2H, 10, bdFrm);
        drawFittedItalicText(sprWidget, "BEST D", 12, 20, 14.0f, 86, COL_WHITE, DATUM_ML);
        drawFittedItalicText(sprWidget, "REF:BEST", 202, 20, 12.0f, 88, COL_SLATE_200, DATUM_MR);
        drawFittedItalicText(sprWidget, buf, 106, r2H / 2 + 2, 44.0f, 188, COL_WHITE, DATUM_MC);
        drawFittedItalicText(sprWidget, isFaster ? "FASTER TIME" : "SLOWER TIME", 106, r2H - 20,
                             12.0f, 188, COL_WHITE, DATUM_MC);
        blitWidgetNoTx(396, r2Y, 212, r2H);
      } else {
        int subW = 184, subH = 60;
        sprWidget.fillRect(0, 0, subW, subH, bdBg);
        drawFittedItalicText(sprWidget, buf, subW / 2, subH / 2, 44.0f, 180, COL_WHITE, DATUM_MC);
        blitWidgetNoTx(502 - subW / 2, r2Y + r2H / 2 + 2 - subH / 2, subW, subH);
      }
      lastDeltaCs     = dCs;
      lastDeltaFaster = isFaster;
    }

    int wInt = (int)(telem.waterTempC + 0.5f);
    if (wInt != lastWaterInt) {
      int subW = 160, subH = 60;
      sprWidget.fillRect(0, 0, subW, subH, COL_CARD_TOP);
      snprintf(buf, sizeof(buf), "%d C", wInt);
      drawFittedItalicText(sprWidget, buf, subW / 2, subH / 2, 44.0f, 156,
                           getWaterColor(telem.waterTempC, isPlus), DATUM_MC);
      blitWidgetNoTx(107 - subW / 2, r3Y + r3H / 2 + 8 - subH / 2, subW, subH);
      lastWaterInt = wInt;
    }

    int sSec = getSessionDisplaySec();
    int sSt  = getSessionTimerStateCode();
    if (sSec != lastSessionSec || sSt != lastSessionState) {
      updateSessionTimerCardImmediate();
    }

    int fInt = (int)(telem.fuelPct + 0.5f);
    if (fInt != lastFuelInt) {
      int boxTop = r3Y + r3H - 96;
      int boxH   = 88;
      sprWidget.fillRect(0, 0, 180, boxH, COL_CARD_TOP);
      drawFittedItalicText(sprWidget, "FUEL", 4, 28, 14.0f, 60, COL_SLATE_400, DATUM_ML);
      uint16_t fCol = getFuelColor(telem.fuelPct, isPlus);
      snprintf(buf, sizeof(buf), "%d%%", fInt);
      drawFittedItalicText(sprWidget, buf, 178, 28, 44.0f, 108, fCol, DATUM_MR);
      sprWidget.fillRoundRect(4, 72, 172, 12, 4, COL_CARD_DARK);
      int fFill = (int)(clampf(telem.fuelPct, 0.0f, 100.0f) * 0.01f * 172);
      if (fFill > 0) sprWidget.fillRoundRect(4, 72, fFill, 12, 4, fCol);
      blitWidgetNoTx(420, boxTop, 180, boxH);
      lastFuelInt = fInt;
    }
    return;
  }

  // P3: PEDAL 部分更新
  if (currentPage == 2) {
    int stInt = (int)roundf(telem.steerDeg);
    if (nowMs - lastGBallMs >= 65) {
      lastGBallMs = nowMs;
      bool steerMoved = (abs(stInt - lastSteerDrawDeg) >= 2);
      if (steerMoved) {
        lastSteerDrawDeg = stInt;
        sprFrame.fillRect(P3_SG_BOX_X, P3_SG_BOX_Y, P3_SG_BOX_W, P3_SG_BOX_H, COL_CARD_TOP);
        drawSteerWithGBallWidget(sprFrame, P3_SG_CX, P3_SG_CY, P3_SG_STEER_R, P3_SG_GBALL_R, telem.steerDeg);
        pushSubCanvas(sprFrame, P3_SG_BOX_X, P3_SG_BOX_Y, P3_SG_BOX_W, P3_SG_BOX_H,
                      P3_SG_BOX_X, P3_SG_BOX_Y);
      } else {
        int gSide = (P3_SG_GBALL_R + 3) * 2;
        int gx0   = P3_SG_CX - (P3_SG_GBALL_R + 3);
        int gy0   = P3_SG_CY - (P3_SG_GBALL_R + 3);
        drawGBallWidget(sprFrame, P3_SG_CX, P3_SG_CY, P3_SG_GBALL_R);
        pushSubCanvas(sprFrame, gx0, gy0, gSide, gSide, gx0, gy0);
      }

      float totalG = sqrtf(telem.latG * telem.latG + telem.lonG * telem.lonG);
      sprWidget.fillRect(0, 0, 148, 34, COL_CARD_TOP);
      snprintf(buf, sizeof(buf), "%.2f G", totalG);
      drawFittedItalicText(sprWidget, buf, 144, 17, 28.0f, 140, COL_CYAN, DATUM_MR);
      blitWidgetNoTx(726, 101, 148, 34);

      sprWidget.fillRect(0, 0, 420, 30, COL_CARD_TOP);
      snprintf(buf, sizeof(buf), "LAT %+.2fG   LON %+.2fG", telem.latG, telem.lonG);
      drawFittedItalicText(sprWidget, buf, 210, 15, 18.0f, 410, COL_SLATE_200, DATUM_MC);
      blitWidgetNoTx(P3_SG_CX - 210, 663, 420, 30);
    }

    if (telem.gear != lastGearInt) {
      int subW = 140, subH = 104;
      sprWidget.fillRect(0, 0, subW, subH, COL_CARD_TOP);
      sprWidget.setClipRect(0, 0, subW, subH);
      drawFittedItalicText(sprWidget, gearToStr(telem.gear), subW / 2, 58, 68.0f, 130,
                           (telem.gear == 7) ? COL_RED_BRIGHT : ((telem.gear == 0) ? COL_GREEN : COL_WHITE),
                           DATUM_MC);
      sprWidget.clearClipRect();
      blitWidgetNoTx(153 - subW / 2, 124, subW, subH);
      lastGearInt = telem.gear;
    }

    int spdInt = (int)(telem.speedKmh + 0.5f);
    if (spdInt != lastSpeedInt) {
      int subW = 264, subH = 112;
      sprWidget.fillRect(0, 0, subW, subH, COL_CARD_TOP);
      sprWidget.setClipRect(0, 0, subW, subH);
      snprintf(buf, sizeof(buf), "%d", spdInt);
      drawFittedItalicText(sprWidget, buf, subW / 2, 66, 80.0f, 254, COL_WHITE, DATUM_MC, 0, "888");
      sprWidget.clearClipRect();
      blitWidgetNoTx(153 - subW / 2, 254, subW, subH);
      lastSpeedInt = spdInt;
    }

    if (abs(stInt - lastSteerInt) >= 1) {
      int subW = 230, subH = 54;
      sprWidget.fillRect(0, 0, subW, subH, COL_CARD_TOP);
      snprintf(buf, sizeof(buf), "%+d deg", stInt);
      drawFittedItalicText(sprWidget, buf, subW / 2, subH / 2, 44.0f, 224, COL_SLATE_200, DATUM_MC);
      blitWidgetNoTx(153 - subW / 2, 440 - subH / 2, subW, subH);
      lastSteerInt = stInt;
    }

    int lapStep = (int)(telem.lapTimeSec * 5.0f);
    int dStep   = (int)(telem.deltaSec * 25.0f);
    if (lapStep != lastLapTimeCs || dStep != lastDeltaCs) {
      sprWidget.fillRect(0, 0, 220, 128, COL_CARD_TOP);
      formatLapTimePrime(telem.lapTimeSec, buf, sizeof(buf));
      drawFittedItalicText(sprWidget, buf, 110, 24, 28.0f, 214, COL_WHITE, DATUM_MC);
      snprintf(buf, sizeof(buf), "%+.2f", telem.deltaSec);
      drawFittedItalicText(sprWidget, buf, 110, 96, 44.0f, 214,
                           (telem.deltaSec <= 0.0f) ? COL_GREEN : COL_RED_BRIGHT, DATUM_MC);
      blitWidgetNoTx(153 - 110, 538, 220, 128);
      lastLapTimeCs = lapStep;
      lastDeltaCs   = dStep;
    }

    int brkInt  = (int)(telem.brakePct + 0.5f);
    int brkPeak = (int)(telem.brakePeakPct + 0.5f);
    int thrInt  = (int)(telem.throttlePct + 0.5f);
    if (abs(brkInt - lastBrkInt) >= 2 || abs(brkPeak - lastBrkPeakInt) >= 2) {
      sprFrame.fillRect(932, 148, 144, 484, COL_CARD_TOP);
      drawVerticalBar(sprFrame, 944, 178, 120, 448, telem.brakePct, telem.brakePeakPct, COL_RED_BRIGHT, "BRAKE");
      pushSubCanvas(sprFrame, 932, 148, 144, 484, 932, 148);
      lastBrkInt     = brkInt;
      lastBrkPeakInt = brkPeak;
    }
    if (abs(thrInt - lastThrInt) >= 2) {
      sprFrame.fillRect(1092, 148, 144, 484, COL_CARD_TOP);
      drawVerticalBar(sprFrame, 1104, 178, 120, 448, telem.throttlePct, 0.0f, COL_GREEN, "THROTTLE");
      pushSubCanvas(sprFrame, 1092, 148, 144, 484, 1092, 148);
      lastThrInt = thrInt;
    }
    return;
  }

  // P4: ROAD 部分更新
  if (abs(telem.rpm - lastRpmInt) >= 30) {
    const int tx = 24, ty = 120, tw = SCR_W - 48, th = 88;
    bool colorFlipped = (lastRoadTachoRpm < 0) ||
                        ((lastRoadTachoRpm >= shiftLimitRpm) != (telem.rpm >= shiftLimitRpm));
    if (colorFlipped) {
      drawRoadWhiteTachoBar(sprFrame, tx, ty, tw, th, telem.rpm, false);
      pushSubCanvas(sprFrame, tx, ty, tw, th, tx, ty);
    } else {
      int oldW = (int)(clampf((float)lastRoadTachoRpm / 9000.0f, 0.0f, 1.0f) * tw);
      int newW = (int)(clampf((float)telem.rpm        / 9000.0f, 0.0f, 1.0f) * tw);
      int x0   = clampi(tx + min(oldW, newW) - 4, tx, tx + tw);
      int x1   = clampi(tx + max(oldW, newW) + 4, tx, tx + tw);
      int uw   = x1 - x0;
      if (uw > 0) {
        sprFrame.setClipRect(x0, ty, uw, th);
        drawRoadWhiteTachoBar(sprFrame, tx, ty, tw, th, telem.rpm, false);
        sprFrame.clearClipRect();
        pushSubCanvas(sprFrame, x0, ty, uw, th, x0, ty);
      }
    }
    lastRoadTachoRpm = telem.rpm;

    sprWidget.fillRect(0, 0, 232, 72, COL_ROAD_BG);
    snprintf(buf, sizeof(buf), "%d", telem.rpm);
    drawFittedItalicText(sprWidget, buf, 228, 38, 68.0f, 224, COL_WHITE, DATUM_MR);
    blitWidgetNoTx(866, 386, 232, 72);
    lastRpmInt = telem.rpm;
  }

  int spdInt = (int)(telem.speedKmh + 0.5f);
  if (spdInt != lastSpeedInt) {
    sprWidget.fillRect(0, 0, 252, 92, COL_ROAD_BG);
    sprWidget.setClipRect(0, 0, 252, 92);
    snprintf(buf, sizeof(buf), "%d", spdInt);
    drawFittedItalicText(sprWidget, buf, 246, 52, 80.0f, 244, COL_WHITE, DATUM_MR, 0, "888");
    sprWidget.clearClipRect();
    blitWidgetNoTx(848, 246, 252, 92);
    lastSpeedInt = spdInt;
  }

  if (telem.gear != lastGearInt) {
    sprWidget.fillRect(0, 0, ROAD_GEAR_BOX_W, ROAD_GEAR_BOX_H, COL_ROAD_BG);
    drawRoadGiantGear(sprWidget,
                      ROAD_GEAR_CX - ROAD_GEAR_BOX_X,
                      ROAD_GEAR_CY - ROAD_GEAR_BOX_Y,
                      telem.gear);
    blitWidgetNoTx(ROAD_GEAR_BOX_X, ROAD_GEAR_BOX_Y, ROAD_GEAR_BOX_W, ROAD_GEAR_BOX_H);
    lastGearInt = telem.gear;
  }

  if (telem.lightBits != lastLightBits) {
    sprWidget.fillRect(0, 0, 200, 220, COL_ROAD_BG);
    drawTurnArrowIcon(sprWidget, 46,  36, false, (telem.lightBits & LBIT_TURN_L)  != 0);
    drawLowBeamIcon(sprWidget,   46,  114, (telem.lightBits & LBIT_LOW_SML) != 0, COL_ROAD_BG);
    drawParkBrakeIcon(sprWidget, 152, 114, (telem.lightBits & LBIT_PARKBK)  != 0);
    drawHighBeamIcon(sprWidget,  46,  190, (telem.lightBits & LBIT_HIGH)    != 0, COL_ROAD_BG);
    blitWidgetNoTx(46, 220, 200, 220);

    sprWidget.fillRect(0, 0, 80, 60, COL_ROAD_BG);
    drawTurnArrowIcon(sprWidget, 40, 30, true, (telem.lightBits & LBIT_TURN_R) != 0);
    blitWidgetNoTx(1148, 226, 80, 60);
    lastLightBits = telem.lightBits;
  }

  int thrInt = (int)(telem.throttlePct + 0.5f);
  int brkInt = (int)(telem.brakePct + 0.5f);
  bool thrChanged = (abs(thrInt - lastThrInt) >= 2);
  bool brkChanged = (abs(brkInt - lastBrkInt) >= 2);
  if (thrChanged) {
    sprWidget.fillRect(0, 0, 120, 54, COL_ROAD_BG);
    snprintf(buf, sizeof(buf), "%d", thrInt);
    drawFittedItalicText(sprWidget, buf, 60, 28, 44.0f, 116, COL_WHITE, DATUM_MC);
    blitWidgetNoTx(276, 266, 120, 54);
    lastThrInt = thrInt;
  }
  if (brkChanged) {
    sprWidget.fillRect(0, 0, 120, 54, COL_ROAD_BG);
    snprintf(buf, sizeof(buf), "%d", brkInt);
    drawFittedItalicText(sprWidget, buf, 60, 28, 44.0f, 116, COL_WHITE, DATUM_MC);
    blitWidgetNoTx(276, 382, 120, 54);
    lastBrkInt = brkInt;
  }

  int wInt = (int)(telem.waterTempC + 0.5f);
  if (wInt != lastWaterInt) {
    sprWidget.fillRect(0, 0, 160, 76, COL_ROAD_BG);
    snprintf(buf, sizeof(buf), "%d", wInt);
    drawFittedItalicText(sprWidget, buf, 80, 38, 68.0f, 152,
                         getWaterColor(telem.waterTempC, true) == COL_RED_BRIGHT ? COL_RED_BRIGHT : COL_WHITE, DATUM_MC);
    blitWidgetNoTx(140, 544, 160, 76);
    lastWaterInt = wInt;
  }

  int fInt = (int)(telem.fuelPct + 0.5f);
  bool fuelChanged = (fInt != lastFuelInt);
  if (fuelChanged) {
    sprWidget.fillRect(0, 0, 160, 76, COL_ROAD_BG);
    snprintf(buf, sizeof(buf), "%d", fInt);
    drawFittedItalicText(sprWidget, buf, 80, 38, 68.0f, 152,
                         getFuelColor(telem.fuelPct, true) == COL_AMBER ? COL_AMBER : COL_WHITE, DATUM_MC);
    blitWidgetNoTx(895, 544, 160, 76);
    lastFuelInt = fInt;
  }

  if (thrChanged || brkChanged) {
    const int barX = 360, barW = 460, midRel = barW / 2;
    sprWidget.fillRect(0, 0, barW, 28, COL_ROAD_FTR);
    sprWidget.fillRect(0, 2, barW, 24, COL_ROAD_BG);
    int brkW = (int)(clampf(telem.brakePct, 0.0f, 100.0f) * 0.01f * (barW / 2 - 4));
    int accW = (int)(clampf(telem.throttlePct, 0.0f, 100.0f) * 0.01f * (barW / 2 - 4));
    if (brkW > 0) sprWidget.fillRect(midRel - 2 - brkW, 4, brkW, 20, COL_RED_BRIGHT);
    if (accW > 0) sprWidget.fillRect(midRel + 2, 4, accW, 20, COL_GREEN);
    sprWidget.drawFastVLine(midRel, 0, 28, COL_WHITE);
    blitWidgetNoTx(barX, ROAD_FTR_Y + 34, barW, 28);
  }

  int b10  = (int)(telem.battVolt * 10.0f + 0.5f);
  int aInt = (int)roundf(telem.ambientTempC);
  if (fuelChanged || b10 != lastBattTenth || aInt != lastAmbInt) {
    drawRoadFooterBar(sprFrame, ROAD_FTR_Y, false);
    if (fuelChanged) {
      pushSubCanvas(sprFrame, 0, ROAD_FTR_Y, 310, SCR_H - ROAD_FTR_Y, 0, ROAD_FTR_Y);
    }
    if (b10 != lastBattTenth) {
      pushSubCanvas(sprFrame, 880, ROAD_FTR_Y + 30, 180, 40, 880, ROAD_FTR_Y + 30);
      lastBattTenth = b10;
    }
    if (aInt != lastAmbInt) {
      pushSubCanvas(sprFrame, 1090, ROAD_FTR_Y + 30, 160, 40, 1090, ROAD_FTR_Y + 30);
      lastAmbInt = aInt;
    }
  }
}

// =========================================================================
// タッチ操作（上部ワイド判定・セッションタイマー開始/一時停止/長押しリセット・スワイプ）
// =========================================================================
static void applyShiftCycle() {
  shiftLimitRpm += 200;
  if (shiftLimitRpm > 8600) shiftLimitRpm = 5000;
  playToneUp();
  updateHeaderBtnImmediate(true, false, false);
  scheduleNvsSave();
}

static void applyBrtNext() {
  brtIdx = (brtIdx + 1) % BRT_COUNT;
  bool wantNight = (brtIdx == 0);
  bool paletteChanged = (wantNight != isNightPalette);
  if (paletteChanged) {
    applyColorPalette(wantNight);
    for (int i = 0; i < NUM_PAGES; i++) pageCacheDirty[i] = true;
  }
  M5.Display.setBrightness(BRT_PWM[brtIdx]);
  playToneTap();
  if (paletteChanged) {
    renderFullFrame();
  } else {
    updateHeaderBtnImmediate(false, true, false);
  }
  scheduleNvsSave();
}

static void applyModeToggle() {
  demoMode = !demoMode;
  resetFuelMedianFilter(millis());
  if (!demoMode) {
    // CANモード切替時：次回SD診断ログを新規120秒記録できるよう準備＆燃料即スナップ
    canLogSecWritten = 0;
    canLogHeaderDone = false;
    portENTER_CRITICAL(&canMux);
    canLive.fuelSnapped = false;
    portEXIT_CRITICAL(&canMux);
  } else {
    telem.fuelRawPct = 72.0f;
    telem.fuelPct    = 72.0f;
  }
  playToneMode();
  updateHeaderBtnImmediate(false, false, true);
  updateLampImmediate();
}

static void cycleDemoLampState() {
  if (demoMode && !bleConnected) {
    demoLampStep = (demoLampStep + 1) % 4;
    playToneTap();
    updateLampImmediate();
  }
}

static void handleTap(int x, int y, uint32_t holdMs) {
  if (y <= 98) {
    for (int i = 0; i < 4; i++) {
      int tx0 = HDR_TAB_X0 + i * (HDR_TAB_W + HDR_TAB_SP) - 3;
      int tx1 = tx0 + HDR_TAB_W + 6;
      if (x >= tx0 && x <= tx1) {
        switchPage(i);
        return;
      }
    }
    if (x >= HDR_SHF_X - 4 && x <= HDR_SHF_X + HDR_SHF_W + 4) { applyShiftCycle();    return; }
    if (x >= HDR_BRT_X - 4 && x <= HDR_BRT_X + HDR_BRT_W + 4) { applyBrtNext();       return; }
    if (x >= HDR_LMP_X - 4 && x <= HDR_LMP_X + HDR_LMP_W + 4) { cycleDemoLampState(); return; }
    if (x >= HDR_MOD_X - 4 && x <= SCR_W)                     { applyModeToggle();    return; }
    return;
  }

  if (currentPage == 0 || currentPage == 1) {
    bool isPlus = (currentPage == 1);
    int topY, r1Y, r1H, r2Y, r2H, r3Y, r3H;
    getP12RowMetrics(isPlus, topY, r1Y, r1H, r2Y, r2H, r3Y, r3H);

    if (x >= 960 && x <= 1270 && y >= topY && y <= topY + 56) {
      circuitIdx = (circuitIdx + 1) % 4;
      playToneTap();
      renderFullFrame();
      scheduleNvsSave();
      return;
    }

    if (x >= 208 && x <= 410 && y >= r3Y && y <= r3Y + r3H) {
      // 右上プリセットバッジ領域をタップ：10分 -> 15分 -> 20分 -> 30分 切替
      if (x >= 324 && y <= r3Y + 46) {
        sessionPresetIdx    = (sessionPresetIdx + 1) % 4;
        sessionTimerRunning = false;
        telem.sessionSec    = (float)(SESSION_PRESET_MIN[sessionPresetIdx] * 60);
        playToneTap();
        scheduleNvsSave();
      } else if (holdMs >= 700) {
        // 長押し：選択中プリセット時間へリセット＆停止
        sessionTimerRunning = false;
        telem.sessionSec    = (float)(SESSION_PRESET_MIN[sessionPresetIdx] * 60);
        playToneDown();
      } else {
        // 短押し：カウントダウン開始 / 一時停止（00:00終了後は自動リセットして即開始）
        if (getSessionDisplaySec() <= 0) {
          telem.sessionSec    = (float)(SESSION_PRESET_MIN[sessionPresetIdx] * 60);
          sessionTimerRunning = true;
          playToneUp();
        } else {
          sessionTimerRunning = !sessionTimerRunning;
          if (sessionTimerRunning) playToneUp(); else playToneTap();
        }
      }
      updateSessionTimerCardImmediate();
      return;
    }
  }
}

static void pollTouch() {
  auto td = M5.Touch.getDetail();
  if (td.isPressed()) {
    if (!touchTracking) {
      touchTracking = true;
      touchStartX   = td.x;
      touchStartY   = td.y;
      touchLastX    = td.x;
      touchLastY    = td.y;
      touchStartMs  = millis();
    } else {
      touchLastX = td.x;
      touchLastY = td.y;
    }
  } else if (touchTracking) {
    touchTracking = false;
    int dx = touchLastX - touchStartX;
    int dy = touchLastY - touchStartY;
    uint32_t holdMs = millis() - touchStartMs;

    if (abs(dx) >= 65 && abs(dx) > abs(dy) * 1.4f && touchStartY > 96) {
      if (dx < 0) switchPage(currentPage + 1);
      else        switchPage(currentPage - 1);
    } else if (abs(dx) < 55 && abs(dy) < 55) {
      handleTap(touchStartX, touchStartY, holdMs);
    }
  }
}

// =========================================================================
// CAN通信（TWAI 1Mbps Normal Mode ACK応答・Core 0 専用受信タスク・SC正式配置）
// =========================================================================
static inline int16_t readI16LE(const uint8_t* d) {
  return (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
}
static inline uint16_t readU16LE(const uint8_t* d) {
  return (uint16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
}
static inline bool isAimValidWord(uint16_t w) {
  return (w != AIM_NA_WORD);
}

// Core 0 専用タスク：画面描画の影響を一切受けず 1Mbps CAN を全フレーム取りこぼしゼロ受信
static void canRxTask(void* param) {
  (void)param;
  uint32_t alerts = 0;
  twai_message_t msg;

  for (;;) {
    if (twai_read_alerts(&alerts, 0) == ESP_OK) {
      if (alerts & TWAI_ALERT_BUS_OFF) {
        portENTER_CRITICAL(&canMux);
        canLive.busOffCount++;
        portEXIT_CRITICAL(&canMux);
        twai_initiate_recovery();
      }
      if (alerts & TWAI_ALERT_BUS_RECOVERED) {
        twai_start();
      }
      if (alerts & TWAI_ALERT_RX_QUEUE_FULL) {
        portENTER_CRITICAL(&canMux);
        canLive.rxFullCount++;
        portEXIT_CRITICAL(&canMux);
      }
    }

    if (twai_receive(&msg, pdMS_TO_TICKS(10)) != ESP_OK) continue;

    int burst = 0;
    do {
      burst++;
      if (!msg.rtr) {
        uint32_t nowMs = millis();
        const uint8_t* d = msg.data;
        uint8_t dlc = (msg.data_length_code <= 8) ? msg.data_length_code : 8;

        portENTER_CRITICAL(&canMux);
        canLive.rxCount++;
        canLive.lastRxMs = nowMs;

        // 全IDスニファ記録（未知ID・実測Hz・生バイト解析用）
        int slot = -1;
        for (int i = 0; i < MAX_CAN_TRACK_IDS; i++) {
          if (canSnaps[i].used && canSnaps[i].id == msg.identifier) { slot = i; break; }
          if (!canSnaps[i].used && slot < 0) slot = i;
        }
        if (slot >= 0) {
          canSnaps[slot].used     = true;
          canSnaps[slot].id       = msg.identifier;
          canSnaps[slot].dlc      = dlc;
          canSnaps[slot].totalCnt++;
          canSnaps[slot].lastMs   = nowMs;
          memcpy(canSnaps[slot].data, d, dlc);
        }

        // 実機検証済み AiM SmartyCam ストリーム（0x420〜0x424, 50Hz）
        if (dlc >= 8) {
          uint16_t w0 = readU16LE(&d[0]);
          uint16_t w1 = readU16LE(&d[2]);
          uint16_t w2 = readU16LE(&d[4]);
          uint16_t w3 = readU16LE(&d[6]);

          switch (msg.identifier) {
            case 0x420: { // CC01:RPM, CC02:Speed, CC03:Gear, CC04:WaterTemp(x10)
              canLive.has0x420 = true;
              canLive.rx420Count++;
              if (isAimValidWord(w0)) canLive.rpm        = clampi((int)w0, 0, 12000);
              if (isAimValidWord(w1)) canLive.speedKmh   = clampf(w1 * 0.1f, 0.0f, 350.0f);
              if (isAimValidWord(w2)) {
                int rawGear = (int)((int16_t)w2) / SC2_GEAR_DIV;
                if (rawGear < 0 || rawGear == 7) canLive.gear = 7;
                else canLive.gear = clampi(rawGear, 0, 6);
              }
              if (isAimValidWord(w3)) canLive.waterTempC = clampf(((int16_t)w3) * 0.1f, -40.0f, 180.0f);
              break;
            }
            case 0x421: { // CC05..CC08: HeadTemp / EGT(LAP) / OilTemp / OilPress
              break;
            }
            case 0x422: { // CC09:BrakePress(->LIGHT_BITS x100), CC10:Throttle(ECU PPS), CC11:BrakePos(ECU BRK P), CC12:Clutch
              canLive.has0x422 = true;
#if SC2_LIGHT_ON_0x422_CC09
              if (isAimValidWord(w0)) {
                // CC09(BrakePress)は常に x100 送信（例: 右=100, 左=200, ハザード=300, サイドB=1600）
                uint16_t lb = (w0 >= 50) ? ((w0 + 50) / 100) : w0;
#if SC2_SWAP_TURN_LR
                uint16_t sw = lb & ~0x03u;
                if (lb & 0x01u) sw |= LBIT_TURN_R;
                if (lb & 0x02u) sw |= LBIT_TURN_L;
                lb = sw;
#endif
                canLive.lightBits = lb & 0x1Fu;
              }
#else
              if (isAimValidWord(w0)) {
                int16_t rawBp = (int16_t)w0;
                float bp = (rawBp <= 0) ? 0.0f : ((rawBp > 150) ? (rawBp * 0.1f) : (float)rawBp);
                canLive.brakePct = clampf(bp, 0.0f, 100.0f);
              }
#endif
              if (isAimValidWord(w1)) {
                int16_t rawThr = (int16_t)w1;
                float thr = (rawThr <= 0) ? 0.0f : ((rawThr > 100) ? (rawThr * 0.1f) : (float)rawThr);
                canLive.throttlePct = clampf(thr, 0.0f, 100.0f);
              }
#if SC2_LIGHT_ON_0x422_CC09
              if (isAimValidWord(w2)) {
                // ECU BRK P(bar) を CC11 へ割当：離した際の -1bar(0xFFFF) 負圧ドリフトを 0% に丸める
                int16_t rawBrk = (int16_t)w2;
                float brk = (rawBrk <= 0) ? 0.0f : ((rawBrk > 150) ? (rawBrk * 0.1f) : (float)rawBrk);
                canLive.brakePct = clampf(brk, 0.0f, 100.0f);
              }
#endif
              break;
            }
            case 0x423: { // CC13:Steer(x10), CC14:Lambda(->ECU AMB T x100), CC15:LatG(x100), CC16:LonG(x100)
              canLive.has0x423 = true;
              if (isAimValidWord(w0)) {
                // AiM SmartyCam CAN の Steering (0x423 W0) は 1 deg/LSB の符号あり整数
                float stVal = ((int16_t)w0) * CAN_STEER_SCALE;
#if CAN_INVERT_STEER
                stVal = -stVal;
#endif
                canLive.steerDeg = clampf(stVal, -720.0f, 720.0f);
              }

              if (isAimValidWord(w1)) {
                canLive.ambientTempC = clampf(((int16_t)w1) * 0.01f, -40.0f, 80.0f);
              }
              if (isAimValidWord(w2)) {
                int16_t rawGx = (int16_t)w2;
                float gx = (abs(rawGx) > 400) ? (rawGx * 0.001f) : (rawGx * 0.01f);
#if CAN_INVERT_LAT_G
                gx = -gx;
#endif
                canLive.latG = clampf(gx, -3.0f, 3.0f);
              }
              if (isAimValidWord(w3)) {
                int16_t rawGy = (int16_t)w3;
                float gy = (abs(rawGy) > 400) ? (rawGy * 0.001f) : (rawGy * 0.01f);
#if CAN_INVERT_LON_G
                gy = -gy;
#endif
                canLive.lonG = clampf(gy, -3.0f, 3.0f);
              }
              break;
            }
            case 0x424: { // CC17(W0):FuelLevel(%), CC18(W1):Battery/ExtVoltage(x10), CC19(W2):VertG, CC20(W3):HR
              canLive.has0x424 = true;
              if (isAimValidWord(w0)) {
                float fl = (w0 > 100) ? (w0 * 0.1f) : (float)w0;
                canLive.fuelRawPct = clampf(fl, 0.0f, 100.0f);
                canLive.hasFuel    = true;
              }
              if (isAimValidWord(w1)) {
                float bv = (w1 > 300) ? (w1 * 0.01f) : (w1 * 0.1f);
                if (bv >= 2.5f && bv <= 18.0f) {
                  canLive.battVolt = bv;
                  canLive.hasBatt  = true;
                }
              }
              break;
            }
            default:
              break;
          }
        }
        portEXIT_CRITICAL(&canMux);
      }
    } while (burst < 64 && twai_receive(&msg, 0) == ESP_OK);
  }
}

static void initCanBus() {
#if CAN_USE_NORMAL_MODE
  twai_mode_t mode = TWAI_MODE_NORMAL;
  const char* modeStr = "NORMAL (ACK ON, RX-only)";
#else
  twai_mode_t mode = TWAI_MODE_LISTEN_ONLY;
  const char* modeStr = "LISTEN-ONLY (No ACK)";
#endif

  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, mode);
  g_config.rx_queue_len = 128;
  g_config.tx_queue_len = 4;
  twai_timing_config_t  t_config = TWAI_TIMING_CONFIG_1MBITS();
  twai_filter_config_t  f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) {
    if (twai_start() == ESP_OK) {
      twai_reconfigure_alerts(TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED |
                              TWAI_ALERT_ERR_PASS | TWAI_ALERT_RX_QUEUE_FULL, nullptr);
      canStarted = true;
      xTaskCreatePinnedToCore(canRxTask, "canRxTask", 4096, nullptr, 3, &canTaskHandle, 0);
      Serial.printf("[CAN] TWAI 1Mbps %s started on Core 0 (TX=53, RX=54)\n", modeStr);
      return;
    }
  }
  Serial.println("[CAN] TWAI init failed");
}

static void appendCanLogToSd(uint32_t nowMs) {
  if (!sdFs || canLogSecWritten >= CAN_LOG_MAX_SEC) return;

  CanIdSnap snaps[MAX_CAN_TRACK_IDS];
  CanLiveState live;
  portENTER_CRITICAL(&canMux);
  memcpy(snaps, canSnaps, sizeof(snaps));
  live = canLive;
  portEXIT_CRITICAL(&canMux);

  twai_status_info_t st = {};
  if (canStarted) twai_get_status_info(&st);

  if (!canLogHeaderDone) {
    if (sdFs->exists(CAN_LOG_PATH)) {
      File chk = sdFs->open(CAN_LOG_PATH, FILE_READ);
      if (chk) {
        size_t sz = chk.size();
        chk.close();
        if (sz > CAN_LOG_MAX_SZ) sdFs->remove(CAN_LOG_PATH);
      }
    }
  }

  File f = sdFs->open(CAN_LOG_PATH, FILE_APPEND);
  if (!f) return;

  if (!canLogHeaderDone) {
    canLogHeaderDone = true;
    f.printf("\n=== 38RACING CAN DIAG SESSION Rev6.7 (ms=%lu, mode=%s, demo=%d) ===\n",
             (unsigned long)nowMs,
             CAN_USE_NORMAL_MODE ? "NORMAL_ACK" : "LISTEN_ONLY",
             demoMode ? 1 : 0);
  }

  f.printf("[t=%lus] totalRx=%lu hz=%u scHz=%u state=%d rxErr=%lu busErr=%lu missed=%lu ovr=%lu busOff=%lu\n",
           (unsigned long)(nowMs / 1000), (unsigned long)live.rxCount,
           (unsigned)canTotalHz, (unsigned)can420Hz,
           (int)st.state, (unsigned long)st.rx_error_counter, (unsigned long)st.bus_error_count,
           (unsigned long)st.rx_missed_count, (unsigned long)st.rx_overrun_count,
           (unsigned long)live.busOffCount);

  for (int i = 0; i < MAX_CAN_TRACK_IDS; i++) {
    const auto& s = snaps[i];
    if (!s.used) continue;
    uint16_t u0 = readU16LE(&s.data[0]), u1 = readU16LE(&s.data[2]);
    uint16_t u2 = readU16LE(&s.data[4]), u3 = readU16LE(&s.data[6]);
    int16_t  i0 = readI16LE(&s.data[0]), i1 = readI16LE(&s.data[2]);
    int16_t  i2 = readI16LE(&s.data[4]), i3 = readI16LE(&s.data[6]);
    f.printf("  ID=0x%03lX (%2uHz,n=%lu) HEX=[%02X %02X %02X %02X %02X %02X %02X %02X] U16=[%u,%u,%u,%u] I16=[%d,%d,%d,%d]\n",
             (unsigned long)s.id, (unsigned)s.hz, (unsigned long)s.totalCnt,
             s.data[0], s.data[1], s.data[2], s.data[3],
             s.data[4], s.data[5], s.data[6], s.data[7],
             u0, u1, u2, u3, i0, i1, i2, i3);
  }
  f.printf("  DECODED: RPM=%d SPD=%.1f GEAR=%s(%d) WTR=%.1f THR=%.1f BRK=%.1f STR=%.1f AMB=%.1f GX=%.2f GY=%.2f BV=%.2f FL=%.1f LB=0x%02X\n",
           live.rpm, live.speedKmh, gearToStr(live.gear), live.gear, live.waterTempC,
           live.throttlePct, live.brakePct, live.steerDeg, live.ambientTempC,
           live.latG, live.lonG, live.battVolt, live.fuelRawPct, live.lightBits);
  f.close();
  canLogSecWritten++;
}

static void dumpCanDiagnosticToSerial() {
  CanIdSnap snapsCopy[MAX_CAN_TRACK_IDS];
  CanLiveState liveCopy;
  portENTER_CRITICAL(&canMux);
  memcpy(snapsCopy, canSnaps, sizeof(snapsCopy));
  liveCopy = canLive;
  portEXIT_CRITICAL(&canMux);

  twai_status_info_t st = {};
  if (canStarted) twai_get_status_info(&st);

  Serial.printf("[CAN DIAG] rx=%lu (tot=%uHz sc=%uHz) state=%d rxErr=%lu busErr=%lu missed=%lu ovr=%lu busOff=%lu sdLog=%lu/%lu\n",
                (unsigned long)liveCopy.rxCount, (unsigned)canTotalHz, (unsigned)can420Hz, (int)st.state,
                (unsigned long)st.rx_error_counter, (unsigned long)st.bus_error_count,
                (unsigned long)st.rx_missed_count, (unsigned long)st.rx_overrun_count,
                (unsigned long)liveCopy.busOffCount,
                (unsigned long)canLogSecWritten, (unsigned long)CAN_LOG_MAX_SEC);
  for (int i = 0; i < MAX_CAN_TRACK_IDS; i++) {
    const auto& s = snapsCopy[i];
    if (!s.used) continue;
    Serial.printf("  0x%03lX (%2uHz) [%02X %02X %02X %02X %02X %02X %02X %02X] U16=[%u,%u,%u,%u]\n",
                  (unsigned long)s.id, (unsigned)s.hz,
                  s.data[0], s.data[1], s.data[2], s.data[3],
                  s.data[4], s.data[5], s.data[6], s.data[7],
                  readU16LE(&s.data[0]), readU16LE(&s.data[2]),
                  readU16LE(&s.data[4]), readU16LE(&s.data[6]));
  }
}

static void pollCanBus(uint32_t nowMs) {
  CanLiveState liveCopy;
  portENTER_CRITICAL(&canMux);
  liveCopy = canLive;
  portEXIT_CRITICAL(&canMux);

  telem.canRxCount = liveCopy.rxCount;
  telem.lastCanMs  = liveCopy.lastRxMs;

  bool aliveNow = (liveCopy.rxCount > 0 && (nowMs - liveCopy.lastRxMs <= 1500));
  if (aliveNow != telem.canAlive) {
    telem.canAlive = aliveNow;
    if (!aliveNow) {
      canTotalHz = 0;
      can420Hz   = 0;
    }
    if (!demoMode) updateHeaderBtnImmediate(false, false, true);
  }

  // !demoMode 時に Core 0 が受信した最新テレメトリを反映
  if (!demoMode && aliveNow) {
    if (liveCopy.has0x420) {
      telem.rpm        = liveCopy.rpm;
      telem.speedKmh   = liveCopy.speedKmh;
      telem.gear       = liveCopy.gear;
      telem.waterTempC = liveCopy.waterTempC;
    }
    if (liveCopy.has0x422) {
      telem.lightBits   = liveCopy.lightBits;
      telem.throttlePct = liveCopy.throttlePct;
      telem.brakePct    = liveCopy.brakePct;
    }
    if (liveCopy.has0x423) {
      telem.steerDeg     = liveCopy.steerDeg;
      telem.ambientTempC = liveCopy.ambientTempC;
      telem.latG         = liveCopy.latG;
      telem.lonG         = liveCopy.lonG;
    }
    if (liveCopy.has0x424) {
      if (liveCopy.hasBatt) telem.battVolt = liveCopy.battVolt;
      if (liveCopy.hasFuel) {
        canHasFuelData   = true;
        telem.fuelRawPct = liveCopy.fuelRawPct;
        if (!liveCopy.fuelSnapped) {
          // CAN受信開始直後の初回値だけ即時表示し、以降は5秒ごとの中央値で更新
          telem.fuelPct = liveCopy.fuelRawPct;
          resetFuelMedianFilter(nowMs);
          fuelMedBuf[fuelMedCount++] = liveCopy.fuelRawPct;
          portENTER_CRITICAL(&canMux);
          canLive.fuelSnapped = true;
          portEXIT_CRITICAL(&canMux);
        }
      }
    }
  }

  // 1秒ごとの実測Hz集計・ヘッダー更新・シリアル出力・SD自動ログ保存
  if (nowMs - lastCanDumpMs >= 1000) {
    lastCanDumpMs = nowMs;

    uint32_t deltaRx    = liveCopy.rxCount    - canLastSecRx;
    uint32_t delta420Rx = liveCopy.rx420Count - canLastSec420Rx;
    canLastSecRx    = liveCopy.rxCount;
    canLastSec420Rx = liveCopy.rx420Count;
    canTotalHz      = (deltaRx    > 9999) ? 9999 : (uint16_t)deltaRx;
    can420Hz        = (delta420Rx > 9999) ? 9999 : (uint16_t)delta420Rx;

    portENTER_CRITICAL(&canMux);
    for (int i = 0; i < MAX_CAN_TRACK_IDS; i++) {
      if (canSnaps[i].used) {
        uint32_t dCnt = canSnaps[i].totalCnt - canSnaps[i].prevSecCnt;
        canSnaps[i].prevSecCnt = canSnaps[i].totalCnt;
        canSnaps[i].hz = (dCnt > 9999) ? 9999 : (uint16_t)dCnt;
      }
    }
    portEXIT_CRITICAL(&canMux);

    uint16_t showHz = (can420Hz > 0) ? can420Hz : canTotalHz;
    if (!demoMode && telem.canAlive && showHz != lastShownCanHz && !revFlashOn) {
      updateHeaderBtnImmediate(false, false, true);
    }

    if (aliveNow && !demoMode) {
      // MODE:CAN に切り替えてから 120 秒間、SD /can_log.txt に自動記録
      if (sdFs && canLogSecWritten < CAN_LOG_MAX_SEC) {
        appendCanLogToSd(nowMs);
      }

      twai_status_info_t st = {};
      if (canStarted) twai_get_status_info(&st);
      Serial.printf("[CAN] %uHz rx=%lu err=%lu/%lu miss=%lu | RPM=%d SPD=%.1f G=%s W=%.1f THR=%.0f BRK=%.0f STR=%.1f AMB=%.1f BV=%.1f FL=%.0f LB=0x%02X\n",
                    (unsigned)can420Hz, (unsigned long)liveCopy.rxCount,
                    (unsigned long)st.rx_error_counter, (unsigned long)st.bus_error_count,
                    (unsigned long)st.rx_missed_count,
                    telem.rpm, telem.speedKmh, gearToStr(telem.gear), telem.waterTempC,
                    telem.throttlePct, telem.brakePct, telem.steerDeg, telem.ambientTempC,
                    telem.battVolt, telem.fuelPct, telem.lightBits);
    }
  }
}

// =========================================================================
// DEMO シミュレーション ＆ CAN/DEMO 共通派生データ更新
// =========================================================================
static void updateDemoSim(float dt, uint32_t nowMs) {
  float t = nowMs * 0.001f;
  float phase = fmodf(t * 0.22f, 1.0f);

  if (phase < 0.72f) {
    float p = phase / 0.72f;
    telem.gear        = clampi(1 + (int)(p * 5.0f), 1, 5);
    float sub         = fmodf(p * 5.0f, 1.0f);
    telem.rpm         = 3400 + (int)(sub * 4100.0f);
    telem.speedKmh    = 35.0f + p * 145.0f;
    telem.throttlePct = 88.0f + 12.0f * sinf(t * 2.5f);
    telem.brakePct    = 0.0f;
    telem.lonG        = 0.42f;
  } else {
    float p = (phase - 0.72f) / 0.28f;
    telem.gear        = clampi(5 - (int)(p * 3.0f), 2, 5);
    telem.rpm         = 6600 - (int)(p * 2600.0f);
    telem.speedKmh    = 180.0f - p * 120.0f;
    telem.throttlePct = 0.0f;
    telem.brakePct    = 85.0f * sinf(p * 3.14159f);
    telem.lonG        = -0.95f * sinf(p * 3.14159f);
  }

  telem.steerDeg   = 115.0f * sinf(t * 1.15f);
  telem.latG       = 1.05f * sinf(t * 1.15f);
  telem.waterTempC = 86.0f + 3.0f * sinf(t * 0.15f);
  telem.fuelRawPct = 72.0f;
  telem.lapTimeSec += dt;
  if (telem.lapTimeSec >= 74.2f) {
    telem.lastLapSec = telem.lapTimeSec;
    if (telem.lapTimeSec < telem.bestLapSec) telem.bestLapSec = telem.lapTimeSec;
    telem.lapTimeSec = 0.0f;
    telem.lapCount++;
  }
  telem.deltaSec = -0.35f * sinf(t * 0.4f);

  uint16_t demoL = LBIT_LOW_SML;
  int blink = ((nowMs / 450) % 2);
  if (blink && sinf(t * 0.5f) > 0.3f)  demoL |= LBIT_TURN_L;
  if (blink && sinf(t * 0.5f) < -0.3f) demoL |= LBIT_TURN_R;
  telem.lightBits = demoL;
}

static void updateDerivedTelemetry(float dt, uint32_t nowMs) {
  if (sessionTimerRunning) {
    telem.sessionSec -= dt;
    if (telem.sessionSec <= 0.0f) {
      telem.sessionSec    = 0.0f;
      sessionTimerRunning = false;
      M5.Speaker.tone(2200, 220);
    }
  }
  float distDeltaM = (telem.speedKmh / 3.6f) * dt;
  telem.lapDistM  += distDeltaM;
  if (telem.lapDistM > 2436.0f) telem.lapDistM -= 2436.0f;
  telem.tripKm    += distDeltaM * 0.001f;

  if (telem.brakePct >= telem.brakePeakPct) {
    telem.brakePeakPct = telem.brakePct;
    telem.brakePeakMs  = nowMs;
  } else if (nowMs - telem.brakePeakMs > 1500) {
    telem.brakePeakPct = fmaxf(telem.brakePct, telem.brakePeakPct - 60.0f * dt);
  }

  // 燃料残量：5秒間（100msおきに最大50サンプル）の中央値（メディアン）を算出し、5秒ごとに更新
  bool fuelSourceValid = demoMode || (telem.canAlive && canHasFuelData);
  if (fuelSourceValid) {
    if (fuelMedWindowMs == 0) {
      resetFuelMedianFilter(nowMs);
    }
    if (fuelMedCount == 0 || (nowMs - fuelMedLastSampMs >= FUEL_MED_SAMPLE_MS)) {
      fuelMedLastSampMs = nowMs;
      if (fuelMedCount < FUEL_MED_MAX_SAMPLES) {
        fuelMedBuf[fuelMedCount++] = telem.fuelRawPct;
      }
    }
    if (nowMs - fuelMedWindowMs >= FUEL_MED_WINDOW_MS) {
      if (fuelMedCount > 0) {
        telem.fuelPct = computeFuelMedian(fuelMedBuf, fuelMedCount);
      }
      fuelMedCount    = 0;
      fuelMedWindowMs = nowMs;
    }
  }

  if (nowMs - lastTrailMs >= 30) {
    lastTrailMs = nowMs;
    gTrail[gTrailHead] = { telem.latG, telem.lonG };
    gTrailHead = (gTrailHead + 1) % G_TRAIL_LEN;
  }
}

// =========================================================================
// BLE NUS 通信（25Hz JSON TX + 4段階ランプ S:<pc>,<rec> RX）
// =========================================================================
class BleServerCB : public BLEServerCallbacks {
  void onConnect(BLEServer* s) override {
    bleConnected = true;
    Serial.println("[BLE] Connected");
  }
  void onDisconnect(BLEServer* s) override {
    bleConnected = false;
    pcConnected  = false;
    recActive    = false;
    Serial.println("[BLE] Disconnected -> Advertising");
    BLEDevice::startAdvertising();
  }
};

class BleRxCB : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pChar) override {
    String val = pChar->getValue();
    for (size_t i = 0; i < val.length(); i++) {
      char ch = val[i];
      if (ch == '\n' || ch == '\r') {
        if (bleRxBuf.length() > 0) {
          if (bleRxBuf.startsWith("S:")) {
            int pc = 0, rec = 0;
            if (sscanf(bleRxBuf.c_str() + 2, "%d,%d", &pc, &rec) == 2) {
              pcConnected = (pc != 0);
              recActive   = (rec != 0);
            }
          }
          bleRxBuf = "";
        }
      } else if (bleRxBuf.length() < 64) {
        bleRxBuf += ch;
      }
    }
  }
};

static void initBleNus() {
  BLEDevice::init(BLE_DEV_NAME);
  BLEDevice::setMTU(247);
  pBleServer = BLEDevice::createServer();
  pBleServer->setCallbacks(new BleServerCB());

  BLEService* pSvc = pBleServer->createService(NUS_SVC_UUID);
  pBleTxChar = pSvc->createCharacteristic(NUS_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pBleTxChar->addDescriptor(new BLE2902());

  pBleRxChar = pSvc->createCharacteristic(NUS_RX_UUID,
                                          BLECharacteristic::PROPERTY_WRITE |
                                          BLECharacteristic::PROPERTY_WRITE_NR);
  pBleRxChar->setCallbacks(new BleRxCB());

  pSvc->start();
  BLEAdvertising* pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(NUS_SVC_UUID);
  pAdv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("[BLE] NUS Advertising started");
}

static void pollBleNus(uint32_t nowMs) {
  if (!bleConnected || !pBleTxChar) return;
  if (nowMs - lastBleTxMs < 40) return;
  lastBleTxMs = nowMs;

  // スマホ(incar_transmitter) & PC(pit_telemetry_hud) 統一規格:
  //   gx = 前後G (lonG), gy = 横G (latG), trk = PC CIRCUIT_DB.short 一致文字列
  //   CANモード時は未取得のダミーGPS/ラップを送らず、スマホ内蔵GPSのラップ計測を活かす
  char json[320];
  int len = 0;
  if (demoMode) {
    len = snprintf(json, sizeof(json),
      "{\"spd\":%.1f,\"rpm\":%d,\"gear\":%d,\"thr\":%.1f,\"brk\":%.1f,"
      "\"gx\":%.2f,\"gy\":%.2f,\"steer\":%.1f,\"wtemp\":%.1f,\"fuel\":%.1f,"
      "\"volts\":%.1f,\"amb\":%.1f,\"trk\":\"%s\","
      "\"lap\":%d,\"distM\":%.1f,\"lapTime\":%.2f,\"lastLap\":%.2f,"
      "\"lb\":%u,\"wb\":%u}\n",
      telem.speedKmh, telem.rpm, telem.gear, telem.throttlePct, telem.brakePct,
      telem.lonG, telem.latG, telem.steerDeg, telem.waterTempC, telem.fuelPct,
      telem.battVolt, telem.ambientTempC, CIRCUIT_BLE_CODES[circuitIdx],
      telem.lapCount, telem.lapDistM, telem.lapTimeSec, telem.lastLapSec,
      telem.lightBits, telem.warnBits);
  } else {
    len = snprintf(json, sizeof(json),
      "{\"spd\":%.1f,\"rpm\":%d,\"gear\":%d,\"thr\":%.1f,\"brk\":%.1f,"
      "\"gx\":%.2f,\"gy\":%.2f,\"steer\":%.1f,\"wtemp\":%.1f,\"fuel\":%.1f,"
      "\"volts\":%.1f,\"amb\":%.1f,\"trk\":\"%s\",\"lb\":%u,\"wb\":%u}\n",
      telem.speedKmh, telem.rpm, telem.gear, telem.throttlePct, telem.brakePct,
      telem.lonG, telem.latG, telem.steerDeg, telem.waterTempC, telem.fuelPct,
      telem.battVolt, telem.ambientTempC, CIRCUIT_BLE_CODES[circuitIdx],
      telem.lightBits, telem.warnBits);
  }

  const int CHUNK = 180;
  for (int off = 0; off < len; off += CHUNK) {
    int n = (len - off > CHUNK) ? CHUNK : (len - off);
    pBleTxChar->setValue((uint8_t*)(json + off), n);
    pBleTxChar->notify();
  }
}

// =========================================================================
// シリアル机上テストコマンド（C / G / L / W / T / R / P / D / F / O / B）
// =========================================================================
static void processSerialCommand(const String& cmdLine) {
  String s = cmdLine;
  s.trim();
  if (s.length() == 0) return;

  char cmd = toupper(s.charAt(0));
  if (cmd == 'C') {
    dumpCanDiagnosticToSerial();
    return;
  }
  if (cmd == 'D') {
    applyModeToggle();
    Serial.printf("[TEST] demoMode=%d\n", demoMode ? 1 : 0);
    return;
  }
  if (cmd == 'F') {
    if (!ppaEnabled) {
      if (!ppaReady) initPpaDisplayBridge();
      ppaEnabled = ppaReady;
    } else {
      ppaEnabled = false;
    }
    Serial.printf("[PPA] ppaEnabled=%d (ppaReady=%d rot270=%d bswap=%d)\n",
                  ppaEnabled ? 1 : 0, ppaReady ? 1 : 0, ppaRot270 ? 1 : 0, ppaByteSwap ? 1 : 0);
    renderFullFrame();
    return;
  }
  if (cmd == 'O') {
    ppaRot270 = !ppaRot270;
    Serial.printf("[PPA] Rotation angle -> %s\n", ppaRot270 ? "270deg CCW" : "90deg CCW");
    renderFullFrame();
    return;
  }
  if (cmd == 'B') {
    ppaByteSwap = !ppaByteSwap;
    Serial.printf("[PPA] byte_swap -> %d\n", ppaByteSwap ? 1 : 0);
    renderFullFrame();
    return;
  }
  if (cmd == 'P') {
    int p = s.substring(1).toInt();
    if (p >= 1 && p <= 4) {
      switchPage(p - 1);
      Serial.printf("[TEST] Page -> P%d\n", p);
    }
    return;
  }
  if (cmd == 'G') {
    int g = s.substring(1).toInt();
    demoMode = false;
    telem.gear = clampi(g, 0, 7);
    updateHeaderBtnImmediate(false, false, true);
    Serial.printf("[TEST] Gear -> %s (%d)\n", gearToStr(telem.gear), telem.gear);
    return;
  }
  if (cmd == 'R') {
    int r = s.substring(1).toInt();
    demoMode = false;
    telem.rpm = clampi(r, 0, 12000);
    updateHeaderBtnImmediate(false, false, true);
    Serial.printf("[TEST] RPM -> %d\n", telem.rpm);
    return;
  }
  if (cmd == 'L') {
    int lb = s.substring(1).toInt();
    demoMode = false;
    telem.lightBits = (uint16_t)(lb & 0x1F);
    updateHeaderBtnImmediate(false, false, true);
    Serial.printf("[TEST] LIGHT_BITS -> 0x%02X (%u)\n", telem.lightBits, telem.lightBits);
    return;
  }
  if (cmd == 'W') {
    int wb = s.substring(1).toInt();
    telem.warnBits = (uint16_t)(wb & 0x7F);
    Serial.printf("[TEST] WARN_BITS -> 0x%02X (%u)\n", telem.warnBits, telem.warnBits);
    return;
  }
  if (cmd == 'T') {
    unsigned int w0 = 0, w1 = 0, w2 = 0, w3 = 0;
    if (sscanf(s.c_str() + 1, "%u %u %u %u", &w0, &w1, &w2, &w3) >= 2) {
      demoMode = false;
      telem.lightBits = (uint16_t)(w0 & 0x1F);
      telem.warnBits  = (uint16_t)(w1 & 0x7F);
      updateHeaderBtnImmediate(false, false, true);
      Serial.printf("[TEST] sim L=0x%02X W=0x%02X (%u,%u)\n", telem.lightBits, telem.warnBits, w2, w3);
    }
    return;
  }
  Serial.println("[TEST] Cmds: C (CAN Diag) | G <0..7> | L <0..31> | W <0..127> | R <rpm> | P <1..4> | D | F (PPA) | O | B");
}

static void pollSerialTest() {
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (serialRxBuf.length() > 0) {
        processSerialCommand(serialRxBuf);
        serialRxBuf = "";
      }
    } else if (serialRxBuf.length() < 64) {
      serialRxBuf += ch;
    }
  }
}

// =========================================================================
// SD 自動マウント ＆ 爆速RGB565キャッシュ付き起動画面ロード
// =========================================================================
static bool initSdAutoMount() {
  sdFs        = nullptr;
  sdMountInfo = "NONE";

  SD_MMC.setPins(SD_PIN_CLK, SD_PIN_CMD, SD_PIN_D0, SD_PIN_D1, SD_PIN_D2, SD_PIN_D3);
  if (SD_MMC.begin("/sdcard", false, false, SDMMC_FREQ_DEFAULT)) {
    sdFs        = &SD_MMC;
    sdMountInfo = "SD_MMC_4BIT";
    Serial.println("[SD] Mounted: SD_MMC 4-bit");
    return true;
  }

  if (SD_MMC.begin("/sdcard", true, false, SDMMC_FREQ_DEFAULT)) {
    sdFs        = &SD_MMC;
    sdMountInfo = "SD_MMC_1BIT";
    Serial.println("[SD] Mounted: SD_MMC 1-bit");
    return true;
  }

  SPI.begin(SD_PIN_CLK, SD_PIN_D0, SD_PIN_CMD, SD_PIN_D3);
  if (SD.begin(SD_PIN_D3, SPI, 25000000)) {
    sdFs        = &SD;
    sdMountInfo = "SPI_SD";
    Serial.println("[SD] Mounted: SPI SD");
    return true;
  }

  Serial.println("[SD] Mount failed (no card or unsupported)");
  return false;
}

static bool parseImageDimensions(const uint8_t* buf, size_t sz, bool isPng, int& outW, int& outH) {
  outW = 0; outH = 0;
  if (!buf || sz < 24) return false;

  if (isPng) {
    static const uint8_t PNG_SIG[8] = { 0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A };
    if (memcmp(buf, PNG_SIG, 8) != 0) return false;
    uint32_t w = ((uint32_t)buf[16] << 24) | ((uint32_t)buf[17] << 16) | ((uint32_t)buf[18] << 8) | buf[19];
    uint32_t h = ((uint32_t)buf[20] << 24) | ((uint32_t)buf[21] << 16) | ((uint32_t)buf[22] << 8) | buf[23];
    if (w > 0 && w <= 16384 && h > 0 && h <= 16384) {
      outW = (int)w;
      outH = (int)h;
      return true;
    }
    return false;
  }

  if (buf[0] != 0xFF || buf[1] != 0xD8) return false;
  size_t pos = 2;
  while (pos + 9 < sz) {
    if (buf[pos] != 0xFF) { pos++; continue; }
    while (pos < sz && buf[pos] == 0xFF) pos++;
    if (pos >= sz) break;
    uint8_t marker = buf[pos++];
    if (marker == 0xD9 || marker == 0xDA) break;
    if (pos + 2 > sz) break;
    uint16_t segLen = ((uint16_t)buf[pos] << 8) | buf[pos + 1];
    if (segLen < 2 || pos + segLen > sz) break;
    if ((marker >= 0xC0 && marker <= 0xC3) || (marker >= 0xC5 && marker <= 0xC7) ||
        (marker >= 0xC9 && marker <= 0xCB) || (marker >= 0xCD && marker <= 0xCF)) {
      if (pos + 7 < sz) {
        outH = ((int)buf[pos + 3] << 8) | buf[pos + 4];
        outW = ((int)buf[pos + 5] << 8) | buf[pos + 6];
        return (outW > 0 && outH > 0);
      }
    }
    pos += segLen;
  }
  return false;
}

static bool findSplashSource(String& outPath, bool& outIsPng, size_t& outSize) {
  outPath  = "";
  outIsPng = true;
  outSize  = 0;
  if (!sdFs) return false;

  const char* paths[] = {
    "/splash.png", "/logo.png", "/boot.png", "/opening.png", "/38racing.png",
    "/splash.jpg", "/logo.jpg"
  };
  for (int i = 0; i < 7; i++) {
    if (sdFs->exists(paths[i])) {
      File f = sdFs->open(paths[i], FILE_READ);
      if (f) {
        outPath  = paths[i];
        outIsPng = (strstr(paths[i], ".png") != nullptr);
        outSize  = f.size();
        f.close();
        return (outSize > 128);
      }
    }
  }

  String foundPng = "", foundJpg = "";
  size_t szPng = 0, szJpg = 0;
  File root = sdFs->open("/");
  if (root && root.isDirectory()) {
    File entry = root.openNextFile();
    while (entry) {
      if (!entry.isDirectory()) {
        String name = String(entry.name());
        if (!name.startsWith("/")) name = "/" + name;
        String base = name.substring(name.lastIndexOf('/') + 1);
        if (!base.startsWith("._") && !base.startsWith(".")) {
          String low = base;
          low.toLowerCase();
          if (foundPng.length() == 0 && low.endsWith(".png")) {
            foundPng = name; szPng = entry.size();
          } else if (foundJpg.length() == 0 && (low.endsWith(".jpg") || low.endsWith(".jpeg"))) {
            foundJpg = name; szJpg = entry.size();
          }
        }
      }
      entry.close();
      if (foundPng.length() > 0) break;
      entry = root.openNextFile();
    }
    root.close();
  }

  if (foundPng.length() > 0 && szPng > 128) {
    outPath = foundPng; outIsPng = true; outSize = szPng; return true;
  }
  if (foundJpg.length() > 0 && szJpg > 128) {
    outPath = foundJpg; outIsPng = false; outSize = szJpg; return true;
  }
  return false;
}

static bool tryLoadSplashCache(size_t expectedSrcSize) {
  if (!sdFs || !sdFs->exists(SPLASH_CACHE_PATH)) return false;
  void* dst = sprFrame.getBuffer();
  if (!dst) return false;

  uint32_t t0 = millis();
  File f = sdFs->open(SPLASH_CACHE_PATH, FILE_READ);
  if (!f) return false;

  SplashCacheHeader hdr;
  if (f.read((uint8_t*)&hdr, sizeof(hdr)) != sizeof(hdr)) { f.close(); return false; }
  if (hdr.magic != SPLASH_CACHE_MAGIC || hdr.srcSize != (uint32_t)expectedSrcSize ||
      hdr.width != (uint32_t)SCR_W || hdr.height != (uint32_t)SCR_H) {
    f.close();
    return false;
  }

  const size_t totalBytes = (size_t)SCR_W * SCR_H * sizeof(uint16_t);
  size_t rd = f.read((uint8_t*)dst, totalBytes);
  f.close();
  if (rd != totalBytes) return false;

  pushFullFrameFast(sprFrame);
  Serial.printf("[SD] Splash FAST CACHE hit! loaded+drawn in %lums\n", (unsigned long)(millis() - t0));
  return true;
}

static void saveSplashCache(size_t srcSize) {
  if (!sdFs) return;
  void* src = sprFrame.getBuffer();
  if (!src) return;

  uint32_t t0 = millis();
  File f = sdFs->open(SPLASH_CACHE_PATH, FILE_WRITE);
  if (!f) return;

  SplashCacheHeader hdr = { SPLASH_CACHE_MAGIC, (uint32_t)srcSize, (uint32_t)SCR_W, (uint32_t)SCR_H };
  const size_t totalBytes = (size_t)SCR_W * SCR_H * sizeof(uint16_t);
  size_t w1 = f.write((const uint8_t*)&hdr, sizeof(hdr));
  size_t w2 = f.write((const uint8_t*)src, totalBytes);
  f.close();
  if (w1 == sizeof(hdr) && w2 == totalBytes) {
    Serial.printf("[SD] Saved Splash FAST CACHE %s in %lums (2nd+ boot will be instant!)\n",
                  SPLASH_CACHE_PATH, (unsigned long)(millis() - t0));
  }
}

static bool drawSplashAutoFromSd() {
  if (!sdFs) return false;

  String path;
  bool   isPng   = true;
  size_t srcSize = 0;
  if (!findSplashSource(path, isPng, srcSize)) {
    Serial.println("[SD] No splash PNG/JPG found on SD root");
    return false;
  }

  if (tryLoadSplashCache(srcSize)) {
    return true;
  }

  File f = sdFs->open(path.c_str(), FILE_READ);
  if (!f) return false;

  bool ok = false;
  if (srcSize > 128 && srcSize < 8 * 1024 * 1024) {
    uint8_t* buf = (uint8_t*)ps_malloc(srcSize);
    if (buf) {
      size_t rd = f.read(buf, srcSize);
      f.close();
      if (rd == srcSize) {
        int imgW = 0, imgH = 0;
        float sc = 1.0f;
        int dstX = 0, dstY = 0;
        if (parseImageDimensions(buf, srcSize, isPng, imgW, imgH)) {
          sc = fminf((float)SCR_W / (float)imgW, (float)SCR_H / (float)imgH);
          int drawW = (int)roundf((float)imgW * sc);
          int drawH = (int)roundf((float)imgH * sc);
          dstX = (SCR_W - drawW) / 2;
          dstY = (SCR_H - drawH) / 2;
          Serial.printf("[SD] Optimizing splash %s (%dx%d) -> scale=%.3f pos=(%d,%d)\n",
                        path.c_str(), imgW, imgH, sc, dstX, dstY);
        }

        M5.Display.fillScreen(COL_BLACK);
        M5.Display.setFont(&fonts::FreeSansBoldOblique18pt7b);
        M5.Display.setTextDatum(DATUM_MC);
        M5.Display.setTextColor(COL_SLATE_200);
        M5.Display.drawString("OPTIMIZING BOOT LOGO (1ST BOOT ONLY)...", SCR_W / 2, SCR_H / 2);

        sprFrame.fillScreen(COL_BLACK);
        ok = isPng ? sprFrame.drawPng(buf, (uint32_t)srcSize, dstX, dstY, SCR_W, SCR_H, 0, 0, sc, sc, DATUM_TL)
                   : sprFrame.drawJpg(buf, (uint32_t)srcSize, dstX, dstY, SCR_W, SCR_H, 0, 0, sc, sc, DATUM_TL);
        if (ok) {
          pushFullFrameFast(sprFrame);
          saveSplashCache(srcSize);
        }
      }
      free(buf);
      if (ok) return true;
    } else {
      f.close();
    }
  } else {
    f.close();
  }

  M5.Display.fillScreen(COL_BLACK);
  ok = isPng ? M5.Display.drawPngFile(*sdFs, path.c_str(), 0, 0)
             : M5.Display.drawJpgFile(*sdFs, path.c_str(), 0, 0);
  return ok;
}

static void drawFallbackSplash(const char* subText) {
  M5.Display.fillScreen(COL_BLACK);
  M5.Display.setFont(&fonts::FreeSansBoldOblique24pt7b);
  M5.Display.setTextSize(2.0f, 2.0f);
  M5.Display.setTextDatum(DATUM_MC);
  M5.Display.setTextColor(COL_RED_BRIGHT);
  M5.Display.drawString("38RACING", SCR_W / 2, SCR_H / 2 - 40);
  M5.Display.setTextSize(0.8f, 0.8f);
  M5.Display.setTextColor(COL_SLATE_200);
  M5.Display.drawString(subText, SCR_W / 2, SCR_H / 2 + 46);
  M5.Display.setTextSize(1.0f, 1.0f);
}

// =========================================================================
// setup() / loop()
// =========================================================================
void setup() {
  uint32_t bootT0 = millis();
  auto cfg = M5.config();
  M5.begin(cfg);
  Serial.begin(115200);
  delay(80);
  esp_reset_reason_t rstReason = esp_reset_reason();
  Serial.printf("[BOOT] Step1: start (reset_reason=%d, stackFree=%u)\n",
                (int)rstReason, (unsigned)(uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t)));

  M5.Speaker.begin();
  M5.Speaker.setVolume(128);

  loadSettings();
  if (rstReason == ESP_RST_PANIC) {
    Serial.println("[BOOT] Panic reset detected -> safe fallback to P1");
    currentPage = 0;
  }
  M5.Display.setRotation(3);
  M5.Display.setBrightness(BRT_PWM[brtIdx]);
  applyColorPalette(brtIdx == 0);
  M5.Display.fillScreen(COL_BLACK);

  sprFrame.setColorDepth(16);
  sprFrame.setPsram(true);
  sprFrame.createSprite(SCR_W, SCR_H);

#if PPA_DEFAULT_ON
  initPpaDisplayBridge();
  ppaEnabled = ppaReady;
#endif

  Serial.println("[BOOT] Step2: SD & Splash & Fonts");
  uint32_t splashShownMs = millis();
  if (initSdAutoMount()) {
    if (!drawSplashAutoFromSd()) {
      drawFallbackSplash("38RACING TELEMETRY DASH");
    }
    splashShownMs = millis();
    loadPinpointVlwFonts();
  } else {
    drawFallbackSplash("38RACING TELEMETRY DASH");
    splashShownMs = millis();
  }

  Serial.println("[BOOT] Step3: Sprites & CAN (Core 0)");
  sprLedBar.setColorDepth(16);  sprLedBar.setPsram(true);  sprLedBar.createSprite(SCR_W, 40);
  sprIndBar.setColorDepth(16);  sprIndBar.setPsram(true);  sprIndBar.createSprite(SCR_W, P2_IND_H);
  sprWidget.setColorDepth(16);  sprWidget.setPsram(true);  sprWidget.createSprite(520, 440);
  blitPackBuf = (uint16_t*)ps_malloc((size_t)SCR_W * SCR_H * sizeof(uint16_t));

  bool okCache = true;
  for (int i = 0; i < NUM_PAGES; i++) {
    sprPageCache[i].setColorDepth(16);
    sprPageCache[i].setPsram(true);
    okCache &= (sprPageCache[i].createSprite(SCR_W, SCR_H) != nullptr);
  }

  initCanBus();

  uint32_t splashElapsed = millis() - splashShownMs;
  if (splashElapsed < 650) delay(650 - splashElapsed);

  renderFullFrame();
  Serial.printf("[BOOT] Step4: First Frame Shown in %ums | sd=%s fonts=%d ppa=%d cache=%d\n",
                (unsigned)(millis() - bootT0), sdMountInfo.c_str(),
                vlwFontCount, ppaEnabled ? 1 : 0, okCache);

  initBleNus();
  Serial.printf("[BOOT] Step5: Full Ready in %ums | freeHeap=%u freePsram=%u stackMinFree=%u\n",
                (unsigned)(millis() - bootT0),
                (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram(),
                (unsigned)(uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t)));

  lastLoopMs   = millis();
  lastRenderMs = lastLoopMs;
}

void loop() {
  M5.update();
  uint32_t nowMs = millis();
  float dt = (nowMs - lastLoopMs) * 0.001f;
  if (dt < 0.0f || dt > 0.25f) dt = 0.016f;
  lastLoopMs = nowMs;

  pollTouch();
  pollSerialTest();
  pollCanBus(nowMs);
  if (demoMode) updateDemoSim(dt, nowMs);
  updateDerivedTelemetry(dt, nowMs);
  pollBleNus(nowMs);
  processDeferredTasks(nowMs);

  // レブリミット案A：スリム赤枠(14px)＋LED帯＋中央バナー(1発転送)＋最新画面復元
  bool isRev = (telem.rpm >= shiftLimitRpm);
  if (isRev) {
    uint32_t intervalMs = (ppaReady && ppaEnabled)
                            ? REV_FLASH_PPA_MS
                            : (revFlashOn ? REV_FLASH_SOFT_ON : REV_FLASH_SOFT_OF);
    if (!revFlashActive) {
      revFlashActive = true;
      revFlashOn     = true;
      drawRevBorderAndBannerOn();
      lastRevToggleMs = millis();
    } else if (nowMs - lastRevToggleMs >= intervalMs) {
      revFlashOn = !revFlashOn;
      if (revFlashOn) {
        drawRevBorderAndBannerOn();
      } else {
        restoreRevBorderAndBannerOff(true);
      }
      lastRevToggleMs = millis();
    }
    if (revFlashOn) return;
  } else if (revFlashActive) {
    revFlashActive = false;
    revFlashOn     = false;
    restoreRevBorderAndBannerOff(true);
  }

  // 通常フレーム部分更新（最大60Hz目標）
  if (nowMs - lastRenderMs >= 16) {
    lastRenderMs = nowMs;
    renderPartialWidgets(false, nowMs);
  }
}

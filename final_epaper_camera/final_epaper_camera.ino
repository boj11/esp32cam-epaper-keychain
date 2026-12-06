/*
 * ============================================================================
 * ESP32-CAM 六色電子紙照相機吊飾 — FINAL 終極零共用焊接版
 * ============================================================================
 * 硬體：AI-Thinker ESP32-CAM (OV2640) + Waveshare 1.54inch e-Paper Module (E)
 *
 * 【最終焊接腳位（背面朝自己、左上 RST 鍵、右邊天線）】
 *   上排 8 支：[留空(GND/R)] [按鈕2(U0T)] [按鈕1(U0R)] [空(VCC)] [按鈕共地(GND)] [空(IO0)] [空(IO16)] [電子紙VCC(3V3)]
 *   下排 8 支：[CLK(IO4)] [DC(IO2)] [RST(IO14)] [CS(IO15)] [DIN(IO13)] [PWR(IO12)] [電子紙GND+電源負極] [5V電源開關]
 *   ※ 電子紙 BUSY 線留空不接；上排左 1 (GND/R) 留空不接！
 *
 * 【雙按鈕操作】（拍照與刷新徹底分離，3 分鐘冷卻期也可無限連拍！）
 *   按鈕 1 (U0R / GPIO3)：
 *     - 短按       ：📸 拍照 → 套目前濾鏡轉六色 → 存進相簿（不刷電子紙，冷卻期也能連拍！小紅燈閃 1 下確認）
 *     - 長按 1 秒  ：🔄 單純刷新／輪轉切換成相簿「下一張圖片」到電子紙（循環一圈，受 180 秒冷卻保護）
 *   按鈕 2 (U0T / GPIO1)：
 *     - 短按       ：🎨 切換濾鏡（1標準 / 2鮮豔 / 3暖色復古 / 4黑白，小紅燈閃 1~4 下提示）
 *     - 長按 1.5 秒：📶 開／關 Wi-Fi 網站（EPaper_Cam / 12345678 / http://192.168.4.1）
 *
 * 【背面小紅燈狀態】
 *   - 常亮     ：就緒可拍（Wi-Fi 關閉）
 *   - 節奏雙閃 ：就緒可拍（Wi-Fi 開啟中）
 *   - 極快閃   ：拍照／處理／電子紙刷新中（約 32 秒，期間勿斷電）
 *   - 慢閃     ：180 秒冷卻保護中
 *   - 三連閃   ：初始化錯誤（PSRAM / LittleFS / 鏡頭）
 *
 * 【Arduino IDE 燒錄設定】
 *   Board            : AI Thinker ESP32-CAM
 *   Partition Scheme : Huge APP (3MB No OTA/1MB SPIFFS)
 *   Upload Speed     : 115200
 * ============================================================================
 */

#include <Arduino.h>
#include <vector>
#include <algorithm>
#include <FS.h>
#include <LittleFS.h>
#include <WiFi.h>
#include <WebServer.h>
#include "driver/gpio.h"
#include "esp_camera.h"
#include "img_converters.h"
#include "EPD_1in54e.h"

// ============================================================
// 1. 使用者可調參數（日後調色／方向只要改這裡！）
// ============================================================
constexpr uint32_t REFRESH_INTERVAL_MS = 180000UL; // 原廠規範：刷新間隔至少 180 秒
constexpr float    DITHER_STRENGTH     = 0.50f;    // Floyd-Steinberg 抖色強度 (0.0 ~ 1.0)
constexpr bool     ROTATE_CAMERA_180   = false;    // 若相機拍出來上下顛倒改 true（硬體旋轉，原圖與六色同步轉）
constexpr bool     ROTATE_PANEL_180    = false;    // 若電子紙實體裝反上下顛倒改 true（不影響手機預覽）
constexpr bool     BOOT_WIFI_ON        = false;    // false = 開機預設關閉 Wi-Fi（長按按鈕 2 開啟）
constexpr size_t   FS_RESERVE_BYTES    = 96 * 1024;

const char* AP_SSID = "EPaper_Cam";
const char* AP_PASS = "12345678";

// 4 組內建濾鏡（日後可針對實拍效果微調數值）
struct FilterConfig {
  const char* name;
  float contrast;    // 對比度 (1.0 = 原始)
  float saturation;  // 飽和度 (1.0 = 原始, >1.0 更鮮豔)
  float warmShift;   // 暖色偏移 (>0 偏暖黃紅, <0 偏冷藍)
  bool  monoOnly;    // true = 純黑白兩色
};

static const FilterConfig FILTERS[4] = {
  { "1.標準自然", 1.05f, 1.05f,  0.0f, false },
  { "2.鮮豔漫畫", 1.20f, 1.35f,  0.0f, false },
  { "3.暖色復古", 1.10f, 1.10f, 18.0f, false },
  { "4.經典黑白", 1.15f, 0.00f,  0.0f, true  }
};
constexpr int FILTER_COUNT = 4;

// Spectra 6 面板六色參考 RGB
struct PaletteColor {
  uint8_t code;
  uint8_t r, g, b;
};

static const PaletteColor PALETTE[6] = {
  { EPD_1IN54E_BLACK,   15,  15,  15 }, // 0x0 黑
  { EPD_1IN54E_WHITE,  245, 245, 240 }, // 0x1 白
  { EPD_1IN54E_YELLOW, 225, 190,  35 }, // 0x2 黃
  { EPD_1IN54E_RED,    175,  35,  30 }, // 0x3 紅
  { EPD_1IN54E_BLUE,    35,  65, 150 }, // 0x5 藍
  { EPD_1IN54E_GREEN,   45, 120,  55 }  // 0x6 綠
};

// ============================================================
// 2. 硬體腳位定義 (AI-Thinker ESP32-CAM)
// ============================================================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

#define LED_RED_PIN       33 // 背面小紅燈（低電位點亮）
#define BTN1_PIN          3  // 上排左 3 (U0R)：按鈕 1（短按拍照 / 長按輪轉下一張）
#define BTN2_PIN          1  // 上排左 2 (U0T)：按鈕 2（短按切濾鏡 / 長按開關 Wi-Fi）

constexpr uint32_t BTN_DEBOUNCE_MS = 40;
constexpr uint32_t BTN1_LONG_MS    = 1000;
constexpr uint32_t BTN2_LONG_MS    = 1500;

// ============================================================
// 3. 全域狀態與緩衝區（雙緩衝確保背景刷新與網頁上傳零衝突）
// ============================================================
enum CamState {
  STATE_READY = 0,
  STATE_CAPTURE,
  STATE_PROCESSING,
  STATE_REFRESHING,
  STATE_COOLDOWN,
  STATE_ERROR
};

volatile CamState g_state = STATE_READY;
volatile bool     g_epdActive = false;
volatile uint32_t g_cooldownUntilMs = 0;

int       g_filterIdx = 0;
bool      g_wifiOn = false;
bool      g_serverInited = false;
WebServer server(80);

uint8_t* g_e6Buf    = nullptr; // 永遠存正向 240x240 (28,800B, PSRAM)，供網頁預覽與存檔
uint8_t* g_epdTxBuf = nullptr; // 專供背景刷新使用 (28,800B, PSRAM)，自動套用 ROTATE_PANEL_180
bool     g_hasE6    = false;
uint32_t g_photoSeq = 0;

std::vector<uint32_t> g_photoIds;
uint32_t g_displayedPhotoId = 0; // 目前顯示在電子紙上的照片 ID（0 = 尚未刷新）
int g_currentAlbumIdx = -1;

int      g_ledBlinkRemain = 0;
uint32_t g_ledBlinkNextMs = 0;
bool     g_ledBlinkOn = false;

// ============================================================
// 4. LED 與狀態輔助
// ============================================================
void triggerLedFeedback(int times) {
  g_ledBlinkRemain = times * 2;
  g_ledBlinkOn = true;
  g_ledBlinkNextMs = millis();
}

const char* stateToStr(CamState s) {
  switch (s) {
    case STATE_READY:      return "ready";
    case STATE_CAPTURE:    return "capture";
    case STATE_PROCESSING: return "processing";
    case STATE_REFRESHING: return "refreshing";
    case STATE_COOLDOWN:   return "cooldown";
    default:               return "error";
  }
}

uint32_t getCooldownRemainSec() {
  if (g_state != STATE_COOLDOWN) return 0;
  int32_t rem = (int32_t)(g_cooldownUntilMs - millis());
  if (rem <= 0) return 0;
  return (uint32_t)((rem + 999) / 1000);
}

void updateStatusLed() {
  uint32_t now = millis();

  if (g_ledBlinkRemain > 0) {
    if (now >= g_ledBlinkNextMs) {
      digitalWrite(LED_RED_PIN, g_ledBlinkOn ? LOW : HIGH);
      g_ledBlinkOn = !g_ledBlinkOn;
      g_ledBlinkRemain--;
      g_ledBlinkNextMs = now + 110;
    }
    return;
  }

  static uint32_t lastToggle = 0;
  switch (g_state) {
    case STATE_READY:
      if (g_wifiOn) {
        uint32_t p = now % 1500;
        bool on = (p < 150) || (p >= 250 && p < 400);
        digitalWrite(LED_RED_PIN, on ? LOW : HIGH);
      } else {
        digitalWrite(LED_RED_PIN, LOW); // 常亮＝就緒
      }
      break;

    case STATE_CAPTURE:
    case STATE_PROCESSING:
    case STATE_REFRESHING:
      if (now - lastToggle >= 90) {
        lastToggle = now;
        digitalWrite(LED_RED_PIN, !digitalRead(LED_RED_PIN));
      }
      break;

    case STATE_COOLDOWN: {
      uint32_t phase = now % 2000;
      digitalWrite(LED_RED_PIN, (phase < 180) ? LOW : HIGH);
      break;
    }

    case STATE_ERROR: {
      uint32_t phase = now % 1000;
      bool on = (phase < 100) || (phase >= 200 && phase < 300) || (phase >= 400 && phase < 500);
      digitalWrite(LED_RED_PIN, on ? LOW : HIGH);
      break;
    }
  }
}

// ============================================================
// 5. LittleFS 相簿存取 (/photos/p_0001.bin 與 p_0001.jpg)
// ============================================================
String binPath(uint32_t id) {
  char buf[32];
  snprintf(buf, sizeof(buf), "/photos/p_%04lu.bin", (unsigned long)id);
  return String(buf);
}

String jpgPath(uint32_t id) {
  char buf[32];
  snprintf(buf, sizeof(buf), "/photos/p_%04lu.jpg", (unsigned long)id);
  return String(buf);
}

void scanAlbum() {
  g_photoIds.clear();
  if (!LittleFS.exists("/photos")) LittleFS.mkdir("/photos");
  File dir = LittleFS.open("/photos");
  if (!dir || !dir.isDirectory()) return;

  File f = dir.openNextFile();
  while (f) {
    String name = String(f.name());
    int slash = name.lastIndexOf('/');
    if (slash >= 0) name = name.substring(slash + 1);
    if (name.startsWith("p_") && name.endsWith(".bin")) {
      uint32_t id = (uint32_t)name.substring(2, name.length() - 4).toInt();
      if (id > 0) g_photoIds.push_back(id);
    }
    f = dir.openNextFile();
  }
  std::sort(g_photoIds.begin(), g_photoIds.end());
  g_currentAlbumIdx = -1;
  if (g_displayedPhotoId != 0) {
    for (size_t i = 0; i < g_photoIds.size(); i++) {
      if (g_photoIds[i] == g_displayedPhotoId) {
        g_currentAlbumIdx = (int)i;
        break;
      }
    }
  }
}

void deletePhotoById(uint32_t id) {
  LittleFS.remove(binPath(id));
  LittleFS.remove(jpgPath(id));
  scanAlbum();
}

void ensureFreeSpace(size_t needBytes) {
  while (!g_photoIds.empty()) {
    size_t freeBytes = LittleFS.totalBytes() - LittleFS.usedBytes();
    if (freeBytes >= needBytes + FS_RESERVE_BYTES) break;
    deletePhotoById(g_photoIds.front());
  }
}

uint32_t savePhotoToAlbum(const uint8_t* e6Data, const uint8_t* jpgData, size_t jpgLen) {
  ensureFreeSpace(EPD_1IN54E_FRAME_BYTES + jpgLen);
  uint32_t nextId = g_photoIds.empty() ? 1 : (g_photoIds.back() + 1);

  File bf = LittleFS.open(binPath(nextId), FILE_WRITE);
  if (!bf) return 0;
  size_t bw = bf.write(e6Data, EPD_1IN54E_FRAME_BYTES);
  bf.close();
  if (bw != EPD_1IN54E_FRAME_BYTES) {
    LittleFS.remove(binPath(nextId));
    return 0;
  }

  if (jpgData && jpgLen > 0) {
    File jf = LittleFS.open(jpgPath(nextId), FILE_WRITE);
    if (jf) {
      jf.write(jpgData, jpgLen);
      jf.close();
    }
  }

  scanAlbum();
  return nextId;
}

bool loadAlbumPhotoToE6(uint32_t id) {
  File bf = LittleFS.open(binPath(id), FILE_READ);
  if (!bf || bf.size() != EPD_1IN54E_FRAME_BYTES) {
    if (bf) bf.close();
    return false;
  }
  size_t br = bf.read(g_e6Buf, EPD_1IN54E_FRAME_BYTES);
  bf.close();
  if (br != EPD_1IN54E_FRAME_BYTES) return false;
  g_hasE6 = true;
  g_photoSeq++;
  return true;
}

// ============================================================
// 6. 六色轉換演算法（640x480 RGB565 → 正向 240x240 六色抖色）
// ============================================================
static inline uint8_t clampByte(float v) {
  if (v < 0.0f) return 0;
  if (v > 255.0f) return 255;
  return (uint8_t)(v + 0.5f);
}

static int findNearestPalette(float r, float g, float b, bool monoOnly) {
  int count = monoOnly ? 2 : 6;
  int bestIdx = 0;
  float bestDist = 1e18f;
  for (int i = 0; i < count; i++) {
    float dr = r - PALETTE[i].r;
    float dg = g - PALETTE[i].g;
    float db = b - PALETTE[i].b;
    float dist = 2.0f * dr * dr + 4.0f * dg * dg + 3.0f * db * db;
    if (dist < bestDist) {
      bestDist = dist;
      bestIdx = i;
    }
  }
  return bestIdx;
}

bool convertRgb565ToE6(const uint8_t* rgb565Buf, int srcW, int srcH, uint8_t* outPacked, const FilterConfig& flt) {
  if (srcW < 480 || srcH < 480) return false;

  const int W = 240;
  const int H = 240;
  float* work = (float*)ps_malloc(W * H * 3 * sizeof(float));
  if (!work) return false;

  int xOff = (srcW - 480) / 2;
  int yOff = (srcH - 480) / 2;

  for (int y = 0; y < H; y++) {
    for (int x = 0; x < W; x++) {
      float sumR = 0, sumG = 0, sumB = 0;
      for (int dy = 0; dy < 2; dy++) {
        int sy = yOff + y * 2 + dy;
        for (int dx = 0; dx < 2; dx++) {
          int sx = xOff + x * 2 + dx;
          size_t idx = ((size_t)sy * srcW + sx) * 2;
          uint16_t px = ((uint16_t)rgb565Buf[idx] << 8) | rgb565Buf[idx + 1];
          sumR += ((px >> 11) & 0x1F) * (255.0f / 31.0f);
          sumG += ((px >> 5)  & 0x3F) * (255.0f / 63.0f);
          sumB += (px & 0x1F)         * (255.0f / 31.0f);
        }
      }
      float r = sumR * 0.25f;
      float g = sumG * 0.25f;
      float b = sumB * 0.25f;

      float gray = 0.299f * r + 0.587f * g + 0.114f * b;
      if (flt.monoOnly) {
        r = g = b = gray;
      } else {
        r = gray + (r - gray) * flt.saturation;
        g = gray + (g - gray) * flt.saturation;
        b = gray + (b - gray) * flt.saturation;
        r += flt.warmShift;
        g += flt.warmShift * 0.35f;
        b -= flt.warmShift * 0.65f;
      }

      r = (r - 128.0f) * flt.contrast + 128.0f;
      g = (g - 128.0f) * flt.contrast + 128.0f;
      b = (b - 128.0f) * flt.contrast + 128.0f;

      size_t wi = ((size_t)y * W + x) * 3;
      work[wi + 0] = clampByte(r);
      work[wi + 1] = clampByte(g);
      work[wi + 2] = clampByte(b);
    }
  }

  memset(outPacked, 0, EPD_1IN54E_FRAME_BYTES);
  for (int y = 0; y < H; y++) {
    for (int x = 0; x < W; x++) {
      size_t wi = ((size_t)y * W + x) * 3;
      float oldR = work[wi + 0];
      float oldG = work[wi + 1];
      float oldB = work[wi + 2];

      int pi = findNearestPalette(oldR, oldG, oldB, flt.monoOnly);
      uint8_t code = PALETTE[pi].code;

      size_t byteIdx = (size_t)y * (W / 2) + (x / 2);
      if ((x & 1) == 0) outPacked[byteIdx] |= (code << 4);
      else              outPacked[byteIdx] |= (code & 0x0F);

      float errR = (oldR - PALETTE[pi].r) * DITHER_STRENGTH;
      float errG = (oldG - PALETTE[pi].g) * DITHER_STRENGTH;
      float errB = (oldB - PALETTE[pi].b) * DITHER_STRENGTH;

      auto addErr = [&](int nx, int ny, float factor) {
        if (nx < 0 || nx >= W || ny < 0 || ny >= H) return;
        size_t ni = ((size_t)ny * W + nx) * 3;
        work[ni + 0] = clampByte(work[ni + 0] + errR * factor);
        work[ni + 1] = clampByte(work[ni + 1] + errG * factor);
        work[ni + 2] = clampByte(work[ni + 2] + errB * factor);
      };

      addErr(x + 1, y,     7.0f / 16.0f);
      addErr(x - 1, y + 1, 3.0f / 16.0f);
      addErr(x,     y + 1, 5.0f / 16.0f);
      addErr(x + 1, y + 1, 1.0f / 16.0f);
    }
  }

  free(work);
  return true;
}

// ============================================================
// 7. 電子紙背景刷新（獨立雙緩衝 + 自動處理 ROTATE_PANEL_180）
// ============================================================
void preparePanelTxBuffer(const uint8_t* srcUpright, uint8_t* dstTx) {
  if (!ROTATE_PANEL_180) {
    memcpy(dstTx, srcUpright, EPD_1IN54E_FRAME_BYTES);
    return;
  }
  // 旋轉 180°：位元組順序反轉且每 byte 高低 4-bit 互換
  for (size_t i = 0; i < EPD_1IN54E_FRAME_BYTES; i++) {
    uint8_t b = srcUpright[EPD_1IN54E_FRAME_BYTES - 1 - i];
    dstTx[i] = (uint8_t)(((b & 0x0F) << 4) | ((b >> 4) & 0x0F));
  }
}

void epdRefreshTask(void* pvParameters) {
  g_epdActive = true;

  DEV_Module_Init();
  EPD_1IN54E_Init();
  EPD_1IN54E_Display(g_epdTxBuf);
  EPD_1IN54E_Sleep();
  vTaskDelay(pdMS_TO_TICKS(2000));
  DEV_Module_Exit();

  g_epdActive = false;
  g_cooldownUntilMs = millis() + REFRESH_INTERVAL_MS;
  g_state = STATE_COOLDOWN;
  vTaskDelete(NULL);
}

bool startEpdRefresh() {
  if (!g_hasE6 || !g_e6Buf || !g_epdTxBuf) return false;
  if (g_state != STATE_READY) return false;

  preparePanelTxBuffer(g_e6Buf, g_epdTxBuf);
  g_state = STATE_REFRESHING;
  BaseType_t ok = xTaskCreatePinnedToCore(
    epdRefreshTask, "epd_refresh", 4096, NULL, 1, NULL, 1
  );
  if (ok != pdPASS) {
    g_state = STATE_ERROR;
    return false;
  }
  return true;
}

// ============================================================
// 8. 拍照存相簿（冷卻期也可連拍不衝突） & 長按輪轉刷新下一張
// ============================================================
bool capturePhotoToAlbum(bool saveToAlbum) {
  // 僅在「目前正在拍/處理」或「電子紙背景刷新中(32秒)」才擋，180 秒冷卻期完全允許連拍！
  if (g_epdActive || g_state == STATE_REFRESHING || g_state == STATE_CAPTURE || g_state == STATE_PROCESSING) {
    return false;
  }

  CamState prevState = g_state;
  g_state = STATE_CAPTURE;

  // 丟棄 3 幀舊影格讓測光與白平衡穩定
  for (int i = 0; i < 3; i++) {
    camera_fb_t* oldFb = esp_camera_fb_get();
    if (oldFb) esp_camera_fb_return(oldFb);
    delay(40);
  }

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb || fb->format != PIXFORMAT_RGB565) {
    if (fb) esp_camera_fb_return(fb);
    g_state = prevState;
    return false;
  }

  g_state = STATE_PROCESSING;

  uint8_t* jpgBuf = nullptr;
  size_t   jpgLen = 0;
  if (saveToAlbum) {
    frame2jpg(fb, 75, &jpgBuf, &jpgLen);
  }

  bool ok = convertRgb565ToE6(fb->buf, fb->width, fb->height, g_e6Buf, FILTERS[g_filterIdx]);
  esp_camera_fb_return(fb);

  if (!ok) {
    if (jpgBuf) free(jpgBuf);
    g_state = prevState;
    return false;
  }

  g_hasE6 = true;
  g_photoSeq++;

  if (saveToAlbum) {
    uint32_t savedId = savePhotoToAlbum(g_e6Buf, jpgBuf, jpgLen);
    if (jpgBuf) free(jpgBuf);
    g_state = prevState; // 完美保留原本的 READY 或 COOLDOWN 狀態，不干擾冷卻計時！
    if (savedId > 0) {
      triggerLedFeedback(1); // 小紅燈閃 1 下代表快門存檔成功！
      return true;
    }
    return false;
  } else {
    g_state = prevState;
    return true;
  }
}

bool switchToNextAlbumPhoto() {
  if (g_state != STATE_READY) return false;
  if (g_photoIds.empty()) {
    triggerLedFeedback(3);
    return false;
  }

  g_currentAlbumIdx = (g_currentAlbumIdx + 1) % (int)g_photoIds.size();
  uint32_t targetId = g_photoIds[g_currentAlbumIdx];
  if (!loadAlbumPhotoToE6(targetId)) return false;
  g_displayedPhotoId = targetId;
  return startEpdRefresh();
}

// ============================================================
// 9. 手機網頁（長按按鈕 2 開啟／關閉）
// ============================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-TW">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>六色電子紙吊飾相簿</title>
<style>
  body { font-family: system-ui, sans-serif; background: #12151a; color: #eef2f6; margin: 0; padding: 14px; text-align: center; }
  h2 { margin: 4px 0 10px; font-size: 19px; }
  .card { background: #1d222b; border-radius: 14px; padding: 14px; margin: 12px auto; max-width: 460px; }
  .badge { display: inline-block; padding: 5px 12px; border-radius: 999px; font-weight: bold; font-size: 13px; background: #2b3545; }
  .btn { width: 100%; padding: 12px; margin: 5px 0; border: none; border-radius: 10px; font-size: 15px; font-weight: bold; cursor: pointer; }
  .btn-sm { padding: 7px 10px; font-size: 13px; width: auto; margin: 2px; border-radius: 8px; }
  .btn-green { background: #22c55e; color: #052e16; }
  .btn-blue  { background: #3b82f6; color: #fff; }
  .btn-amber { background: #f59e0b; color: #1c1200; }
  .btn-red   { background: #ef4444; color: #fff; }
  .btn-gray  { background: #334155; color: #e2e8f0; }
  .btn:disabled { opacity: 0.45; cursor: not-allowed; }
  .row { display: flex; gap: 8px; justify-content: center; flex-wrap: wrap; }
  .hint { font-size: 12px; color: #94a3b8; margin-top: 6px; }
  canvas.prev { width: 180px; height: 180px; border-radius: 8px; border: 1px solid #334155; background: #0a0c10; }
  .album-item { display: flex; align-items: center; gap: 10px; background: #141820; border-radius: 10px; padding: 8px; margin: 8px 0; text-align: left; }
  .album-item img, .album-item canvas { width: 72px; height: 72px; border-radius: 6px; object-fit: cover; background: #000; flex-shrink: 0; }
  .album-info { flex: 1; font-size: 13px; }
</style>
</head>
<body>
  <h2>📷 六色電子紙吊飾控制台</h2>

  <div class="card">
    <div>狀態：<span id="st" class="badge">...</span>　濾鏡：<span id="flt" class="badge">...</span></div>
    <div id="cd" class="hint"></div>
    <div id="fsInfo" class="hint"></div>
    <hr style="border:0;border-top:1px solid #2d3542;margin:10px 0">
    <div class="row">
      <button id="bPrev" class="btn btn-blue" style="flex:1" onclick="post('/preview_snap')">👁️ 只拍預覽</button>
      <button id="bFlt"  class="btn btn-gray" style="flex:1" onclick="post('/next_filter')">🎨 換濾鏡</button>
    </div>
    <button id="bCap" class="btn btn-green" onclick="post('/capture')">📸 拍照存相簿（冷卻期也可連拍！）</button>
    <div class="row">
      <button id="bNext"  class="btn btn-amber" style="flex:1" onclick="post('/next_photo')">🔄 刷新下一張到電子紙</button>
      <button id="bWhite" class="btn btn-gray"  style="flex:1" onclick="post('/clear_white')">⬜ 刷全白</button>
    </div>
  </div>

  <div class="card">
    <div style="font-weight:bold;margin-bottom:6px">🖼️ 傳照片到吊飾（自動轉 240×240 六色）</div>
    <input type="file" id="fileIn" accept="image/*" style="width:100%;margin:6px 0">
    <div class="row">
      <button id="bUpSave" class="btn btn-blue" style="flex:1" onclick="uploadPhone(false)">💾 只存進相簿</button>
      <button id="bUpRef"  class="btn btn-amber" style="flex:1" onclick="uploadPhone(true)">⬆️ 存入並刷新</button>
    </div>
    <div class="hint">「只存進相簿」不受 3 分鐘冷卻限制，可一次傳多張給按鈕輪播！</div>
  </div>

  <div class="card">
    <div style="font-weight:bold;margin-bottom:6px">目前預覽 (六色模擬)</div>
    <canvas id="mainCanvas" class="prev" width="240" height="240"></canvas>
  </div>

  <div class="card">
    <div style="display:flex;justify-content:space-between;align-items:center">
      <b>📁 吊飾相簿（收照片 / 刪照片）</b>
      <button class="btn btn-sm btn-red" onclick="clearAll()">清空相簿</button>
    </div>
    <div id="albumList" class="hint">載入中...</div>
  </div>

<script>
const PAL = [
  {c:0, r:15,  g:15,  b:15},
  {c:1, r:245, g:245, b:240},
  {c:2, r:225, g:190, b:35},
  {c:3, r:175, g:35,  b:30},
  {c:5, r:35,  g:65,  b:150},
  {c:6, r:45,  g:120, b:55}
];
const CODE2RGB = {0:[15,15,15], 1:[245,245,240], 2:[225,190,35], 3:[175,35,30], 5:[35,65,150], 6:[45,120,55]};
let lastSeq = -1;
let lastAlbumSig = "";

function drawE6ToCanvas(buf, canvas) {
  const ctx = canvas.getContext('2d');
  const img = ctx.createImageData(240, 240);
  for (let i = 0; i < buf.length; i++) {
    const c1 = CODE2RGB[(buf[i] >> 4) & 0x0F] || [128,128,128];
    const c2 = CODE2RGB[buf[i] & 0x0F] || [128,128,128];
    const p = i * 8;
    img.data[p]=c1[0]; img.data[p+1]=c1[1]; img.data[p+2]=c1[2]; img.data[p+3]=255;
    img.data[p+4]=c2[0]; img.data[p+5]=c2[1]; img.data[p+6]=c2[2]; img.data[p+7]=255;
  }
  ctx.putImageData(img, 0, 0);
}

async function pollStatus() {
  try {
    const j = await (await fetch('/status')).json();
    document.getElementById('st').textContent = j.state.toUpperCase();
    document.getElementById('flt').textContent = j.filter;
    document.getElementById('cd').textContent = j.cooldown > 0 ? (`冷卻倒數：${j.cooldown} 秒`) : (j.state === 'refreshing' ? '電子紙刷新中（約 32 秒），請勿斷電...' : '就緒');
    document.getElementById('fsInfo').textContent = `相簿：${j.count} 張｜空間已用 ${(j.used/1024).toFixed(0)} / ${(j.total/1024).toFixed(0)} KB`;

    const canRef = (j.state === 'ready');
    const canSnap = (j.state === 'ready' || j.state === 'cooldown');
    document.getElementById('bCap').disabled = !canSnap;
    document.getElementById('bPrev').disabled = !canSnap;
    document.getElementById('bNext').disabled = !canRef;
    document.getElementById('bWhite').disabled = !canRef;
    document.getElementById('bUpRef').disabled = !canRef;

    if (j.seq !== lastSeq && j.hasE6) {
      lastSeq = j.seq;
      const res = await fetch('/latest.bin?t=' + Date.now());
      if (res.ok) drawE6ToCanvas(new Uint8Array(await res.arrayBuffer()), document.getElementById('mainCanvas'));
    }
    if (j.albumSig !== lastAlbumSig) {
      lastAlbumSig = j.albumSig;
      loadAlbum();
    }
  } catch (e) {}
}

async function loadAlbum() {
  const list = await (await fetch('/album')).json();
  const box = document.getElementById('albumList');
  if (!list.length) { box.innerHTML = '<div class="hint">相簿還是空的，拍一張或上傳圖片吧！</div>'; return; }
  box.innerHTML = '';
  for (const item of list.slice().reverse()) {
    const div = document.createElement('div');
    div.className = 'album-item';
    const thumb = item.jpg
      ? `<img src="/photo.jpg?id=${item.id}" alt="">`
      : `<canvas id="cv_${item.id}" width="240" height="240"></canvas>`;
    const dlBtn = item.jpg
      ? `<a href="/photo.jpg?id=${item.id}" download="photo_${item.id}.jpg" class="btn btn-sm btn-blue" style="text-decoration:none;display:inline-block">📥 下載</a>`
      : '';
    div.innerHTML = `${thumb}
      <div class="album-info">
        <div><b>照片 #${item.id}</b> ${item.current ? '<span style="color:#22c55e">(目前顯示)</span>' : ''}</div>
        <div style="margin-top:6px">
          <button class="btn btn-sm btn-green" onclick="post('/display?id=${item.id}')">🖥️ 刷新</button>
          ${dlBtn}
          <button class="btn btn-sm btn-red" onclick="delPhoto(${item.id})">🗑️ 刪</button>
        </div>
      </div>`;
    box.appendChild(div);
    if (!item.jpg) {
      fetch(`/photo.bin?id=${item.id}`).then(r=>r.arrayBuffer()).then(ab=>{
        const cv = document.getElementById('cv_' + item.id);
        if (cv) drawE6ToCanvas(new Uint8Array(ab), cv);
      });
    }
  }
}

async function post(url) { await fetch(url, { method: 'POST' }); pollStatus(); }
async function delPhoto(id) {
  if (!confirm(`確定刪除照片 #${id}？`)) return;
  await fetch(`/delete?id=${id}`, { method: 'POST' });
  lastAlbumSig = "";
  pollStatus();
}
async function clearAll() {
  if (!confirm('確定清空整本相簿？')) return;
  await fetch('/delete_all', { method: 'POST' });
  lastAlbumSig = "";
  pollStatus();
}

async function uploadPhone(alsoRefresh) {
  const f = document.getElementById('fileIn').files[0];
  if (!f) { alert('請先選一張圖片'); return; }
  const bmp = await createImageBitmap(f);
  const c = document.createElement('canvas');
  c.width = 240; c.height = 240;
  const ctx = c.getContext('2d');
  const s = Math.min(bmp.width, bmp.height);
  ctx.drawImage(bmp, (bmp.width-s)/2, (bmp.height-s)/2, s, s, 0, 0, 240, 240);
  const d = ctx.getImageData(0, 0, 240, 240).data;
  const w = new Float32Array(240*240*3);
  for (let i=0; i<240*240; i++) { w[i*3]=d[i*4]; w[i*3+1]=d[i*4+1]; w[i*3+2]=d[i*4+2]; }
  const out = new Uint8Array(240*240/2);
  for (let y=0; y<240; y++) {
    for (let x=0; x<240; x++) {
      const idx = (y*240+x)*3;
      const r=w[idx], g=w[idx+1], b=w[idx+2];
      let best=PAL[0], bd=1e18;
      for (const p of PAL) {
        const dr=r-p.r, dg=g-p.g, db=b-p.b;
        const dist = 2*dr*dr + 4*dg*dg + 3*db*db;
        if (dist < bd) { bd = dist; best = p; }
      }
      const bi = y*120 + (x>>1);
      if ((x&1)===0) out[bi] |= (best.c<<4); else out[bi] |= best.c;
      const er=(r-best.r)*0.5, eg=(g-best.g)*0.5, eb=(b-best.b)*0.5;
      const add=(nx,ny,k)=>{ if(nx>=0&&nx<240&&ny>=0&&ny<240){ const ni=(ny*240+nx)*3; w[ni]+=er*k; w[ni+1]+=eg*k; w[ni+2]+=eb*k; }};
      add(x+1,y,7/16); add(x-1,y+1,3/16); add(x,y+1,5/16); add(x+1,y+1,1/16);
    }
  }
  const url = alsoRefresh ? '/upload_e6?refresh=1' : '/upload_e6?refresh=0';
  const r = await fetch(url, { method: 'POST', headers: {'Content-Type':'application/octet-stream'}, body: out });
  if (r.ok) alert(alsoRefresh ? '已存入相簿並開始刷新電子紙！' : '已存入相簿！');
  else alert('上傳失敗：' + await r.text());
  lastAlbumSig = "";
  pollStatus();
}

setInterval(pollStatus, 1000);
pollStatus();
</script>
</body>
</html>
)rawliteral";

void registerWebRoutes() {
  if (g_serverInited) return;
  g_serverInited = true;

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
  });

  server.on("/status", HTTP_GET, []() {
    String sig = String(g_photoIds.size()) + "_" + (g_photoIds.empty() ? "0" : String(g_photoIds.back())) + "_" + String(g_currentAlbumIdx);
    String json = "{\"state\":\"" + String(stateToStr(g_state)) +
                  "\",\"cooldown\":" + String(getCooldownRemainSec()) +
                  ",\"filter\":\"" + String(FILTERS[g_filterIdx].name) +
                  "\",\"hasE6\":" + String(g_hasE6 ? "true" : "false") +
                  ",\"seq\":" + String(g_photoSeq) +
                  ",\"count\":" + String(g_photoIds.size()) +
                  ",\"used\":" + String(LittleFS.usedBytes()) +
                  ",\"total\":" + String(LittleFS.totalBytes()) +
                  ",\"albumSig\":\"" + sig + "\"}";
    server.send(200, "application/json", json);
  });

  server.on("/album", HTTP_GET, []() {
    String json = "[";
    for (size_t i = 0; i < g_photoIds.size(); i++) {
      uint32_t id = g_photoIds[i];
      if (i > 0) json += ",";
      bool hasJpg = LittleFS.exists(jpgPath(id));
      bool isCur = ((int)i == g_currentAlbumIdx);
      json += "{\"id\":" + String(id) +
              ",\"jpg\":" + String(hasJpg ? "true" : "false") +
              ",\"current\":" + String(isCur ? "true" : "false") + "}";
    }
    json += "]";
    server.send(200, "application/json", json);
  });

  server.on("/latest.bin", HTTP_GET, []() {
    if (!g_hasE6 || !g_e6Buf) { server.send(404, "text/plain", "No E6"); return; }
    server.send_P(200, "application/octet-stream", (const char*)g_e6Buf, EPD_1IN54E_FRAME_BYTES);
  });

  server.on("/photo.jpg", HTTP_GET, []() {
    uint32_t id = (uint32_t)server.arg("id").toInt();
    File f = LittleFS.open(jpgPath(id), FILE_READ);
    if (!f) { server.send(404, "text/plain", "Not found"); return; }
    server.streamFile(f, "image/jpeg");
    f.close();
  });

  server.on("/photo.bin", HTTP_GET, []() {
    uint32_t id = (uint32_t)server.arg("id").toInt();
    File f = LittleFS.open(binPath(id), FILE_READ);
    if (!f) { server.send(404, "text/plain", "Not found"); return; }
    server.streamFile(f, "application/octet-stream");
    f.close();
  });

  server.on("/preview_snap", HTTP_POST, []() {
    bool ok = capturePhotoToAlbum(false);
    server.send(ok ? 200 : 409, "text/plain", ok ? "OK" : "BUSY");
  });

  server.on("/capture", HTTP_POST, []() {
    bool ok = capturePhotoToAlbum(true);
    server.send(ok ? 200 : 409, "text/plain", ok ? "OK" : "BUSY");
  });

  server.on("/next_filter", HTTP_POST, []() {
    g_filterIdx = (g_filterIdx + 1) % FILTER_COUNT;
    triggerLedFeedback(g_filterIdx + 1);
    server.send(200, "text/plain", FILTERS[g_filterIdx].name);
  });

  server.on("/next_photo", HTTP_POST, []() {
    bool ok = switchToNextAlbumPhoto();
    server.send(ok ? 200 : 409, "text/plain", ok ? "OK" : "BUSY_OR_EMPTY");
  });

  server.on("/display", HTTP_POST, []() {
    if (g_state != STATE_READY) { server.send(409, "text/plain", "BUSY"); return; }
    uint32_t id = (uint32_t)server.arg("id").toInt();
    if (!loadAlbumPhotoToE6(id)) { server.send(404, "text/plain", "Not found"); return; }
    for (size_t i = 0; i < g_photoIds.size(); i++) {
      if (g_photoIds[i] == id) { g_currentAlbumIdx = (int)i; break; }
    }
    g_displayedPhotoId = id;
    bool ok = startEpdRefresh();
    server.send(ok ? 200 : 500, "text/plain", ok ? "OK" : "ERR");
  });

  server.on("/delete", HTTP_POST, []() {
    uint32_t id = (uint32_t)server.arg("id").toInt();
    deletePhotoById(id);
    server.send(200, "text/plain", "OK");
  });

  server.on("/delete_all", HTTP_POST, []() {
    std::vector<uint32_t> copy = g_photoIds;
    for (uint32_t id : copy) {
      LittleFS.remove(binPath(id));
      LittleFS.remove(jpgPath(id));
    }
    scanAlbum();
    server.send(200, "text/plain", "OK");
  });

  server.on("/clear_white", HTTP_POST, []() {
    if (g_state != STATE_READY) { server.send(409, "text/plain", "BUSY"); return; }
    memset(g_e6Buf, 0x11, EPD_1IN54E_FRAME_BYTES);
    g_hasE6 = true;
    g_photoSeq++;
    bool ok = startEpdRefresh();
    server.send(ok ? 200 : 500, "text/plain", ok ? "OK" : "ERR");
  });

  server.on("/upload_e6", HTTP_POST, []() {
    bool doRefresh = (server.arg("refresh") == "1");
    if (doRefresh && g_state != STATE_READY) {
      server.send(409, "text/plain", "冷卻或刷新中，請改按「只存進相簿」");
      return;
    }
    String body = server.arg("plain");
    if (body.length() != EPD_1IN54E_FRAME_BYTES) {
      server.send(400, "text/plain", "Invalid size");
      return;
    }
    const uint8_t* raw = (const uint8_t*)body.c_str();
    uint32_t id = savePhotoToAlbum(raw, nullptr, 0);
    if (id == 0) {
      server.send(500, "text/plain", "Save failed");
      return;
    }
    // 僅在非刷新期間更新預覽緩衝，避免與背景刷新衝突
    if (!g_epdActive) {
      memcpy(g_e6Buf, raw, EPD_1IN54E_FRAME_BYTES);
      g_hasE6 = true;
      g_photoSeq++;
    }
    if (doRefresh) {
      g_displayedPhotoId = id;
      scanAlbum();
      startEpdRefresh();
    }
    server.send(200, "text/plain", "OK");
  });
}

void setWifiEnabled(bool enable) {
  if (enable == g_wifiOn) return;
  if (enable) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    registerWebRoutes();
    server.begin();
    g_wifiOn = true;
    triggerLedFeedback(5);
  } else {
    server.stop();
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    g_wifiOn = false;
    triggerLedFeedback(2);
  }
}

// ============================================================
// 10. 雙按鈕短按／長按狀態機
// ============================================================
struct ButtonTracker {
  uint8_t  pin;
  uint32_t longPressMs;
  bool     pressed = false;
  bool     longHandled = false;
  uint32_t downMs = 0;
};

ButtonTracker g_btn1 = { BTN1_PIN, BTN1_LONG_MS };
ButtonTracker g_btn2 = { BTN2_PIN, BTN2_LONG_MS };

int pollOneButton(ButtonTracker& b) {
  bool isLow = (digitalRead(b.pin) == LOW);
  uint32_t now = millis();

  if (isLow) {
    if (!b.pressed) {
      b.pressed = true;
      b.longHandled = false;
      b.downMs = now;
    } else if (!b.longHandled && (now - b.downMs >= b.longPressMs)) {
      b.longHandled = true;
      return 2; // 長按
    }
  } else {
    if (b.pressed) {
      uint32_t held = now - b.downMs;
      b.pressed = false;
      if (!b.longHandled && held >= BTN_DEBOUNCE_MS) {
        return 1; // 短按
      }
    }
  }
  return 0;
}

void pollButtons() {
  if (g_epdActive) return;

  int e1 = pollOneButton(g_btn1);
  if (e1 == 1) {
    capturePhotoToAlbum(true); // 短按：純拍照存相簿（冷卻期也可連拍！）
  } else if (e1 == 2) {
    switchToNextAlbumPhoto();  // 長按 1 秒：刷新輪轉下一張到電子紙
  }

  int e2 = pollOneButton(g_btn2);
  if (e2 == 1) {
    g_filterIdx = (g_filterIdx + 1) % FILTER_COUNT;
    triggerLedFeedback(g_filterIdx + 1);
  } else if (e2 == 2) {
    setWifiEnabled(!g_wifiOn);
  }
}

// ============================================================
// 11. 相機初始化、setup() 與 loop()
// ============================================================
bool initCamera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_RGB565;
  config.frame_size   = FRAMESIZE_VGA; // 640x480
  config.fb_count     = 1;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;

  if (esp_camera_init(&config) != ESP_OK) return false;

  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_exposure_ctrl(s, 1);
    s->set_aec2(s, 1);
    s->set_gain_ctrl(s, 1);
    if (ROTATE_CAMERA_180) {
      s->set_vflip(s, 1);
      s->set_hmirror(s, 1);
    }
  }
  return true;
}

void setup() {
  pinMode(EPD_SCK_PIN, OUTPUT);
  digitalWrite(EPD_SCK_PIN, LOW);
  pinMode(EPD_PWR_PIN, OUTPUT);
  digitalWrite(EPD_PWR_PIN, LOW);

  pinMode(LED_RED_PIN, OUTPUT);
  digitalWrite(LED_RED_PIN, HIGH);

  if (!psramFound()) {
    g_state = STATE_ERROR;
    return;
  }

  g_e6Buf    = (uint8_t*)ps_malloc(EPD_1IN54E_FRAME_BYTES);
  g_epdTxBuf = (uint8_t*)ps_malloc(EPD_1IN54E_FRAME_BYTES);
  if (!g_e6Buf || !g_epdTxBuf) {
    g_state = STATE_ERROR;
    return;
  }

  if (!LittleFS.begin(true)) {
    g_state = STATE_ERROR;
    return;
  }
  scanAlbum();
  if (!g_photoIds.empty()) {
    loadAlbumPhotoToE6(g_photoIds.back());
  }

  if (!initCamera()) {
    g_state = STATE_ERROR;
    return;
  }

  if (BOOT_WIFI_ON) {
    setWifiEnabled(true);
  } else {
    WiFi.mode(WIFI_OFF);
  }

  // 最後才徹底釋放 UART0 (先 begin 再 end 解除 Core 3.x 鎖定)，交給按鈕 1 / 按鈕 2
  Serial.begin(115200);
  delay(20);
  Serial.end();
  delay(20);
  gpio_reset_pin((gpio_num_t)BTN1_PIN);
  gpio_reset_pin((gpio_num_t)BTN2_PIN);
  pinMode(BTN1_PIN, INPUT_PULLUP);
  pinMode(BTN2_PIN, INPUT_PULLUP);

  // 開機防誤觸：若通電當下剛好壓著按鈕，須放開重按才觸發
  g_btn1.pressed = g_btn1.longHandled = (digitalRead(BTN1_PIN) == LOW);
  g_btn2.pressed = g_btn2.longHandled = (digitalRead(BTN2_PIN) == LOW);

  g_state = STATE_READY;
}

void loop() {
  if (g_wifiOn) {
    server.handleClient();
  }

  if (g_state == STATE_COOLDOWN && (int32_t)(millis() - g_cooldownUntilMs) >= 0) {
    g_state = STATE_READY;
  }

  pollButtons();
  updateStatusLed();
  delay(10);
}

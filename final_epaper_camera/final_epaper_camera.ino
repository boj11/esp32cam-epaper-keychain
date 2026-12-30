/*
 * ============================================================================
 * ESP32-CAM 六色電子紙照相機吊飾 — FINAL 黃金調色＋拖曳裁切＋零共用焊接版
 * ============================================================================
 * 硬體：AI-Thinker ESP32-CAM (OV2640) + Waveshare 1.54inch e-Paper Module (E)
 *
 * 【5 組場景模式（第 1 組保留原廠 V3.1，第 2~4 組實拍調校黃金參數，第 5 組 1-bit Atkinson 黑白）】
 *   1. 原廠 V3.1 標準        ：原始 V3.1 色盤＋FS(0.50)，開機預設
 *   2. 高光人像 (Atkinson)   ：白衣／高光多時最清爽（dith=0.55, contrast=1.05, sat=0.90, temp=-5, cleanHi=18）
 *   3. 黃光人像 (Sierra Lite)：室內黃光自拍最自然（dith=0.65, contrast=1.07, bright=+8, sat=1.15, temp=-2, cleanHi=31）
 *   4. 戶外強光 (Atkinson)   ：戶外強光／人較小時最立體（dith=0.45, contrast=1.07, bright=-27, sat=1.05, temp=-9, cleanHi=31）
 *   5. 經典黑白 (Atkinson)   ：1-bit 完整灰階 Atkinson 抖動，細膩柔和不死黑！
 *
 * 【最終焊接腳位（背面朝自己、左上 RST 鍵、右邊天線）】
 *   上排 8 支：[留空(GND/R)] [按鈕2(U0T)] [按鈕1(U0R)] [空(VCC)] [按鈕共地(GND)] [空(IO0)] [空(IO16)] [電子紙VCC(3V3)]
 *   下排 8 支：[CLK(IO4)] [DC(IO2)] [RST(IO14)] [CS(IO15)] [DIN(IO13)] [PWR(IO12)] [電子紙GND+電源負極] [5V電源開關]
 *
 * 【雙按鈕操作】（拍照與刷新徹底分離，3 分鐘冷卻期也可連拍不衝突！）
 *   按鈕 1 (U0R / GPIO3)：
 *     - 短按       ：📸 拍照 → 套目前場景模式轉六色 → 存進相簿（冷卻期也能連拍！小紅燈閃 1 下）
 *     - 長按 1 秒  ：🔄 單純刷新／輪轉相簿「下一張圖片」到電子紙（受 180 秒冷卻保護）
 *   按鈕 2 (U0T / GPIO1)：
 *     - 短按       ：🎨 切換 5 組場景模式（小紅燈閃 1~5 下提示）
 *     - 長按 1.5 秒：📶 開／關 Wi-Fi 網站（EPaper_Cam / 12345678 / http://192.168.4.1）
 *
 * 【雙 LED 狀態分工（零新增零件！）】
 *   🔴 紅燈 (IO33 背面)：
 *     - 待機 (Wi-Fi 關) ：常亮（一眼確認已開機）
 *     - Wi-Fi 開啟中    ：規律閃爍（每 0.5 秒閃一次）
 *     - 拍照存檔成功    ：快閃 1 下
 *     - 切換模式 1~5    ：快閃 1~5 下
 *   ⚪ 微亮白燈 (IO4 正面閃光燈 PWM 1.6% 降亮，不刺眼且超省電)：
 *     - 電子紙刷新中(32秒)：穩定慢閃（每 0.5 秒亮/滅，提醒勿斷電）
 *     - 180 秒冷卻等待中 ：每 2 秒微閃 1 下（超省電，提醒尚不可刷圖但可連拍）
 *     - 冷卻結束就緒     ：全滅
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
#include "image_engine.h"

// ============================================================
// 1. 使用者可調參數
// ============================================================
constexpr uint32_t REFRESH_INTERVAL_MS = 180000UL; // 原廠規範：刷新間隔至少 180 秒
constexpr bool     ROTATE_CAMERA_180   = false;    // 若相機拍出來上下顛倒改 true
constexpr bool     ROTATE_PANEL_180    = false;    // 若電子紙實體裝反改 true
constexpr bool     BOOT_WIFI_ON        = false;    // false = 開機預設關閉 Wi-Fi（長按按鈕 2 開啟）
constexpr size_t   FS_RESERVE_BYTES    = 96 * 1024;

const char* AP_SSID = "EPaper_Cam";
const char* AP_PASS = "12345678";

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
#define BTN1_PIN          3  // 上排左 3 (U0R)：按鈕 1（短按連拍存相簿 / 長按刷新下一張）
#define BTN2_PIN          1  // 上排左 2 (U0T)：按鈕 2（短按切場景模式 / 長按開關 Wi-Fi）

constexpr uint32_t BTN_DEBOUNCE_MS = 40;
constexpr uint32_t BTN1_LONG_MS    = 1000;
constexpr uint32_t BTN2_LONG_MS    = 1500;

// ============================================================
// 3. 全域狀態與 PSRAM 緩衝區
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

int  g_modeIdx = 0; // 0..4（預設 1.原廠V3.1標準）
int  g_camWb   = 0; // OV2640 硬體白平衡: 0=自動, 1=晴天, 2=陰天, 3=白燈, 4=黃燈
int  g_camAe   = 0; // OV2640 硬體曝光補償: -2 .. +2

bool      g_wifiOn = false;
bool      g_serverInited = false;
WebServer server(80);

uint8_t* g_e6Buf    = nullptr; // 28,800B (PSRAM) 正向預覽／存檔
uint8_t* g_epdTxBuf = nullptr; // 28,800B (PSRAM) 背景刷新專用（零衝突）
uint8_t* g_upTmpBuf = nullptr; // 28,800B (PSRAM) 串流上傳暫存
size_t   g_upOff    = 0;
bool     g_upOk     = false;
bool     g_hasE6    = false;
uint32_t g_photoSeq = 0;

std::vector<uint32_t> g_photoIds;
uint32_t g_displayedPhotoId = 0;
int      g_currentAlbumIdx  = -1;

int      g_ledBlinkRemain    = 0;
uint32_t g_ledBlinkNextMs    = 0;
bool     g_ledBlinkOn        = false;
bool     g_ledFeedbackActive = false;

// ============================================================
// 4. 雙 LED 狀態控制（🔴 IO33 紅燈 + ⚪ IO4 微亮白燈）與狀態輔助
// ============================================================
// 紅燈回饋：先暗 120ms 拉開間距，再清脆閃爍 times 次並完整保留結尾暗拍（常亮模式下也一眼看得清！）
void triggerLedFeedback(int times) {
  if (times <= 0) return;
  g_ledBlinkRemain = times * 2 + 1; // 奇數＝先滅 1 拍，接續 亮/滅 × times
  g_ledBlinkOn = false;
  g_ledBlinkNextMs = millis();
  g_ledFeedbackActive = true;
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

  // --- (A) 🔴 背面紅燈 (IO33, LOW=亮 / HIGH=滅)：負責開機常亮、Wi-Fi 閃爍、拍照／模式回饋 ---
  if (g_ledFeedbackActive) {
    if ((int32_t)(now - g_ledBlinkNextMs) >= 0) {
      if (g_ledBlinkRemain > 0) {
        digitalWrite(LED_RED_PIN, g_ledBlinkOn ? LOW : HIGH);
        g_ledBlinkOn = !g_ledBlinkOn;
        g_ledBlinkRemain--;
        g_ledBlinkNextMs = now + 120;
      } else {
        g_ledFeedbackActive = false; // 最後一拍「滅」完整走完 120ms 才回到常亮／Wi-Fi 閃爍
      }
    }
  } else if (g_state == STATE_ERROR) {
    uint32_t phase = now % 1000;
    bool on = (phase < 100) || (phase >= 200 && phase < 300) || (phase >= 400 && phase < 500);
    digitalWrite(LED_RED_PIN, on ? LOW : HIGH);
  } else if (g_state == STATE_CAPTURE || g_state == STATE_PROCESSING) {
    static uint32_t lastCapToggle = 0;
    if (now - lastCapToggle >= 80) {
      lastCapToggle = now;
      digitalWrite(LED_RED_PIN, !digitalRead(LED_RED_PIN));
    }
  } else if (g_wifiOn) {
    // Wi-Fi 開啟中：每 0.5 秒規律閃爍
    digitalWrite(LED_RED_PIN, ((now % 1000) < 500) ? LOW : HIGH);
  } else {
    // Wi-Fi 關閉且正常運作（含待機／刷新中／冷卻中）：常亮
    digitalWrite(LED_RED_PIN, LOW);
  }

  // --- (B) ⚪ 正面微亮白燈 (IO4, PWM 1.6% 亮度)：負責電子紙刷新中／冷卻等待 ---
  // 注意：g_epdActive == true 期間由 epdRefreshTask 獨佔 IO4（傳輸完後於 32 秒顯影期間慢閃）
  if (!g_epdActive) {
    if (g_state == STATE_COOLDOWN) {
      // 180 秒冷卻期間：每 2 秒微閃 1 下（120ms 亮 / 1880ms 滅，超省電！）
      DEV_WhiteLed_Set((now % 2000) < 120);
    } else {
      // 待機就緒／拍照瞬間／錯誤狀態：全滅（拍照瞬間熄滅也避免白光干擾鏡頭！）
      DEV_WhiteLed_Set(false);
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
// 6. 電子紙背景刷新（獨立雙緩衝 + 自動處理 ROTATE_PANEL_180）
// ============================================================
void preparePanelTxBuffer(const uint8_t* srcUpright, uint8_t* dstTx) {
  if (!ROTATE_PANEL_180) {
    memcpy(dstTx, srcUpright, EPD_1IN54E_FRAME_BYTES);
    return;
  }
  for (size_t i = 0; i < EPD_1IN54E_FRAME_BYTES; i++) {
    uint8_t b = srcUpright[EPD_1IN54E_FRAME_BYTES - 1 - i];
    dstTx[i] = (uint8_t)(((b & 0x0F) << 4) | ((b >> 4) & 0x0F));
  }
}

void epdRefreshTask(void* pvParameters) {
  DEV_Module_Init();
  EPD_1IN54E_Init();
  EPD_1IN54E_Display(g_epdTxBuf);
  EPD_1IN54E_Sleep();
  vTaskDelay(pdMS_TO_TICKS(2000));
  DEV_Module_Exit();

  g_cooldownUntilMs = millis() + REFRESH_INTERVAL_MS;
  g_state = STATE_COOLDOWN;
  g_epdActive = false; // 最後才把 IO4 控制權交還給 loop() 的冷卻白燈
  vTaskDelete(NULL);
}

bool startEpdRefresh() {
  if (!g_hasE6 || !g_e6Buf || !g_epdTxBuf) return false;
  if (g_state != STATE_READY) return false;

  preparePanelTxBuffer(g_e6Buf, g_epdTxBuf);
  DEV_WhiteLed_ReleaseForSpi(); // 先在主執行緒歸還 IO4 給 SPI，零競態條件
  g_epdActive = true;
  g_state = STATE_REFRESHING;
  BaseType_t ok = xTaskCreatePinnedToCore(
    epdRefreshTask, "epd_refresh", 4096, NULL, 1, NULL, 1
  );
  if (ok != pdPASS) {
    g_epdActive = false;
    g_state = STATE_ERROR;
    return false;
  }
  return true;
}

// ============================================================
// 7. OV2640 硬體白平衡／曝光 ＋ 拍照存相簿（冷卻期也可連拍！）
// ============================================================
void applyCameraSensorSettings() {
  sensor_t* s = esp_camera_sensor_get();
  if (!s) return;
  s->set_whitebal(s, 1);
  s->set_awb_gain(s, 1);
  s->set_wb_mode(s, g_camWb);       // 0=自動, 1=晴天, 2=陰天, 3=白燈, 4=室內黃燈
  s->set_exposure_ctrl(s, 1);
  s->set_aec2(s, 1);
  s->set_ae_level(s, g_camAe);      // -2 .. +2
  s->set_gain_ctrl(s, 1);
}

bool capturePhotoToAlbum(bool saveToAlbum) {
  if (g_epdActive || g_state == STATE_REFRESHING || g_state == STATE_CAPTURE || g_state == STATE_PROCESSING) {
    return false;
  }

  CamState prevState = g_state;
  g_state = STATE_CAPTURE;
  DEV_WhiteLed_Set(false); // 拍照瞬間確保正面微亮白燈熄滅，避免干擾測光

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

  bool ok = convertRgb565WithPreset(fb->buf, fb->width, fb->height, g_e6Buf, g_modeIdx);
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
    g_state = prevState; // 完美維持 READY 或 COOLDOWN，絕不打斷冷卻計時
    if (savedId > 0) {
      triggerLedFeedback(1); // 小紅燈閃 1 下確認存檔
      return true;
    }
    return false;
  } else {
    g_state = prevState;
    return true;
  }
}

bool switchToNextAlbumPhoto() {
  if (g_state != STATE_READY) {
    triggerLedFeedback(3); // 冷卻中或忙碌：紅燈快閃 3 下提醒
    return false;
  }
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
// 8. 手機網頁（內建手指拖曳縮放裁切＋5 組場景模式即時預覽＋相簿）
// ============================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-TW">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>六色電子紙吊飾控制台</title>
<style>
  * { box-sizing: border-box; }
  body { font-family: system-ui, sans-serif; background: #101318; color: #eef2f6; margin: 0; padding: 12px; text-align: center; }
  h2 { margin: 4px 0 10px; font-size: 19px; }
  .card { background: #1a2029; border-radius: 14px; padding: 13px; margin: 10px auto; max-width: 470px; }
  .badge { display: inline-block; padding: 4px 10px; border-radius: 999px; font-weight: bold; font-size: 12px; background: #2b3545; margin: 2px; }
  .btn { width: 100%; padding: 11px; margin: 4px 0; border: none; border-radius: 10px; font-size: 14px; font-weight: bold; cursor: pointer; }
  .btn-sm { padding: 7px 10px; font-size: 12px; width: auto; margin: 2px; border-radius: 8px; }
  .btn-green { background: #22c55e; color: #052e16; }
  .btn-blue  { background: #3b82f6; color: #fff; }
  .btn-amber { background: #f59e0b; color: #1c1200; }
  .btn-red   { background: #ef4444; color: #fff; }
  .btn-gray  { background: #334155; color: #e2e8f0; }
  .btn:disabled { opacity: 0.4; cursor: not-allowed; }
  .row { display: flex; gap: 6px; justify-content: center; flex-wrap: wrap; }
  .mode-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; margin: 8px 0; }
  .mbtn { padding: 9px 6px; border: 2px solid #2d3748; border-radius: 9px; background: #131820; color: #cbd5e1; font-size: 12px; font-weight: bold; cursor: pointer; }
  .mbtn.active { border-color: #22c55e; background: #143322; color: #fff; }
  .ctrl { text-align: left; font-size: 12px; margin: 6px 0; color: #cbd5e1; }
  .ctrl-head { display: flex; justify-content: space-between; }
  input[type=range] { width: 100%; accent-color: #3b82f6; }
  select { background: #242c38; color: #fff; border: 1px solid #3f4b5e; border-radius: 6px; padding: 5px 8px; font-size: 12px; }
  .hint { font-size: 12px; color: #94a3b8; margin-top: 5px; }
  .crop-pair { display: flex; gap: 8px; justify-content: center; align-items: center; flex-wrap: wrap; margin: 8px 0; }
  .crop-box { width: 196px; height: 196px; border: 2px solid #22c55e; border-radius: 8px; overflow: hidden; touch-action: none; background: #fff; position: relative; }
  .crop-box canvas, canvas.prev { width: 196px; height: 196px; display: block; border-radius: 6px; background: #0a0c10; }
  canvas.prev { border: 1px solid #334155; image-rendering: pixelated; margin: 0 auto; }
  .album-item { display: flex; align-items: center; gap: 10px; background: #131820; border-radius: 10px; padding: 8px; margin: 8px 0; text-align: left; }
  .album-item img, .album-item canvas { width: 72px; height: 72px; border-radius: 6px; object-fit: cover; background: #000; flex-shrink: 0; }
  .album-info { flex: 1; font-size: 13px; }
</style>
</head>
<body>
  <h2>📷 六色電子紙吊飾控制台</h2>

  <!-- 相機控制與場景模式 -->
  <div class="card">
    <div>
      <span id="st" class="badge">...</span>
      <span id="flt" class="badge">...</span>
    </div>
    <div id="cd" class="hint"></div>
    <div id="fsInfo" class="hint"></div>

    <div class="mode-grid" id="camModes"></div>

    <div class="row" style="justify-content:space-between;background:#131820;padding:8px 10px;border-radius:10px;margin:6px 0;font-size:12px">
      <label>鏡頭白平衡
        <select id="camWb" onchange="setCamHw()">
          <option value="0">自動</option>
          <option value="4">室內黃燈</option>
          <option value="3">白光辦公室</option>
          <option value="1">戶外晴天</option>
          <option value="2">陰天</option>
        </select>
      </label>
      <label>鏡頭曝光
        <select id="camAe" onchange="setCamHw()">
          <option value="-2">-2 (暗)</option>
          <option value="-1">-1</option>
          <option value="0" selected>0 (標準)</option>
          <option value="1">+1</option>
          <option value="2">+2 (亮)</option>
        </select>
      </label>
    </div>

    <div class="row">
      <button id="bPrev" class="btn btn-blue" style="flex:1" onclick="post('/preview_snap')">👁️ 只拍預覽</button>
      <button id="bCap"  class="btn btn-green" style="flex:1" onclick="post('/capture')">📸 連拍存相簿</button>
    </div>
    <div class="row">
      <button id="bNext"  class="btn btn-amber" style="flex:1" onclick="post('/next_photo')">🔄 刷新下一張</button>
      <button id="bWhite" class="btn btn-gray"  style="flex:1" onclick="post('/clear_white')">⬜ 刷全白</button>
    </div>

    <div style="margin-top:8px">
      <div class="hint" style="margin-bottom:4px">相機最近預覽</div>
      <canvas id="camCanvas" class="prev" width="240" height="240"></canvas>
    </div>
  </div>

  <!-- 手機傳圖：手指拖曳裁切 + 秒出即時預覽 -->
  <div class="card">
    <div style="font-weight:bold;margin-bottom:6px">🖼️ 手機傳圖（手指拖曳對齊主角＋即時預覽！）</div>
    <input type="file" id="fileIn" accept="image/*" style="width:100%;margin:6px 0">

    <div id="cropEditor" style="display:none">
      <div class="crop-pair">
        <div>
          <div class="hint" style="margin-bottom:3px">👆 拖曳調整位置</div>
          <div class="crop-box" id="cropBox"><canvas id="cropCv" width="240" height="240"></canvas></div>
        </div>
        <div>
          <div class="hint" style="margin-bottom:3px">✨ 即時六色預覽</div>
          <canvas id="upPrevCv" class="prev" width="240" height="240"></canvas>
        </div>
      </div>

      <div class="ctrl">
        <div class="ctrl-head"><span>縮放倍率</span><span id="vZ">1.00x</span></div>
        <input type="range" id="rZoom" min="0.5" max="3.0" step="0.02" value="1.0" oninput="onCropChange()">
      </div>
      <div class="row" style="margin-bottom:6px">
        <button class="btn btn-sm btn-gray" onclick="resetCrop(false)">置中填滿</button>
        <button class="btn btn-sm btn-gray" onclick="resetCrop(true)">完整留白邊</button>
      </div>

      <div class="mode-grid" id="upModes"></div>

      <div class="ctrl">
        <div class="ctrl-head"><span>微調亮度（依照片明暗微調）</span><span id="vBr">0</span></div>
        <input type="range" id="rBr" min="-35" max="35" step="1" value="0" oninput="renderUpPreview()">
      </div>
      <div class="ctrl">
        <div class="ctrl-head"><span>微調色溫（負值去黃）</span><span id="vTp">0</span></div>
        <input type="range" id="rTp" min="-25" max="25" step="1" value="0" oninput="renderUpPreview()">
      </div>

      <div class="row" style="margin-top:8px">
        <button id="bUpSave" class="btn btn-blue" style="flex:1" onclick="sendPacked(false)">💾 存進相簿 (0.1秒)</button>
        <button id="bUpRef"  class="btn btn-amber" style="flex:1" onclick="sendPacked(true)">⬆️ 存入並刷新螢幕</button>
      </div>
    </div>
    <div class="hint">選完照片後，用手指在左框拖曳對齊位置、在右框秒看成品再上傳！</div>
  </div>

  <!-- 吊飾相簿 -->
  <div class="card">
    <div style="display:flex;justify-content:space-between;align-items:center">
      <b>📁 吊飾相簿（收照片 / 刪照片）</b>
      <button class="btn btn-sm btn-red" onclick="clearAll()">清空相簿</button>
    </div>
    <div id="albumList" class="hint">載入中...</div>
  </div>

<script>
// 與 ESP32 image_engine.h 100% 同步的 V3.1 黃金參數與色盤
const PAL = [
  {c:0, r:15,  g:15,  b:15},
  {c:1, r:245, g:245, b:240},
  {c:2, r:225, g:190, b:35},
  {c:3, r:175, g:35,  b:30},
  {c:5, r:35,  g:65,  b:150},
  {c:6, r:45,  g:120, b:55}
];
const CODE2RGB = {0:[15,15,15], 1:[245,245,240], 2:[225,190,35], 3:[175,35,30], 5:[35,65,150], 6:[45,120,55]};
const PRESETS = [
  { name:"1.原廠V3.1標準",       k:"v31",    dith:0.50, contrast:1.05, bright:0,   sat:1.00, temp:0,  shp:0, cleanHi:0,  mono:false },
  { name:"2.高光人像(Atkinson)", k:"atk",    dith:0.55, contrast:1.05, bright:0,   sat:0.90, temp:-5, shp:1, cleanHi:18, mono:false },
  { name:"3.黃光人像(Sierra)",   k:"sierra", dith:0.65, contrast:1.07, bright:8,   sat:1.15, temp:-2, shp:1, cleanHi:31, mono:false },
  { name:"4.戶外強光(Atkinson)", k:"atk",    dith:0.45, contrast:1.07, bright:-27, sat:1.05, temp:-9, shp:1, cleanHi:31, mono:false },
  { name:"5.經典黑白(Atkinson)", k:"atk",    dith:0.75, contrast:1.06, bright:5,   sat:1.00, temp:0,  shp:1, cleanHi:0,  mono:true  }
];
const clamp255 = v => v < 0 ? 0 : (v > 255 ? 255 : v);

let camModeIdx = 0, upModeIdx = 0;
let lastSeq = -1, lastAlbumSig = "", hwSynced = false;

// 手機裁切狀態
let upImg = null, upObjUrl = null, cX = 0, cY = 0, cZoom = 1.0, cFit = false;
let upPacked = null;
let dragOn = false, dSX = 0, dSY = 0, dOX = 0, dOY = 0, pinchDist0 = 0, pinchZoom0 = 1;

function buildModeGrids() {
  const cg = document.getElementById('camModes');
  const ug = document.getElementById('upModes');
  cg.innerHTML = ''; ug.innerHTML = '';
  PRESETS.forEach((p, i) => {
    const b1 = document.createElement('button');
    b1.className = 'mbtn' + (i === camModeIdx ? ' active' : '');
    if (i === PRESETS.length - 1 && PRESETS.length % 2 === 1) b1.style.gridColumn = 'span 2';
    b1.textContent = p.name; b1.id = 'cm_' + i;
    b1.onclick = () => post('/set_mode?m=' + i);
    cg.appendChild(b1);

    const b2 = document.createElement('button');
    b2.className = 'mbtn' + (i === upModeIdx ? ' active' : '');
    if (i === PRESETS.length - 1 && PRESETS.length % 2 === 1) b2.style.gridColumn = 'span 2';
    b2.textContent = p.name; b2.id = 'um_' + i;
    b2.onclick = () => {
      upModeIdx = i;
      updateUpModeUI();
      document.getElementById('rBr').value = 0;
      document.getElementById('rTp').value = 0;
      renderUpPreview();
    };
    ug.appendChild(b2);
  });
}

function updateCamModeUI(idx) {
  camModeIdx = idx;
  for (let i = 0; i < PRESETS.length; i++) {
    const el = document.getElementById('cm_' + i);
    if (el) el.className = 'mbtn' + (i === idx ? ' active' : '');
  }
}
function updateUpModeUI() {
  for (let i = 0; i < PRESETS.length; i++) {
    const el = document.getElementById('um_' + i);
    if (el) el.className = 'mbtn' + (i === upModeIdx ? ' active' : '');
  }
}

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

function drawCropBox() {
  const ctx = document.getElementById('cropCv').getContext('2d');
  ctx.fillStyle = '#ffffff';
  ctx.fillRect(0, 0, 240, 240);
  if (!upImg) return;
  const base = cFit ? Math.min(240 / upImg.width, 240 / upImg.height)
                    : Math.max(240 / upImg.width, 240 / upImg.height);
  const s = base * cZoom;
  const dw = upImg.width * s, dh = upImg.height * s;
  ctx.drawImage(upImg, (240 - dw) / 2 + cX, (240 - dh) / 2 + cY, dw, dh);
}

function onCropChange() {
  cZoom = +document.getElementById('rZoom').value;
  document.getElementById('vZ').textContent = cZoom.toFixed(2) + 'x';
  drawCropBox();
  renderUpPreview();
}

function resetCrop(fit) {
  cFit = fit; cX = 0; cY = 0; cZoom = 1.0;
  document.getElementById('rZoom').value = '1.0';
  onCropChange();
}

// 在手機瀏覽器端以與 ESP32 完全一致的 V3.1 + Atkinson / Sierra Lite 秒算預覽與成品
function renderUpPreview() {
  if (!upImg) return;
  const P = PRESETS[upModeIdx];
  const brOff = +document.getElementById('rBr').value;
  const tpOff = +document.getElementById('rTp').value;
  document.getElementById('vBr').textContent = brOff;
  document.getElementById('vTp').textContent = tpOff;

  const raw = document.getElementById('cropCv').getContext('2d').getImageData(0, 0, 240, 240).data;
  const w = new Float32Array(57600 * 3);
  const totBr = P.bright + brOff, totTp = P.temp + tpOff;

  for (let i = 0; i < 57600; i++) {
    let r = raw[i*4]   + totBr + totTp;
    let g = raw[i*4+1] + totBr + totTp * 0.25;
    let b = raw[i*4+2] + totBr - totTp * 0.85;
    if (P.mono) {
      let luma = 0.299*r + 0.587*g + 0.114*b;
      luma = (luma - 128) * P.contrast + 128;
      r = g = b = luma;
    } else {
      const gray = 0.299*r + 0.587*g + 0.114*b;
      r = gray + (r - gray) * P.sat;
      g = gray + (g - gray) * P.sat;
      b = gray + (b - gray) * P.sat;
      r = (r - 128) * P.contrast + 128;
      g = (g - 128) * P.contrast + 128;
      b = (b - 128) * P.contrast + 128;
      if (P.cleanHi > 0) {
        const lum = 0.299*r + 0.587*g + 0.114*b;
        const hiS = 255 - P.cleanHi * 2;
        if (lum > hiS) {
          const t = Math.min(1, (lum - hiS) / Math.max(1, P.cleanHi * 1.4));
          r += (248 - r) * t; g += (248 - g) * t; b += (245 - b) * t;
        }
      }
    }
    w[i*3] = clamp255(r); w[i*3+1] = clamp255(g); w[i*3+2] = clamp255(b);
  }

  if (P.shp > 0) {
    const cp = new Float32Array(w);
    const k = P.shp === 1 ? (1/12) : (1/8);
    for (let y = 1; y < 239; y++) {
      for (let x = 1; x < 239; x++) {
        const p = (y*240 + x)*3;
        for (let c = 0; c < 3; c++) {
          const ctr = cp[p+c];
          const nb = cp[p-3+c] + cp[p+3+c] + cp[p-720+c] + cp[p+720+c];
          w[p+c] = clamp255(ctr + (ctr*4 - nb) * k);
        }
      }
    }
  }

  const out = new Uint8Array(28800);
  const strength = P.k === 'atk' ? Math.min(1.0, P.dith * 1.35) : P.dith;
  const addE = (nx, ny, er, eg, eb, f) => {
    if (nx >= 0 && nx < 240 && ny < 240) {
      const ni = (ny*240 + nx)*3;
      w[ni] += er*f; w[ni+1] += eg*f; w[ni+2] += eb*f;
    }
  };

  const serpentine = (P.k !== 'v31');
  for (let y = 0; y < 240; y++) {
    const l2r = !serpentine || ((y & 1) === 0), dir = l2r ? 1 : -1;
    for (let x = l2r ? 0 : 239; x !== (l2r ? 240 : -1); x += dir) {
      const p = (y*240 + x)*3;
      const r = clamp255(w[p]), g = clamp255(w[p+1]), b = clamp255(w[p+2]);
      let best = PAL[0], er = 0, eg = 0, eb = 0;
      if (P.mono) {
        best = (r >= 128) ? PAL[1] : PAL[0];
        const target = (best === PAL[1]) ? 255 : 0;
        er = eg = eb = (r - target) * strength;
      } else {
        let bd = 1e18;
        for (const pc of PAL) {
          const dr = r - pc.r, dg = g - pc.g, db = b - pc.b;
          const d = 2*dr*dr + 4*dg*dg + 3*db*db;
          if (d < bd) { bd = d; best = pc; }
        }
        er = (r - best.r) * strength; eg = (g - best.g) * strength; eb = (b - best.b) * strength;
      }
      const bi = y*120 + (x >> 1);
      if ((x & 1) === 0) out[bi] |= (best.c << 4); else out[bi] |= best.c;
      if (P.k === 'atk') {
        const f = 1/8;
        addE(x+dir, y, er,eg,eb, f); addE(x+2*dir, y, er,eg,eb, f);
        addE(x-dir, y+1, er,eg,eb, f); addE(x, y+1, er,eg,eb, f); addE(x+dir, y+1, er,eg,eb, f);
        addE(x, y+2, er,eg,eb, f);
      } else if (P.k === 'sierra') {
        addE(x+dir, y, er,eg,eb, 0.5); addE(x-dir, y+1, er,eg,eb, 0.25); addE(x, y+1, er,eg,eb, 0.25);
      } else {
        addE(x+dir, y, er,eg,eb, 7/16); addE(x-dir, y+1, er,eg,eb, 3/16);
        addE(x, y+1, er,eg,eb, 5/16); addE(x+dir, y+1, er,eg,eb, 1/16);
      }
    }
  }
  upPacked = out;
  drawE6ToCanvas(out, document.getElementById('upPrevCv'));
}

async function sendPacked(alsoRefresh) {
  if (!upPacked) { alert('請先選一張圖片'); return; }
  const fd = new FormData();
  fd.append('e6', new Blob([upPacked], { type: 'application/octet-stream' }), 'img.bin');
  const r = await fetch(`/upload_e6?refresh=${alsoRefresh ? 1 : 0}`, { method: 'POST', body: fd });
  if (r.ok) alert(alsoRefresh ? '已存入相簿並開始刷新電子紙！' : '已存入相簿！');
  else alert('失敗：' + await r.text());
  lastAlbumSig = "";
  pollStatus();
}

async function setCamHw() {
  const wb = document.getElementById('camWb').value;
  const ae = document.getElementById('camAe').value;
  await fetch(`/set_cam?wb=${wb}&ae=${ae}`, { method: 'POST' });
}

async function pollStatus() {
  try {
    const j = await (await fetch('/status')).json();
    document.getElementById('st').textContent = j.state.toUpperCase();
    document.getElementById('flt').textContent = j.modeName;
    document.getElementById('cd').textContent = j.cooldown > 0
      ? (`冷卻倒數：${j.cooldown} 秒（仍可連拍存相簿與手機傳圖）`)
      : (j.state === 'refreshing' ? '電子紙刷新中（約 32 秒），請勿斷電...' : '就緒');
    document.getElementById('fsInfo').textContent = `相簿：${j.count} 張｜Flash 已用 ${(j.used/1024).toFixed(0)} / ${(j.total/1024).toFixed(0)} KB`;
    updateCamModeUI(j.modeIdx);
    if (!hwSynced) {
      hwSynced = true;
      document.getElementById('camWb').value = String(j.wb);
      document.getElementById('camAe').value = String(j.ae);
    }

    const canRef  = (j.state === 'ready');
    const canSnap = (j.state === 'ready' || j.state === 'cooldown');
    document.getElementById('bCap').disabled   = !canSnap;
    document.getElementById('bPrev').disabled  = !canSnap;
    document.getElementById('bNext').disabled  = !canRef;
    document.getElementById('bWhite').disabled = !canRef;
    if (document.getElementById('bUpRef')) document.getElementById('bUpRef').disabled = !canRef;

    if (j.seq !== lastSeq && j.hasE6) {
      lastSeq = j.seq;
      const res = await fetch('/latest.bin?t=' + Date.now());
      if (res.ok) drawE6ToCanvas(new Uint8Array(await res.arrayBuffer()), document.getElementById('camCanvas'));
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
  if (!list.length) { box.innerHTML = '<div class="hint">相簿還是空的，拍一張或傳張美圖進來吧！</div>'; return; }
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

async function post(url) {
  const r = await fetch(url, { method: 'POST' });
  if (r.status === 409) alert('電子紙刷新中或 180 秒冷卻中（或相簿為空），請稍候再試！');
  pollStatus();
}
async function delPhoto(id) {
  if (!confirm(`確定刪除照片 #${id}？`)) return;
  await fetch(`/delete?id=${id}`, { method: 'POST' });
  lastAlbumSig = ""; pollStatus();
}
async function clearAll() {
  if (!confirm('確定清空整本相簿？')) return;
  await fetch('/delete_all', { method: 'POST' });
  lastAlbumSig = ""; pollStatus();
}

// 綁定手機觸控拖曳 + 雙指縮放 + 電腦滑鼠拖曳
document.getElementById('fileIn').onchange = e => {
  const f = e.target.files[0]; if (!f) return;
  if (upObjUrl) URL.revokeObjectURL(upObjUrl);
  upObjUrl = URL.createObjectURL(f);
  const img = new Image();
  img.onload = () => {
    upImg = img;
    document.getElementById('cropEditor').style.display = 'block';
    resetCrop(false);
  };
  img.src = upObjUrl;
};

const cb = document.getElementById('cropBox');
const scaleRatio = 240 / 196;
cb.addEventListener('mousedown', e => { dragOn = true; dSX = e.clientX; dSY = e.clientY; dOX = cX; dOY = cY; });
window.addEventListener('mousemove', e => { if (!dragOn) return; cX = dOX + (e.clientX - dSX) * scaleRatio; cY = dOY + (e.clientY - dSY) * scaleRatio; drawCropBox(); });
window.addEventListener('mouseup', () => { if (dragOn) { dragOn = false; renderUpPreview(); } });

cb.addEventListener('touchstart', e => {
  e.preventDefault();
  if (e.touches.length === 1) {
    dragOn = true; dSX = e.touches[0].clientX; dSY = e.touches[0].clientY; dOX = cX; dOY = cY;
  } else if (e.touches.length === 2) {
    dragOn = false;
    pinchDist0 = Math.hypot(e.touches[0].clientX - e.touches[1].clientX, e.touches[0].clientY - e.touches[1].clientY);
    pinchZoom0 = cZoom;
  }
}, { passive: false });
cb.addEventListener('touchmove', e => {
  e.preventDefault();
  if (e.touches.length === 1 && dragOn) {
    cX = dOX + (e.touches[0].clientX - dSX) * scaleRatio;
    cY = dOY + (e.touches[0].clientY - dSY) * scaleRatio;
    drawCropBox();
  } else if (e.touches.length === 2 && pinchDist0 > 0) {
    const dist = Math.hypot(e.touches[0].clientX - e.touches[1].clientX, e.touches[0].clientY - e.touches[1].clientY);
    cZoom = Math.max(0.5, Math.min(3.0, pinchZoom0 * (dist / pinchDist0)));
    document.getElementById('rZoom').value = cZoom.toFixed(2);
    document.getElementById('vZ').textContent = cZoom.toFixed(2) + 'x';
    drawCropBox();
  }
}, { passive: false });
cb.addEventListener('touchend', () => { dragOn = false; pinchDist0 = 0; renderUpPreview(); });

buildModeGrids();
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
                  ",\"modeIdx\":" + String(g_modeIdx) +
                  ",\"modeName\":\"" + String(PRESET_MODES[g_modeIdx].name) +
                  "\",\"wb\":" + String(g_camWb) +
                  ",\"ae\":" + String(g_camAe) +
                  ",\"hasE6\":" + String(g_hasE6 ? "true" : "false") +
                  ",\"seq\":" + String(g_photoSeq) +
                  ",\"count\":" + String(g_photoIds.size()) +
                  ",\"used\":" + String(LittleFS.usedBytes()) +
                  ",\"total\":" + String(LittleFS.totalBytes()) +
                  ",\"albumSig\":\"" + sig + "\"}";
    server.send(200, "application/json", json);
  });

  server.on("/set_mode", HTTP_POST, []() {
    int m = server.arg("m").toInt();
    if (m >= 0 && m < IMG_MODE_COUNT) {
      g_modeIdx = m;
      triggerLedFeedback(g_modeIdx + 1);
    }
    server.send(200, "text/plain", PRESET_MODES[g_modeIdx].name);
  });

  server.on("/set_cam", HTTP_POST, []() {
    if (server.hasArg("wb")) g_camWb = constrain(server.arg("wb").toInt(), 0, 4);
    if (server.hasArg("ae")) g_camAe = constrain(server.arg("ae").toInt(), -2, 2);
    applyCameraSensorSettings();
    server.send(200, "text/plain", "OK");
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

  // 串流接收 28,800B 成品圖寫入 PSRAM（0.1 秒完成，不佔內部 DRAM）
  server.on(
    "/upload_e6", HTTP_POST,
    []() {
      bool doRefresh = (server.arg("refresh") == "1");
      if (!g_upOk || g_upOff != EPD_1IN54E_FRAME_BYTES) {
        server.send(400, "text/plain", "檔案大小不符");
        return;
      }
      if (doRefresh && g_state != STATE_READY) {
        server.send(409, "text/plain", "冷卻或刷新中，請改按「存進相簿」");
        return;
      }
      uint32_t id = savePhotoToAlbum(g_upTmpBuf, nullptr, 0);
      if (id == 0) { server.send(500, "text/plain", "Save failed"); return; }
      if (!g_epdActive) {
        memcpy(g_e6Buf, g_upTmpBuf, EPD_1IN54E_FRAME_BYTES);
        g_hasE6 = true;
        g_photoSeq++;
      }
      if (doRefresh) {
        g_displayedPhotoId = id;
        scanAlbum();
        startEpdRefresh();
      }
      server.send(200, "text/plain", "OK");
    },
    []() {
      HTTPUpload& up = server.upload();
      if (up.status == UPLOAD_FILE_START) {
        g_upOff = 0;
        g_upOk  = (g_upTmpBuf != nullptr);
      } else if (up.status == UPLOAD_FILE_WRITE) {
        if (g_upOk && (g_upOff + up.currentSize <= EPD_1IN54E_FRAME_BYTES)) {
          memcpy(g_upTmpBuf + g_upOff, up.buf, up.currentSize);
          g_upOff += up.currentSize;
        } else {
          g_upOk = false;
        }
      }
    }
  );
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
// 9. 雙按鈕短按／長按狀態機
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
    g_modeIdx = (g_modeIdx + 1) % IMG_MODE_COUNT;
    triggerLedFeedback(g_modeIdx + 1); // 閃 1~5 下提示場景模式
  } else if (e2 == 2) {
    setWifiEnabled(!g_wifiOn);
  }
}

// ============================================================
// 10. 相機初始化、setup() 與 loop()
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

  applyCameraSensorSettings();
  sensor_t* s = esp_camera_sensor_get();
  if (s && ROTATE_CAMERA_180) {
    s->set_vflip(s, 1);
    s->set_hmirror(s, 1);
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
  g_upTmpBuf = (uint8_t*)ps_malloc(EPD_1IN54E_FRAME_BYTES);
  if (!g_e6Buf || !g_epdTxBuf || !g_upTmpBuf) {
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
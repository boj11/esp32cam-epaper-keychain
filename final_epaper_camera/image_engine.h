#ifndef _IMAGE_ENGINE_H_
#define _IMAGE_ENGINE_H_

#include <Arduino.h>
#include <stdint.h>
#include "EPD_1in54e.h"

// 原廠 V3.1 實測六色色盤（索引 0..5）
struct V31Color {
  uint8_t epdCode;
  uint8_t r, g, b;
};

static const V31Color V31_PAL[6] = {
  { EPD_1IN54E_BLACK,   15,  15,  15 }, // 0: 黑
  { EPD_1IN54E_WHITE,  245, 245, 240 }, // 1: 白
  { EPD_1IN54E_YELLOW, 225, 190,  35 }, // 2: 黃
  { EPD_1IN54E_RED,    175,  35,  30 }, // 3: 紅
  { EPD_1IN54E_BLUE,    35,  65, 150 }, // 4: 藍 (0x5)
  { EPD_1IN54E_GREEN,   45, 120,  55 }  // 5: 綠 (0x6)
};

enum DitherKernel {
  KERNEL_FS_V31   = 0, // 原廠 V3.1 單向 Floyd-Steinberg
  KERNEL_ATKINSON = 1, // D: Atkinson 6/8 誤差擴散（高光人像／戶外強光／1-bit 經典黑白）
  KERNEL_SIERRA   = 2  // C: Sierra Lite 3 鄰居誤差擴散（室內黃光人像）
};

struct PresetMode {
  const char*  name;
  DitherKernel kernel;
  float        dith;      // 基準抖動強度（Atkinson 內部會自動 ×1.35，上限 1.0）
  float        contrast;
  float        bright;
  float        sat;
  float        temp;      // 負值去黃
  int          shp;       // 0=關, 1=柔和 1/12, 2=中 1/8
  int          cleanHi;   // 亮部溫和提白防黑點
  bool         mono;
};

constexpr int IMG_MODE_COUNT = 5;

// 第 1 組固定保留原廠 V3.1；第 2~4 組為 PC Lab 實拍調校黃金參數；第 5 組為修正版 1-bit Atkinson 黑白
static const PresetMode PRESET_MODES[IMG_MODE_COUNT] = {
  // 1. 原廠 V3.1 標準（開機預設）
  { "1.原廠V3.1標準",       KERNEL_FS_V31,   0.50f, 1.05f,   0.0f, 1.00f,  0.0f, 0,  0, false },
  // 2. 高光人像（白色高光多時，Atkinson）
  { "2.高光人像(Atkinson)", KERNEL_ATKINSON, 0.55f, 1.05f,   0.0f, 0.90f, -5.0f, 1, 18, false },
  // 3. 黃光人像（室內黃光自拍，Sierra Lite）
  { "3.黃光人像(Sierra)",   KERNEL_SIERRA,   0.65f, 1.07f,   8.0f, 1.15f, -2.0f, 1, 31, false },
  // 4. 戶外強光（戶外背景亮/人較小，Atkinson）
  { "4.戶外強光(Atkinson)", KERNEL_ATKINSON, 0.45f, 1.07f, -27.0f, 1.05f, -9.0f, 1, 31, false },
  // 5. 經典黑白（全強度 1-bit Atkinson，完整保留中間灰階不死黑！）
  { "5.經典黑白(Atkinson)", KERNEL_ATKINSON, 0.75f, 1.06f,   5.0f, 1.00f,  0.0f, 1,  0, true  }
};

static inline float clamp255f(float v) {
  return (v < 0.0f) ? 0.0f : ((v > 255.0f) ? 255.0f : v);
}

static inline uint8_t nearestV31Color(float r, float g, float b) {
  uint8_t best = 0;
  float bestD = 1e18f;
  for (uint8_t c = 0; c < 6; c++) {
    float dr = r - V31_PAL[c].r;
    float dg = g - V31_PAL[c].g;
    float db = b - V31_PAL[c].b;
    float d = 2.0f * dr * dr + 4.0f * dg * dg + 3.0f * db * db;
    if (d < bestD) { bestD = d; best = c; }
  }
  return best;
}

// ============================================================
// 將 OV2640 640x480 RGB565 中央 480x480 2x2 縮放為 240x240 並走選定模式管線
// ============================================================
static bool convertRgb565WithPreset(const uint8_t* rgb565Buf, int srcW, int srcH,
                                    uint8_t* outPacked, int modeIdx) {
  if (srcW < 480 || srcH < 480 || !rgb565Buf || !outPacked) return false;
  if (modeIdx < 0 || modeIdx >= IMG_MODE_COUNT) modeIdx = 0;
  const PresetMode& P = PRESET_MODES[modeIdx];

  const int W = 240, H = 240;
  float* work = (float*)ps_malloc(W * H * 3 * sizeof(float));
  if (!work) return false;

  int xOff = (srcW - 480) / 2;
  int yOff = (srcH - 480) / 2;

  // 1. 2x2 平均縮小 + 亮度/色溫/飽和/對比 + 亮部溫和提白 (cleanHi)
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
      float r = sumR * 0.25f + P.bright + P.temp;
      float g = sumG * 0.25f + P.bright + P.temp * 0.25f;
      float b = sumB * 0.25f + P.bright - P.temp * 0.85f;

      if (P.mono) {
        // 黑白模式先轉精確灰階再調對比，避免彩色通道誤差互相干擾
        float luma = 0.299f * r + 0.587f * g + 0.114f * b;
        luma = (luma - 128.0f) * P.contrast + 128.0f;
        r = g = b = luma;
      } else {
        float gray = 0.299f * r + 0.587f * g + 0.114f * b;
        r = gray + (r - gray) * P.sat;
        g = gray + (g - gray) * P.sat;
        b = gray + (b - gray) * P.sat;

        r = (r - 128.0f) * P.contrast + 128.0f;
        g = (g - 128.0f) * P.contrast + 128.0f;
        b = (b - 128.0f) * P.contrast + 128.0f;

        if (P.cleanHi > 0) {
          float lum = 0.299f * r + 0.587f * g + 0.114f * b;
          float hiStart = 255.0f - P.cleanHi * 2.0f;
          if (lum > hiStart) {
            float denom = P.cleanHi * 1.4f;
            if (denom < 1.0f) denom = 1.0f;
            float t = (lum - hiStart) / denom;
            if (t > 1.0f) t = 1.0f;
            r = r + (248.0f - r) * t;
            g = g + (248.0f - g) * t;
            b = b + (245.0f - b) * t;
          }
        }
      }

      size_t wi = ((size_t)y * W + x) * 3;
      work[wi + 0] = clamp255f(r);
      work[wi + 1] = clamp255f(g);
      work[wi + 2] = clamp255f(b);
    }
    if ((y & 31) == 0) yield();
  }

  // 2. 柔和微銳化 (1/12 或 1/8)
  if (P.shp > 0) {
    float* cp = (float*)ps_malloc(W * H * 3 * sizeof(float));
    if (cp) {
      memcpy(cp, work, W * H * 3 * sizeof(float));
      float k = (P.shp == 1) ? (1.0f / 12.0f) : (1.0f / 8.0f);
      for (int y = 1; y < H - 1; y++) {
        for (int x = 1; x < W - 1; x++) {
          size_t p = ((size_t)y * W + x) * 3;
          for (int c = 0; c < 3; c++) {
            float ctr = cp[p + c];
            float nb  = cp[p - 3 + c] + cp[p + 3 + c] + cp[p - W * 3 + c] + cp[p + W * 3 + c];
            work[p + c] = clamp255f(ctr + (ctr * 4.0f - nb) * k);
          }
        }
      }
      free(cp);
    }
  }

  // 3. 誤差擴散並直接打包 28,800 bytes
  memset(outPacked, 0, EPD_1IN54E_FRAME_BYTES);
  bool serpentine = (P.kernel != KERNEL_FS_V31);
  float strength = P.dith;
  if (P.kernel == KERNEL_ATKINSON) {
    strength = (P.dith * 1.35f > 1.0f) ? 1.0f : (P.dith * 1.35f);
  }

  auto addErr = [&](int nx, int ny, float er, float eg, float eb, float f) {
    if (nx < 0 || nx >= W || ny >= H) return;
    size_t ni = ((size_t)ny * W + nx) * 3;
    work[ni + 0] += er * f;
    work[ni + 1] += eg * f;
    work[ni + 2] += eb * f;
  };

  for (int y = 0; y < H; y++) {
    bool l2r = !serpentine || ((y & 1) == 0);
    int dir  = l2r ? 1 : -1;
    int startX = l2r ? 0 : (W - 1);
    int endX   = l2r ? W : -1;

    for (int x = startX; x != endX; x += dir) {
      size_t wi = ((size_t)y * W + x) * 3;
      float r = clamp255f(work[wi + 0]);
      float g = clamp255f(work[wi + 1]);
      float b = clamp255f(work[wi + 2]);

      uint8_t best;
      float er, eg, eb;
      if (P.mono) {
        // 1-bit 純灰階量化（以 0 與 255 為準做完整 Atkinson 誤差擴散，細膩不死黑！）
        best = (r >= 128.0f) ? 1 : 0;
        float target = (best == 1) ? 255.0f : 0.0f;
        er = eg = eb = (r - target) * strength;
      } else {
        best = nearestV31Color(r, g, b);
        er = (r - V31_PAL[best].r) * strength;
        eg = (g - V31_PAL[best].g) * strength;
        eb = (b - V31_PAL[best].b) * strength;
      }

      uint8_t code = V31_PAL[best].epdCode;
      size_t bi = (size_t)y * 120 + (x >> 1);
      if ((x & 1) == 0) outPacked[bi] |= (code << 4);
      else              outPacked[bi] |= (code & 0x0F);

      if (P.kernel == KERNEL_ATKINSON) {
        constexpr float F = 1.0f / 8.0f;
        addErr(x + dir,     y,     er, eg, eb, F);
        addErr(x + 2 * dir, y,     er, eg, eb, F);
        addErr(x - dir,     y + 1, er, eg, eb, F);
        addErr(x,           y + 1, er, eg, eb, F);
        addErr(x + dir,     y + 1, er, eg, eb, F);
        addErr(x,           y + 2, er, eg, eb, F);
      } else if (P.kernel == KERNEL_SIERRA) {
        addErr(x + dir, y,     er, eg, eb, 0.50f);
        addErr(x - dir, y + 1, er, eg, eb, 0.25f);
        addErr(x,       y + 1, er, eg, eb, 0.25f);
      } else {
        addErr(x + dir, y,     er, eg, eb, 7.0f / 16.0f);
        addErr(x - dir, y + 1, er, eg, eb, 3.0f / 16.0f);
        addErr(x,       y + 1, er, eg, eb, 5.0f / 16.0f);
        addErr(x + dir, y + 1, er, eg, eb, 1.0f / 16.0f);
      }
    }
    if ((y & 31) == 0) yield();
  }

  free(work);
  return true;
}

#endif

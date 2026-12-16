#ifndef _DEV_CONFIG_H_
#define _DEV_CONFIG_H_

#include <Arduino.h>
#include <stdint.h>
#include <stdio.h>

#define UBYTE   uint8_t
#define UWORD   uint16_t
#define UDOUBLE uint32_t

/**
 * AI-Thinker ESP32-CAM 終極零共用焊接腳位
 * 下排 6 支腳全給電子紙，上排 U0R/U0T 獨立給按鈕 1/2，BUSY 不接改安全固定延時
 **/
#define EPD_SCK_PIN     4   // 下排左 1: IO4  (CLK，與正面閃光燈共用；非傳輸時降亮當狀態燈)
#define EPD_DC_PIN      2   // 下排左 2: IO2  (DC)
#define EPD_RST_PIN     14  // 下排左 3: IO14 (RST)
#define EPD_CS_PIN      15  // 下排左 4: IO15 (CS)
#define EPD_MOSI_PIN    13  // 下排左 5: IO13 (DIN)
#define EPD_PWR_PIN     12  // 下排左 6: IO12 (PWR - 模組內建 100k 下拉，開機安全)
#define EPD_BUSY_PIN    -1  // 不接 BUSY，改由程式安全等待 32 秒

// 正面閃光燈降亮狀態燈參數（使用 LEDC Channel 4 / Timer 2，避開相機 Channel 0 / Timer 0）
#define LED_WHITE_PIN        EPD_SCK_PIN
#define LED_WHITE_LEDC_CH    4
#define LED_WHITE_LEDC_FREQ  5000
#define LED_WHITE_LEDC_BITS  8
#define LED_WHITE_DIM_DUTY   4   // 0~255，4 約 1.6% 亮度（柔和微亮不刺眼、耗電 < 2mA）

#define GPIO_PIN_SET    1
#define GPIO_PIN_RESET  0

#define DEV_Digital_Write(_pin, _value) digitalWrite(_pin, (_value) == 0 ? LOW : HIGH)
#define DEV_Digital_Read(_pin)          digitalRead(_pin)
#define DEV_Delay_ms(__xms)             delay(__xms)

UBYTE DEV_Module_Init(void);
void GPIO_Mode(UWORD GPIO_Pin, UWORD Mode);
void DEV_SPI_WriteByte(UBYTE data);
UBYTE DEV_SPI_ReadByte(void);
void DEV_SPI_Write_nByte(UBYTE *pData, UDOUBLE len);
void DEV_Module_Exit(void);
void DEV_WhiteLed_Set(bool on);
void DEV_WhiteLed_ReleaseForSpi(void);

#endif
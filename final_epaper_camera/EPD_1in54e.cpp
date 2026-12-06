#include "EPD_1in54e.h"
#include "Debug.h"

static void EPD_1IN54E_SendCommand(UBYTE reg)
{
    DEV_Digital_Write(EPD_DC_PIN, 0);
    DEV_Digital_Write(EPD_CS_PIN, 0);
    DEV_SPI_WriteByte(reg);
    DEV_Digital_Write(EPD_CS_PIN, 1);
}

static void EPD_1IN54E_SendData(UBYTE data)
{
    DEV_Digital_Write(EPD_DC_PIN, 1);
    DEV_Digital_Write(EPD_CS_PIN, 0);
    DEV_SPI_WriteByte(data);
    DEV_Digital_Write(EPD_CS_PIN, 1);
}

static void EPD_1IN54E_SendData2(const UBYTE *buf, uint32_t Len)
{
    DEV_Digital_Write(EPD_DC_PIN, 1);
    DEV_Digital_Write(EPD_CS_PIN, 0);
    DEV_SPI_Write_nByte((UBYTE *)buf, Len);
    DEV_Digital_Write(EPD_CS_PIN, 1);
}

// 分段延時，確保 FreeRTOS 背景任務（狀態燈閃爍與手機網頁）全程流暢
static void EPD_1IN54E_SafeWaitMs(uint32_t totalMs)
{
#if EPD_BUSY_PIN >= 0
    uint32_t startMs = millis();
    while (!DEV_Digital_Read(EPD_BUSY_PIN)) {
        DEV_Delay_ms(20);
        if (millis() - startMs > 45000UL) break;
    }
    DEV_Delay_ms(20);
#else
    uint32_t elapsed = 0;
    while (elapsed < totalMs) {
        uint32_t step = (totalMs - elapsed > 50) ? 50 : (totalMs - elapsed);
        DEV_Delay_ms(step);
        elapsed += step;
    }
#endif
}

static void EPD_1IN54E_Reset(void)
{
    DEV_Digital_Write(EPD_RST_PIN, 0);
    DEV_Delay_ms(20);
    DEV_Digital_Write(EPD_RST_PIN, 1);
    DEV_Delay_ms(20);
    EPD_1IN54E_SafeWaitMs(200);
}

static void EPD_1IN54E_TurnOnDisplay(void)
{
    EPD_1IN54E_SendCommand(0x04); // Power ON
    EPD_1IN54E_SafeWaitMs(500);

    EPD_1IN54E_SendCommand(0x12); // Display Refresh (約 27 秒，固定安全等 32 秒)
    EPD_1IN54E_SendData(0x00);
    DEV_Delay_ms(10);
    EPD_1IN54E_SafeWaitMs(32000);

    EPD_1IN54E_SendCommand(0x02); // Power OFF
    EPD_1IN54E_SendData(0x00);
    EPD_1IN54E_SafeWaitMs(1000);
}

void EPD_1IN54E_Init(void)
{
    EPD_1IN54E_Reset();
    EPD_1IN54E_SafeWaitMs(100);

    EPD_1IN54E_SendCommand(0xE9);
    EPD_1IN54E_SendData(0x01);
}

void EPD_1IN54E_Clear(UBYTE color)
{
    UWORD Width = (EPD_1IN54E_WIDTH % 2 == 0) ? (EPD_1IN54E_WIDTH / 2) : (EPD_1IN54E_WIDTH / 2 + 1);
    UWORD Height = EPD_1IN54E_HEIGHT;

    EPD_1IN54E_SendCommand(0x10);
    for (UWORD j = 0; j < Height; j++) {
        for (UWORD i = 0; i < Width; i++) {
            EPD_1IN54E_SendData((color << 4) | color);
        }
        if ((j & 15) == 0) yield();
    }

    EPD_1IN54E_TurnOnDisplay();
}

void EPD_1IN54E_Display(const UBYTE *Image)
{
    UWORD Width = (EPD_1IN54E_WIDTH % 2 == 0) ? (EPD_1IN54E_WIDTH / 2) : (EPD_1IN54E_WIDTH / 2 + 1);
    UWORD Height = EPD_1IN54E_HEIGHT;

    EPD_1IN54E_SendCommand(0x10);
    for (UWORD j = 0; j < Height; j++) {
        for (UWORD i = 0; i < Width; i++) {
            EPD_1IN54E_SendData(Image[i + j * Width]);
        }
        if ((j & 15) == 0) yield();
    }

    EPD_1IN54E_TurnOnDisplay();
}

void EPD_1IN54E_Sleep(void)
{
    EPD_1IN54E_SendCommand(0x07);
    EPD_1IN54E_SendData(0xA5);
}

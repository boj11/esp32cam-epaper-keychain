#include "DEV_Config.h"

static bool s_whiteLedAttached = false;
static bool s_whiteLedOn       = false;

void DEV_WhiteLed_Set(bool on)
{
    if (on) {
        if (!s_whiteLedAttached) {
            ledcAttachChannel(LED_WHITE_PIN, LED_WHITE_LEDC_FREQ, LED_WHITE_LEDC_BITS, LED_WHITE_LEDC_CH);
            s_whiteLedAttached = true;
            s_whiteLedOn = false;
        }
        if (!s_whiteLedOn) {
            ledcWrite(LED_WHITE_PIN, LED_WHITE_DIM_DUTY);
            s_whiteLedOn = true;
        }
    } else {
        if (s_whiteLedAttached) {
            if (s_whiteLedOn) {
                ledcWrite(LED_WHITE_PIN, 0);
                s_whiteLedOn = false;
            }
        } else {
            digitalWrite(LED_WHITE_PIN, LOW);
            s_whiteLedOn = false;
        }
    }
}

void DEV_WhiteLed_ReleaseForSpi(void)
{
    if (s_whiteLedAttached) {
        ledcWrite(LED_WHITE_PIN, 0);
        ledcDetach(LED_WHITE_PIN);
        s_whiteLedAttached = false;
    }
    s_whiteLedOn = false;
    pinMode(EPD_SCK_PIN, OUTPUT);
    digitalWrite(EPD_SCK_PIN, LOW);
}

void GPIO_Config(void)
{
    // 先解除白燈 PWM 並確保 IO4 (CLK/正面閃光燈) 歸還給 SPI 且為低電位
    DEV_WhiteLed_ReleaseForSpi();

#if EPD_BUSY_PIN >= 0
    pinMode(EPD_BUSY_PIN, INPUT);
#endif

    pinMode(EPD_RST_PIN, OUTPUT);
    pinMode(EPD_DC_PIN, OUTPUT);
    pinMode(EPD_PWR_PIN, OUTPUT);
    pinMode(EPD_MOSI_PIN, OUTPUT);
    pinMode(EPD_CS_PIN, OUTPUT);

    digitalWrite(EPD_CS_PIN, HIGH);
    digitalWrite(EPD_DC_PIN, HIGH);
    digitalWrite(EPD_SCK_PIN, LOW);
    digitalWrite(EPD_PWR_PIN, HIGH); // 開啟電子紙模組電源
    delay(20);
}

void GPIO_Mode(UWORD GPIO_Pin, UWORD Mode)
{
    if (Mode == 0) {
        pinMode(GPIO_Pin, INPUT);
    } else {
        pinMode(GPIO_Pin, OUTPUT);
    }
}

UBYTE DEV_Module_Init(void)
{
    GPIO_Config();
    return 0;
}

void DEV_SPI_WriteByte(UBYTE data)
{
    for (int i = 0; i < 8; i++)
    {
        if ((data & 0x80) == 0) digitalWrite(EPD_MOSI_PIN, GPIO_PIN_RESET);
        else                    digitalWrite(EPD_MOSI_PIN, GPIO_PIN_SET);

        data <<= 1;
        digitalWrite(EPD_SCK_PIN, GPIO_PIN_SET);
        digitalWrite(EPD_SCK_PIN, GPIO_PIN_RESET);
    }
}

UBYTE DEV_SPI_ReadByte(void)
{
    UBYTE j = 0xff;
    GPIO_Mode(EPD_MOSI_PIN, 0);
    for (int i = 0; i < 8; i++)
    {
        j = j << 1;
        if (digitalRead(EPD_MOSI_PIN)) j = j | 0x01;
        else                           j = j & 0xfe;

        digitalWrite(EPD_SCK_PIN, GPIO_PIN_SET);
        digitalWrite(EPD_SCK_PIN, GPIO_PIN_RESET);
    }
    GPIO_Mode(EPD_MOSI_PIN, 1);
    return j;
}

void DEV_SPI_Write_nByte(UBYTE *pData, UDOUBLE len)
{
    for (UDOUBLE i = 0; i < len; i++)
        DEV_SPI_WriteByte(pData[i]);
}

void DEV_Module_Exit(void)
{
    // 關閉所有輸出避免倒灌，並透過 PWR 徹底切斷電子紙模組電源 (0 耗電)
    DEV_WhiteLed_ReleaseForSpi();
    digitalWrite(EPD_MOSI_PIN, LOW);
    digitalWrite(EPD_CS_PIN, LOW);
    digitalWrite(EPD_DC_PIN, LOW);
    digitalWrite(EPD_RST_PIN, LOW);
    digitalWrite(EPD_PWR_PIN, LOW);
}
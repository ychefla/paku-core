#pragma once

// Include secrets (WiFi and MQTT credentials)
// Copy include/secrets.h.template to include/secrets.h and fill in your credentials
#include "secrets.h"


#define WIFI_CONNECT_WAIT_MAX        (30 * 1000)

#define NTP_SERVER1                  "pool.ntp.org"
#define NTP_SERVER2                  "time.nist.gov"
#define GMT_OFFSET_SEC               0
#define DAY_LIGHT_OFFSET_SEC         0
// if CUSTOM_TIMEZONE is not defined then TIMEZONE API used based on IP, check zones.h
// #define CUSTOM_TIMEZONE             "Europe/London"

/* Automatically update local time */
#define GET_TIMEZONE_API             "https://ipapi.co/timezone/"

/*ESP32S3*/
// =============================================================================
// Board-specific pin definitions
// =============================================================================

#if defined(DEVICE_LILYGO_T_DISPLAY_S3)
// --- LilyGo T-Display S3 (ST7789V SPI LCD) ---

#define PIN_LCD_BL                   38

#define PIN_LCD_D0                   39
#define PIN_LCD_D1                   40
#define PIN_LCD_D2                   41
#define PIN_LCD_D3                   42
#define PIN_LCD_D4                   45
#define PIN_LCD_D5                   46
#define PIN_LCD_D6                   47
#define PIN_LCD_D7                   48

#define PIN_POWER_ON                 15

#define PIN_LCD_RES                  5
#define PIN_LCD_CS                   6
#define PIN_LCD_DC                   7
#define PIN_LCD_WR                   8
#define PIN_LCD_RD                   9

#define PIN_BUTTON_1                 0
#define PIN_BUTTON_2                 14
#define PIN_BAT_VOLT                 4

#define PIN_IIC_SCL                  17
#define PIN_IIC_SDA                  18

#define PIN_TOUCH_INT                16   // Not used — no touch hardware on this board (free GPIO)
#define PIN_TOUCH_RES                21   // Not used — no touch hardware on this board (free GPIO)

/* External expansion */
#define PIN_SD_CMD                   13
#define PIN_SD_CLK                   11
#define PIN_SD_D0                    12

// =============================================================================
// P2 connector  (top→bottom, antenna end→USB end)
// Pin order as labeled on PCB: 3V · 1 · 2 · 3 · 10 · 11 · 12 · 13 · NC · NC · G · +5V
// =============================================================================
// NRF24L01+ and IR transmitter run on 5 V — use the +5V pin at the BOTTOM of P2.
//   3V   (top)    — 3.3 V, available
//   G1   → NRF24 CE
//   G2   → NRF24 CSN
//   G3   → NRF24 IRQ  (GPIO3 is a strapping pin; NRF24 IRQ idles HIGH = OK)
//   G10  → NRF24 SCK
//   G11  → NRF24 MOSI
//   G12  → NRF24 MISO
//   G13  → IR DATA
//   NC
//   NC
//   G    → GND  (NRF24 GND, IR GND)
//   +5V  (bottom) → NRF24 VCC, IR VCC

/* NRF24L01+ for MiLight/MIBO control */
#define PIN_NRF24_CE                 1    // Chip Enable
#define PIN_NRF24_CSN                2    // SPI Chip Select
#define PIN_NRF24_IRQ                3    // Interrupt (active LOW, idles HIGH — safe on strapping pin)
#define PIN_NRF24_SCK                10   // SPI Clock
#define PIN_NRF24_MOSI               11   // SPI MOSI
#define PIN_NRF24_MISO               12   // SPI MISO

/* MaxxFan IR LED — follows the NRF24 bundle on the left connector */
#define PIN_IR_LED                   13   // IR transmitter DATA

// =============================================================================
// P1 connector — rows 1-4 (top = antenna end)
// =============================================================================
// Relay module connects to the top rows of P1:
//   GND  (row 1 or 2) → Relay GND
//   G43  (row 3)      → Relay IN1  (GPIO43 = CLK_OUT1; free when USB CDC active)
//   G44  (row 4)      → Relay IN2  (GPIO44 = CLK_OUT2; free when USB CDC active)
// GPIO43/44 are also accessible via the JST Qwiic connector at the bottom of the board.

/* 2-channel relay module */
#define PIN_RELAY_1                  43   // Relay channel 1 control (active LOW typical)
#define PIN_RELAY_2                  44   // Relay channel 2 control (active LOW typical)

#elif defined(DEVICE_WAVESHARE_LCD_4_3) || defined(DEVICE_WAVESHARE_LCD_5)
// =============================================================================
// Waveshare ESP32-S3-Touch-LCD-4.3 / 5 — Common pins
// =============================================================================
// Both boards share the same PCB family. Pin data sourced from the
// Espressif ESP32_Display_Panel library and Waveshare demo code.
// Confidence: HIGH for I2C, Touch, SD, RS485, CAN.  LCD RGB bus pins
// verified against ESP32_Display_Panel board profile for these SKUs.

/* I2C bus (shared: touch GT911 @ 0x5D, IO expander CH422G @ 0x24,
   and on the 5" board: RTC PCF85063A @ 0x51) */
#define PIN_IIC_SDA                  8
#define PIN_IIC_SCL                  9

/* GT911 capacitive touch */
#define PIN_TOUCH_INT                4    // Touch interrupt (active LOW)
// Note: Touch RESET is on CH422G EXIO1 (not a direct GPIO)

/* CH422G I2C IO expander (addr 0x24) — directly addressable GPIOs:
   EXIO1 = TP_RST (touch reset)
   EXIO2 = LCD_BL (backlight enable)
   EXIO3 = LCD_RST (LCD reset)
   EXIO4 = SD_CS (SD card chip select)
   EXIO5 = USB_SEL (USB path selection)             */
#define CH422G_I2C_ADDR              0x24
#define CH422G_EXIO_TP_RST           1    // Touch panel reset
#define CH422G_EXIO_LCD_BL           2    // LCD backlight
#define CH422G_EXIO_LCD_RST          3    // LCD reset
#define CH422G_EXIO_SD_CS            4    // SD card chip-select
#define CH422G_EXIO_USB_SEL          5    // USB path selection

/* SD card (directly wired GPIOs — CS via CH422G EXIO4 above) */
#define PIN_SD_CMD                   11   // SPI MOSI
#define PIN_SD_CLK                   12   // SPI CLK
#define PIN_SD_D0                    13   // SPI MISO

/* RS485 transceiver */
#define PIN_RS485_TX                 15
#define PIN_RS485_RX                 16

/* CAN / TWAI transceiver */
#define PIN_CAN_TX                   20
#define PIN_CAN_RX                   19

/* MaxxFan IR LED (connect external IR LED here) */
#define PIN_IR_LED                   43   // GPIO43 (shared with UART header TX on 4.3")

/* NRF24L01+ for MiLight/MIBO control (no dedicated pins on Waveshare —
   reuse SD SPI bus when SD card is not active; CE/CSN on UART header) */
#define PIN_NRF24_CE                 43   // GPIO43 (UART header TX)
#define PIN_NRF24_CSN                44   // GPIO44 (UART header RX)
#define PIN_NRF24_SCK                12   // SPI CLK (shared with SD_CLK)
#define PIN_NRF24_MOSI               11   // SPI MOSI (shared with SD_CMD)
#define PIN_NRF24_MISO               13   // SPI MISO (shared with SD_D0)

/* ST7262 RGB LCD bus (800×480, RGB565 parallel)
   Defined here for reference; the RGB LCD driver is not yet implemented. */
#define PIN_LCD_HSYNC                46
#define PIN_LCD_VSYNC                3
#define PIN_LCD_DE                   5
#define PIN_LCD_PCLK                 7
/* Blue [4:0] */
#define PIN_LCD_B0                   14
#define PIN_LCD_B1                   38
#define PIN_LCD_B2                   18
#define PIN_LCD_B3                   17
#define PIN_LCD_B4                   10
/* Green [5:0] */
#define PIN_LCD_G0                   39
#define PIN_LCD_G1                   0
#define PIN_LCD_G2                   45
#define PIN_LCD_G3                   48
#define PIN_LCD_G4                   47
#define PIN_LCD_G5                   21
/* Red [4:0] */
#define PIN_LCD_R0                   1
#define PIN_LCD_R1                   2
#define PIN_LCD_R2                   42
#define PIN_LCD_R3                   41
#define PIN_LCD_R4                   40

// ---- Board-specific extras ----

#if defined(DEVICE_WAVESHARE_LCD_4_3)
/* External UART header (PH2.0 connector) */
#define PIN_UART_EXT_TX              43
#define PIN_UART_EXT_RX              44
/* External ADC header (PH2.0 connector) */
#define PIN_ADC_EXT                  6    // ADC1_CH5 on ESP32-S3

#elif defined(DEVICE_WAVESHARE_LCD_5)
/* PCF85063A RTC on the shared I2C bus */
#define PCF85063A_I2C_ADDR           0x51
/* Isolated IO is routed through CH422G — no extra direct GPIOs */
#endif  // DEVICE_WAVESHARE_LCD_4_3 / _5

#elif defined(DEVICE_ESP32_CH340C_30PIN)
// =============================================================================
// Generic ESP32 30-pin dev board (CH340C USB-serial)
// =============================================================================
// GPIO2  = onboard LED (active HIGH)
// GPIO4  = flow sensor (reserved)
// Adjust these pin assignments to match your wiring.

/* MaxxFan IR LED */
#define PIN_IR_LED                   25   // GPIO25 — connect IR LED here

/* NRF24L01+ for MiLight/MIBO control (VSPI bus) */
#define PIN_NRF24_CE                 22   // Chip Enable
#define PIN_NRF24_CSN                21   // SPI Chip Select
#define PIN_NRF24_SCK                18   // VSPI SCK
#define PIN_NRF24_MOSI               23   // VSPI MOSI
#define PIN_NRF24_MISO               19   // VSPI MISO

/* Mitsubishi CN105 heat pump — UART2 via BSS138 level shifter (docs/heatpump/) */
#define PIN_HP_RX                    16   // ← heat pump TX (CN105 pin 4)
#define PIN_HP_TX                    17   // → heat pump RX (CN105 pin 5)

#elif defined(DEVICE_ESP32_S3_HEADLESS)
// =============================================================================
// ESP32-S3 N16R8 headless dev board
// =============================================================================
// GPIO35-37 are taken by the octal PSRAM — do not use.
// No peripherals wired yet (Ruuvi tags are BLE only).

#endif  // Board selection

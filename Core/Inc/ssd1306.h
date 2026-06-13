#ifndef __SSD1306_H
#define __SSD1306_H

#include "main.h"
#include "ssd1306_fonts.h"
#include <stdint.h>
#include <string.h>

/* I2C 句柄：使用 I2C3 */
#define SSD1306_I2C_PORT        hi2c3
extern I2C_HandleTypeDef        SSD1306_I2C_PORT;

/* OLED I2C 地址（7位地址 0x3C 左移 1 位） */
#define SSD1306_I2C_ADDR        (0x3C << 1)

/* 屏幕尺寸 */
#define SSD1306_WIDTH           128
#define SSD1306_HEIGHT          64

/* 颜色定义 */
typedef enum {
    Black = 0x00,   // 像素灭
    White = 0x01    // 像素亮
} SSD1306_COLOR;

/* 错误码 */
typedef enum {
    SSD1306_OK   = 0x00,
    SSD1306_ERR  = 0x01
} SSD1306_Error_t;

/* 接口函数 */
void SSD1306_Init(void);
void SSD1306_Fill(SSD1306_COLOR color);
void SSD1306_UpdateScreen(void);
void SSD1306_DrawPixel(uint8_t x, uint8_t y, SSD1306_COLOR color);
char SSD1306_WriteChar(char ch, FontDef Font, SSD1306_COLOR color);
char SSD1306_WriteString(char* str, FontDef Font, SSD1306_COLOR color);
void SSD1306_SetCursor(uint8_t x, uint8_t y);

#endif

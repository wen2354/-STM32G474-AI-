#include "ssd1306.h"

/* 显存：128 列 × 8 页 = 1024 字节 */
static uint8_t SSD1306_Buffer[SSD1306_WIDTH * SSD1306_HEIGHT / 8];

/* 当前光标位置 */
static uint16_t CurrentX = 0;
static uint16_t CurrentY = 0;

/* 写命令 */
static void ssd1306_WriteCmd(uint8_t cmd) {
    HAL_I2C_Mem_Write(&SSD1306_I2C_PORT, SSD1306_I2C_ADDR, 0x00, 1, &cmd, 1, 100);
}

/* 写数据（一次写整个显存） */
static void ssd1306_WriteData(uint8_t* data, uint16_t size) {
    HAL_I2C_Mem_Write(&SSD1306_I2C_PORT, SSD1306_I2C_ADDR, 0x40, 1, data, size, 1000);
}

/* 初始化序列 */
void SSD1306_Init(void) {
    HAL_Delay(100);

    ssd1306_WriteCmd(0xAE);  // 关显示
    ssd1306_WriteCmd(0x20);  // 设置内存寻址模式
    ssd1306_WriteCmd(0x10);  // 页寻址模式
    ssd1306_WriteCmd(0xB0);  // 起始页 0
    ssd1306_WriteCmd(0xC8);  // COM 扫描方向反向
    ssd1306_WriteCmd(0x00);  // 列低 4 位
    ssd1306_WriteCmd(0x10);  // 列高 4 位
    ssd1306_WriteCmd(0x40);  // 起始行 0
    ssd1306_WriteCmd(0x81);  // 对比度
    ssd1306_WriteCmd(0xFF);
    ssd1306_WriteCmd(0xA1);  // 段重映射（左右翻转）
    ssd1306_WriteCmd(0xA6);  // 正常显示
    ssd1306_WriteCmd(0xA8);  // 多路复用比
    ssd1306_WriteCmd(0x3F);  // 1/64
    ssd1306_WriteCmd(0xA4);  // 输出跟随显存
    ssd1306_WriteCmd(0xD3);  // 显示偏移
    ssd1306_WriteCmd(0x00);
    ssd1306_WriteCmd(0xD5);  // 时钟分频
    ssd1306_WriteCmd(0xF0);
    ssd1306_WriteCmd(0xD9);  // 预充电周期
    ssd1306_WriteCmd(0x22);
    ssd1306_WriteCmd(0xDA);  // COM 引脚配置
    ssd1306_WriteCmd(0x12);
    ssd1306_WriteCmd(0xDB);  // VCOMH 电压
    ssd1306_WriteCmd(0x20);
    ssd1306_WriteCmd(0x8D);  // 电荷泵
    ssd1306_WriteCmd(0x14);  // 启用
    ssd1306_WriteCmd(0xAF);  // 开显示

    SSD1306_Fill(Black);
    SSD1306_UpdateScreen();
    CurrentX = 0;
    CurrentY = 0;
}

/* 填充整屏颜色 */
void SSD1306_Fill(SSD1306_COLOR color) {
    uint32_t i;
    for (i = 0; i < sizeof(SSD1306_Buffer); i++) {
        SSD1306_Buffer[i] = (color == Black) ? 0x00 : 0xFF;
    }
}

/* 把显存刷到屏幕 */
void SSD1306_UpdateScreen(void) {
    uint8_t i;
    for (i = 0; i < 8; i++) {
        ssd1306_WriteCmd(0xB0 + i);
        ssd1306_WriteCmd(0x00);
        ssd1306_WriteCmd(0x10);
        ssd1306_WriteData(&SSD1306_Buffer[SSD1306_WIDTH * i], SSD1306_WIDTH);
    }
}

/* 画单点 */
void SSD1306_DrawPixel(uint8_t x, uint8_t y, SSD1306_COLOR color) {
    if (x >= SSD1306_WIDTH || y >= SSD1306_HEIGHT) return;
    if (color == White) {
        SSD1306_Buffer[x + (y / 8) * SSD1306_WIDTH] |= 1 << (y % 8);
    } else {
        SSD1306_Buffer[x + (y / 8) * SSD1306_WIDTH] &= ~(1 << (y % 8));
    }
}

/* 写字符 */
char SSD1306_WriteChar(char ch, FontDef Font, SSD1306_COLOR color) {
    uint32_t i, b, j;
    if (ch < 32 || ch > 126) return 0;
    if (SSD1306_WIDTH < (CurrentX + Font.FontWidth) ||
        SSD1306_HEIGHT < (CurrentY + Font.FontHeight)) {
        return 0;
    }
    for (i = 0; i < Font.FontHeight; i++) {
        b = Font.data[(ch - 32) * Font.FontHeight + i];
        for (j = 0; j < Font.FontWidth; j++) {
            if ((b << j) & 0x8000) {
                SSD1306_DrawPixel(CurrentX + j, CurrentY + i, (SSD1306_COLOR)color);
            } else {
                SSD1306_DrawPixel(CurrentX + j, CurrentY + i, (SSD1306_COLOR)!color);
            }
        }
    }
    CurrentX += Font.FontWidth;
    return ch;
}

/* 写字符串 */
char SSD1306_WriteString(char* str, FontDef Font, SSD1306_COLOR color) {
    while (*str) {
        if (SSD1306_WriteChar(*str, Font, color) != *str) return *str;
        str++;
    }
    return *str;
}

/* 设置光标 */
void SSD1306_SetCursor(uint8_t x, uint8_t y) {
    CurrentX = x;
    CurrentY = y;
}

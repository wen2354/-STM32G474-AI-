/*
 * ssd1306_fonts.h
 *
 *  Created on: 2026年5月22日
 *      Author: wenkang
 */

#ifndef __SSD1306_FONTS_H
#define __SSD1306_FONTS_H
#include <stdint.h>
typedef struct {
    const uint8_t FontWidth;
    uint8_t FontHeight;
    const uint16_t *data;
} FontDef;
extern FontDef Font_7x10;



#endif /* INC_SSD1306_FONTS_H_ */

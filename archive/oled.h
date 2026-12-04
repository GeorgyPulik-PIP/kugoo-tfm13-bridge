#ifndef OLED_H
#define OLED_H

#include <stdint.h>

void OLED_Init(void);
void OLED_Clear(void);
void OLED_Flush(void);
void OLED_Puts(int col, int page, const char *s);

#endif
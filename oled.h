#ifndef H_OLED
#define H_OLDE

#include <stdint.h>

bool oled_init();                                          // false if the display doesn't ACK
void oled_clear();                                         // clears the framebuffer only
void oled_print(uint8_t x, uint8_t page, const char* s);   // x: pixel column 0-127, page: row 0-7 (8 px each)
void oled_flush();                                         // sends the framebuffer to the display
#endif

#ifndef WS2812_H
#define WS2812_H

#include "stdint.h"

// 灯数
#define PIXEL_NUM_1 19
#define NUM_1 (24 * PIXEL_NUM_1 + 224) // Reset 280us / 1.25us = 224

#define PIXEL_NUM_2 19
#define NUM_2 (24 * PIXEL_NUM_2 + 224) // Reset 280us / 1.25us = 224

#define PIXEL_NUM_3 19
#define NUM_3 (24 * PIXEL_NUM_3 + 224) // Reset 280us / 1.25us = 224

#define PIXEL_NUM_4 19
#define NUM_4 (24 * PIXEL_NUM_4 + 224) // Reset 280us / 1.25us = 224

#define PIXEL_NUM_R_SIGN 8
#define NUM_R_SIGN (24 * PIXEL_NUM_R_SIGN + 224) // Reset 280us / 1.25us = 224
// 上边框灯数
#define PIXEL_NUM_FRAME_UP 19
#define NUM_FRAME_UP (24 * PIXEL_NUM_FRAME_UP + 224) // Reset 280us / 1.25us = 224

// 下边框灯数
#define PIXEL_NUM_FRAME_DOWN 92
#define NUM_FRAME_DOWN (24 * PIXEL_NUM_FRAME_DOWN + 224) // Reset 280us / 1.25us = 224

// 靶环灯数
#define PIXEL_NUM_CIRCLE 275
#define NUM_CIRCLE (24 * PIXEL_NUM_CIRCLE + 224) // Reset 280us / 1.25us = 224

// 环数
#define PIXEL_TEN_RING_NUM 4
#define TEN_RING_NUM (24 * PIXEL_TEN_RING_NUM + 224)

#define PIXEL_NINE_RING_NUM 8
#define NINE_RING_NUM (24 * PIXEL_NINE_RING_NUM + 224)

#define PIXEL_EIGHT_RING_NUM 15
#define EIGHT_RING_NUM (24 * PIXEL_EIGHT_RING_NUM + 224)

#define PIXEL_SEVEN_RING_NUM 20
#define SEVEN_RING_NUM (24 * PIXEL_SEVEN_RING_NUM + 224)

#define PIXEL_SIX_RING_NUM 25
#define SIX_RING_NUM (24 * PIXEL_SIX_RING_NUM + 224)

#define PIXEL_FIVE_RING_NUM 30
#define FIVE_RING_NUM (24 * PIXEL_FIVE_RING_NUM + 224)

#define PIXEL_FOUR_RING_NUM 35
#define FOUR_RING_NUM (24 * PIXEL_FOUR_RING_NUM + 224)

#define PIXEL_THREE_RING_NUM 40
#define THREE_RING_NUM (24 * PIXEL_THREE_RING_NUM + 224)

#define PIXEL_TWO_RING_NUM 45
#define TWO_RING_NUM (24 * PIXEL_TWO_RING_NUM + 224)

#define PIXEL_ONE_RING_NUM 50
#define ONE_RING_NUM (24 * PIXEL_ONE_RING_NUM + 224)

// 高电平有效时间, 随自动重载值变化, 2:1
#define WS1 70
#define WS0 35

// 上边框
void WS_WriteAll_RGB_FRAME_UP(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS_CloseAll_FRAME_UP(void);

// 下边框
void WS_WriteAll_RGB_FRAME_DOWN(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS_CloseAll_FRAME_DOWN(void);

// 靶环
void WS_WriteALL_RGB_Circle(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS_CloseAll_Circle(void);
// 十字
void WS_Write_Cross(uint8_t n_R, uint8_t n_G, uint8_t n_B);
// 环数
void WS_Write_RGB_TEN_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS_Write_RGB_NINE_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS_Write_RGB_EIGHT_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS_Write_RGB_SEVEN_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS_Write_RGB_SIX_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS_Write_RGB_FIVE_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS_Write_RGB_FOUR_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS_Write_RGB_THREE_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS_Write_RGB_TWO_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS_Write_RGB_ONE_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B);

// R标
void WS_Load_R_Sign(uint8_t R, uint8_t G, uint8_t B);
static void WS_Load_r_sign(void);
static void WS281x_SetPixelRGB_R_SIGN(uint16_t n, uint8_t red, uint8_t green, uint8_t blue);
void WS_WriteAll_RGB_R_SIGN(uint8_t n_R, uint8_t n_G, uint8_t n_B);

void WS2812_Light_RGB_1(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS2812_Set_Pixel_RGB_1(uint16_t n, uint8_t red, uint8_t green, uint8_t blue);
void WS2812_Load_RGB_1(void);

void WS2812_Light_RGB_2(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS2812_Set_Pixel_RGB_2(uint16_t n, uint8_t red, uint8_t green, uint8_t blue);
void WS2812_Load_RGB_2(void);

void WS2812_Light_RGB_3(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS2812_Set_Pixel_RGB_3(uint16_t n, uint8_t red, uint8_t green, uint8_t blue);
void WS2812_Load_RGB_3(void);

void WS2812_Light_RGB_4(uint8_t n_R, uint8_t n_G, uint8_t n_B);
void WS2812_Set_Pixel_RGB_4(uint16_t n, uint8_t red, uint8_t green, uint8_t blue);
void WS2812_Load_RGB_4(void);
#endif // !WS2812_H
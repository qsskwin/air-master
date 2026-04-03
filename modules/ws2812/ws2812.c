#include "ws2812.h"
#include "tim.h"

static uint16_t send_Buf_frame_up[NUM_FRAME_UP];
static uint16_t send_Buf_frame_down[NUM_FRAME_DOWN];
static uint16_t send_Buf_Circle[NUM_CIRCLE];
static uint16_t send_Buf_r_sign[NUM_R_SIGN];

static uint16_t send_Buf_1[NUM_1];
static uint16_t send_Buf_2[NUM_2];
static uint16_t send_Buf_3[NUM_3];
static uint16_t send_Buf_4[NUM_4];

// 高位先发，GRB顺序发送数据
static uint32_t WS281x_Color(uint8_t red, uint8_t green, uint8_t blue)
{
	return green << 16 | red << 8 | blue;
}

/* 上边框 */
// TIM_DMA发送
static void WS_Load_frame_up(void)
{
	HAL_TIM_PWM_Start_DMA(&htim8, TIM_CHANNEL_1, (uint32_t *)send_Buf_frame_up, NUM_FRAME_UP);
}

// 设置上边框buff
static void WS281x_SetPixelRGB_FRAME_UP(uint16_t n, uint8_t red, uint8_t green, uint8_t blue)
{
	if (n < PIXEL_NUM_FRAME_UP)
	{
		for (uint8_t i = 0; i < 24; ++i)
		{
			send_Buf_frame_up[24 * n + i] = (((WS281x_Color(red, green, blue) << i) & 0X800000) ? WS1 : WS0);
		}
	}
}

// 点亮上边框
void WS_WriteAll_RGB_FRAME_UP(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	for (uint8_t n = 0; n < PIXEL_NUM_FRAME_UP; n++)
	{
		WS281x_SetPixelRGB_FRAME_UP(n, n_R, n_G, n_B);
	}

	WS_Load_frame_up();
}

// 关闭上边框
void WS_CloseAll_FRAME_UP(void)
{
	uint16_t i;

	for (i = 0; i < PIXEL_NUM_FRAME_UP * 24; i++)
		send_Buf_frame_up[i] = WS0; // 写入逻辑0的占空比

	for (i = PIXEL_NUM_FRAME_UP * 24; i < NUM_FRAME_UP; i++)
		send_Buf_frame_up[i] = 0; // 占空比为0，全为低电平

	WS_Load_frame_up();
}

/* 下边框 */
static void WS_Load_frame_down(void)
{
	HAL_TIM_PWM_Start_DMA(&htim8, TIM_CHANNEL_2, (uint32_t *)send_Buf_frame_down, NUM_FRAME_DOWN);
}

static void WS281x_SetPixelRGB_FRAME_DOWN(uint16_t n, uint8_t red, uint8_t green, uint8_t blue)
{
	uint8_t i;

	if (n < PIXEL_NUM_FRAME_DOWN)
	{
		for (i = 0; i < 24; ++i)
		{
			send_Buf_frame_down[24 * n + i] = (((WS281x_Color(red, green, blue) << i) & 0X800000) ? WS1 : WS0);
		}
	}
}

void WS_WriteAll_RGB_FRAME_DOWN(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	uint16_t n = 0;

	for (n = 0; n < PIXEL_NUM_FRAME_DOWN; n++)
	{
		WS281x_SetPixelRGB_FRAME_DOWN(n, n_R, n_G, n_B);
	}

	WS_Load_frame_down();
}

void WS_CloseAll_FRAME_DOWN(void)
{
	uint16_t i;

	for (i = 0; i < (PIXEL_NUM_FRAME_DOWN) * 24; i++)
		send_Buf_frame_down[i] = WS0;

	for (i = PIXEL_NUM_FRAME_DOWN * 24; i < NUM_FRAME_DOWN; i++)
		send_Buf_frame_down[i] = 0;

	WS_Load_frame_down();
}

/* 靶环 */
static void WS_Load_Circle(void)
{
	HAL_TIM_PWM_Start_DMA(&htim8, TIM_CHANNEL_1, (uint32_t *)send_Buf_Circle, NUM_CIRCLE);
}

static void WS281x_SetPixelRGB_CIR(uint16_t n, uint8_t red, uint8_t green, uint8_t blue)
{
	uint8_t i;

	if (n < PIXEL_NUM_CIRCLE)
	{
		for (i = 0; i < 24; ++i)
		{
			send_Buf_Circle[24 * n + i] = (((WS281x_Color(red, green, blue) << i) & 0X800000) ? WS1 : WS0);
		}
	}
}

void WS_WriteALL_RGB_Circle(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	uint16_t n = 0;

	for (n = 0; n < PIXEL_NUM_CIRCLE; n++)
	{
		WS281x_SetPixelRGB_CIR(n, n_R, n_G, n_B);
	}

	WS_Load_Circle();
}

void WS_CloseAll_Circle(void)
{
	uint16_t i;

	for (i = 0; i < PIXEL_NUM_CIRCLE * 24; i++)
		send_Buf_Circle[i] = WS0;

	for (i = PIXEL_NUM_CIRCLE * 24; i < NUM_CIRCLE; i++)
		send_Buf_Circle[i] = 0;

	WS_Load_Circle();
}

// 靶环十字
void WS_Write_Cross(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	for (int i = 0; i < 1; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 12; i < 13; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 25; i < 26; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 38; i < 39; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 50; i < 51; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 61; i < 62; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 72; i < 73; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 84; i < 85; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 95; i < 96; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 105; i < 106; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 115; i < 116; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 125; i < 126; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 135; i < 136; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 144; i < 145; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 152; i < 153; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 161; i < 162; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 170; i < 171; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 178; i < 179; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 185; i < 186; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 230; i < 231; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 225; i < 226; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 240; i < 241; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 192; i < 193; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);
	for (int i = 235; i < 236; i++)
		WS281x_SetPixelRGB_CIR(i, n_R, n_G, n_B);

	WS_Load_Circle();
}

/* 环数 */
// 十环
void WS_Write_RGB_TEN_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	uint16_t n = 0;

	for (n = 268; n < 272; n++)
	{
		WS281x_SetPixelRGB_CIR(n, n_R, n_G, n_B);
	}

	WS_Load_Circle();
}

// 九环
void WS_Write_RGB_NINE_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	uint16_t n = 0;

	for (n = 260; n < 268; n++)
	{
		WS281x_SetPixelRGB_CIR(n, n_R, n_G, n_B);
	}

	WS_Load_Circle();
}

// 八环
void WS_Write_RGB_EIGHT_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	uint16_t n = 0;

	for (n = 245; n < 260; n++)
	{
		WS281x_SetPixelRGB_CIR(n, n_R, n_G, n_B);
	}

	WS_Load_Circle();
}

// 七环
void WS_Write_RGB_SEVEN_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	uint16_t n = 0;

	for (n = 225; n < 245; n++)
	{
		WS281x_SetPixelRGB_CIR(n, n_R, n_G, n_B);
	}

	WS_Load_Circle();
}

// 六环
void WS_Write_RGB_SIX_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	uint16_t n = 0;

	for (n = 200; n < 225; n++)
	{
		WS281x_SetPixelRGB_CIR(n, n_R, n_G, n_B);
	}

	WS_Load_Circle();
}

// 五环
void WS_Write_RGB_FIVE_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	uint16_t n = 0;

	for (n = 170; n < 200; n++)
	{
		WS281x_SetPixelRGB_CIR(n, n_R, n_G, n_B);
	}

	WS_Load_Circle();
}

// 四环
void WS_Write_RGB_FOUR_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	uint16_t n = 0;

	for (n = 135; n < 170; n++)
	{
		WS281x_SetPixelRGB_CIR(n, n_R, n_G, n_B);
	}

	WS_Load_Circle();
}

// 三环
void WS_Write_RGB_THREE_RING(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	uint16_t n = 0;

	for (n = 95; n < 135; n++)
	{
		WS281x_SetPixelRGB_CIR(n, n_R, n_G, n_B);
	}

	WS_Load_Circle();
}

void WS2812_Load_RGB_1(void)
{
	HAL_TIM_PWM_Start_DMA(&htim8, TIM_CHANNEL_1, (uint32_t *)send_Buf_1, NUM_1);
}

void WS2812_Set_Pixel_RGB_1(uint16_t n, uint8_t red, uint8_t green, uint8_t blue)
{
	if (n < PIXEL_NUM_1)
	{
		for (uint8_t i = 0; i < 24; ++i)
		{
			send_Buf_1[24 * n + i] = (((WS281x_Color(red, green, blue) << i) & 0X800000) ? WS1 : WS0);
		}
	}
}
void WS2812_Light_RGB_1(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	uint16_t n = 0;
	for(n = 0; n < PIXEL_NUM_1; n++)
	{
		WS2812_Set_Pixel_RGB_1(n, n_R, n_G, n_B);
	}
	WS2812_Load_RGB_1();
}

void WS2812_Load_RGB_2(void)
{
	HAL_TIM_PWM_Start_DMA(&htim8, TIM_CHANNEL_3, (uint32_t *)send_Buf_2, NUM_2);
}

void WS2812_Set_Pixel_RGB_2(uint16_t n, uint8_t red, uint8_t green, uint8_t blue)
{
	if (n < PIXEL_NUM_2)
	{
		for (uint8_t i = 0; i < 24; ++i)
		{
			send_Buf_2[24 * n + i] = (((WS281x_Color(red, green, blue) << i) & 0X800000) ? WS1 : WS0);
		}
	}
}

void WS2812_Light_RGB_2(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	uint16_t n = 0;
	for(n = 0; n < PIXEL_NUM_2; n++)
	{
		WS2812_Set_Pixel_RGB_2(n, n_R, n_G, n_B);
	}
	WS2812_Load_RGB_2();
}

void WS2812_Load_RGB_3(void)
{
	HAL_TIM_PWM_Start_DMA(&htim1, TIM_CHANNEL_1, (uint32_t *)send_Buf_3, NUM_3);
}

void WS2812_Set_Pixel_RGB_3(uint16_t n, uint8_t red, uint8_t green, uint8_t blue)
{
	if (n < PIXEL_NUM_3)
	{
		for (uint8_t i = 0; i < 24; ++i)
		{
			send_Buf_3[24 * n + i] = (((WS281x_Color(red, green, blue) << i) & 0X800000) ? WS1 : WS0);
		}
	}
}

void WS2812_Light_RGB_3(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	uint16_t n = 0;
	for(n = 0; n < PIXEL_NUM_3; n++)
	{
		WS2812_Set_Pixel_RGB_3(n, n_R, n_G, n_B);
	}
	WS2812_Load_RGB_3();
}

void WS2812_Load_RGB_4(void)
{
	HAL_TIM_PWM_Start_DMA(&htim1, TIM_CHANNEL_3, (uint32_t *)send_Buf_4, NUM_4);
}

void WS2812_Set_Pixel_RGB_4(uint16_t n, uint8_t red, uint8_t green, uint8_t blue)
{
	if (n < PIXEL_NUM_4)
	{
		for (uint8_t i = 0; i < 24; ++i)
		{
			send_Buf_4[24 * n + i] = (((WS281x_Color(red, green, blue) << i) & 0X800000) ? WS1 : WS0);
		}
	}
}

void WS2812_Light_RGB_4(uint8_t n_R, uint8_t n_G, uint8_t n_B)
{
	uint16_t n = 0;
	for(n = 0; n < PIXEL_NUM_4; n++)
	{
		WS2812_Set_Pixel_RGB_4(n, n_R, n_G, n_B);
	}
	WS2812_Load_RGB_4();
}


#ifndef __RC_N3_H
#define __RC_N3_H

#include <stdint.h>
#include "main.h"
#include "usart.h"

#define RC_N3_CH_VALUE_OFFSET      ((uint16_t)1024)
typedef union
{
    struct // 用于访问键盘状态
    {
        uint16_t w : 1;
        uint16_t s : 1;
        uint16_t d : 1;
        uint16_t a : 1;
        uint16_t shift : 1;
        uint16_t ctrl : 1;
        uint16_t q : 1;
        uint16_t e : 1;
        uint16_t r : 1;
        uint16_t f : 1;
        uint16_t g : 1;
        uint16_t z : 1;
        uint16_t x : 1;
        uint16_t c : 1;
        uint16_t v : 1;
        uint16_t b : 1;
    };
    uint16_t keys; // 用于memcpy而不需要进行强制类型转换
} rc_n3_key_t;
typedef struct
{
        struct
        {
            int16_t ch[4];
            uint8_t mode_sw;
            uint8_t stop;
            uint8_t left_button;//fn;
            uint8_t	right_button;
            int16_t wheel;
            uint8_t shutter;
        } rc;
        struct
        {
            int16_t x;
            int16_t y;
            int16_t z;
            uint8_t press_l;
            uint8_t press_r;
            uint8_t middle;
        } mouse;
    uint8_t stop_count;
    uint8_t left_button_count;
    uint8_t right_button_count;
    uint8_t shutter_count;
    rc_n3_key_t key[3];
	uint16_t crc16;
	uint8_t key_count[3][16];

} RC_N3_ctrl_t;

RC_N3_ctrl_t *RC_N3_INIT(UART_HandleTypeDef *rc_usart_handle);
uint8_t RC_N3IsOnline();
#endif


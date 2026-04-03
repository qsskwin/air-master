#include "RC_N3.h"
#include "string.h"
#include "bsp_usart.h"
#include "memory.h"
#include "stdlib.h"
#include "daemon.h"
#include "bsp_log.h"
static RC_N3_ctrl_t rc_n3_ctrl[2];

static USARTInstance *rc_n3_usart_instance;
static DaemonInstance *rc_n3_daemon_instance;
static void RC_N3_Callback();
static void RC_N3LostCallback(void *id); 
static uint8_t rc_n3_init_flag = 0;

RC_N3_ctrl_t *RC_N3_INIT(UART_HandleTypeDef *rc_usart_handle)
{
	USART_Init_Config_s init_config = {0};
	rc_n3_init_flag = 1;
	init_config.recv_buff_size = 21u;
	init_config.usart_handle = rc_usart_handle;
	init_config.module_callback = RC_N3_Callback; 
	rc_n3_usart_instance = USARTRegister(&init_config);   

	Daemon_Init_Config_s daemon_conf = {
		.reload_count = 10, 
		.callback = RC_N3LostCallback,
		.owner_id = NULL,
	};
	rc_n3_daemon_instance = DaemonRegister(&daemon_conf);

	return rc_n3_ctrl;
}




static void RC_N3_Callback()
{
	DaemonReload(rc_n3_daemon_instance);
	uint8_t *sbus_buf;
	sbus_buf = rc_n3_usart_instance->recv_buff; 
	if(sbus_buf[0] == 0xa9 && sbus_buf[1] == 0x53) 
	{			
		rc_n3_ctrl[0].rc.ch[0] = ((sbus_buf[2] | (sbus_buf[3] << 8)) & 0x07ff) - RC_N3_CH_VALUE_OFFSET;        //!< Channel 0
		rc_n3_ctrl[0].rc.ch[1] = (((sbus_buf[3] >> 3) | (sbus_buf[4] << 5)) & 0x07ff) - RC_N3_CH_VALUE_OFFSET; //!< Channel 1
		rc_n3_ctrl[0].rc.ch[2] = (((sbus_buf[4] >> 6) | (sbus_buf[5] << 2) |          //!< Channel 2
													(sbus_buf[6] << 10)) & 0x07ff) - RC_N3_CH_VALUE_OFFSET;
		rc_n3_ctrl[0].rc.ch[3] = (((sbus_buf[6] >> 1) | (sbus_buf[7] << 7)) & 0x07ff) - RC_N3_CH_VALUE_OFFSET; //!< Channel 3
		rc_n3_ctrl[0].rc.mode_sw = ((sbus_buf[7] >> 4) & 0x0003); 
		rc_n3_ctrl[0].rc.stop = ((sbus_buf[7] >> 6) & 0x01);
		rc_n3_ctrl[0].rc.left_button = ((sbus_buf[7] >> 7) & 0x01);//fn
		rc_n3_ctrl[0].rc.right_button = ((sbus_buf[8] >> 0) & 0x01);
		rc_n3_ctrl[0].rc.wheel = (((sbus_buf[8] >> 1) | (sbus_buf[9] << 7)) & 0x07FF) - RC_N3_CH_VALUE_OFFSET;
		rc_n3_ctrl[0].rc.shutter = (sbus_buf[9] >> 4) & 0x01;
		
		rc_n3_ctrl[0].mouse.x = (sbus_buf[10] | (sbus_buf[11] << 8));
		rc_n3_ctrl[0].mouse.y = (sbus_buf[12] | (sbus_buf[13] << 8));
		rc_n3_ctrl[0].mouse.z = (sbus_buf[14] | (sbus_buf[15] << 8));
		
		rc_n3_ctrl[0].mouse.press_l = (sbus_buf[16] >> 0) & 0x03;
		rc_n3_ctrl[0].mouse.press_r = (sbus_buf[16] >> 2) & 0x03;
		rc_n3_ctrl[0].mouse.middle = (sbus_buf[16] >> 4) & 0x03;
		
		rc_n3_ctrl[0].key[0].keys = (uint16_t)(sbus_buf[17] | (sbus_buf[18] << 8));
	
		rc_n3_ctrl[0].crc16 = (sbus_buf[19] | (sbus_buf[20] << 8));

		uint8_t stop_last = rc_n3_ctrl[1].rc.stop,
			left_button_last = rc_n3_ctrl[1].rc.left_button,
			right_button_last = rc_n3_ctrl[1].rc.right_button,
			shutter_last = rc_n3_ctrl[1].rc.shutter;

		if(rc_n3_ctrl[0].rc.stop == 1 && stop_last == 0)
			rc_n3_ctrl[0].stop_count++;
		if(rc_n3_ctrl[0].rc.left_button == 1 && left_button_last == 0)
			rc_n3_ctrl[0].left_button_count++;
		if(rc_n3_ctrl[0].rc.right_button == 1 && right_button_last == 0)
			rc_n3_ctrl[0].right_button_count++;
		if(rc_n3_ctrl[0].rc.shutter == 1 && shutter_last == 0)
			rc_n3_ctrl[0].shutter_count++;
		
		if(rc_n3_ctrl[0].key[0].ctrl)
			rc_n3_ctrl[0].key[1].keys = rc_n3_ctrl[0].key[0].keys;
		else
			memset(&rc_n3_ctrl[0].key[1], 0, sizeof(rc_n3_key_t));

		if(rc_n3_ctrl[0].key[0].shift)
			rc_n3_ctrl[0].key[2].keys = rc_n3_ctrl[0].key[0].keys;
		else
			memset(&rc_n3_ctrl[0].key[2], 0, sizeof(rc_n3_key_t));

		uint16_t key_now = rc_n3_ctrl[0].key[0].keys,
			key_last = rc_n3_ctrl[1].key[0].keys,
			key_with_ctrl = rc_n3_ctrl[0].key[1].keys,
			key_with_shift = rc_n3_ctrl[0].key[2].keys,	
			key_last_with_ctrl = rc_n3_ctrl[1].key[1].keys,
			key_last_with_shift = rc_n3_ctrl[1].key[2].keys;

		for(uint16_t i = 0, j = 0x1; i < 16; j <<= 1, i++)
		{
			if(i == 4 || i == 5)
				continue;
			if((key_now & j) && !(key_last & j) && !(key_with_ctrl & j) && !(key_with_shift & j))
				rc_n3_ctrl[0].key_count[0][i]++;
			if((key_with_ctrl & j) && !(key_last_with_ctrl & j))
				rc_n3_ctrl[0].key_count[1][i]++;
			if((key_with_shift & j) && !(key_last_with_shift & j))
				rc_n3_ctrl[0].key_count[2][i]++;
		}
		memcpy(&rc_n3_ctrl[1], &rc_n3_ctrl[0], sizeof(RC_N3_ctrl_t));

	}
}

static void RC_N3LostCallback(void *id)
{
	memset(rc_n3_ctrl, 0, sizeof(rc_n3_ctrl));
	USARTServiceInit(rc_n3_usart_instance);
	LOGWARNING("[rc-n3] remote control lost");
}

uint8_t RC_N3IsOnline()
{
	if(rc_n3_init_flag)
		return DaemonIsOnline(rc_n3_daemon_instance);
	return 0;
}


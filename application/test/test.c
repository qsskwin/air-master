#include "test.h"
#include "DMmotor.h"
#include "LK9025.h"


static LKMotorInstance *motor;
static uint8_t tx_buff[8] = {0x64,0x00,0x00,0x00,0x00,0x00,0x00,0x00};

void test_init()
{
    Motor_Init_Config_s config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 0x01,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 1.0f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement | PID_OutputFilter,
                .IntegralLimit = 100.0f,
                .MaxOut = 500.0f,
            },
            .speed_PID = {
                .Kp = 0.5f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement | PID_OutputFilter,
                .IntegralLimit = 200.0f,
                .MaxOut = 300.0f,
            },
            .other_angle_feedback_ptr = NULL,
            .other_speed_feedback_ptr = NULL,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = OPEN_LOOP,
            .close_loop_type = OPEN_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
        },
        
    };
    motor = LKMotorInit(&config);

}

void test_task()
{
    HAL_CAN_AddTxMessage(motor->motor_can_ins->can_handle, &motor->motor_can_ins->txconf, tx_buff, &motor->motor_can_ins->tx_mailbox);


}
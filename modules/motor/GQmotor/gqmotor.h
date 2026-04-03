#ifndef GQMOTOR
#define GQMOTOR

#include "livelybot_can.h"
#include <string.h>
#include <stdint.h>
#include "bsp_can.h"
#include "controller.h"
#include "daemon.h"
#include "motor_def.h"
#define GQ_MOTOR_CNT 4

// typedef struct
// {
//     motor_state_t measure;
//     // Motor_Control_Setting_s motor_settings;
//     Motor_Working_Type_e stop_flag;
//     CANInstance *motor_can_instace;
//     uint32_t lost_cnt;
// } GQMotorInstance;


typedef struct 
{
    uint8_t id;
    uint8_t state;
    float velocity;
    float last_position;
    float position;
    float torque;
    float T_Mos;
    float T_Rotor;
    int32_t total_round;
} GQ_Motor_Measure_s;

typedef struct
{
    uint16_t position_des;
    uint16_t velocity_des;
    uint16_t torque_des;
    uint16_t Kp;
    uint16_t Kd;
}GQMotor_Send_s;





typedef struct
{
    GQ_Motor_Measure_s measure;
    Motor_Control_Setting_s motor_settings;
    PIDInstance current_PID;
    PIDInstance speed_PID;
    PIDInstance angle_PID;
    float *other_angle_feedback_ptr;
    float *other_speed_feedback_ptr;
    float *speed_feedforward_ptr;
    float *current_feedforward_ptr;
    float pid_ref;
    float feedforword;
    Motor_Working_Type_e stop_flag;
    CANInstance *motor_can_instance;
    DaemonInstance* motor_daemon;
    uint32_t lost_cnt;
    GQMotor_Work_Mode gqwork_mode;
    float test;
    Feedback_Reverse_Flag_e feedback_reverse_flag;
} GQMotorInstance;



GQMotorInstance *GQMotorInit(Motor_Init_Config_s *config);
void GQMotorSetRef(GQMotorInstance *motor, float ref);
void GQMotorSetFeedforword(GQMotorInstance *motor, float ref);
void GQMotorEnable(GQMotorInstance *motor);
void GQMotorStop(GQMotorInstance *motor);
void GQMotorTask();
//void GQMotorControlInit();

#endif // GQMOTOR_H


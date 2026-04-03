/**
 * @file gqmotor.c
 * @brief 通用电机驱动
 * @version 0.1
 * @date 2024-11-28
 * 目前高擎没有can的协议解析，读取不了电机状态，只能发送电机控制指令。
 * pid计算使用电机的内置pid，可以通过上位机调节。改id只能通过上位机，目前电机是位置控制
 * 
 */
#include "gqmotor.h"
#include "memory.h"
#include "general_def.h"
#include "user_lib.h"
#include "cmsis_os.h"
#include "string.h"
#include "stdlib.h"
#include "bsp_log.h"
#include "livelybot_can.h"
#include "motor_def.h"

static uint8_t idx;
static GQMotorInstance *gq_motor_instance[GQ_MOTOR_CNT];
static osThreadId gq_task_handle[GQ_MOTOR_CNT];
extern CAN_RxHeaderTypeDef rx_header;
extern uint8_t can1_rdata[24];

static void GQMotorLostCallback(void *motor_ptr)
{
    GQMotorInstance *motor = (GQMotorInstance *)motor_ptr;
    LOGWARNING("[GQMotor] motor lost, id: %d", motor->motor_can_instance->tx_id);
}


static void GQMotorDecode(CANInstance *motor_can)
{
    GQMotorInstance *motor = (GQMotorInstance *)motor_can->id;
    CAN_HandleTypeDef *hcan = motor_can->can_handle;
    DaemonReload(motor->motor_daemon);
    // LivelyBot_CAN_RxFifo0MsgPendingCallback(motor_can);
    uint8_t len = 0;
    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, can1_rdata);
    if (rx_header.DLC != 0)
    {
        len = rx_header.DLC;
        if (rx_header.IDE == CAN_ID_STD) // 检查是否是标准帧
            {
                motor_state.motor_data.motor.id = rx_header.StdId; // 获取标准帧ID
            }
            else if (rx_header.IDE == CAN_ID_EXT) // 检查是否是扩展帧
            {
                motor_state.motor_data.motor.id = rx_header.ExtId; // 获取扩展帧ID
            }
        // motor_state.motor_data.motor.id = rx_header.StdId;
        memcpy(&motor_state.motor_data.data[4], &can1_rdata[2], len - 2);  
        motor->measure.position = (*(int16_t *)&can1_rdata[2]) * 0.0001f;
        motor->measure.velocity = (*(int16_t *)&can1_rdata[4]) * 0.00025f;
        motor->measure.torque = (*(int16_t *)&can1_rdata[6]) * 0.004563f;
        motor_read_flag = 1;
    }
}

//重设零位
static void GQMotorCaliEncoder(GQMotorInstance *motor)
{
    CAN_HandleTypeDef *hcannn = motor->motor_can_instance->can_handle;
    uint8_t id = motor->measure.id;
    rezero_pos(hcannn, id);
}

GQMotorInstance *GQMotorInit(Motor_Init_Config_s *config)
{
    GQMotorInstance *motor = (GQMotorInstance *)malloc(sizeof(GQMotorInstance));
    //if的作用是判断是否分配成功
    if (motor == NULL) {
        return NULL;
    }
    memset(motor, 0, sizeof(GQMotorInstance));

    PIDInit(&motor->speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&motor->angle_PID, &config->controller_param_init_config.angle_PID);
    PIDInit(&motor->current_PID, &config->controller_param_init_config.current_PID);

    motor->other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
    motor->current_feedforward_ptr = config->controller_param_init_config.current_feedforward_ptr;
    motor->speed_feedforward_ptr = config->controller_param_init_config.speed_feedforward_ptr;

    //motor->angle_PID = config->controller_param_init_config.angle_PID;

    motor->motor_settings = config->controller_setting_init_config;
    motor->other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
    
    config->can_init_config.can_module_callback = GQMotorDecode;
    config->can_init_config.id = motor;
    config->can_init_config.ide = CAN_ID_EXT;  //设置为扩展帧
    motor->motor_can_instance = CANRegister(&config->can_init_config);
    motor->measure.id = motor->motor_can_instance->tx_id;//电机id
    motor->gqwork_mode = config->controller_setting_init_config.gq_work_mode;//电机工作模式
    motor->feedback_reverse_flag = config->controller_setting_init_config.feedback_reverse_flag;
    
    // 注册守护线程
    Daemon_Init_Config_s conf = {
        .callback = GQMotorLostCallback,
        .owner_id = motor,
        .reload_count = 10,// 100ms未收到数据则丢失
    };
    motor->motor_daemon = DaemonRegister(&conf);

    //将新创建的电机实例添加到全局数组中
    gq_motor_instance[idx++] = motor;
    return motor;
}

void GQMotorSetRef(GQMotorInstance *motor, float ref)
{
    motor->pid_ref = ref;
}

void GQMotorSetFeedforword(GQMotorInstance *motor, float ref)
{
    motor->feedforword = ref;
}

void GQMotorEnable(GQMotorInstance *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}

void GQMotorStop(GQMotorInstance *motor)
{
    motor->stop_flag = MOTOR_STOP;
}

GQMotorInstance *motor;
void GQMotorTask()
{
    float pid_ref, set, feedforword, feedforword_k;
    // motor = (GQMotorInstance *)argument;
    Motor_Control_Setting_s *setting; //= &motor->motor_settings;  //电机控制参数
    GQMotor_Send_s motor_send_mailbox;
    float pid_measure;


    for (size_t i = 0; i < idx; ++i)
    {
        motor = gq_motor_instance[i];
        setting = &motor->motor_settings;
        pid_ref = motor->pid_ref;//获取目标值
        feedforword = motor->feedforword;
        feedforword_k = motor->angle_PID.feedforword_k;
        
        if (setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            set *= -1;//反转

        if (motor->stop_flag == MOTOR_STOP)
        {
            set_motor_stop(motor->motor_can_instance->can_handle, motor->motor_can_instance->tx_id);
            // motor_read(motor->motor_can_instance->can_handle, motor->motor_can_instance->tx_id);
        }
        else
        {
                // 根据当前工作模式选择控制函数
            if (motor->gqwork_mode == MOTOR_MODE_VELOCITY)
            {
                motor_control_vel(motor->motor_can_instance->can_handle, motor->measure.id, set, 100);
            }
            else if (motor->gqwork_mode == MOTOR_MODE_POSITION)
            {
                set = pid_ref;
                motor->test = set;
                motor_control_pos(motor->motor_can_instance->can_handle, motor->measure.id, set, 400);
            }
            else if (motor->gqwork_mode == MOTOR_MODE_TORQUE)
            {
                if ((setting->close_loop_type & ANGLE_LOOP) && setting->outer_loop_type == ANGLE_LOOP)
                {
                    if (setting->angle_feedback_source == OTHER_FEED)
                    if (motor->feedback_reverse_flag)
                    {
                        pid_measure = -*motor->other_angle_feedback_ptr;//C板陀螺仪方向pitch轴是反过来的，反馈量要加一个负号,控制pitch
                    }
                    else
                    {
                        pid_measure = *motor->other_angle_feedback_ptr;//控制yaw
                    }
                    pid_ref = PIDCalculate(&motor->angle_PID, pid_measure, pid_ref);
                }
                
                

                if ((setting->close_loop_type & SPEED_LOOP) && (setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
                {
                    if (setting->speed_feedback_source == OTHER_FEED)
                    if (motor->feedback_reverse_flag)
                    {
                        pid_measure = -*motor->other_speed_feedback_ptr;//控制pitch
                    }
                    else
                    {
                        pid_measure = *motor->other_speed_feedback_ptr;//控制yaw
                    }
                    pid_ref = PIDCalculate(&motor->speed_PID, pid_measure, pid_ref);
                }
                
                
                // if (pid_ref > 0){
                //     pid_ref += 5;
                // }
                // else if (pid_ref < 0){
                //     pid_ref -= 5;
                // }
                set = pid_ref;
                set = pid_ref + feedforword;
                // set = feedforword;
                motor->test = set;
                motor_control_tqe(motor->motor_can_instance->can_handle,motor->measure.id, (int32_t)set);
                //motor_control_vel(motor->motor_can_instance->can_handle, motor->measure.id, (int32_t)set, 110);
            }
        }
        osDelay(3);
    }
}

//要去robot_task.c里的OSTaskInit()函数里添加GQMotorControlInit();
// void GQMotorControlInit()
// {
//     // 定义任务名称的前缀
//     char gq_task_name[5] = "gq";

//     // 如果没有任何电机实例，直接返回
//     if (!idx)
//         return;

//     // 遍历所有已注册的电机实例
//     for (size_t i = 0; i < idx; i++)
//     {
//         // 定义一个缓冲区，用于存储电机实例的ID
//         char gq_id_buff[2] = {0};

//         // 将电机实例的索引转换为字符串，并存储在缓冲区中
//         __itoa(i, gq_id_buff, 10);

//         // 将电机实例的ID附加到任务名称的后面
//         strcat(gq_task_name, gq_id_buff);

//         // 定义一个新的线程，名称为 gq_task_name，入口函数为 GQMotorTask，优先级为 osPriorityNormal，堆栈大小为 128
//         osThreadDef(gq_task_name, GQMotorTask, osPriorityNormal, 0, 128);

//         // 创建并启动线程，将电机实例作为参数传递给线程
//         gq_task_handle[i] = osThreadCreate(osThread(gq_task_name), gq_motor_instance[i]);
//     }
// }
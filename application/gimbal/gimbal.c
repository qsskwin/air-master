#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "LK9025.h"
#include "ins_task.h"
#include "ch_imu.h"
#include "gqmotor.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include "buzzer.h"
#include "usart.h"
#include "arm_math.h"
#include "DMmotor.h"

/**
 * 由于无人机在空中很容易收到影响，姿态变化，所以我们选择使用imu，以大地作为绝对的参考系，保证稳定
 * 但由于yaw会持续漂移, 所以目前用绝对编码角度作为反馈量, 此行为会导致云台遵循云台坐标系而非地面坐标系
 * 为了与视觉坐标系(地面坐标系)对齐,需进行变换实现以IMU角度为反馈的效果
**/

static attitude_t *gimbal_IMU_data; // 云台IMU数据
static LKMotorInstance *yaw_motor;//yaw使用lk瓴控电机
static DMMotorInstance *pitch_motor;//pitch使用达妙电机
static BuzzzerInstance *buzzer;//蜂鸣器

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

static int32_t yaw_motor_ecd_initial;//初始电机编码,需实际测量中间对应编码,0-65535
static float yaw_ecd;

//机身相对地面坐标系偏移的roll和pitch, 由IMU获取
static float32_t roll_body, pitch_body;
//发给电机的实际控制角度,属于云台坐标系
static float32_t yaw_rel, pitch_rel;

// static BMI088Instance *bmi088; // 云台IMU
void GimbalInit()
{
    gimbal_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源

    //BuzzerInit();
    Buzzer_config_s buzzer_config = {
        .alarm_level = OCTAVE_2,
        .loudness = 100,
        .octave = 4,
    };
    // buzzer = BuzzerRegister(&buzzer_config);

    yaw_ecd = 0;
    yaw_motor_ecd_initial = 54755;//云台对正时的yaw电机编码角度,需实测 0-65535
    // YAW
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 0.225, //0.12 
                .Ki = 1, //5
                .Kd = 0,
                .DeadBand = 0,//云台不允许有死区，云台对于角度的要求很高，角度差距大了之后精度差得很多
                .CoefA = 0.1,
                .CoefB = 0.3,
                .Improve = PID_ChangingIntegrationRate,
                .IntegralLimit = 1000,
                .MaxOut = 20000,
            },
            .speed_PID = {
                .Kp = 500, //160
                .Ki = 0,  //15
                .Kd = 0,
                .Improve = 0,
                .IntegralLimit = 300,
                .MaxOut = 2000,
            },
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_angle_feedback_ptr = &yaw_ecd,
            .other_speed_feedback_ptr = &gimbal_IMU_data->Gyro[2],
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            // .outer_loop_type = SPEED_LOOP,
            .outer_loop_type = ANGLE_LOOP,
            // .close_loop_type = OPEN_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
        },
        .motor_type = LK9025
    };
    // PITCH
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 0x02,
            .rx_id = 0x00,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 0.42, // 10
                .Ki = 0.8,//0.07
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 100,
                .MaxOut = 500,
            },
            .speed_PID = {
                .Kp = 5,
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 250,
                .MaxOut = 2000,
                .CoefA = 5,//变速积分
                .CoefB = 1,
            },
            .other_angle_feedback_ptr = &gimbal_IMU_data->Roll,
            .other_speed_feedback_ptr = &gimbal_IMU_data->Gyro[1],

            .DM_MIT_Kd = 0.0f,  
            .DM_MIT_Kp = 0.0f,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            // .outer_loop_type = SPEED_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            // .close_loop_type = SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
        },
    };

    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
    yaw_motor = LKMotorInit(&yaw_config);
    pitch_motor = MITMotorInit(&pitch_config);

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}


//根据电机编码计算yaw的值
static void Yaw_ecdCal()
{
    yaw_ecd = -((int)yaw_motor->measure.ecd - yaw_motor_ecd_initial) / 182.04f; //65535 / 360

    if (yaw_ecd > 180){
        yaw_ecd -= 360;//以最小的角度进行转动，如果算出来是+340，最后就转-20
    }
    if (yaw_ecd < -180){
        yaw_ecd += 360;
    }
}


void Transform_Cal()
{
    float32_t yaw_r, pitch_r, roll_r;//计算要使用的角度
    float32_t cos_pitch, sin_pitch, cos_roll, sin_roll, cos_yaw, sin_yaw;
    float32_t vx, vy, vz;
    float32_t var;//用于计算的变量

    //给定yaw和pitch值(属于地面坐标系)
    yaw_r = gimbal_cmd_recv.yaw;
    pitch_r = gimbal_cmd_recv.pitch;
    //云台坐标系下的roll角,从imu中获取
    roll_r = gimbal_IMU_data->Pitch;

    cos_pitch = arm_cos_f32(DEGREE_2_RAD *pitch_r);
    sin_pitch = arm_sin_f32(DEGREE_2_RAD *pitch_r);
    cos_roll = arm_cos_f32(DEGREE_2_RAD * roll_r);
    sin_roll = arm_sin_f32(DEGREE_2_RAD * roll_r);
    cos_yaw = arm_cos_f32(DEGREE_2_RAD * yaw_r);
    sin_yaw = arm_sin_f32(DEGREE_2_RAD * yaw_r);

    //计算云台坐标系下的方向向量并旋转至云台坐标系
    vx = cos_pitch * cos_yaw;
    vy = cos_roll * cos_pitch * sin_yaw + sin_roll * sin_pitch;
    vz = -sin_roll * cos_pitch * sin_yaw + cos_roll * sin_pitch;

    //根据方向向量反解出云台坐标系下的相对yaw和pitch
    arm_atan2_f32(vy, vx, &yaw_rel);
    arm_sqrt_f32(vx * vx + vy * vy, &var);
    arm_atan2_f32(vz, var, &pitch_rel);

    //弧度转角度
    yaw_rel *= RAD_2_DEGREE;
    pitch_rel *= RAD_2_DEGREE;
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // 获取云台控制数据
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    //根据电机获取云台yaw
    Yaw_ecdCal();

    Transform_Cal();

    if (pitch_rel < -10.0f)//-45
        pitch_rel = -10.0f;
    if (pitch_rel > 15.0f)
        pitch_rel = 15.0f;
    if (yaw_rel < -45.0f)
        yaw_rel = -45.0f;
    if (yaw_rel > 45.0f)
        yaw_rel = 45.0f;

    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        DMMotorStop(pitch_motor);
        LKMotorStop(yaw_motor);
        break;

    case GIMBAL_FREE_MODE: //常规模式
        DMMotorEnable(pitch_motor);
        DMMotorSetRef(pitch_motor, pitch_rel);
        // DMMotorSetPosition(pitch_motor,pitch_rel);
        DMMotorSetCurrentFeedForward(pitch_motor, 0.09f);
        LKMotorEnable(yaw_motor);
        LKMotorSetRef(yaw_motor, yaw_rel);
        break;
    // 云台
    case GIMBAL_GYRO_MODE:
        //待定
        break;
    default:
        break;
    }

    gimbal_feedback_data.gimbal_imu_data = *gimbal_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor->measure.angle_single_round;
    gimbal_feedback_data.yaw_ecd = yaw_ecd;
    
    // 推送消息
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    //先进行登记，进行订阅，之后再进行发送
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
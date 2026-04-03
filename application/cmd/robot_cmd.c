// app
#include "robot_def.h"
#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bmi088.h"
#include "ws2812.h"
#include "ch_imu.h"
#include "remote_fs.h"
#include "RC_N3.h"
#include "referee_task.h"
#include "referee_UI.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"

#define Fs_Remote_Ctrl // 富斯遥控器控制

// 私有宏,自动将编码器转换成角度值

// ECD就是编码器的值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360

static referee_info_t* referee_data; // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI数据
static Self_Color_e self_color;

static RC_N3_ctrl_t *rc_data_n3;
static RC_Fs_Ctrl_s *rc_data_fs;
static Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
static Vision_Send_s vision_send_data;  // 视觉发送数据
static float vision_recv_yaw_last;     // 视觉上一次接收的yaw数据,用于视觉丢失时保持最后的目标位置
static float vision_recv_pitch_last;   // 视觉上一次接收的pitch数据,用于视觉丢失时保持最后的目标位置

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static float imu_feed_pitch; // 调试用
static float imu_feed_pitch_gyro;

static Robot_Status_e robot_state; // 机器人整体工作状态

BMI088Instance *bmi088_test; // 云台IMU
BMI088_Data_t bmi088_data;
void RobotCMDInit()
{

    //在裁判系统进行初始化后，能够直接得到
    referee_data = UITaskInit(&huart6, &ui_data); // 裁判系统初始化,会同时初始化UI
    rc_data_n3 = RC_N3_INIT(&huart1);
    rc_data_fs = Remote_Fs_Init(&huart3);
    vision_recv_data = VisionInit(NULL); // 视觉通信串口

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

    // pitch轴的目标角度
    gimbal_cmd_send.pitch = 0;
    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入

    imu_feed_pitch = -gimbal_fetch_data.gimbal_imu_data.Roll;
    imu_feed_pitch_gyro = -gimbal_fetch_data.gimbal_imu_data.Gyro[1];
}

/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
static void RemoteControlSet()
{

    // 视觉控制:swa为下且视觉识别到目标
    if (fs_switch_is_down(rc_data_fs->swa) && vision_recv_data->target_state != NO_TARGET) // 左侧开关状态为[中],视觉模式
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;

        gimbal_cmd_send.yaw = (vision_recv_data->yaw == 0 ? vision_recv_yaw_last : (vision_recv_data->yaw)); // 由于视觉调试时角度给反所以添加负号-H
        gimbal_cmd_send.pitch = (vision_recv_data->pitch == 0 ? vision_recv_pitch_last : (vision_recv_data->pitch));

        if (vision_recv_data->yaw != 0)
        {
            vision_recv_yaw_last = vision_recv_data->yaw;
        }
        if (vision_recv_data->pitch != 0)
        {
            vision_recv_pitch_last = vision_recv_data->pitch;
        }

        shoot_cmd_send.shoot_mode = SHOOT_ON;
        shoot_cmd_send.friction_mode = FRICTION_ON;

        if (vision_recv_data->target_state == READY_TO_FIRE)
        {
            shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
            
        }
        // else
        // {
            // shoot_cmd_send.load_mode = LOAD_STOP;
            // shoot_cmd_send.friction_mode = FRICTION_OFF;
            // shoot_cmd_send.shoot_mode = SHOOT_OFF;
        // }
    }

    // swa状态为[上],或视觉未识别到目标,纯遥控器拨杆控制
    if (fs_switch_is_up(rc_data_fs->swa) || vision_recv_data->target_state == NO_TARGET)
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;

        // 按照摇杆的输出大小进行角度增量,增益系数需调整
        gimbal_cmd_send.yaw -= 0.002f * (float)rc_data_fs->rocker_l_;
        gimbal_cmd_send.pitch += 0.001f * (float)rc_data_fs->rocker_l1;
        // 摩擦轮控制,拨轮向上打为负,向下为正
        // 有一个阈值错开的情况，在手指将拨轮向下拨动的时候，一直在采样，从200到600会经历较长一段时间，这段时间能让摩擦轮比拨盘先动
        if (rc_data_fs->rocker_r1 > 200)
        {
            shoot_cmd_send.friction_mode = FRICTION_ON;
            shoot_cmd_send.shoot_mode = SHOOT_ON;
        }
        else
        {
            shoot_cmd_send.friction_mode = FRICTION_OFF;
            shoot_cmd_send.shoot_mode = SHOOT_OFF;
        }
        // 拨弹控制,遥控器固定为一种拨弹模式,可自行选择
        if (rc_data_fs->rocker_r1 > 600)
        {
            // 通过swc的拨杆的位置，切换发弹模式
            switch (rc_data_fs->swc)
            {
            case -1:
                shoot_cmd_send.load_mode = LOAD_1_BULLET;
                /* code */
                break;
            case 0:
                shoot_cmd_send.load_mode = LOAD_3_BULLET;
                break;
            case 1:
                shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
                break;
            default:
                shoot_cmd_send.load_mode = LOAD_STOP;
                break;
            }
            // //if格式
            // if (fs_switch_is_up(rc_data_fs->swc))
            // {
            //     shoot_cmd_send.load_mode = LOAD_1_BULLET;
            // }
            // else if (fs_switch_is_mid(rc_data_fs->swc))
            // {
            //     shoot_cmd_send.load_mode = LOAD_3_BULLET;
            // }
            // else if (fs_switch_is_down(rc_data_fs->swc))
            // {
            //     shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
            // }
            // else
            // {
            //     shoot_cmd_send.load_mode = LOAD_STOP;
            // }

            // shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        }
        else
            shoot_cmd_send.load_mode = LOAD_STOP;
        // 射频控制,固定每秒1发,后续可以根据左侧拨轮的值大小切换射频
    }

    // 这个根据imu的具体情况进行调整，可能由于imu侧放或者倒放导致轴向和编码器的轴向不同
    imu_feed_pitch = -gimbal_fetch_data.gimbal_imu_data.Roll;
    imu_feed_pitch_gyro = -gimbal_fetch_data.gimbal_imu_data.Gyro[1];

    shoot_cmd_send.shoot_rate = 20;
}

/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet()
{

    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    shoot_cmd_send.shoot_mode = SHOOT_ON;

    // gimbal_cmd_send.yaw -= (float)rc_data[TEMP].mouse.x / 660 * 10; // 系数待测
    // gimbal_cmd_send.pitch += (float)rc_data[TEMP].mouse.y / 660 * 10;

    // switch(rc_data[TEMP].key[KEY_PRESS].z)
    // {
    // case 1:
    //     gimbal_cmd_send.ui_mode = UI_REFRESH;
    //     break;
    // default:
    //     gimbal_cmd_send.ui_mode = UI_KEEP;
    //     break;
    // }

    // switch (rc_data[TEMP].key_count[KEY_PRESS][Key_W] % 2) // W键开关摩擦轮
    // {
    // case 0:
    //     shoot_cmd_send.friction_mode = FRICTION_OFF;
    //     break;
    // default:
    //     shoot_cmd_send.friction_mode = FRICTION_ON;
    //     break;
    // }

    // switch (rc_data[TEMP].mouse.press_l) // 鼠标左键射击,放在切换发射模式下面
    // {
    //     case 0:
    //         shoot_cmd_send.load_mode = LOAD_STOP;
    //         break;
    //     default:
    //         if (shoot_cmd_send.friction_mode != FRICTION_ON)
    //         {
    //             shoot_cmd_send.load_mode = LOAD_STOP; // 摩擦轮不开启则拨盘不转, 防止卡弹
    //             break;
    //         }
    //         else
    //         {
    //             shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    //             break;
    //         }
    // }

    // switch(rc_data[TEMP].mouse.press_r)
    // {
    //     case 0:
    //         if (rc_data[TEMP].mouse.press_l != 1)
    //         {
    //             shoot_cmd_send.load_mode = LOAD_STOP;
    //         }
    //         break;
    //     default:
    //         if (shoot_cmd_send.friction_mode != FRICTION_ON)
    //         {
    //             gimbal_cmd_send.yaw = (vision_recv_data->yaw == 0 ? gimbal_cmd_send.yaw : (vision_recv_data->yaw));
    //             shoot_cmd_send.load_mode = LOAD_STOP; // 摩擦轮不开启则拨盘不转, 防止卡弹
    //             break;
    //         }
    //         else
    //         {
    //             gimbal_cmd_send.yaw = (vision_recv_data->yaw == 0 ? gimbal_cmd_send.yaw : (vision_recv_data->yaw));
    //             shoot_cmd_send.load_mode = LOAD_BURSTFIRE; // 摩擦轮不开启则拨盘不转, 防止卡弹
    //             break;
    //         }
    // }

    // switch (rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 2) // C键切换pitch手动/自动瞄准
    // {
    // case 0:
    //     break;
    // default:
    //     gimbal_cmd_send.pitch = (vision_recv_data->pitch == 0 ? gimbal_cmd_send.pitch : vision_recv_data->pitch);
    //     break;
    // }
}
/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler()
{

    if (fs_switch_is_down(rc_data_fs->swd) || robot_state == ROBOT_STOP)
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        LOGERROR("[CMD] emergency stop!");
    }
    // 遥控器右侧开关为[上],恢复正常运行
    else if (fs_switch_is_up(rc_data_fs->swd))
    {
        robot_state = ROBOT_READY;
        LOGINFO("[CMD] reinstate, robot ready");
    }
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
    // 从其他应用获取回传数据
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);

    RemoteControlSet();

    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况

    // 发布信息
    // 限位
    if (gimbal_cmd_send.pitch < -10.0f) //-45
        gimbal_cmd_send.pitch = -10.0f;
    if (gimbal_cmd_send.pitch > 15.0f)
        gimbal_cmd_send.pitch = 15.0f;

    if (gimbal_cmd_send.yaw < -45.0f) //-45
        gimbal_cmd_send.yaw = -45.0f;
    if (gimbal_cmd_send.yaw > 45.0f)
        gimbal_cmd_send.yaw = 45.0f;

    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);

    // 视觉信息发送
    self_color = referee_data->GameRobotState.robot_id > 12 ? COLOR_BLUE : COLOR_RED;
    VisionSetFlag(self_color, 0, 23); // 颜色为己方颜色,25wei she su
    VisionSetAltitude(gimbal_fetch_data.yaw_ecd, -gimbal_fetch_data.gimbal_imu_data.Roll, gimbal_fetch_data.gimbal_imu_data.Pitch);
    VisionSend();
}

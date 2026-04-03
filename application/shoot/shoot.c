#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"

#include "referee_task.h"

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *friction_l, *friction_r, *loader; // 拨盘电机
// static servo_instance *lid; 需要增加弹舱盖

static Publisher_t *shoot_pub;                  // 订阅者凭证/邮箱钥匙
static Shoot_Ctrl_Cmd_s shoot_cmd_recv;         // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;                 // 发布者凭证
static Shoot_Upload_Data_s shoot_feedback_data; // 来自cmd的发射控制信息

// dwt定时,计算冷却用

// 避免了直接使用hal delay的写法，使用dwt定时，每次记下当前的时间戳，下次再进入循环的时候对比时间戳的间隔得到时间
// hibernate：冬眠起始时间
// dead_time：持续时间
static float hibernate_time = 0, dead_time = 0;
static friction_mode_e test;

static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI

static loader_mode_e last_load_mode = LOAD_STOP; // 记忆上一次的拨盘状态，实现单发和三发

void ShootInit()
{
    test = FRICTION_OFF;

    // 左摩擦轮

    // 允许指名道姓的给变量赋值
    // 只要给一个成员赋值了，其他没有被写出来的成员都会被自动填成0orNULL
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan2,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 15, // 20
                .Ki = 0,  // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0,   // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

            .outer_loop_type = SPEED_LOOP,

            // 使用到了串级PID，计算的时候从外到内
            .close_loop_type = CURRENT_LOOP | SPEED_LOOP ,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
        },
        .motor_type = M3508};
    friction_config.can_init_config.tx_id = 6;
    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = 5; // 右摩擦轮,改txid和方向就行
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    friction_r = DJIMotorInit(&friction_config);

    // 拨盘电机
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 7,
        },
        .controller_param_init_config = {
            .angle_PID = {
                // 如果启用位置环来控制发弹,需要较大的I值保证输出力矩的线性度否则出现接近拨出的力矩大幅下降
                .Kp = 100, // 使用10根本不行，angle环都是用来控制单发和三发发弹的，给的目标角度不会太大，kp太小的话容易转得太慢
                .Ki = 0,
                .Kd = 0,
                .MaxOut = 20000,//将限幅加到很大，加快速度
            },
            .speed_PID = {
                .Kp = 10, // 10
                .Ki = 0,  // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000,
                .MaxOut = 5000,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0,   // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000,
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            // 在上电初始化的时候，BSS清零机制会将值设置成0，但是如果是角度环在外，目标就是达到0这个位置，但是有可能现在是120，所以有可能疯转
            .outer_loop_type = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
            .close_loop_type = CURRENT_LOOP | SPEED_LOOP | ANGLE_LOOP,//增加角度环，方便单发和三发的发射
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
        },
        .motor_type = M2006 // 英雄使用m3508
    };
    loader = DJIMotorInit(&loader_config);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    // 对shoot mode等于SHOOT_STOP的情况特殊处理,直接停止所有电机(紧急停止)
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorSetRef(friction_l, 0);
        DJIMotorSetRef(friction_r, 0);
        DJIMotorStop(loader);
    }
    else // 恢复运行
    {
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);
        DJIMotorEnable(loader);
    }

    // 如果上一次触发单发或3发指令的时间加上不应期仍然大于当前时间(尚未休眠完毕),直接返回即可
    // 单发模式主要提供给能量机关激活使用(以及英雄的射击大部分处于单发)
    if (hibernate_time + dead_time > DWT_GetTimeline_ms())
        return;

    // 若不在休眠状态,根据robotCMD传来的控制模式进行拨盘电机参考值设定和模式切换
    switch (shoot_cmd_recv.load_mode)
    {
    // 停止拨盘
    case LOAD_STOP:
        DJIMotorOuterLoop(loader, SPEED_LOOP); // 切换到速度环
        DJIMotorSetRef(loader, 0);             // 同时设定参考值为0,这样停止的速度最快
        break;
    // 单发模式,根据鼠标按下的时间,触发一次之后需要进入不响应输入的状态(否则按下的时间内可能多次进入,导致多次发射)
    case LOAD_1_BULLET: // 激活能量机关/干扰对方用,英雄用.
        if (last_load_mode != LOAD_1_BULLET)
        {
            DJIMotorOuterLoop(loader, ANGLE_LOOP);                                        // 切换到角度环，只能使用角度环
            DJIMotorSetRef(loader, loader->measure.total_angle + one_circle * REDUCTION_RATIO_LOADER/ NUM_PER_CIRCLE); // 控制量增加一发弹丸的角度
            hibernate_time = DWT_GetTimeline_ms();                                        // 记录触发指令的时间
            dead_time = 150;                                                              // 完成1发弹丸发射的时间
        }
        break;
        // 设置死区的意义：有点像防抖
        // 而且要等待机械结构此时到达指定的目标
        // 而且不能改成绝对变量累加，因为单发的目的只是将这一发子弹打出去
    // 三连发,如果不需要后续可能删除
    case LOAD_3_BULLET:
        if (last_load_mode != LOAD_3_BULLET)
        {
            DJIMotorOuterLoop(loader, ANGLE_LOOP);                                            // 切换到角度环，只能使用角度环
            DJIMotorSetRef(loader, loader->measure.total_angle + 3 * one_circle * REDUCTION_RATIO_LOADER/ NUM_PER_CIRCLE); // 发射3发
            hibernate_time = DWT_GetTimeline_ms();                                            // 记录触发指令的时间
            dead_time = 300;                                                                  // 完成3发弹丸发射的时间
        }
        break;
    // 连发模式,对速度闭环,射频后续修改为可变,目前固定为1Hz
    case LOAD_BURSTFIRE:
        // 改成速度环了
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        // //发弹数使用的是float
        // //先获取裁判系统的热量：裁判系统是层与层之间的，直接使用返回指针获取
        // float q_rest = shoot_cmd_recv.;
        // float
        DJIMotorSetRef(loader, shoot_cmd_recv.shoot_rate * one_circle * REDUCTION_RATIO_LOADER / NUM_PER_CIRCLE); //*2.5f
        // x颗/秒换算成速度: 已知一圈的载弹量,由此计算出1s需要转的角度,注意换算角速度(DJIMotor的速度单位是angle per second)
        break;
        // 拨盘反转,对速度闭环,后续增加卡弹检测(通过裁判系统剩余热量反馈和电机电流)
        // 也有可能需要从switch-case中独立出来

    case LOAD_REVERSE:
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        // ...
        break;
        // 理论上来说，永远不可能跑进default，但是由于可能受到磁力干扰或者不可抗的因素
        // 所以写一个default防止真的出现了未知情况，进入这个无限循环，蓝屏或者被看门狗找到，防止疯车
    default:
        while (1)
            ; // 未知模式,停止运行,检查指针越界,内存溢出等问题
    }
    last_load_mode = shoot_cmd_recv.load_mode;

    // 确定是否开启摩擦轮,后续可能修改为键鼠模式下始终开启摩擦轮(上场时建议一直开启)
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        // 根据收到的弹速设置设定摩擦轮电机参考值,需实测后填入
        switch (shoot_cmd_recv.bullet_speed)
        {
        case SMALL_AMU_30:
            DJIMotorSetRef(friction_l, 50500); // 50500
            DJIMotorSetRef(friction_r, 50500);
            break;
        default:                               //
            DJIMotorSetRef(friction_l, 37000); // 40500,摩擦轮角速度
            DJIMotorSetRef(friction_r, 37000); // 40500
            break;
        }
    }
    else // 关闭摩擦轮
    {
        DJIMotorSetRef(friction_l, 0);
        DJIMotorSetRef(friction_r, 0);
    }

    // 给cmd返回信息
    // 顶级防呆，只有测得的转动速度达到很大的时候，才会反馈为摩擦轮开启
    if (friction_l->measure.speed_aps > 10000 || friction_r->measure.speed_aps > 10000)
    {
        shoot_feedback_data.friction_mode = FRICTION_ON;
        test = shoot_feedback_data.friction_mode;
    }
    else
    {
        shoot_feedback_data.friction_mode = FRICTION_OFF;
        test = shoot_feedback_data.friction_mode;
    }

    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}
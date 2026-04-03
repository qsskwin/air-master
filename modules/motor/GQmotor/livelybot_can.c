#include "livelybot_can.h"
#include "can.h"
#include "bsp_can.h"
#include <string.h>
#include "bsp_dwt.h"
// #include "print_log/print_log.h"

CAN_RxHeaderTypeDef rx_header;
CAN_TxHeaderTypeDef tx_header;
uint8_t can1_rdata[24] = {0};

motor_state_t motor_state;
uint8_t motor_read_flag = 0;


/**
 * @brief 位置控制
 * @param id  电机ID
 * @param pos 位置：单位 0.0001 圈，如 pos = 5000 表示转到 0.5 圈的位置。
 * @param 力矩：单位：0.01 NM，如 torque = 110 表示最大力矩为 1.1NM
 */
void motor_control_pos(CAN_HandleTypeDef *hcan, uint8_t id, int32_t pos, int16_t tqe)
{
    uint8_t tdata[8] = {0x07, 0x07, 0x0A, 0x05, 0x00, 0x00, 0x80, 0x00};

    *(int16_t *)&tdata[2] = pos;
    *(int16_t *)&tdata[6] = tqe;

    can_send(hcan, 0x8000 | id, tdata, 8);
}


/**
 * @brief 速度控制
 * @param id 电机ID
 * @param vel 速度：单位 0.00025 转/秒，如 val = 1000 表示 0.25 转/秒
 * @param tqe 力矩：单位：0.01 NM，如 torque = 110 表示最大力矩为 1.1NM
 */
void motor_control_vel(CAN_HandleTypeDef *hcan, uint8_t id, int16_t vel, int16_t tqe)
{
    uint8_t tdata[8] = {0x07, 0x07, 0x00, 0x80, 0x20, 0x00, 0x80, 0x00};

    *(int16_t *)&tdata[4] = vel;
    *(int16_t *)&tdata[6] = tqe;

    can_send(hcan, 0x8000 | id, tdata, 8);
}


/**
 * @brief 力矩模式
 * @param id 电机ID
 * @param tqe 力矩：单位：0.01 NM，如 torque = 110 表示最大力矩为 1.1NM
 */
void motor_control_tqe(CAN_HandleTypeDef *hcan, uint8_t id, int32_t tqe)

{
  uint8_t tdata[8] = {0x05, 0x13, 0x00, 0x80, 0x20, 0x00, 0x80, 0x00};

  *(int16_t *)&tdata[2] = tqe;

  can_send(hcan, 0x8000 | id, tdata, 4);
}


/**
 * @brief 电机位置-速度-最大力矩控制，int16型
 * @param id  电机ID
 * @param pos 位置：单位 0.0001 圈，如 pos = 5000 表示转到 0.5 圈的位置。
 * @param vel 速度：单位 0.00025 转/秒，如 val = 1000 表示 0.25 转/秒
 * @param tqe 最大力矩：单位：0.01 NM，如 torque = 110 表示最大力矩为 1.1NM
 */
void motor_control_pos_vel_tqe(CAN_HandleTypeDef *hcan, uint8_t id, int16_t pos, int16_t vel, int16_t tqe)
{
    static uint8_t tdata[8] = {0x07, 0x35, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

    *(int16_t *)&tdata[2] = vel;
    *(int16_t *)&tdata[4] = tqe;
    *(int16_t *)&tdata[6] = pos;

    can_send(hcan, 0x8000 | id, tdata, 8);
}


/**
 * @brief 将当前位置设为电机零位(此指令只是在 RAM 中修改，还需配合 `conf write` 指令保存到 flash 中)
 * @param id 电机ID
 */
void rezero_pos(CAN_HandleTypeDef *hcan, uint8_t id)
{
    uint8_t tdata[] = {0x40, 0x01, 0x04, 0x64, 0x20, 0x63, 0x0a};

    can_send(hcan, 0x8000 | id, tdata, sizeof(tdata));
    // HAL_Delay(1000);  // 使用hal_delay报错
    DWT_Delay(1);

    conf_write(hcan, id);  // 保存设置
}


/**
 * @brief 将电机 RAM 中设置保存到 flash 中(使用此指令后建议给电机重新上电)
 * @param id 电机ID
 */
void conf_write(CAN_HandleTypeDef *hcan, uint8_t id)
{
    uint8_t tdata[] = {0x05, 0xb3, 0x02, 0x00, 0x00};

    can_send(hcan, 0x8000 | id, tdata, sizeof(tdata));
}


/**
 * @brief 周期返回电机位置、速度、力矩数据(返回数据格式和使用 0x17，0x01 指令获取的格式一样)
 * @param id 电机ID
 * @param t 返回周期（单位：ms）
 */
void timed_return_motor_status(CAN_HandleTypeDef *hcan, uint8_t id, int16_t t_ms)
{
    uint8_t tdata[] = {0x05, 0xb4, 0x02, 0x00, 0x00};

    *(int16_t *)&tdata[3] = t_ms;

    can_send(hcan, 0x8000 | id, tdata, sizeof(tdata));
}


/**
 * @brief 电机停止，注意：需让电机停止后再重置零位，否则无效
 * @param fdcanHandle &hfdcanx
 * @param motor id 电机ID
 */
void set_motor_stop(CAN_HandleTypeDef *fdcanHandle, uint8_t id)
{
    static uint8_t cmd[] = {0x01, 0x00, 0x00};

    can_send(fdcanHandle, 0x8000 | id, cmd, sizeof(cmd));
}


/**
 * @brief 电机刹车
 * @param fdcanHandle &hfdcanx
 * @param motor id 电机ID
 */
void set_motor_brake(CAN_HandleTypeDef *fdcanHandle, uint8_t id)
{
    static uint8_t cmd[] = {0x01, 0x00, 0x0f};

    can_send(fdcanHandle, 0x8000 | id, cmd, sizeof(cmd));
}


/**
 * @brief 读取电机位置、速度、力矩指令
 * @param id 电机ID
 */
void motor_read(CAN_HandleTypeDef *hcan, uint8_t id)
{
    static uint8_t tdata[8] = {0x17, 0x01};

    can_send(hcan, 0x8000 | id, tdata, sizeof(tdata));
}
/// @brief 有问题的函数名，需要修改与其他地方的函数名不一致，原函数名为HAL_CAN_RxFifo0MsgPendingCallback
/// 
// void LivelyBot_CAN_RxFifo0MsgPendingCallback(CANInstance *can_instance)
// {
//   CAN_HandleTypeDef *hcan = can_instance->can_handle; // 使用 CANInstance 结构体中的 can_handle 成员
//   uint8_t len = 0; // 初始化数据长度变量
//   if(hcan->Instance == CAN1) // 检查是否是CAN1实例
//   {
//       // 从接收FIFO0中获取CAN消息
//       HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, can1_rdata);
//       if (rx_header.DLC != 0) // 检查数据长度码（DLC）是否不为0
//       {
//           len = rx_header.DLC; // 获取数据长度
//           if (rx_header.IDE == CAN_ID_STD) // 检查是否是标准帧
//             {
//                 motor_state.motor_data.motor.id = rx_header.StdId; // 获取标准帧ID
//             }
//             else if (rx_header.IDE == CAN_ID_EXT) // 检查是否是扩展帧
//             {
//                 motor_state.motor_data.motor.id = rx_header.ExtId; // 获取扩展帧ID
//             }

//           // 将接收到的数据复制到电机状态数据结构体中，从第4字节开始，长度为len-2
//           memcpy(&motor_state.motor_data.data[4], &can1_rdata[2], len - 2);  
          
//           // 解析电机位置数据，单位为0.0001圈
//           motor_state.motor_data.motor.position = (*(int16_t *)&can1_rdata[2]) * 0.0001f;
          
//           // 解析电机速度数据，单位为0.00025转/秒
//           motor_state.motor_data.motor.velocity = (*(int16_t *)&can1_rdata[4]) * 0.00025f;
          
//           // 解析电机力矩数据，*0.004563是因为斜率为0.004563Nm，看文档可知
//           motor_state.motor_data.motor.torque = (*(int16_t *)&can1_rdata[6]) * 0.004563f;
          
//           // 打印电机位置、速度和力矩数据
//         //   print_log("motor pos-vel-torque:%lf,%lf,%lf\n", motor_state.motor_data.motor.position, motor_state.motor_data.motor.velocity , motor_state.motor_data.motor.torque);
          
//           // 设置电机读取标志
//           motor_read_flag = 1;
//       }
//   }  
// }

/**
 * @brief 通过CAN总线发送消息
 * @param hcan CAN句柄
 * @param id 消息ID
 * @param msg 消息数据
 * @param len 消息长度
 * @return uint8_t 返回0表示成功
 */
uint8_t can_send(CAN_HandleTypeDef* hcan, uint16_t id, uint8_t *msg, uint16_t len)
{
  // 判断ID类型，如果ID大于0x7FF，则为扩展ID，否则为标准ID
  if(id > 0x7FF)
  {
    tx_header.IDE = CAN_ID_EXT;  // 设置为扩展ID
    tx_header.ExtId = id;        // 设置扩展ID值
  }
  else
  {
    tx_header.IDE = CAN_ID_STD;  // 设置为标准ID
    tx_header.StdId = id;        // 设置标准ID值
  }
  
  tx_header.RTR = CAN_RTR_DATA;  // 设置为数据帧
  tx_header.DLC = len;           // 设置数据长度
  
  // 尝试将消息添加到第一个发送邮箱
  if(HAL_CAN_AddTxMessage(hcan, &tx_header, msg, (uint32_t*)CAN_TX_MAILBOX0) != HAL_OK)
  {
    // 如果第一个发送邮箱已满，尝试将消息添加到第二个发送邮箱
    if(HAL_CAN_AddTxMessage(hcan, &tx_header, msg, (uint32_t*)CAN_TX_MAILBOX1) != HAL_OK)
    {
      // 如果第二个发送邮箱也已满，尝试将消息添加到第三个发送邮箱
      HAL_CAN_AddTxMessage(hcan, &tx_header, msg, (uint32_t*)CAN_TX_MAILBOX2);
    }
  }
  
  return 0;  // 返回0表示成功
}



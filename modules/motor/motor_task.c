#include "motor_task.h"
#include "LK9025.h"
#include "HT04.h"
#include "dji_motor.h"
#include "step_motor.h"
#include "servo_motor.h"
#include "gqmotor.h"
#include "DMmotor.h"

void MotorControlTask()
{
    DJIMotorControl();
    LKMotorControl();

}

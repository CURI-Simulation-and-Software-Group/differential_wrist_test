#ifndef MOTOR_H
#define MOTOR_H
#include "can_fd.h"
#include <unistd.h>
#include <cstdint>
#include <cstring>
#include <iostream>
#ifdef __cplusplus
extern "C"
{
#endif
typedef enum{
    open_loop = 0,
    cur_control = 1,
    vel_control = 2,
    pos_control = 3
}CONTROL_MODE;

#define ADDR_IAP_FLAG 0x49
#define ADDR_WORK_MODE 0x30
#define ADDR_CLEAR_ERROR 0x0F
class WhjMotor {
public:
    // 构造函数
    WhjMotor(uint32_t motor_id = 1);

    // 成员函数
    int enable();
    int clearError();
    int select_mode(uint8_t controlMode);
    int set_velocity(double velRpm);
    int set_current(double curMa);
    int set_absposition(double posDeg);
    int read_status(void);
    int decodeMotorData(uint8_t* respMaxData);
    int decodeMotorData2(uint8_t* respMaxData);
    // 获取电机状态
    uint32_t motor_id_;
    double pos_;
    double last_pos_;
    double vel_;
    double cur_;
    int error_code_;
    int enable_status_;
    int brake_status_;
    int write_success_ = 0;
    int control_success_= 0;
private:
    // 私有成员函数
    int write_register(uint8_t addr, uint8_t values, uint8_t dlc);
    
    int servoControl(uint32_t canId, int32_t controlTarget);
};

#ifdef __cplusplus
}
#endif
#endif
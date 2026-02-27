#ifndef L28_H
#define L28_H
#include "can_fd.h"
#include <unistd.h>
#include <cstdint>
#include <cstring>
#include <iostream>
#ifdef __cplusplus
extern "C"
{
#endif


#define ADDR_IAP_FLAG 0x49
typedef enum{
    cur_control = 1,
    pos_control = 2,
    curpos_control = 3
}CONTROL_TYPE;
union FloatBytes {
    float value;
    uint8_t bytes[4];
};
class PFL28 {
public:
    // 构造函数
    PFL28(uint32_t motor_id = 1);

    // 成员函数
    int set_current(double curA);
    int set_absposition(double posDeg);
    int set_curposition(double posDeg, double curA);
    int decodeData(uint8_t* respMaxData);
    uint32_t motor_id_;
    float pos_;
    float last_pos_;
    float cur_;
    int error_code_;
    int enable_status_;
    int brake_status_;
    int write_success_ = 0;
    int control_success_= 0;
private:
    // 私有成员函数
    
    int servoControl(uint32_t canId, float controlTarget, float curTarget, CONTROL_TYPE controlType);
};

#ifdef __cplusplus
}
#endif
#endif
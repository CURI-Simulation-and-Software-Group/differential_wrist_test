#include "L28.h"  


#define TIMEOUT_MS 10
// 构造函数
PFL28::PFL28(uint32_t motor_id) : motor_id_(motor_id), pos_(0.0f), cur_(0.0f), last_pos_(0.0) {}
// 成员函数实现



int PFL28::set_current(double curA) {
    uint32_t canId = motor_id_;
    if (curA > 2.5)
    {
        std::cerr << "Current command out of range 2.5.0 : motor id : " << (int)motor_id_ << std::endl;
    }if(curA < 0.0)
    {
        std::cerr << "Current command must be positive : motor id : " << (int)motor_id_ << std::endl;
    }
    float curUnits = (float)(curA);
    return servoControl(canId,0.0, curUnits, cur_control);
}

int PFL28::set_absposition(double posDeg) {
    uint32_t canId = motor_id_;
    if (posDeg > 9.5)
    {
        std::cerr << "Position command out of range 10.0 : motor id : " << (int)motor_id_ << std::endl;
    }if(posDeg < 0.0)
    {
        std::cerr << "Position command must be positive : motor id : " << (int)motor_id_ << std::endl;
    }
    float posUnits = (float)(posDeg);
    //std::cout << "Setting position to: " << posUnits << " for motor ID: " << (int)motor_id_ << std::endl;
    return servoControl(canId, posUnits,2.5, pos_control);
}

int PFL28::set_curposition(double posDeg, double curA){
    uint32_t canId = motor_id_;
    if (posDeg > 9.5)
    {
        std::cerr << "Position command out of range 10.0 : motor id : " << (int)motor_id_ << std::endl;
    }if(posDeg < 0.0)
    {
        std::cerr << "Position command must be positive : motor id : " << (int)motor_id_ << std::endl;
    }
    if (curA > 2.5)
    {
        std::cerr << "Current command out of range 2.5.0 : motor id : " << (int)motor_id_ << std::endl;
    }if(curA < 0.0)
    {
        std::cerr << "Current command must be positive : motor id : " << (int)motor_id_ << std::endl;
    }
    float curUnits = (float)(curA);
    float posUnits = (float)(posDeg);

    std::cout << "Setting position to: " << posUnits << " for motor ID: " << (int)motor_id_ << std::endl;
    return servoControl(canId, posUnits,curUnits, curpos_control);
}

int PFL28::decodeData(uint8_t* respMaxData) {
    // pos_ 来自D0-D3（小端）
    FloatBytes posUnion;
    posUnion.bytes[0] = respMaxData[0];  // 低字节
    posUnion.bytes[1] = respMaxData[1];
    posUnion.bytes[2] = respMaxData[2];
    posUnion.bytes[3] = respMaxData[3];  // 高字节
    pos_ = posUnion.value;

    // cur_ 来自D4-D7（小端）
    FloatBytes curUnion;
    curUnion.bytes[0] = respMaxData[4];
    curUnion.bytes[1] = respMaxData[5];
    curUnion.bytes[2] = respMaxData[6];
    curUnion.bytes[3] = respMaxData[7];
    cur_ = curUnion.value;

    return 0;
}

int PFL28::servoControl(uint32_t canId, float posTarget, float curTarget, CONTROL_TYPE controlType) {
    uint8_t sendData[8] = {0};  // 初始化全0，修正数组大小

    FloatBytes PostargetUnion;
    FloatBytes CurtargetUnion;
    PostargetUnion.value = posTarget;
    CurtargetUnion.value = curTarget;
    if (controlType == cur_control) {
        // D0-D3: 全0
        // D4-D7: cur float字节（小端）
        sendData[4] = CurtargetUnion.bytes[0];
        sendData[5] = CurtargetUnion.bytes[1];
        sendData[6] = CurtargetUnion.bytes[2];
        sendData[7] = CurtargetUnion.bytes[3];
    } else if (controlType == pos_control) {
        // D0-D3: pos float字节（小端）
        // D4-D7: 全0
        sendData[0] = PostargetUnion.bytes[0];
        sendData[1] = PostargetUnion.bytes[1];
        sendData[2] = PostargetUnion.bytes[2];
        sendData[3] = PostargetUnion.bytes[3];
    } else
    {
        sendData[0] = PostargetUnion.bytes[0];
        sendData[1] = PostargetUnion.bytes[1];
        sendData[2] = PostargetUnion.bytes[2];
        sendData[3] = PostargetUnion.bytes[3];
        sendData[4] = CurtargetUnion.bytes[0];
        sendData[5] = CurtargetUnion.bytes[1];
        sendData[6] = CurtargetUnion.bytes[2];
        sendData[7] = CurtargetUnion.bytes[3];
    }

    uint8_t dlc = 8;
    uint32_t respId = 0;
    uint8_t respMaxData[64];
    uint8_t respDlc = 0;
    control_success_ = 0;

    uint8_t sendStatus = canfd_send(0, 0, canId, sendData, dlc);
    if (sendStatus < 0) {
        std::cerr << "Failed to send data to motor ID: " << (int)motor_id_ << std::endl;
        return -1; // 发送数据失败
    }

    uint8_t receiveStatus = canfd_receive(0, 0, &respId, respMaxData, &respDlc, TIMEOUT_MS);
    if (receiveStatus < 0) {
        std::cerr << "Failed to received data from motor ID: " << (int)motor_id_ << std::endl;
        return -1; // 接收数据失败
    }

    return decodeData(respMaxData);
}
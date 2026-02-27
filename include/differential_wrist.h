// DifferentialWrist.h
#pragma once

#include "L28.h"
#include <array>
#include <iostream>
#include <cmath>

class DifferentialWrist {
public:
    // 构造函数，传入两个电机的 CAN ID
    DifferentialWrist(uint32_t motor_id1, uint32_t motor_id2);

    // 获取当前两个自由度的角度（单位：度）
    // 返回值：{pitch_deg, yaw_deg}
    std::array<double, 2> getCurrentAngles() const;

    // 位置控制：输入目标 [pitch_deg, yaw_deg]
    // 会自动计算两个推杆的目标位置并下发
    int set_target_angles(const std::array<double, 2>& target_angles_deg);
private:
    PFL28 motor1_;  // 电机1
    PFL28 motor2_;  // 电机2
    static constexpr std::array<double, 2> bias = {4.0, 4.0};
    // 差速变换矩阵：关节角度 → 推杆位置（逆运动学）
    // target_pos = J_inv * target_angles
    // 这里给出一个常用示例（可根据实际几何测量调整）
    // 假设对称结构，pitch 主要由两电机同向运动，yaw 由差动运动
    // static constexpr double J_inv_data[2][2] = {
    //     { 0.5,  0.5},   // motor1_pos = 0.5*pitch + 0.5*yaw
    //     { 0.5, -0.5}    // motor2_pos = 0.5*pitch - 0.5*yaw
    // };

    // // 正向运动学矩阵（可选，用于 getCurrentAngles）
    // static constexpr double J_data[2][2] = {
    //     { 1.0,  1.0},   // pitch = motor1_pos + motor2_pos
    //     { 1.0, -1.0}    // yaw   = motor1_pos - motor2_pos
    // };
    static constexpr double J_inv_data[2][2] = {
        {1.0,  1.0},   // motor1 = bias1 + 1.0*pitch + 1.0*yaw
        {1.0, -1.0}    // motor2 = bias2 + 1.0*pitch - 1.0*yaw
    };

    // 正运动学矩阵（对应上面逆矩阵）
    static constexpr double J_data[2][2] = {
        {0.5,  0.5},   // pitch = 0.5*(motor1-bias1) + 0.5*(motor2-bias2)
        {0.5, -0.5}    // yaw   = 0.5*(motor1-bias1) - 0.5*(motor2-bias2)
    };
    static constexpr double PITCH_MIN = -4.0;
    static constexpr double PITCH_MAX =  4.0;
    static constexpr double YAW_MIN   = -2.0;
    static constexpr double YAW_MAX   =  2.0;
    // 矩阵乘法辅助函数（2x1）
    static std::array<double, 2> matrix_multiply_2x2_2x1(
        const double mat[2][2], const std::array<double, 2>& vec);
};

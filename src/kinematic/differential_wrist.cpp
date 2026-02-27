// DifferentialWrist.cpp
#include "differential_wrist.h"

DifferentialWrist::DifferentialWrist(uint32_t motor_id1, uint32_t motor_id2)
    : motor1_(motor_id1), motor2_(motor_id2) {}

std::array<double, 2> DifferentialWrist::getCurrentAngles() const {
    // 先减去偏置
    std::array<double, 2> adjusted_pos = {
        motor1_.pos_ - bias[0],
        motor2_.pos_ - bias[1]
    };

    // 正运动学计算
    return matrix_multiply_2x2_2x1(J_data, adjusted_pos);
}

int DifferentialWrist::set_target_angles(const std::array<double, 2>& target_angles_deg) {
    double pitch_target = target_angles_deg[0];
    double yaw_target   = target_angles_deg[1];

    // 新增：关节角度软限位检查
    if (pitch_target < PITCH_MIN || pitch_target > PITCH_MAX ||
        yaw_target   < YAW_MIN   || yaw_target   > YAW_MAX) {
        std::cerr << "[DifferentialWrist] 目标关节角度超出软限位！\n"
                  << "  允许范围: pitch [" << PITCH_MIN << ", " << PITCH_MAX << "] deg, "
                  << "yaw [" << YAW_MIN << ", " << YAW_MAX << "] deg\n"
                  << "  实际目标: pitch = " << pitch_target << " deg, "
                  << "yaw = " << yaw_target << " deg\n";
        return -1;
    }
    // 逆运动学：计算两个推杆的目标位置
    std::array<double, 2> delta_pos = matrix_multiply_2x2_2x1(J_inv_data, target_angles_deg);
    
    double pos1_target = bias[0] + delta_pos[0];
    double pos2_target = bias[1] + delta_pos[1];


    std::cout << "pos 1 target" << pos1_target << "pos 2 target" << pos2_target <<std::endl;
    int ret1 = motor1_.set_curposition(pos1_target, 1.0);
    int ret2 = motor2_.set_curposition(pos2_target, 1.0);
    // int ret1 = motor1_.set_absposition(pos1_target);
    // int ret2 = motor2_.set_absposition(pos2_target);
    if (ret1 < 0 || ret2 < 0) {
        std::cerr << "[DifferentialWrist] Failed to send position command to one or both motors.\n";
        return -1;
    }

    return 0;
}



std::array<double, 2> DifferentialWrist::matrix_multiply_2x2_2x1(
    const double mat[2][2], const std::array<double, 2>& vec) {
    std::array<double, 2> result;
    result[0] = mat[0][0] * vec[0] + mat[0][1] * vec[1];
    result[1] = mat[1][0] * vec[0] + mat[1][1] * vec[1];
    return result;
}
constexpr std::array<double, 2> DifferentialWrist::bias;
constexpr double DifferentialWrist::J_inv_data[2][2];
constexpr double DifferentialWrist::J_data[2][2];
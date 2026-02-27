#ifndef ROBOT_ARM_H
#define ROBOT_ARM_H
#include <iostream>
#include <thread>
#include <iomanip>
#include <csignal>
#include <math.h>
#include <unistd.h>
#include <map>
#include <mutex>
#include "motor.h"
#include <vector>
#include "polynomial_trajectory.h"
#include "pos_controller.h"
#include <cstdio>  // 用于FILE*和fprintf
class RobotArms {
public:
    // 构造函数：传入左臂和右臂的电机ID数组（每个臂7个ID）
    RobotArms(int arm_index = 0, int can_channel = 0, const uint32_t* motor_ids = nullptr, const int *enable_list= nullptr,
             const double * gear_ratio = nullptr, const int * sign = nullptr, const double *init_mdh_degrees = nullptr);
    
    // 析构函数
    ~RobotArms();
    int initialize();
    int set_control_mode(CONTROL_MODE mode);
    
    int set_mdh_position(int index, double mdh_pos);
    int set_velocity(int index, double vel_degree);
    int set_current(int index, double cur_ma);
    
    int plan_to_mdh_position(double *mdh_degrees,double dt, double T,double* kp, CONTROL_MODE mode);
    double get_mdh_position(int index);
    double get_velocity(int index);
    double get_current(int index);
    double mdh_to_joints(int index, const double mdh_degrees);
    double joints_to_mdh(int index, const double joints_degrees);
private:
    WhjMotor arm_motors_[7];
    double gear_ratio_[7];
    int sign_[7];
    double init_mdh_degrees_[7];
    int enable_list_[7];
    int arm_index_;
    int can_channel_;
    int num_joints_ = 7;
    std::map<uint32_t, WhjMotor*> motor_map_;
    int poll_responses(int timeout_ms=10);
};

#endif // ROBOT_ARM_H
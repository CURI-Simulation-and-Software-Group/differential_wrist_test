#pragma once
#include <yaml-cpp/yaml.h>
#include <array>
#include <cstdint>
#include <stdexcept>
#include "kinematics.h"
#include <string>
#include <fstream>

const size_t NUM_ARM = 2;
const size_t NUM_JOINTS_PER_ARM = 7;
const size_t NUM_JOINTS_HEAD = 2;

// Data Structures
struct KinematicParams {
    std::array<double, NUM_JOINTS_PER_ARM> a{};
    std::array<double, NUM_JOINTS_PER_ARM> alpha{};
    std::array<double, NUM_JOINTS_PER_ARM> d{};
    std::array<int, NUM_JOINTS_PER_ARM> sign{};
    std::array<double, 6> base_to_world{};
    std::array<double, NUM_JOINTS_PER_ARM> offset{};
    std::array<double, NUM_JOINTS_PER_ARM> initial_position{};
};
struct DynamicParms {
    std::array<double, NUM_JOINTS_PER_ARM*4> dynamic_parameters{};
};


struct MotorParams {
    std::array<uint32_t, NUM_JOINTS_PER_ARM> ids{};
    std::array<int, NUM_JOINTS_PER_ARM> enabled{};
    std::array<double, NUM_JOINTS_PER_ARM> gear_ratios{};
    std::array<int, NUM_JOINTS_PER_ARM> sign{};
    std::array<double, NUM_JOINTS_PER_ARM> rated_torque{};
    int can_channel = 0;
    int pdo_auto_report_ms = 0;
    int use_pdo = 0;
};

struct TorqueSensorParams {
    std::array<unsigned int,NUM_JOINTS_PER_ARM> ids{};
    std::array<int, NUM_JOINTS_PER_ARM> enabled{};
    int device_type; // 0: CANABLE, 1: USBCANII
    int can_channel = 0;
};

struct HandParams {
    int id = 0;
    int16_t hand_cmd[6];
};

struct ControlParams {
    struct PositionControl {
        double dt = 0.0;
        double T = 0.0;
        bool use_hand = false;
        bool use_torque_sensor = false;
        std::array<double, NUM_JOINTS_PER_ARM> command_degrees{};
        std::array<double, 6> cartesian_command{};
    };

    struct VelocityControl {
        double interpolation_dt = 0.0;
        int interpolation_T = 0;
        std::array<double, NUM_JOINTS_PER_ARM> kp{};
        std::array<double, NUM_JOINTS_PER_ARM> max_velocity{};
        double error_tolerance = 0.0;
        bool use_torque_sensor = false;
        std::array<double, NUM_JOINTS_PER_ARM> command_degrees{};
    };

    struct ForceControl {
        struct Admittance {
            double dt = 0.0;
            int T = 0;
            std::array<double, NUM_JOINTS_PER_ARM> stiffness{};
            std::array<double, NUM_JOINTS_PER_ARM> damping{};
            std::array<double, NUM_JOINTS_PER_ARM> inertia{};
            std::array<double, NUM_JOINTS_PER_ARM> deadzone{};
            std::array<double, NUM_JOINTS_PER_ARM> output_limits{};
            bool use_torque_sensor = false;
        };

        struct GravityCompensation {
            double dt = 0.0;
            int T = 0;
            std::array<double, 28> dynamics_parameters{}; // 7 * 4
            std::array<double, NUM_JOINTS_PER_ARM> stiffness{};
            std::array<double, NUM_JOINTS_PER_ARM> damping{};
            bool use_torque_sensor = false;
        };

        Admittance admittance[NUM_ARM];
        GravityCompensation gravity_compensation[NUM_ARM];
    };

    PositionControl position[NUM_ARM];
    VelocityControl velocity[NUM_ARM];
    ForceControl force;

    PositionControl head_position;
    VelocityControl head_velocity;
};

struct RobotConfig {
    size_t num_arms = NUM_ARM;
    size_t num_joints_per_arm = NUM_JOINTS_PER_ARM;
    size_t num_joints_head = 2;
    double pulse_to_degree = 0.0;
    double pulse_to_radian = 0.0;

    KinematicParams kinematics[NUM_ARM]; // left and right arm
    DynamicParms dynamic[NUM_ARM]; // left and right arm
    MotorParams motors[NUM_ARM+1];// left and right arm and head
    TorqueSensorParams torque_sensors[NUM_ARM];
    HandParams hands[NUM_ARM];
    ControlParams control;
};

class ConfigLoader {
public:
    explicit ConfigLoader(const std::string& filename);
    RobotConfig& getRobotConfig(){ return robot_config_; }

private:
    RobotConfig robot_config_;

    void loadFromFile(const std::string& filename);
    void parseKinematics(const YAML::Node& node);
    void parseHardware(const YAML::Node& node);
    void parseControl(const YAML::Node& node);
    void parseDynamics(const YAML::Node& node);
    template<typename T, size_t N>
    void copyYAMLToArray(const YAML::Node& yaml_node, std::array<T, N>& dest) {
        if (!yaml_node || yaml_node.size() > N) {
            throw std::runtime_error("Invalid array size in YAML or node is empty");
        }
        for (size_t i = 0; i < yaml_node.size(); ++i) {
            dest[i] = yaml_node[i].as<T>();
        }
    };

    template<typename T, size_t N>
    void copyYAMLToArrayOpt(const YAML::Node& yaml_node, std::array<T, N>& dest, bool optional = false) {
        if (!yaml_node && optional) return;
        if (!yaml_node || yaml_node.size() != N) {
            throw std::runtime_error("Invalid or missing array in YAML");
        }
        for (size_t i = 0; i < N; ++i) {
            dest[i] = yaml_node[i].as<T>();
        }
    };
};

ConfigLoader::ConfigLoader(const std::string& filename) {
    loadFromFile(filename);
}
void ConfigLoader::loadFromFile(const std::string& filename) {
    YAML::Node config = YAML::LoadFile(filename);

    if (!config["robot"] || !config["kinematics"] || !config["hardware"] || !config["control"]) {
        throw std::runtime_error("Missing required sections in config file");
    }

    robot_config_.num_joints_per_arm = config["robot"]["num_joints_per_arm"].as<size_t>();
    robot_config_.num_joints_head = config["robot"]["num_joints_head"].as<size_t>();
    robot_config_.pulse_to_degree = config["robot"]["pulse_to_degree"].as<double>();
    robot_config_.pulse_to_radian = config["robot"]["pulse_to_radian"].as<double>();

    parseKinematics(config["kinematics"]);
    parseDynamics(config["dynamics"]);
    parseHardware(config["hardware"]);
    parseControl(config["control"]);
}

void ConfigLoader::parseKinematics(const YAML::Node& node) {
    const char* arm_names[NUM_ARM] = {"left_arm", "right_arm"};
    for (int i = 0; i < NUM_ARM; ++i) {
        auto& kin = robot_config_.kinematics[i];
        const YAML::Node& arm_node = node[arm_names[i]];

        copyYAMLToArray(arm_node["a"], kin.a);
        copyYAMLToArray(arm_node["alpha"], kin.alpha);
        copyYAMLToArray(arm_node["d"], kin.d);
        copyYAMLToArray(arm_node["sign"], kin.sign);
        copyYAMLToArray(arm_node["base_to_world"], kin.base_to_world);
        copyYAMLToArray(arm_node["offset"], kin.offset);
        copyYAMLToArray(arm_node["init_mdhpos"], kin.initial_position);

        // Update global robot array
        for (size_t j = 0; j < NUM_JOINTS_PER_ARM; ++j) {
            g_robot[i].m_mdh.a[j] = kin.a[j];
            g_robot[i].m_mdh.alpha[j] = kin.alpha[j];
            g_robot[i].m_mdh.d[j] = kin.d[j];
            g_robot[i].m_mdh.offset[j] = kin.offset[j];
            g_robot[i].m_mdh.sign[j] = robot_config_.motors[i].sign[j];
            g_robot[i].m_mdh.m_init_mdhpos[j] = kin.initial_position[j];
            g_robot[i].m_ratio.joint_ratio[j] = robot_config_.motors[i].gear_ratios[j];
            
        }
        for (size_t j = 0; j < 6; ++j) {
            g_robot[i].m_mdh.base_to_world[j] = kin.base_to_world[j];
        }
    }
}
void ConfigLoader::parseDynamics(const YAML::Node& node) {
    const char* arm_names[NUM_ARM] = {"left_arm", "right_arm"};
    for (int i = 0; i < NUM_ARM; ++i) {
        auto& dyn = robot_config_.dynamic[i];
        const YAML::Node& arm_node = node[arm_names[i]];

        copyYAMLToArray(arm_node["dynamics_parm"], dyn.dynamic_parameters);
    }
}
void ConfigLoader::parseHardware(const YAML::Node& node) {
    const char* arm_names[NUM_ARM+1] = {"left_arm", "right_arm", "head"};

    for (int i = 0; i < (NUM_ARM+1); ++i) {
        auto& motor = robot_config_.motors[i];
        const YAML::Node& motor_node = node["motor"][arm_names[i]];

        copyYAMLToArray(motor_node["ids"], motor.ids);
        copyYAMLToArray(motor_node["enabled"], motor.enabled);
        copyYAMLToArray(motor_node["gear_ratios"], motor.gear_ratios);
        copyYAMLToArray(motor_node["sign"], motor.sign);
        copyYAMLToArray(motor_node["rated_torque"], motor.rated_torque);
        motor.use_pdo = node["can"]["use_pdo"].as<bool>();
        motor.can_channel = node["can"][arm_names[i]]["channel"].as<int>();
        motor.pdo_auto_report_ms = node["can"][arm_names[i]]["pdo_auto_report_ms"].as<int>();
    }

    for (int i = 0; i < NUM_ARM; ++i) {
        auto& ts = robot_config_.torque_sensors[i];
        const YAML::Node& ts_node = node["torque_sensor"][arm_names[i]];

        copyYAMLToArray(ts_node["ids"], ts.ids);
        copyYAMLToArray(ts_node["enabled"], ts.enabled);
        ts.can_channel = node["can"]["torque_sensor"]["channel"][i].as<int>();
        ts.device_type = node["can"]["torque_sensor"]["device_type"].as<int>();
    }

    for (int i = 0; i < NUM_ARM; ++i) {
        robot_config_.hands[i].id = node["hand"][arm_names[i]]["id"].as<int>();
        for (int j = 0;j<6;++j)
        {
            robot_config_.hands[i].hand_cmd[j]= node["hand"][arm_names[i]]["cmd"][j].as<int16_t>();
        }
        
        
    }

}

void ConfigLoader::parseControl(const YAML::Node& node) {
    const char* arm_names[NUM_ARM] = {"left_arm", "right_arm"};
    const YAML::Node& pos_node = node["position"];
    const YAML::Node& vel_node = node["velocity"];
    const YAML::Node& force_node = node["force"];

    // Position control
    for (int i = 0; i < NUM_ARM; ++i) {
        auto& pc = robot_config_.control.position[i];
        const YAML::Node& arm_node = pos_node[arm_names[i]];

        pc.dt = arm_node["dt"].as<double>();
        pc.T = arm_node["T"].as<double>();
        pc.use_torque_sensor = arm_node["use_torque_sensor"].as<bool>();
        copyYAMLToArray(arm_node["command_degrees"], pc.command_degrees);
        copyYAMLToArray(arm_node["cartesian_command"], pc.cartesian_command);
    }

    // Velocity control
    for (int i = 0; i < NUM_ARM; ++i) {
        auto& vc = robot_config_.control.velocity[i];
        const YAML::Node& arm_node = vel_node[arm_names[i]];

        vc.interpolation_dt = arm_node["interpolation_dt"].as<double>();
        vc.interpolation_T = arm_node["interpolation_T"].as<int>();
        vc.error_tolerance = arm_node["error_tolerance"].as<double>();
        vc.use_torque_sensor = arm_node["use_torque_sensor"].as<bool>();
        copyYAMLToArray(arm_node["kp"], vc.kp);
        copyYAMLToArray(arm_node["max_velocity"], vc.max_velocity);
        copyYAMLToArray(arm_node["command_degrees"], vc.command_degrees);
    }

    // Force control
    const YAML::Node& ac_node = force_node["admittance"];
    const YAML::Node& gc_node = force_node["gravity_compensation"];

    for (int i = 0; i < NUM_ARM; ++i) {
        auto& ac = robot_config_.control.force.admittance[i];
        const YAML::Node& arm_node = ac_node[arm_names[i]];

        ac.dt = arm_node["dt"].as<double>();
        ac.T = arm_node["T"].as<int>();
        copyYAMLToArray(arm_node["K"], ac.stiffness);
        copyYAMLToArray(arm_node["damp"], ac.damping);
        copyYAMLToArray(arm_node["inertia"], ac.inertia);
        copyYAMLToArray(arm_node["deadzone"], ac.deadzone);
        copyYAMLToArray(arm_node["output_limits"], ac.output_limits);
    }

    for (int i = 0; i < NUM_ARM; ++i) {
        auto& gc = robot_config_.control.force.gravity_compensation[i];
        const YAML::Node& arm_node = gc_node[arm_names[i]];

        gc.dt = arm_node["dt"].as<double>();
        gc.T = arm_node["T"].as<int>();
        gc.use_torque_sensor = arm_node["use_torque_sensor"].as<bool>();
        copyYAMLToArray(arm_node["K"], gc.stiffness);
        copyYAMLToArray(arm_node["damp"], gc.damping);
    }
}
#define MAX_TRAJECTORY_POINTS 12
struct PourTea
{
    int num_points;
    int operation_mode[2]; // 0: position control, 1: velocity control
    double dt[2][MAX_TRAJECTORY_POINTS];
    double T[2][MAX_TRAJECTORY_POINTS];
    double vel_T[2][MAX_TRAJECTORY_POINTS];
    bool use_hand;
    double pour_tea_target[NUM_ARM][MAX_TRAJECTORY_POINTS][NUM_JOINTS_PER_ARM];
    int16_t hand_angles[NUM_ARM][MAX_TRAJECTORY_POINTS][6];
};

class DemoParamLoader {
public:
    PourTea pour_tea;
    
    explicit DemoParamLoader(const std::string& filename) {
        YAML::Node config = YAML::LoadFile(filename);
        // 基础参数验证
        parsePourTeaParams(config["pour_tea"]);
    }

private:
    void parsePourTeaParams(const YAML::Node& node) {
        // Parse basic parameters
        pour_tea.use_hand = node["use_hand"].as<bool>();
        pour_tea.num_points = node["num_points"].as<double>();
        // Handle different arm names in YAML (left_arm_t vs left_arm)
        const char* yaml_arm_names[NUM_ARM] = {"left_arm", "right_arm"};
        for (int i = 0; i < NUM_ARM; ++i) {
            const YAML::Node& arm_node = node[yaml_arm_names[i]];
            pour_tea.operation_mode[i] = arm_node["control_mode"].as<int>();
            //Parse joint angles trajectory
            int trajectory_points = std::min(static_cast<int>(arm_node["joint_angles"].size()), 10);
            
            for (int point = 0; point < trajectory_points; ++point) {
                const YAML::Node& point_data = arm_node["joint_angles"][point];
                const YAML::Node& hand_data = arm_node["hand_angles"][point];
                pour_tea.dt[i][point] = arm_node["dt"][point].as<double>();
                pour_tea.T[i][point] = arm_node["T"][point].as<double>();
                pour_tea.vel_T[i][point] = arm_node["vel_T"][point].as<double>();
                for (int j = 0; j < NUM_JOINTS_PER_ARM; ++j) {
                    pour_tea.pour_tea_target[i][point][j] = point_data[j].as<double>();
                }
                for (int j = 0; j < 6; ++j) {
                    pour_tea.hand_angles[i][point][j] = hand_data[j].as<int>();
                }
            }
            
    
        }
    }
};
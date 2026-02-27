#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <array>
#include <cmath>
#include <signal.h>

#include "L28.h"
#include "can_fd.h"
#include "differential_wrist.h"
#include "polynomial_trajectory.h"

// 全局标志，用于 Ctrl+C 中断
volatile sig_atomic_t g_running = 1;

void signal_handler(int sig) {
    std::cout << "\n收到中断信号，准备归零并退出...\n";
    g_running = 0;
}

int main(int argc, char *argv[])
{
    // 注册 Ctrl+C 信号
    signal(SIGINT, signal_handler);

    // 初始化 CAN
    if (canfd_init(0, 0) < 0) {
        std::cerr << "CAN 初始化失败！\n";
        return -1;
    }

    // 创建手腕实例（根据你的电机 ID 修改）
    DifferentialWrist wrist(0x01, 0x02);

    // 打印初始角度
    std::cout << std::fixed << std::setprecision(3);
    auto current = wrist.getCurrentAngles();
    std::cout << "初始角度: pitch = " << current[0] << "°, yaw = " << current[1] << "°\n\n";

    // 先强制归零（安全起见）
    std::cout << "先归零位姿...\n";
    wrist.set_target_angles({0.0, 0.0});
    std::this_thread::sleep_for(std::chrono::seconds(4));

    const double PI = 3.141592653589793;

    // 参数定义
    const double time_to_start = 4.0;   // 从零位平滑移动到转圈起始点的时间（五次多项式）
    const double T_circle     = 15.0;  // 完整转一圈的时间（慢一点更好看，转圈更明显）
    const double time_back    = 4.0;   // 从转圈结束点回零的时间（五次多项式）

    const std::array<double, 2> circle_start = {0.0, 2.0};  // 转圈起始/结束点：pitch=0°, yaw=+2°（yaw 极限）

    std::cout << "开始执行手腕“转一圈” demo（只有一段核心转圈运动）\n";
    std::cout << "运动流程：\n";
    std::cout << "1. 五次多项式平滑 yaw 到 +2°（起始点）\n";
    std::cout << "2. 参数化椭圆轨迹完整转一圈（pitch ±4°，yaw ±2°，视觉上像手腕末端画圈转动）\n";
    std::cout << "3. 五次多项式平滑回到零位\n";
    std::cout << "转圈部分约 " << T_circle << " 秒，运动非常平滑、无冲击。\n";
    std::cout << "按 Ctrl+C 可随时中断并归零。\n\n";

    // 第1段：五次多项式从 {0,0} 到 {0, +2°}
    if (g_running) {
        std::cout << "第1段：移动到转圈起始点 (pitch=0°, yaw=2°)\n";
        auto A_pitch1 = polynomial_trajectory::calculateCoefficients(0.0, 0.0, 0.0, circle_start[0], 0.0, 0.0, time_to_start);
        auto A_yaw1   = polynomial_trajectory::calculateCoefficients(0.0, 0.0, 0.0, circle_start[1], 0.0, 0.0, time_to_start);

        auto seg_start = std::chrono::steady_clock::now();
        const double dt = 0.05;  // 50ms 控制周期

        while (g_running) {
            double t = std::chrono::duration_cast<std::chrono::duration<double>>(
                std::chrono::steady_clock::now() - seg_start).count();
            if (t >= time_to_start) break;

            auto [tp, _, __] = polynomial_trajectory::evaluatePolynomial(A_pitch1, t);
            auto [ty, ___, ____] = polynomial_trajectory::evaluatePolynomial(A_yaw1, t);

            wrist.set_target_angles({tp, ty});

            current = wrist.getCurrentAngles();
            std::cout << "\rt = " << std::setw(5) << std::setprecision(2) << t << "s | "
                      << "目标: (p=" << std::setw(6) << tp << ", y=" << std::setw(6) << ty << ") | "
                      << "当前: (p=" << std::setw(6) << current[0] << ", y=" << std::setw(6) << current[1] << ")"
                      << std::flush;

            std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(dt * 1000)));
        }
        std::cout << "\n第1段完成\n\n";
    }

    // 第2段：核心“转一圈”（参数化椭圆轨迹，完整一圈）
    if (g_running) {
        std::cout << "第2段（核心）：开始转一圈（椭圆轨迹，约 " << T_circle << " 秒）\n";

        auto circle_start_time = std::chrono::steady_clock::now();
        const double dt = 0.05;

        while (g_running) {
            double t = std::chrono::duration_cast<std::chrono::duration<double>>(
                std::chrono::steady_clock::now() - circle_start_time).count();
            if (t >= T_circle) break;

            double theta = 2.0 * PI * t / T_circle;
            double target_pitch = 4.0 * std::sin(theta);                   // pitch ±4°
            double target_yaw   = 2.0 * std::cos(theta);                   // yaw ±2°，起始为 +2°

            wrist.set_target_angles({target_pitch, target_yaw});

            current = wrist.getCurrentAngles();
            std::cout << "\rt = " << std::setw(5) << std::setprecision(2) << t << "s | "
                      << "目标: (p=" << std::setw(6) << target_pitch << ", y=" << std::setw(6) << target_yaw << ") | "
                      << "当前: (p=" << std::setw(6) << current[0] << ", y=" << std::setw(6) << current[1] << ")"
                      << std::flush;

            std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(dt * 1000)));
        }
        std::cout << "\n转一圈完成\n\n";
    }

    // 第3段：五次多项式从 {0, +2°} 回 {0,0}
    if (g_running) {
        std::cout << "第3段：平滑回到零位\n";
        auto A_pitch2 = polynomial_trajectory::calculateCoefficients(circle_start[0], 0.0, 0.0, 0.0, 0.0, 0.0, time_back);
        auto A_yaw2   = polynomial_trajectory::calculateCoefficients(circle_start[1], 0.0, 0.0, 0.0, 0.0, 0.0, time_back);

        auto seg_start = std::chrono::steady_clock::now();
        const double dt = 0.05;

        while (g_running) {
            double t = std::chrono::duration_cast<std::chrono::duration<double>>(
                std::chrono::steady_clock::now() - seg_start).count();
            if (t >= time_back) break;

            auto [tp, _, __] = polynomial_trajectory::evaluatePolynomial(A_pitch2, t);
            auto [ty, ___, ____] = polynomial_trajectory::evaluatePolynomial(A_yaw2, t);

            wrist.set_target_angles({tp, ty});

            current = wrist.getCurrentAngles();
            std::cout << "\rt = " << std::setw(5) << std::setprecision(2) << t << "s | "
                      << "目标: (p=" << std::setw(6) << tp << ", y=" << std::setw(6) << ty << ") | "
                      << "当前: (p=" << std::setw(6) << current[0] << ", y=" << std::setw(6) << current[1] << ")"
                      << std::flush;

            std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(dt * 1000)));
        }
        std::cout << "\n第3段完成\n\n";
    }

    std::cout << "手腕“转一圈” demo 完成，已回到零位。\n";
    return 0;
}
#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <array>
#include <signal.h>

#include "L28.h"
#include "can_fd.h"
#include "differential_wrist.h"
#include "polynomial_trajectory.h"

// 全局中断标志（支持 Ctrl+C 安全退出）
volatile sig_atomic_t g_running = 1;

void signal_handler(int sig) {
    std::cout << "\n收到中断信号，直接停止并尝试归零...\n";
    g_running = 0;
}

int main(int argc, char *argv[])
{
    // 注册 Ctrl+C
    signal(SIGINT, signal_handler);

    // 初始化 CAN
    if (canfd_init(0, 0) < 0) {
        std::cerr << "CAN 初始化失败！\n";
        return -1;
    }

    // 创建手腕实例（根据你的电机 ID 修改）
    DifferentialWrist wrist(0x01, 0x02);

    // 获取并打印当前角度（作为起点）
    std::cout << std::fixed << std::setprecision(3);
    auto current = wrist.getCurrentAngles();
    std::cout << "当前角度（轨迹起点）: pitch = " << current[0] << "°, yaw = " << current[1] << "°\n";

    // 如果当前已经在零位附近，直接退出
    if (std::abs(current[0]) < 0.1 && std::abs(current[1]) < 0.1) {
        std::cout << "已经在零位附近，无需运动。\n";
        return 0;
    }

    // 轨迹参数
    const double T = 2.0;  // 总时间 6 秒（可根据实际速度调整，越大越慢越平滑）

    std::cout << "开始五次多项式平滑归零（时间 " << T << " 秒）\n";
    std::cout << "起点/终点速度和加速度均为 0，运动非常平滑。\n\n";

    // 分别为 pitch 和 yaw 计算五次多项式系数
    auto A_pitch = polynomial_trajectory::calculateCoefficients(
        current[0], 0.0, 0.0,   // 起点位置、速度、加速度
        0.0,        0.0, 0.0,   // 终点位置、速度、加速度
        T
    );

    auto A_yaw = polynomial_trajectory::calculateCoefficients(
        current[1], 0.0, 0.0,
        0.0,        0.0, 0.0,
        T
    );

    // 开始计时并执行轨迹
    auto start_time = std::chrono::steady_clock::now();
    const double dt = 0.05;  // 50ms 控制周期

    while (g_running) {
        double t = std::chrono::duration_cast<std::chrono::duration<double>>(
            std::chrono::steady_clock::now() - start_time).count();

        if (t >= T) break;

        // 计算当前目标角度
        auto [target_pitch, _, __] = polynomial_trajectory::evaluatePolynomial(A_pitch, t);
        auto [target_yaw,   ___, ____] = polynomial_trajectory::evaluatePolynomial(A_yaw, t);

        wrist.set_target_angles({target_pitch, target_yaw});

        // 实时打印
        current = wrist.getCurrentAngles();
        std::cout << "\rt = " << std::setw(5) << std::setprecision(2) << t << "s | "
                  << "目标: (p=" << std::setw(6) << target_pitch << ", y=" << std::setw(6) << target_yaw << ") | "
                  << "当前: (p=" << std::setw(6) << current[0] << ", y=" << std::setw(6) << current[1] << ")"
                  << std::flush;

        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(dt * 1000)));
    }

    // 确保最终到位
    std::cout << "\n轨迹完成，强制设置零位...\n";
    wrist.set_target_angles({0.0, 0.0});
    std::this_thread::sleep_for(std::chrono::seconds(1));

    std::cout << "平滑归零完成。\n";
    return 0;
}
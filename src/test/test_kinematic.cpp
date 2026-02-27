#include <iostream>
#include <iomanip>
#include <thread>
#include <signal.h>
#include <fstream>
#include <chrono>
#include <vector>
#include <cmath>
#include <array>

#include "L28.h"
#include "can_fd.h"
#include "differential_wrist.h"

// 全局标志，用于信号中断
volatile sig_atomic_t g_running = 1;

void signal_handler(int sig) {
    std::cout << "\n收到中断信号，准备归零并退出...\n";
    g_running = 0;
}

int main(int argc, char *argv[])
{
    // 注册信号处理（Ctrl+C）
    signal(SIGINT, signal_handler);

    // 初始化 CAN FD（根据你的硬件修改参数）
    canfd_init(0, 0);

    // 创建 DifferentialWrist 实例（电机 CAN ID 0x01 和 0x02）
    DifferentialWrist wrist(0x01, 0x02);

    // 打印初始角度
    auto current = wrist.getCurrentAngles();
    std::cout << std::fixed << std::setprecision(3);
    std::cout << "初始角度: pitch = " << current[0] << "°, yaw = " << current[1] << "°\n\n";

    // 定义测试轨迹（{pitch, yaw}，单位：度）
    std::vector<std::array<double, 2>> trajectory = {
        {0.0, 0.0},   // 归零
        {4.0, 0.0},   // pitch 正向
        {0.0, 2.0},   // pitch + yaw
        {0.0, -2.0},   // yaw 正向
        {-4.0, 0.0},   // 对角运动
        {0.0, 0.0},
        {-4.0, 0.0},
        {4.0, 0.0},   // 再次归零
        {0.0, 2.0},
        {0.0, -2.0}
    };

    std::cout << "开始执行位置控制轨迹（共 " << trajectory.size() << " 个点）...\n";
    std::cout << "每个目标保持 5 秒，按 Ctrl+C 可中断并归零。\n\n";

    for (const auto& target : trajectory) {
        if (!g_running) break;

        std::cout << "设置目标: pitch = " << target[0] << "°, yaw = " << target[1] << "°\n";
        int ret = wrist.set_target_angles(target);
        if (ret < 0) {
            std::cerr << "设置目标失败！\n";
            break;
        }

        // 在等待期间实时打印当前角度
        auto start_time = std::chrono::steady_clock::now();
        while (g_running &&
               std::chrono::duration_cast<std::chrono::seconds>(
                   std::chrono::steady_clock::now() - start_time).count() < 0.5) {
            current = wrist.getCurrentAngles();
            std::cout << "\r当前角度: pitch = " << std::setw(8) << current[0]
                      << "°, yaw = " << std::setw(8) << current[1] << "°" << std::flush;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        std::cout << "\n\n";
    }

    // 程序结束前确保归零
    if (g_running) {
        std::cout << "轨迹完成，归零...\n";
        wrist.set_target_angles({0.0, 0.0});
        std::this_thread::sleep_for(std::chrono::seconds(2));
    } else {
        std::cout << "中断退出，已尝试归零。\n";
    }

    std::cout << "测试结束。\n";
    return 0;
}
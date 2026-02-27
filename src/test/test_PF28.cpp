#include <iostream>
#include <iomanip>
#include <thread>
#include <signal.h>
#include <fstream>
#include <chrono>
#include <vector>
#include <cmath>
#include "L28.h"
#include "can_fd.h"
////////////////////////////////////////////////////////////// @brief Define pos control trajectory
int main(int argc, char *argv[])
{   
    //Load configuration form config.yaml
    canfd_init(0, 0);
    
    PFL28 L28_1(0x01); // Motor ID 1
    PFL28 L28_2(0x02); // Motor ID 2
    for (int i = 0;i<3;++i)
    {
        double pos = 4.0;
        double cur = 1.5;
        L28_1.set_curposition(pos, cur);
        L28_2.set_curposition(pos, cur);
        std::cout<< "Setting position" << pos <<  " to with current" << cur <<" A for motor ID: " << (int)L28_1.motor_id_ << std::endl;
        std::cout<< "Setting position" << pos <<  " to with current" << cur <<" A for motor ID: " << (int)L28_2.motor_id_ << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(1500)); // Wait for 1 second to allow the motor to respond
        pos = 0;
        cur = 1.5;
        L28_1.set_curposition(pos, cur);
        L28_2.set_curposition(pos, cur);
        std::cout<< "Setting position" << pos <<  " to with current" << cur <<" A for motor ID: " << (int)L28_1.motor_id_ << std::endl;
        printf("Motor ID: %d\n", L28_1.motor_id_);
        printf("Current Position: %.2f\n", L28_1.pos_);
        printf("Current: %.2f\n", L28_1.cur_);
        printf("Motor ID: %d\n", L28_2.motor_id_);
        printf("Current Position: %.2f\n", L28_2.pos_);
        printf("Current: %.2f\n", L28_2.cur_);
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    }
   
    return 0;
}

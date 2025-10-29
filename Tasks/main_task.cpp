#include "main_task.hpp"
#include <cmath>
#include <stdio.h>
#include <unistd.h> // 用于usleep函数
#include<cstdint>

                    

// 定义位置运动序列
struct PositionSequence {
    float start_angle;
    float end_angle;
    const char* name;
};

// 位置序列数组
PositionSequence position_sequences[] = {
    {-5.0f * M_PI / 6.0f, 5.0f * M_PI / 6.0f, "-5π/6 to 5π/6"},
    {M_PI / 3.0f, 2.0f * M_PI / 3.0f, "π/3 to 2π/3"},
    {M_PI / 4.0f, -M_PI, "π/4 to -π"}
};

const int SEQUENCE_COUNT = sizeof(position_sequences) / sizeof(PositionSequence);

class MotorController {
public:
    MotorController() : motor_(0x01) {} // 电机ID为1
    
    // 速度闭环演示：正弦速度跟踪
    void demonstrateVelocityControl() {
        printf("=== 速度闭环演示：正弦速度跟踪 ===\n");
        
        float amplitude = 2.0f;  // 速度幅度：2 rad/s
        float frequency = 0.5f;  // 频率：0.5 Hz
        float duration = 4.0f;   // 持续时间：4秒
        
        for (float t = 0; t < duration; t += 0.001f) {
            motor_.trackSineWave(amplitude, frequency, t);
            
            // 模拟CAN数据更新（在实际中这会由CAN中断触发）
            simulateCANUpdate();
            
            // 打印状态（每100次打印一次）
            static int count = 0;
            if (count++ % 100 == 0) {
                printf("Time: %.2fs, Target Vel: %.3f rad/s, Actual Vel: %.3f rad/s\n", 
                       t, amplitude * sin(2 * M_PI * frequency * t), motor_.vel());
            }
            
            usleep(1000); // 1ms延迟，模拟控制周期
        }
        printf("\n");
    }
    
    // 位置闭环演示：执行所有位置序列
    void demonstratePositionControl() {
        printf("=== 位置闭环演示 ===\n");
        
        for (int i = 0; i < SEQUENCE_COUNT; i++) {
            printf("执行序列 %d: %s\n", i + 1, position_sequences[i].name);
            executePositionSequence(position_sequences[i]);
            printf("序列 %d 完成\n\n", i + 1);
            usleep(1000000); // 序列间暂停1秒
        }
    }
    
    // 执行单个位置序列
    void executePositionSequence(const PositionSequence& seq) {
        float target_angle = seq.end_angle;
        float tolerance = 0.02f; // 位置容差：0.02 rad
        
        printf("从 %.3f rad 运动到 %.3f rad\n", seq.start_angle, seq.end_angle);
        
        // 模拟设置初始位置
        simulateSetAngle(seq.start_angle);
        
        int step = 0;
        while (true) {
            motor_.positionControl(target_angle, 0.001f);
            
            // 模拟CAN数据更新
            simulateCANUpdate();
            
            // 检查是否到达目标位置
            if (fabs(motor_.angle() - target_angle) < tolerance) {
                printf("到达目标位置！角度: %.3f rad\n", motor_.angle());
                break;
            }
            
            // 每100步打印一次状态
            if (step++ % 100 == 0) {
                printf("当前位置: %.3f rad, 目标位置: %.3f rad, 误差: %.3f rad\n", 
                       motor_.angle(), target_angle, motor_.angle() - target_angle);
            }
            
            // 超时保护
            if (step > 5000) { // 5秒超时
                printf("位置控制超时！\n");
                break;
            }
            
            usleep(1000); // 1ms延迟
        }
    }
    
private:
    GM6020 motor_;
    
    // 模拟CAN数据更新（在实际硬件中，这会由CAN接收中断处理）
    void simulateCANUpdate() {
        // 这里模拟从电机接收到的数据
        // 在实际系统中，这会调用motor_.decode(can_data)
        
        // 简单模拟：假设电机能很好地跟踪指令
        static uint8_t simulated_data[8] = {0};
        
        // 更新角度（基于当前输入模拟）
        int16_t angle_sim = (int16_t)(motor_.angle() * 180.0f / M_PI * 10.0f); // 转换为0.1度单位
        simulated_data[0] = (angle_sim >> 8) & 0xFF;
        simulated_data[1] = angle_sim & 0xFF;
        
        // 更新速度（简单模拟）
        int16_t vel_sim = (int16_t)(motor_.vel() * 180.0f / M_PI); // 转换为度/秒单位
        simulated_data[2] = (vel_sim >> 8) & 0xFF;
        simulated_data[3] = vel_sim & 0xFF;
        
        motor_.decode(simulated_data);
    }
    
    // 模拟设置初始角度
    void simulateSetAngle(float angle) {
        uint8_t simulated_data[8] = {0};
        int16_t angle_sim = (int16_t)(angle * 180.0f / M_PI * 10.0f);
        simulated_data[0] = (angle_sim >> 8) & 0xFF;
        simulated_data[1] = angle_sim & 0xFF;
        motor_.decode(simulated_data);
    }
};

int main() {
    MotorController controller;
    
    // 演示速度闭环
    controller.demonstrateVelocityControl();
    
    // 演示位置闭环
    controller.demonstratePositionControl();
    
    printf("所有控制演示完成！\n");
    return 0;
}
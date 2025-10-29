#ifndef MAIN_TASK_HPP
#define MAIN_TASK_HPP
#ifndef M_PI     
#define M_PI 3.14159265358979323846
#endif
#include <cstdint>
#include <cmath>


// PID参数结构体
typedef struct {
    float kp;
    float ki;
    float kd;
    float integral_limit;
    float output_limit;
} PidParams;

// PID控制器类
class Pid {
public:
    Pid() = default;
    Pid(PidParams params) : 
    params_(params), integral_(0.0f), prev_error_(0.0f) {}
        
    ~Pid() = default;
    
    void reset() {
        integral_ = 0.0f;
        prev_error_ = 0.0f;
    }
    
    float calculate(float target, float feedback, float dt) {
        float error = target - feedback;
        
        // 比例项
        float p_out = params_.kp * error;
        
        // 积分项
        integral_ += error * dt;
        // 积分限幅
        if (integral_ > params_.integral_limit) integral_ = params_.integral_limit;
        if (integral_ < -params_.integral_limit) integral_ = -params_.integral_limit;
        float i_out = params_.ki * integral_;
        
        // 微分项
        float d_out = params_.kd * (error - prev_error_) / dt;
        prev_error_ = error;
        
        // 输出总和并限幅
        float output = p_out + i_out + d_out;
        if (output > params_.output_limit) output = params_.output_limit;
        if (output < -params_.output_limit) output = -params_.output_limit;
        
        return output;
    }
    
    void setParams(PidParams params) {
        params_ = params;
    }

private:
    PidParams params_;
    float integral_;
    float prev_error_;
};

// GM6020电机类
class GM6020 {
public:
    GM6020() = default;
    GM6020(uint32_t id) { 
        id_ = id;
        input_ = 0.0f;
        angle_ = 0.0f;
        vel_ = 0.0f;
        current_ = 0.0f;
        temp_ = 0.0f;
        
        // 默认PID参数
        PidParams vel_params = {0.005f, 0.1f, 0.05f, 1000.0f, 30000.0f};
        PidParams pos_params = {5.0f, 0.05f, 0.1f, 1000.0f, 20000.0f};
        
        vel_pid_ = Pid(vel_params);
        pos_pid_ = Pid(pos_params);
    };
    ~GM6020() = default;
    
    // CAN通信ID
    uint32_t txId(void) { return 0x1FF + id_; };  // 发送ID
    uint32_t rxId(void) { return 0x205 + id_; };  // 接收ID
    
    // 获取状态信息
    float angle(void) { return angle_; };
    float vel(void) { return vel_; };
    float current(void) { return current_; };
    float temp(void) { return temp_; };
    
    // 设置输入电流
    void setInput(float current) { input_ = current; };
    
    // 速度闭环控制
    void velocityControl(float target_vel, float dt) {
        float current_control = vel_pid_.calculate(target_vel, vel_, dt);
        setInput(current_control);
    }
    
    // 位置闭环控制
    void positionControl(float target_angle, float dt) {
        // 位置环输出作为速度环的目标
        float target_vel = pos_pid_.calculate(target_angle, angle_, dt);
        // 速度环控制
        velocityControl(target_vel, dt);
    }
    
    // 正弦速度跟踪
    void trackSineWave(float amplitude, float frequency, float time) {
        float target_vel = amplitude * sin(2 * M_PI * frequency * time);
        velocityControl(target_vel, 0.001f); // 假设1ms控制周期
    }
    
    // CAN数据编码（发送）
    bool encode(uint8_t *data) {
        if (!data) return false;
        
        int16_t current_cmd = (int16_t)(input_); // 转换为整型
        
        data[0] = (current_cmd >> 8) & 0xFF;
        data[1] = current_cmd & 0xFF;
        data[2] = 0;
        data[3] = 0;
        data[4] = 0;
        data[5] = 0;
        data[6] = 0;
        data[7] = 0;
        
        return true;
    }
    
    // CAN数据解码（接收）
    bool decode(uint8_t *data) {
        if (!data) return false;
        
        // 解析角度（0.1度/LSB）
        int16_t angle_raw = (data[0] << 8) | data[1];
        angle_ = angle_raw * 0.1f * M_PI / 180.0f; // 转换为弧度
        
        // 解析速度（1度/秒/LSB）
        int16_t vel_raw = (data[2] << 8) | data[3];
        vel_ = vel_raw * M_PI / 180.0f; // 转换为弧度/秒
        
        // 解析电流
        int16_t current_raw = (data[4] << 8) | data[5];
        current_ = current_raw;
        
        // 解析温度
        temp_ = data[6];
        
        return true;
    }
    
    // 设置PID参数
    void setVelocityPidParams(PidParams params) {
        vel_pid_.setParams(params);
    }
    
    void setPositionPidParams(PidParams params) {
        pos_pid_.setParams(params);
    }

private:
    uint32_t id_;
    float input_;
    
    float angle_;    // 弧度
    float vel_;      // 弧度/秒
    float current_;  // 电流值
    float temp_;     // 温度
    
    Pid vel_pid_;    // 速度环PID
    Pid pos_pid_;    // 位置环PID
};

#endif

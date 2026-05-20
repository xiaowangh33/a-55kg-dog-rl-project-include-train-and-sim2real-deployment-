#include "control_parameters.h"

void ControlParameters::GenerateMydogParameters(){
    // body_len_x_ = 0.1745*2;
    // body_len_y_ = 0.062*2;
    // hip_len_ = 0.0985;
    // thigh_len_ = 0.20;
    // shank_len_ = 0.21;
    body_len_x_ = 0.22446 + 0.16554;   // 前后 hip 相对 torso 的 offset
    body_len_y_ = 0.091785 + 0.098215; // 左右 hip 相对 torso 的 offset

    hip_len_   = 0.088;                // FL/FR/HL/HR hip->thigh 连接点距离一致
    thigh_len_ = 0.3300;              // thigh->shank 的长度（取 FL）
    shank_len_ = 0.3310;              // shank->foot 的距离（球体中心）

    pre_height_ = 0.20;
    stand_height_ = 0.43;
    
    //swing_leg_kp_ << 100., 100., 100.;
    //swing_leg_kd_ << 2.5, 2.5, 2.5;
    // swing_leg_kp_ << 180., 180., 180.;
    // swing_leg_kd_ << 3.5, 3.5, 3.5;

    fl_joint_lower_ << -1.178, -3.84, 0;
    fl_joint_upper_ << 1.178, 0.26, 2.1;
    joint_vel_limit_ << 17, 17, 18;
    torque_limit_ << 84, 84, 180;
}

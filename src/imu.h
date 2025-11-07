//
// Created by hyj on 18-1-19.
//

#ifndef IMUSIMWITHPOINTLINE_IMU_H
#define IMUSIMWITHPOINTLINE_IMU_H

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <iostream>
#include <vector>

#include "param.h"

/**
 * @struct MotionData
 * @brief 存储某一时刻IMU的真实或模拟运动状态
 *
 * @details
 * 该结构体封装了IMU在世界坐标系（world）下的完整状态信息：
 * - 时间戳
 * - 位姿（旋转 Rwb 与平移 twb）
 * - 线加速度与角速度（可含噪声或理想值）
 * - 偏置项（随时间变化的陀螺仪和加速度计偏置）
 * - IMU在世界坐标系下的线速度
 *
 * 符号说明：
 * - `Rwb`：从 body 坐标系到 world 坐标系的旋转矩阵
 * - `twb`：IMU 在 world 坐标系下的位置向量
 * - `imu_acc`：IMU在自身坐标系下的线加速度测量值
 * - `imu_gyro`：IMU在自身坐标系下的角速度测量值
 */
struct MotionData
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW  ///< Eigen 内存对齐宏，避免 vector<Eigen::Vector3d> 崩溃

        double timestamp;          ///< 当前时刻时间戳（秒）
    Eigen::Matrix3d Rwb;       ///< IMU姿态：body -> world 的旋转矩阵
    Eigen::Vector3d twb;       ///< IMU位置：IMU原点在world坐标系下的平移

    Eigen::Vector3d imu_acc;   ///< IMU测得的线加速度（单位：m/s²，body系）
    Eigen::Vector3d imu_gyro;  ///< IMU测得的角速度（单位：rad/s，body系）

    Eigen::Vector3d imu_gyro_bias; ///< 陀螺仪偏置（慢变漂移）
    Eigen::Vector3d imu_acc_bias;  ///< 加速度计偏置（慢变漂移）

    Eigen::Vector3d imu_velocity;  ///< IMU在world坐标系下的线速度（用于积分验证）
};


/**
 * @brief 将欧拉角 (roll, pitch, yaw) 转换为旋转矩阵
 * @param eulerAngles 欧拉角 [roll, pitch, yaw]，单位：弧度
 * @return 对应的旋转矩阵 R (body -> world)
 *
 * @note
 * - roll 绕 x 轴
 * - pitch 绕 y 轴
 * - yaw 绕 z 轴
 */
Eigen::Matrix3d euler2Rotation(Eigen::Vector3d eulerAngles);


/**
 * @brief 将欧拉角变化率（角速度的欧拉形式）转换为IMU坐标系下的角速度
 * @param eulerAngles 欧拉角 [roll, pitch, yaw]，单位：弧度
 * @return 转换矩阵，使得 ω_body = R * eulerRates
 *
 * @note
 * 用于计算真实角速度 imu_gyro = eulerRates2bodyRates(euler) * eulerRates
 */
Eigen::Matrix3d eulerRates2bodyRates(Eigen::Vector3d eulerAngles);


/**
 * @class IMU
 * @brief 模拟IMU的运动学模型与噪声模型
 *
 * @details
 * 该类负责生成IMU随时间变化的运动轨迹（位置、姿态、速度），
 * 并为理想数据添加符合噪声特性的扰动（白噪声 + 偏置随机游走）。
 *
 * 主要功能包括：
 * - 生成IMU理想运动轨迹：`MotionModel(t)`
 * - 向IMU数据添加噪声：`addIMUnoise()`
 * - 用IMU积分验证轨迹恢复精度：`testImu()`
 */
class IMU
{
public:
    /**
     * @brief 构造函数
     * @param p 参数对象 Param，用于提供噪声特性、时间步长等信息
     */
    IMU(Param p);

    Param param_;  ///< 全局参数对象（包含噪声模型、时间间隔等）

    Eigen::Vector3d gyro_bias_; ///< 当前陀螺仪偏置（随时间漂移）
    Eigen::Vector3d acc_bias_;  ///< 当前加速度计偏置（随时间漂移）

    Eigen::Vector3d init_velocity_; ///< 初始线速度（用于积分轨迹恢复）
    Eigen::Vector3d init_twb_;      ///< 初始位置
    Eigen::Matrix3d init_Rwb_;      ///< 初始姿态

    /**
     * @brief 生成给定时刻 t 下的IMU真实运动数据
     * @param t 时间（秒）
     * @return MotionData 含姿态、位置、速度、加速度、角速度等完整状态
     *
     * @note
     * 模拟轨迹为椭圆轨迹 + 正弦高度变化，
     * 同时欧拉角按时间线性旋转（yaw 一圈、roll/pitch 轻微摆动）。
     */
    MotionData MotionModel(double t);

    /**
     * @brief 向理想IMU数据添加随机噪声和偏置漂移
     * @param[in,out] data 需要加噪的IMU数据
     * @note
     * 噪声由高斯分布生成：
     * - 陀螺仪/加速度计白噪声：N(0, σ²)
     * - 偏置随机游走：bias += σ_bias * sqrt(dt) * randn()
     */
    void addIMUnoise(MotionData& data);

    /**
     * @brief 从文件读取IMU数据并执行积分，验证轨迹恢复精度
     * @param src 输入文件路径（IMU原始数据）
     * @param dist 输出文件路径（积分得到的轨迹）
     * @details
     * 通过简单的欧拉积分方式，将IMU角速度与加速度转换为姿态与位置，
     * 并输出恢复的轨迹（与真实轨迹对比验证噪声模型的合理性）。
     */
    void testImu(std::string src, std::string dist);
};

#endif // IMUSIMWITHPOINTLINE_IMU_H

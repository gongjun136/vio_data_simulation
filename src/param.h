//
// Created by hyj on 17-6-22.
//

#ifndef IMUSIM_PARAM_H
#define IMUSIM_PARAM_H

#include <Eigen/Core>

/**
 * @class Param
 * @brief 全局参数类：用于定义IMU与相机的时间参数、噪声参数、相机内外参数等。
 *
 * @details
 * 该类主要在整个IMU仿真和数据生成流程中提供统一的参数配置。
 * 包含：
 * - 时间参数（采样频率与时长）
 * - IMU噪声模型参数（陀螺仪与加速度计）
 * - 相机噪声与内参
 * - 相机与IMU之间的外参（旋转和平移）
 */
class Param
{
public:
    /**
     * @brief 默认构造函数
     * @details 在 param.cpp 中实现，其中初始化了相机与IMU之间的外参（R_bc, t_bc）。
     */
    Param();

    // ================================
    // 时间参数设置
    // ================================

    int imu_frequency = 200;   ///< IMU 数据频率 [Hz]，即每秒采样次数
    int cam_frequency = 30;    ///< 相机帧率 [Hz]
    double imu_timestep = 1. / imu_frequency; ///< IMU 采样周期 [s]
    double cam_timestep = 1. / cam_frequency; ///< 相机采样周期 [s]
    double t_start = 0.0;      ///< 仿真开始时间 [s]
    double t_end = 20.0;       ///< 仿真结束时间 [s]，默认20秒

    // ================================
    // IMU 噪声参数
    // ================================

    double gyro_bias_sigma = 1.0e-5;  ///< 陀螺仪偏置漂移标准差 [rad/s^1.5]
    double acc_bias_sigma = 0.0001;  ///< 加速度计偏置漂移标准差 [m/s^2/sqrt(s)]

    double gyro_noise_sigma = 0.015;  ///< 陀螺仪白噪声标准差 [rad/s * 1/sqrt(Hz)]
    double acc_noise_sigma = 0.019;  ///< 加速度计白噪声标准差 [m/s² * 1/sqrt(Hz)]

    // ================================
    // 图像噪声参数
    // ================================

    double pixel_noise = 1.0; ///< 图像观测像素噪声标准差 [像素]

    // ================================
    // 相机内参（针孔模型）
    // ================================

    double fx = 460;  ///< 焦距 fx [像素]
    double fy = 460;  ///< 焦距 fy [像素]
    double cx = 255;  ///< 主点坐标 cx [像素]
    double cy = 255;  ///< 主点坐标 cy [像素]
    double image_w = 640; ///< 图像宽度 [像素]
    double image_h = 640; ///< 图像高度 [像素]

    // ================================
    // 相机与IMU外参（位姿变换）
    // ================================

    Eigen::Matrix3d R_bc; ///< 旋转矩阵 R_bc：从IMU坐标系（body）到相机坐标系（camera）的旋转
    Eigen::Vector3d t_bc; ///< 平移向量 t_bc：从IMU坐标系到相机坐标系的平移

    /**
     * @note 坐标系说明：
     * - body系：IMU自身的惯性坐标系（通常右前上）
     * - camera系：相机坐标系（通常右下前）
     * - R_bc 表示将IMU数据旋转到相机系的方向变换
     * - t_bc 表示IMU原点在相机坐标系中的平移偏移
     */
};

#endif // IMUSIM_PARAM_H

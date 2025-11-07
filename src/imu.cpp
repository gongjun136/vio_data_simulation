//
// Created by hyj on 18-1-19.
//

#include <random>
#include "imu.h"
#include "utilities.h"

// euler2Rotation:   body frame to interitail frame
Eigen::Matrix3d euler2Rotation(Eigen::Vector3d eulerAngles)
{
    double roll = eulerAngles(0);
    double pitch = eulerAngles(1);
    double yaw = eulerAngles(2);

    double cr = cos(roll);
    double sr = sin(roll);
    double cp = cos(pitch);
    double sp = sin(pitch);
    double cy = cos(yaw);
    double sy = sin(yaw);

    Eigen::Matrix3d RIb;
    RIb << cy * cp, cy * sp * sr - sy * cr, sy * sr + cy * cr * sp,
        sy * cp, cy * cr + sy * sr * sp, sp * sy * cr - cy * sr,
        -sp, cp * sr, cp * cr;
    return RIb;
}

Eigen::Matrix3d eulerRates2bodyRates(Eigen::Vector3d eulerAngles)
{
    double roll = eulerAngles(0);
    double pitch = eulerAngles(1);

    double cr = cos(roll);
    double sr = sin(roll);
    double cp = cos(pitch);
    double sp = sin(pitch);

    Eigen::Matrix3d R;
    R << 1, 0, -sp,
        0, cr, sr * cp,
        0, -sr, cr * cp;

    return R;
}

IMU::IMU(Param p) : param_(p)
{
    gyro_bias_ = Eigen::Vector3d::Zero();
    acc_bias_ = Eigen::Vector3d::Zero();
}

/**
 * @brief 为理想的 IMU 数据添加随机噪声和偏置漂移
 * @param[in,out] data 当前时刻的 IMU 理想测量数据（输入），添加噪声后的测量结果（输出）
 *
 * @details
 * 本函数模拟真实 IMU 的测量误差模型，包括：
 * 1. **白噪声（white noise）**：每个采样独立的高斯噪声；
 * 2. **随机游走（bias random walk）**：传感器偏置随时间缓慢变化；
 *
 */
void IMU::addIMUnoise(MotionData& data)
{
    // =========================================
    // 1. 初始化随机数生成器（高斯分布 N(0,1)）
    // =========================================
    std::random_device rd;                  ///< 真随机种子（硬件熵源）
    std::default_random_engine generator_(rd()); ///< 随机数生成引擎
    std::normal_distribution<double> noise(0.0, 1.0); ///< 标准正态分布 N(0,1)

    // =========================================
    // 2. 为角速度 (gyroscope) 添加测量噪声
    // =========================================

    // 生成三轴陀螺仪的独立高斯噪声样本
    Eigen::Vector3d noise_gyro(
        noise(generator_), noise(generator_), noise(generator_)
    );

    // 陀螺仪噪声协方差平方根矩阵（假设各轴独立且同方差）
    Eigen::Matrix3d gyro_sqrt_cov =
        param_.gyro_noise_sigma * Eigen::Matrix3d::Identity();

    // 添加白噪声与当前偏置
    // data.imu_gyro 是理想角速度
    // 附加项: σ * N(0,1) / sqrt(dt) + bias
    data.imu_gyro =
        data.imu_gyro +
        gyro_sqrt_cov * noise_gyro / sqrt(param_.imu_timestep) +
        gyro_bias_;

    // =========================================
    // 3. 为加速度 (accelerometer) 添加测量噪声
    // =========================================

    // 三轴加速度高斯噪声样本
    Eigen::Vector3d noise_acc(
        noise(generator_), noise(generator_), noise(generator_)
    );

    // 加速度计噪声协方差平方根矩阵
    Eigen::Matrix3d acc_sqrt_cov =
        param_.acc_noise_sigma * Eigen::Matrix3d::Identity();

    // 加噪： a_measured = a_true + noise / sqrt(dt) + bias
    data.imu_acc =
        data.imu_acc +
        acc_sqrt_cov * noise_acc / sqrt(param_.imu_timestep) +
        acc_bias_;

    // =========================================
    // 4. 更新偏置：随机游走模型
    // =========================================

    // ---- 陀螺仪偏置漂移 ----
    Eigen::Vector3d noise_gyro_bias(
        noise(generator_), noise(generator_), noise(generator_)
    );

    // 随机游走：b_g_new = b_g_old + σ_bg * sqrt(dt) * N(0,1)
    gyro_bias_ +=
        param_.gyro_bias_sigma * sqrt(param_.imu_timestep) * noise_gyro_bias;

    // 更新当前偏置写回输出数据
    data.imu_gyro_bias = gyro_bias_;

    // ---- 加速度计偏置漂移 ----
    Eigen::Vector3d noise_acc_bias(
        noise(generator_), noise(generator_), noise(generator_)
    );

    acc_bias_ +=
        param_.acc_bias_sigma * sqrt(param_.imu_timestep) * noise_acc_bias;

    data.imu_acc_bias = acc_bias_;
}

/**
 * @brief 模拟 IMU 在时间 t 下的理想运动状态（位置、姿态、角速度、加速度）
 * @param t 当前时刻 [秒]
 * @return MotionData 结构体，包含 IMU 在该时刻的所有真实物理量
 *
 * @details
 * 本函数构造了一个“椭圆轨迹 + 正弦高度 + 缓慢旋转”的三维运动模型：
 * - 平面 (x, y) 上按椭圆轨迹运动；
 * - z 方向做正弦波上下振动；
 * - 欧拉角（roll、pitch、yaw）随时间缓慢变化；
 * - yaw 在 20s 内旋转一整圈；
 * - roll、pitch 在 [-0.1, 0.1] ~ [-0.2, 0.2] 范围内小幅摆动。
 *
 * 该模型用于生成理想的 IMU 输出（无噪声），之后再由 addIMUnoise() 加入随机扰动。
 */
MotionData IMU::MotionModel(double t)
{
    MotionData data; ///< 输出的IMU状态数据容器

    // ================================
    // 1. 轨迹参数定义（控制运动形状）
    // ================================
    float ellipse_x = 15; ///< 椭圆轨迹的 x 半轴长度 [m]
    float ellipse_y = 20; ///< 椭圆轨迹的 y 半轴长度 [m]
    float z = 1;          ///< z轴运动的振幅 [m]，沿 z 正弦上下波动
    float K1 = 10;        ///< z 轴正弦频率是 x/y 的 10 倍
    float K = M_PI / 10;  ///< 控制角速度的比例系数，使得在 20s 内 yaw 转一整圈

    // ================================
    // 2. 平移量（位置、一阶速度、二阶加速度）
    // ================================

    // IMU 在世界坐标系 (world frame) 下的位置 twb
    Eigen::Vector3d position(
        ellipse_x * cos(K * t) + 5, // x(t) = a * cos(Kt) + 偏移
        ellipse_y * sin(K * t) + 5, // y(t) = b * sin(Kt) + 偏移
        z * sin(K1 * K * t) + 5     // z(t) = 振幅 * sin(高频) + 偏移
    );

    // 速度（对位置求一阶导）
    Eigen::Vector3d dp(
        -K * ellipse_x * sin(K * t), // dx/dt
        K * ellipse_y * cos(K * t),  // dy/dt
        z * K1 * K * cos(K1 * K * t) // dz/dt
    );

    // 二阶导（加速度）
    double K2 = K * K;
    Eigen::Vector3d ddp(
        -K2 * ellipse_x * cos(K * t),       // d²x/dt²
        -K2 * ellipse_y * sin(K * t),       // d²y/dt²
        -z * K1 * K1 * K2 * sin(K1 * K * t) // d²z/dt²
    );

    // ================================
    // 3. 姿态变化（欧拉角及其导数）
    // ================================
    double k_roll = 0.1;  ///< roll 振幅系数
    double k_pitch = 0.2; ///< pitch 振幅系数

    // 欧拉角随时间变化
    // yaw = K*t 表示匀速旋转一圈
    Eigen::Vector3d eulerAngles(
        k_roll * cos(t),  ///< roll(t)
        k_pitch * sin(t), ///< pitch(t)
        K * t             ///< yaw(t)
    );

    // 欧拉角变化率（角速度的欧拉角表示）
    Eigen::Vector3d eulerAnglesRates(
        -k_roll * sin(t), ///< d(roll)/dt
        k_pitch * cos(t), ///< d(pitch)/dt
        K                 ///< d(yaw)/dt（常数）
    );

    // 若只需平面旋转，可改用：
    // Eigen::Vector3d eulerAngles(0.0, 0.0, K * t);
    // Eigen::Vector3d eulerAnglesRates(0.0, 0.0, K);

    // ================================
    // 4. 计算旋转矩阵与角速度
    // ================================

    // 由欧拉角得到姿态矩阵 Rwb（从 body 到 world）
    Eigen::Matrix3d Rwb = euler2Rotation(eulerAngles);

    // 将欧拉角变化率转为IMU坐标系下的角速度
    // ω_body = R * eulerRates
    Eigen::Vector3d imu_gyro = eulerRates2bodyRates(eulerAngles) * eulerAnglesRates;

    // ================================
    // 5. 计算IMU在body系下的线加速度
    // ================================

    // 世界坐标系下的重力向量 (ENU)：z轴朝上，所以为 (0,0,-9.81)
    Eigen::Vector3d gn(0, 0, -9.81);

    // IMU测得的加速度（body系）：
    // a_body = Rbw * ( a_world - g_world )
    // 即把世界系下的加速度减去重力，再旋转到IMU坐标系
    Eigen::Vector3d imu_acc = Rwb.transpose() * (ddp - gn);

    // ================================
    // 6. 封装输出结果
    // ================================
    data.timestamp = t;       ///< 当前时间
    data.twb = position;      ///< 位置
    data.Rwb = Rwb;           ///< 姿态
    data.imu_velocity = dp;   ///< 世界系速度
    data.imu_gyro = imu_gyro; ///< body系角速度（理想值）
    data.imu_acc = imu_acc;   ///< body系线加速度（理想值）

    return data;
}

/**
 * @brief 读取 IMU 数据文件并使用欧拉积分模型进行轨迹重建
 * @param src  输入文件路径（IMU原始测量数据，例如 imu_pose.txt）
 * @param dist 输出文件路径（积分得到的位姿轨迹，例如 imu_int_pose.txt）
 *
 * @details
 * 本函数的目的是验证 IMU 动力学模型是否合理：
 * - 从 `LoadPose()` 读取理想或含噪 IMU 数据（角速度、线加速度）；
 * - 以初始姿态/位置/速度为起点，对整个 IMU 序列进行积分；
 * - 按惯性导航方程更新位置、速度、姿态；
 * - 最终将积分得到的轨迹输出到文件，便于可视化与误差分析。
 *
 * 离散积分模型采用欧拉近似：
 * \f[
 * \begin{aligned}
 * q_{t+1} &= q_t \otimes \text{Exp}\left(\frac{1}{2} \omega_t \Delta t \right) \\
 * v_{t+1} &= v_t + ( R_t a_t + g ) \Delta t \\
 * p_{t+1} &= p_t + v_t \Delta t + \frac{1}{2} ( R_t a_t + g ) \Delta t^2
 * \end{aligned}
 * \f]
 *
 * 其中：
 * - \( q_t \)：IMU的姿态四元数；
 * - \( R_t \)：对应的旋转矩阵；
 * - \( a_t \)：IMU测得的线加速度（body系）；
 * - \( \omega_t \)：IMU测得的角速度（body系）；
 * - \( g = [0,0,-9.81]^T \)：重力加速度（ENU坐标系下）；
 * - 所有积分采用欧拉法近似（未使用中值积分）。
 */
void IMU::testImu(std::string src, std::string dist)
{
    // ==============================================================
    // 1. 从文件读取IMU数据（角速度+加速度+位姿）
    // ==============================================================
    std::vector<MotionData> imudata;
    LoadPose(src, imudata);  ///< 调用utilities.cpp中的LoadPose()读取src文件

    // ==============================================================
    // 2. 打开输出文件
    // ==============================================================
    std::ofstream save_points;
    save_points.open(dist);

    // ==============================================================
    // 3. 初始化积分状态（位置、姿态、速度）
    // ==============================================================
    double dt = param_.imu_timestep;       ///< IMU采样周期 Δt

    Eigen::Vector3d Pwb = init_twb_;       ///< 初始位置（IMU在世界系中的位置）
    Eigen::Quaterniond Qwb(init_Rwb_);     ///< 初始姿态（世界系←IMU系）
    Eigen::Vector3d Vw = init_velocity_;   ///< 初始速度（世界系）

    Eigen::Vector3d gw(0, 0, -9.81);       ///< 世界坐标系下重力加速度向量（ENU坐标）
    Eigen::Vector3d temp_a;                ///< 临时变量：加速度（用于中间调试）
    Eigen::Vector3d theta;                 ///< 临时变量：角度变化（用于调试）

    // ==============================================================
    // 4. 对每个时间步执行欧拉积分
    // ==============================================================
    for (int i = 1; i < imudata.size(); ++i)
    {
        MotionData imupose = imudata[i];  ///< 当前时刻IMU的测量数据

        // ----------------------------------------------------------
        // (1) 姿态积分：由角速度得到增量四元数 Δq
        // ----------------------------------------------------------
        // 四元数近似增量公式：
        // dq ≈ [1, ½ * ω * Δt]   （忽略二阶项）
        Eigen::Quaterniond dq;
        Eigen::Vector3d dtheta_half = imupose.imu_gyro * dt / 2.0;

        dq.w() = 1;
        dq.x() = dtheta_half.x();
        dq.y() = dtheta_half.y();
        dq.z() = dtheta_half.z();
        dq.normalize();  ///< 归一化，保持单位四元数性质

        // ----------------------------------------------------------
        // (2) 加速度积分：从IMU坐标系旋转到世界系
        // ----------------------------------------------------------
        // IMU 动力学方程： a_world = Rwb * a_body + g
        // 注意：此处未考虑bias（如果有bias应减去）
        Eigen::Vector3d acc_w = Qwb * imupose.imu_acc + gw;

        // ----------------------------------------------------------
        // (3) 姿态更新
        // ----------------------------------------------------------
        // 新姿态 = 旧姿态 ⊗ 增量旋转
        Qwb = Qwb * dq;

        // ----------------------------------------------------------
        // (4) 位置与速度更新（欧拉法）
        // ----------------------------------------------------------
        // p_{t+1} = p_t + v_t Δt + ½ a Δt²
        Pwb = Pwb + Vw * dt + 0.5 * dt * dt * acc_w;
        // v_{t+1} = v_t + a Δt
        Vw = Vw + acc_w * dt;

        // ----------------------------------------------------------
        // (5) 保存结果到文件
        // ----------------------------------------------------------
        // 输出格式（每行）：
        // timestamp qw qx qy qz tx ty tz qw qx qy qz tx ty tz
        // 由于本项目未使用相机，这里将IMU位姿重复两次以保持格式兼容。
        save_points << imupose.timestamp << " "
            << Qwb.w() << " "
            << Qwb.x() << " "
            << Qwb.y() << " "
            << Qwb.z() << " "
            << Pwb(0) << " "
            << Pwb(1) << " "
            << Pwb(2) << " "
            << Qwb.w() << " "
            << Qwb.x() << " "
            << Qwb.y() << " "
            << Qwb.z() << " "
            << Pwb(0) << " "
            << Pwb(1) << " "
            << Pwb(2) << " "
            << std::endl;
    }

    // ==============================================================
    // 5. 打印结束标志
    // ==============================================================
    std::cout << "test end" << std::endl;
}

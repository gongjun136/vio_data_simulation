//
// Created by hyj on 18-1-19.
//
#include "utilities.h"


void save_points(std::string filename, std::vector<Eigen::Vector4d, Eigen::aligned_allocator<Eigen::Vector4d> > points)
{
    std::ofstream save_points;
    save_points.open(filename.c_str());

    for (int i = 0; i < points.size(); ++i) {
        Eigen::Vector4d p = points[i];

        save_points<<p(0)<<" "
                   <<p(1)<<" "
                   <<p(2)<<" "
                   <<p(3)<<std::endl;
    }
}
void save_features(std::string filename,
                   std::vector<Eigen::Vector4d, Eigen::aligned_allocator<Eigen::Vector4d> > points,
                   std::vector<Eigen::Vector2d, Eigen::aligned_allocator<Eigen::Vector2d> > features)
{
    std::ofstream save_points;
    save_points.open(filename.c_str());

    for (int i = 0; i < points.size(); ++i) {
        Eigen::Vector4d p = points[i];
        Eigen::Vector2d f = features[i];
        save_points<<p(0)<<" "
                   <<p(1)<<" "
                   <<p(2)<<" "
                   <<p(3)<<" "
                   <<f(0)<<" "
                   <<f(1)<<" "
                   <<std::endl;
    }
}
void save_lines(std::string filename,
                std::vector<Eigen::Vector4d, Eigen::aligned_allocator<Eigen::Vector4d> > features)
{
    std::ofstream save_points;
    save_points.open(filename.c_str());

    for (int i = 0; i < features.size(); ++i) {
        Eigen::Vector4d f = features[i];
        save_points<<f(0)<<" "
                   <<f(1)<<" "
                   <<f(2)<<" "
                   <<f(3)<<" "
                   <<std::endl;
    }
}

void LoadPose(std::string filename, std::vector<MotionData>& pose)
{

    std::ifstream f;
    f.open(filename.c_str());

    if(!f.is_open())
    {
        std::cerr << " can't open LoadFeatures file "<<std::endl;
        return;
    }

    while (!f.eof()) {

        std::string s;
        std::getline(f,s);

        if(! s.empty())
        {
            std::stringstream ss;
            ss << s;

            MotionData data;
            double time;
            Eigen::Quaterniond q;
            Eigen::Vector3d t;
            Eigen::Vector3d gyro;
            Eigen::Vector3d acc;

            ss>>time;
            ss>>q.w();
            ss>>q.x();
            ss>>q.y();
            ss>>q.z();
            ss>>t(0);
            ss>>t(1);
            ss>>t(2);
            ss>>gyro(0);
            ss>>gyro(1);
            ss>>gyro(2);
            ss>>acc(0);
            ss>>acc(1);
            ss>>acc(2);


            data.timestamp = time;
            data.imu_gyro = gyro;
            data.imu_acc = acc;
            data.twb = t;
            data.Rwb = Eigen::Matrix3d(q);
            pose.push_back(data);

        }
    }

}

/**
 * @brief 将一段轨迹（IMU或相机的时序状态）保存到文本文件
 * @param filename 输出文件名
 * @param pose     一系列按时间排序的 MotionData 状态列表
 *
 * @details
 * 输出格式为一行一帧，每一行包含：
 * time qw qx qy qz tx ty tz gx gy gz ax ay az
 *
 * 其中：
 * - time  ：时间戳（秒）
 * - q{wxyz}：IMU的姿态（世界坐标系下 Rwb 转成四元数）
 * - t{xyz}：IMU的位置 twb (IMU在world系的位置)
 * - g{xyz}：IMU测得的角速度 imu_gyro （单位 rad/s，body系下）
 * - a{xyz}：IMU测得的线加速度 imu_acc（单位 m/s²，body系下）
 *
 * 这个函数生成的是“训练/仿真专用格式”，方便之后重新读入（LoadPose）。
 * 注意：这个输出格式和 TUM 数据集的轨迹格式不一样。
 */
void save_Pose(std::string filename, std::vector<MotionData> pose)
{
    std::ofstream save_points;
    save_points.open(filename.c_str());  // 打开输出文件

    for (int i = 0; i < pose.size(); ++i) {
        MotionData data = pose[i];

        double time = data.timestamp;    // 时间戳
        Eigen::Quaterniond q = Eigen::Quaterniond(data.Rwb); // Rwb 转成四元数
        Eigen::Vector3d t = data.twb;          // 位移 twb (world系下IMU的位置)
        Eigen::Vector3d gyro = data.imu_gyro;     // 角速度 (body系下)
        Eigen::Vector3d acc = data.imu_acc;      // 线加速度 (body系下)

        // 写入一行：时间 + 姿态(四元数) + 平移 + 角速度 + 加速度
        save_points << time << " "
            << q.w() << " "
            << q.x() << " "
            << q.y() << " "
            << q.z() << " "
            << t(0) << " "
            << t(1) << " "
            << t(2) << " "
            << gyro(0) << " "
            << gyro(1) << " "
            << gyro(2) << " "
            << acc(0) << " "
            << acc(1) << " "
            << acc(2) << " "
            << std::endl;
    }
}


/**
 * @brief 以 TUM 格式保存位姿轨迹（不含速度/IMU读数），方便用常见可视化/评估工具（如 evo_traj）加载
 * @param filename 输出文件名
 * @param pose     轨迹状态序列（通常是相机位姿或IMU位姿）
 *
 * @details
 * 输出格式为一行一帧：
 * timestamp tx ty tz qx qy qz qw
 *
 * 这正是 TUM RGB-D dataset / EuRoC MAV dataset 等常见评估工具（evo_traj、rpg_trajectory_evaluation）所使用的标准格式：
 * - timestamp：时间（建议是秒或秒.纳秒）
 * - t{xyz}   ：平移向量（相机或IMU在世界坐标系下的位置）
 * - q{xyzw}  ：四元数（世界到相机/IMU的旋转，注意顺序是 x y z w）
 *
 * 相比 save_Pose，本函数：
 *   1. 调整了四元数输出顺序为 qx qy qz qw（TUM标准）
 *   2. 仅输出位姿（位置+姿态），不包含陀螺仪、加速度计读数
 *   3. 控制了小数精度，保证评估工具的数值一致性
 */
void save_Pose_asTUM(std::string filename, std::vector<MotionData> pose)
{
    std::ofstream save_points;
    // 设置输出为固定小数表示法（不是科学计数法）
    save_points.setf(std::ios::fixed, std::ios::floatfield);
    save_points.open(filename.c_str());

    for (int i = 0; i < pose.size(); ++i) {
        MotionData data = pose[i];

        double time = data.timestamp;         // 时间戳
        Eigen::Quaterniond q = Eigen::Quaterniond(data.Rwb); // 姿态 Rwb -> 四元数
        Eigen::Vector3d t = data.twb;               // 平移 twb (世界->body 的平移)
        Eigen::Vector3d gyro = data.imu_gyro;          // IMU角速度 (这里其实没输出)
        Eigen::Vector3d acc = data.imu_acc;           // IMU加速度 (这里其实没输出)

        // 先写时间戳，时间戳希望更高精度
        save_points.precision(9);
        save_points << time << " ";

        // 再写位置+四元数，但精度可以低一些（5位小数够画轨迹）
        save_points.precision(5);
        save_points << t(0) << " "
            << t(1) << " "
            << t(2) << " "
            << q.x() << " "
            << q.y() << " "
            << q.z() << " "
            << q.w()
            << std::endl;
    }
}

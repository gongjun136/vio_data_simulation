//
// Created by hyj on 17-6-22.
//

#include <fstream>
#include <sys/stat.h>
#include "../src/imu.h"
#include "../src/utilities.h"
#include "../src/compat.h"

using Point = Eigen::Vector4d;
using Points = std::vector<Point, Eigen::aligned_allocator<Point>>;
using Line = std::pair<Eigen::Vector4d, Eigen::Vector4d>;
using Lines = std::vector<Line, Eigen::aligned_allocator<Line>>;

/**
 * @brief 从文件中读取3D线段，构建三维点和线段集合
 * @param[out] points 输出的三维点集合
 * @param[out] lines  输出的三维线段集合
 * @note 输入文件为 "house_model/house.txt"，每行包含两点坐标 (x1 y1 z1 x2 y2 z2)
 */
void CreatePointsLines(Points &points, Lines &lines)
{
    std::ifstream f;
    f.open(std::string(ROOT_DIR) + "data/house_model/house.txt");

    while (!f.eof())
    {
        std::string s;
        std::getline(f, s);
        if (!s.empty())
        {
            std::stringstream ss;
            ss << s;
            double x, y, z;

            // 读取线段的两个端点
            ss >> x;
            ss >> y;
            ss >> z;
            Eigen::Vector4d pt0(x, y, z, 1);
            ss >> x;
            ss >> y;
            ss >> z;
            Eigen::Vector4d pt1(x, y, z, 1);

            // 检查pt0是否已存在（去重）
            bool isHistoryPoint = false;
            for (int i = 0; i < points.size(); ++i)
            {
                Eigen::Vector4d pt = points[i];
                if (pt == pt0)
                {
                    isHistoryPoint = true;
                }
            }
            if (!isHistoryPoint)
                points.push_back(pt0);

            // 检查pt1是否已存在（去重）
            isHistoryPoint = false;
            for (int i = 0; i < points.size(); ++i)
            {
                Eigen::Vector4d pt = points[i];
                if (pt == pt1)
                {
                    isHistoryPoint = true;
                }
            }
            if (!isHistoryPoint)
                points.push_back(pt1);

            // 将线段加入lines集合
            lines.emplace_back(pt0, pt1); // lines
        }
    }

    // 为了丰富场景，可人工复制并平移一部分点，你也可以注释掉
    int n = points.size();
    for (int j = 0; j < n; ++j)
    {
        Eigen::Vector4d p = points[j] + Eigen::Vector4d(0.5, 0.5, -0.5, 0);
        points.push_back(p);
    }

    // 保存所有点到文件
    save_points(std::string(ROOT_DIR) + "data/all_points.txt", points);
}

int main()
{

    // Eigen::Quaterniond Qwb;
    // Qwb.setIdentity();
    // Eigen::Vector3d omega (0,0,M_PI/10);
    // double dt_tmp = 0.005;
    // for (double i = 0; i < 20.; i += dt_tmp) {
    //     Eigen::Quaterniond dq;
    //     Eigen::Vector3d dtheta_half =  omega * dt_tmp /2.0;
    //     dq.w() = 1;
    //     dq.x() = dtheta_half.x();
    //     dq.y() = dtheta_half.y();
    //     dq.z() = dtheta_half.z();
    //     Qwb = Qwb * dq;
    // }
    // std::cout << Qwb.coeffs().transpose() <<"\n"<<Qwb.toRotationMatrix() << std::endl;

    // ---------- 1. 创建输出文件夹 ----------
    std::string output_path = std::string(ROOT_DIR) + "data";
    std::string keyframe_path = output_path + "/keyframe";
    mkdir(output_path.c_str(), 0777);
    mkdir(keyframe_path.c_str(), 0777);

    // ---------- 2. 从模型文件生成三维点与线 ----------
    Points points;
    Lines lines;
    CreatePointsLines(points, lines);

    // ---------- 3. 初始化IMU参数与模型 ----------
    Param params;
    IMU imuGen(params);

    // ---------- 4. 生成IMU轨迹（无噪声与加噪版本） ----------
    std::vector<MotionData> imudata;       ///< 理想IMU数据
    std::vector<MotionData> imudata_noise; ///< 加噪IMU数据
    for (float t = params.t_start; t < params.t_end;)
    {
        // 根据运动模型生成IMU状态（位置、姿态、加速度、角速度）
        MotionData data = imuGen.MotionModel(t);
        imudata.push_back(data);

        // 为该时刻的数据加入高斯噪声
        MotionData data_noise = data;
        imuGen.addIMUnoise(data_noise);
        imudata_noise.push_back(data_noise);

        t += 1.0 / params.imu_frequency;
    }
    // 保存IMU的初始状态（供积分测试用）
    imuGen.init_velocity_ = imudata[0].imu_velocity;
    imuGen.init_twb_ = imudata.at(0).twb;
    imuGen.init_Rwb_ = imudata.at(0).Rwb;
    // 保存IMU数据
    save_Pose(std::string(ROOT_DIR) + "data/imu_pose.txt", imudata);
    save_Pose(std::string(ROOT_DIR) + "data/imu_pose_noise.txt", imudata_noise);
    // ---------- 5. 测试IMU积分模型 ----------
    imuGen.testImu(std::string(ROOT_DIR) + "data/imu_pose.txt", std::string(ROOT_DIR) + "data/imu_int_pose.txt");             // 理想数据积分
    imuGen.testImu(std::string(ROOT_DIR) + "data/imu_pose_noise.txt", std::string(ROOT_DIR) + "data/imu_int_pose_noise.txt"); // 含噪数据积分

    // ---------- 6. 生成相机位姿轨迹 ----------
    std::vector<MotionData> camdata;
    for (float t = params.t_start; t < params.t_end;)
    {

        MotionData imu = imuGen.MotionModel(t); // 从IMU模型获取当前IMU位姿
        MotionData cam;

        cam.timestamp = imu.timestamp;
        cam.Rwb = imu.Rwb * params.R_bc;           // 相机在世界坐标系的姿态
        cam.twb = imu.twb + imu.Rwb * params.t_bc; // 相机在世界坐标系的位置（Twc = Twb * Tbc）

        camdata.push_back(cam);
        t += 1.0 / params.cam_frequency;
    }
    // 保存相机轨迹
    save_Pose(std::string(ROOT_DIR) + "data/cam_pose.txt", camdata);
    save_Pose_asTUM(std::string(ROOT_DIR) + "data/cam_pose_tum.txt", camdata); // TUM格式（可用evo_traj查看）s

    // ---------- 7. 生成每帧的点观测数据 ----------
    for (int n = 0; n < camdata.size(); ++n)
    {
        MotionData data = camdata[n];
        Eigen::Matrix4d Twc = Eigen::Matrix4d::Identity();
        Twc.block(0, 0, 3, 3) = data.Rwb;
        Twc.block(0, 3, 3, 1) = data.twb;

        // 遍历所有的特征点，看哪些特征点在视野里
        std::vector<Eigen::Vector4d, Eigen::aligned_allocator<Eigen::Vector4d>> points_cam;   // ３维点在当前cam视野里
        std::vector<Eigen::Vector2d, Eigen::aligned_allocator<Eigen::Vector2d>> features_cam; // 对应的２维图像坐标
        for (int i = 0; i < points.size(); ++i)
        {
            Eigen::Vector4d pw = points[i];           // 最后一位存着feature id
            pw[3] = 1;                                // 改成齐次坐标最后一位
            Eigen::Vector4d pc1 = Twc.inverse() * pw; // T_wc.inverse() * Pw  -- > point in cam frame

            if (pc1(2) < 0)
                continue; // z必须大于０,在摄像机坐标系前方

            Eigen::Vector2d obs(pc1(0) / pc1(2), pc1(1) / pc1(2));
            // if( (obs(0)*460 + 255) < params.image_h && ( obs(0) * 460 + 255) > 0 &&
            // (obs(1)*460 + 255) > 0 && ( obs(1)* 460 + 255) < params.image_w )
            {
                points_cam.push_back(points[i]);
                features_cam.push_back(obs);
            }
        }

        // 保存该帧的点观测
        std::stringstream filename1;
        filename1 << keyframe_path+"/all_points_" << n << ".txt";
        save_features(filename1.str(), points_cam, features_cam);
    }

    // ---------- 8. 生成每帧的线观测数据 ----------
    for (int n = 0; n < camdata.size(); ++n)
    {
        MotionData data = camdata[n];
        Eigen::Matrix4d Twc = Eigen::Matrix4d::Identity();
        Twc.block(0, 0, 3, 3) = data.Rwb;
        Twc.block(0, 3, 3, 1) = data.twb;

        // 遍历所有的特征点，看哪些特征点在视野里
        // std::vector<Eigen::Vector4d, Eigen::aligned_allocator<Eigen::Vector4d> > points_cam;    // ３维点在当前cam视野里
        std::vector<Eigen::Vector4d, Eigen::aligned_allocator<Eigen::Vector4d>> features_cam; // 对应的２维图像坐标
        for (int i = 0; i < lines.size(); ++i)
        {
            Line linept = lines[i];

            Eigen::Vector4d pc1 = Twc.inverse() * linept.first;  // T_wc.inverse() * Pw  -- > point in cam frame
            Eigen::Vector4d pc2 = Twc.inverse() * linept.second; // T_wc.inverse() * Pw  -- > point in cam frame

            if (pc1(2) < 0 || pc2(2) < 0)
                continue; // z必须大于０,在摄像机坐标系前方

            Eigen::Vector4d obs(pc1(0) / pc1(2), pc1(1) / pc1(2),
                                pc2(0) / pc2(2), pc2(1) / pc2(2));
            // if(obs(0) < params.image_h && obs(0) > 0 && obs(1)> 0 && obs(1) < params.image_w)
            {
                features_cam.push_back(obs);
            }
        }

        // save points
        std::stringstream filename1;
        filename1 << keyframe_path + "/all_lines_" << n << ".txt";
        save_lines(filename1.str(), features_cam);
    }

    return 0;
}

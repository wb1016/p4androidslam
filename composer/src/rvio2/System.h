/**
* This file is part of R-VIO2.
*
* Copyright (C) 2022 Zheng Huai <zhuai@udel.edu> and Guoquan Huang <ghuang@udel.edu>
* For more information see <http://github.com/rpng/R-VIO2>
*
* R-VIO2 is free software: you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* R-VIO2 is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with R-VIO2. If not, see <http://www.gnu.org/licenses/>.
*/

// Plain C++ front-end around the upstream R-VIO2 estimator. ROS nodes,
// publishers and parameter-server access are replaced by a constructor that
// reads a cv::FileStorage file and by value-returning accessors.

#ifndef RVIO2_SYSTEM_H
#define RVIO2_SYSTEM_H

#include <deque>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Sparse>

#include <opencv2/core/core.hpp>

#include "Feature.h"
#include "InputBuffer.h"
#include "Propagator.h"
#include "Tracker.h"
#include "Updater.h"
#include "static_init.h"

namespace RVIO2 {

// One estimate at an image timestamp. qkG is the body (IMU) orientation in the
// world frame as (x, y, z, w); pGk is its position in the world frame.
struct PoseOutput {
    double Timestamp = 0.0;
    Eigen::Vector3f pGk = Eigen::Vector3f::Zero();
    Eigen::Vector4f qkG = Eigen::Vector4f::Zero();
};

struct StaticInitReport {
    bool attempted = false;
    bool ok = false;
    bool disabled = false;
    double window_seconds = 0.0;
    double window_rotation_deg = 0.0;
    double mean_rate_dps = 0.0;
    double accel_norm = 0.0;
    double elapsed_seconds = 0.0;
    double bg_norm_dps = 0.0;
};

class System {
public:
    explicit System(const std::string& settings_file);
    ~System();

    System(const System&) = delete;
    System& operator=(const System&) = delete;

    void PushImuData(ImuData* sample) { buffer_->PushImuData(sample); }
    void PushImageData(ImageData* image) { buffer_->PushImageData(image); }

    // Processes one synchronized image/IMU measurement. False means no
    // complete measurement is available yet (or the estimator stopped).
    bool run(PoseOutput* output = nullptr);

    void GetCalib(Eigen::Vector4f* q_ci, Eigen::Vector3f* t_ci,
                  double* td) const;
    void GetSeed(Eigen::Vector4f* q_ci, Eigen::Vector3f* t_ci,
                 double* td) const;

    const StaticInitReport& GetInit() const { return init_report_; }
    bool IsInitialized() const { return initialized_; }
    bool Fatal() const { return fatal_; }
    bool CalibFrozen() const { return freeze_calib_; }

    int PoseStepClampCount() const;
    float MaxPoseStepClampedDeg() const;
    float PoseStepLimitDeg() const;
    int RejectedNonFiniteUpdateCount() const;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
    bool initialize(const ImageData& image,
                    const std::vector<ImuData>& imu_samples);

    void resetInitWindow();

    // Filter state and information factor.
    Eigen::VectorXf Localx;
    Eigen::MatrixXf LocalFactor;
    std::deque<Eigen::Vector3f> mqLocalw;
    std::deque<Eigen::Vector3f> mqLocalv;
    std::unordered_map<int, Feature*> mmFeatures;
    std::vector<int> mvActiveFeatureIDs;

    bool enable_alignment_ = false;
    bool use_gt_calib_ = false;
    bool freeze_calib_ = false;
    bool initialized_ = false;
    bool fatal_ = false;

    int image_id_ = 0;
    int max_slam_points_ = 0;
    int local_window_size_ = 0;

    float gravity_ = 9.81f;
    float imu_rate_ = 0.0f;
    float cam_rate_ = 0.0f;
    float cam_time_offset_ = 0.0f;

    float gyro_noise_ = 0.0f;
    float gyro_bias_walk_ = 0.0f;
    float accel_noise_ = 0.0f;
    float accel_bias_walk_ = 0.0f;

    float angle_threshold_ = 0.0f;
    float length_threshold_ = 0.0f;
    float static_init_seconds_ = 0.0f;

    Eigen::Matrix3f mRci = Eigen::Matrix3f::Identity();
    Eigen::Vector3f mtci = Eigen::Vector3f::Zero();
    Eigen::Matrix3f seed_Rci_ = Eigen::Matrix3f::Identity();
    Eigen::Vector3f seed_tci_ = Eigen::Vector3f::Zero();
    float seed_time_offset_ = 0.0f;

    rvio2::StaticInitPolicy init_policy_;
    StaticInitReport init_report_;

    int init_sample_count_ = 0;
    Eigen::Vector3f init_gyro_sum_ = Eigen::Vector3f::Zero();
    Eigen::Vector3f init_accel_sum_ = Eigen::Vector3f::Zero();
    double init_seconds_ = 0.0;
    double init_rotation_deg_ = 0.0;
    double init_first_stamp_ = -1.0;
    Eigen::Vector3f init_last_gyro_ = Eigen::Vector3f::Zero();
    cv::Mat init_last_image_;

    std::unique_ptr<InputBuffer> buffer_;
    std::unique_ptr<Propagator> propagator_;
    std::unique_ptr<Updater> updater_;
    std::unique_ptr<Tracker> tracker_;
};

}  // namespace RVIO2

#endif

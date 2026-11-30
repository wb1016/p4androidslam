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

// Plain C++ orchestration of the upstream R-VIO2 estimator.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

#include <Eigen/Core>
#include <opencv2/core/eigen.hpp>

#include "System.h"
#include "../util/numerics.h"

namespace RVIO2 {
namespace {

float read_float(const cv::FileStorage& settings, const char* key,
                 float fallback) {
    const cv::FileNode node = settings[key];
    return node.empty() ? fallback : static_cast<float>(node);
}

int read_int(const cv::FileStorage& settings, const char* key, int fallback) {
    const cv::FileNode node = settings[key];
    return node.empty() ? fallback : static_cast<int>(node);
}

Eigen::Vector4f quaternion_from_rotation(const Eigen::Matrix3f& rotation) {
    return RotToQuat(rotation);
}

}  // namespace

System::System(const std::string& settings_file) {
    cv::FileStorage settings(settings_file, cv::FileStorage::READ);
    if (!settings.isOpened())
        throw std::runtime_error("cannot open settings file: " + settings_file);

    enable_alignment_ = read_int(settings, "INI.EnableAlignment", 1) != 0;
    use_gt_calib_ = read_int(settings, "INI.UseGroundTruthCalib", 0) != 0;
    freeze_calib_ = read_int(settings, "INI.FreezeCalib",
                             use_gt_calib_ ? 1 : 0) != 0;

    const float sigma_rot = read_float(settings, "INI.CalibPriorSigmaRot",
                                       1.0e-3f);
    const float sigma_trans = read_float(settings, "INI.CalibPriorSigmaTrans",
                                         1.0e-3f);
    const float sigma_time = read_float(settings, "INI.CalibPriorSigmaTime",
                                        1.0e-6f);

    local_window_size_ = read_int(settings, "Tracker.nMaxTrackingLength", 10) - 1;
    max_slam_points_ = read_int(settings, "Tracker.nMaxSlamPoints", 25);

    angle_threshold_ = read_float(settings, "INI.nAngleThrd", 2.0f);
    length_threshold_ = read_float(settings, "INI.nLengthThrd", 0.05f);
    static_init_seconds_ = read_float(settings, "INI.nStaticInitTime", 0.0f);

    gravity_ = read_float(settings, "IMU.nG", 9.81f);
    imu_rate_ = read_float(settings, "IMU.dps", 1600.0f);
    gyro_noise_ = read_float(settings, "IMU.sigma_g", 6.63e-5f);
    gyro_bias_walk_ = read_float(settings, "IMU.sigma_wg", 1.0e-5f);
    accel_noise_ = read_float(settings, "IMU.sigma_a", 6.86e-4f);
    accel_bias_walk_ = read_float(settings, "IMU.sigma_wa", 1.0e-4f);

    cam_rate_ = read_float(settings, "Camera.fps", 240.0f);
    cam_time_offset_ = read_float(
        settings, use_gt_calib_ ? "Camera.nTimeOffset_GT" : "Camera.nTimeOffset",
        0.0f);

    cv::Mat transform;
    if (use_gt_calib_)
        settings["Camera.T_BC0_GT"] >> transform;
    if (transform.rows != 4 || transform.cols != 4)
        settings["Camera.T_BC0"] >> transform;
    if (transform.rows != 4 || transform.cols != 4)
        throw std::runtime_error("Camera.T_BC0 must be a 4x4 matrix");

    Eigen::Matrix4f camera_from_imu;
    cv::cv2eigen(transform, camera_from_imu);
    const Eigen::Matrix3f R_ic = camera_from_imu.topLeftCorner<3, 3>();
    const Eigen::Vector3f t_ic = camera_from_imu.topRightCorner<3, 1>();
    mRci = R_ic.transpose();
    mtci = -mRci * t_ic;

    seed_Rci_ = mRci;
    seed_tci_ = mtci;
    seed_time_offset_ = cam_time_offset_;

    buffer_.reset(new InputBuffer(settings));
    propagator_.reset(new Propagator(settings));
    updater_.reset(new Updater(settings));
    tracker_.reset(new Tracker(settings));

    updater_->SetCalibPrior(quaternion_from_rotation(seed_Rci_), seed_tci_,
                             seed_time_offset_, freeze_calib_,
                             sigma_rot, sigma_trans, sigma_time);
}

System::~System() {
    for (auto& entry : mmFeatures)
        delete entry.second;
    mmFeatures.clear();
}

void System::GetCalib(Eigen::Vector4f* q_ci, Eigen::Vector3f* t_ci,
                      double* td) const {
    if (q_ci)
        *q_ci = quaternion_from_rotation(mRci);
    if (t_ci)
        *t_ci = mtci;
    if (td)
        *td = static_cast<double>(cam_time_offset_);
}

void System::GetSeed(Eigen::Vector4f* q_ci, Eigen::Vector3f* t_ci,
                     double* td) const {
    if (q_ci)
        *q_ci = quaternion_from_rotation(seed_Rci_);
    if (t_ci)
        *t_ci = seed_tci_;
    if (td)
        *td = static_cast<double>(seed_time_offset_);
}

int System::PoseStepClampCount() const {
    return updater_ ? updater_->PoseStepClampCount() : 0;
}

float System::MaxPoseStepClampedDeg() const {
    return updater_ ? updater_->MaxPoseStepClampedDeg() : 0.0f;
}

float System::PoseStepLimitDeg() const {
    return updater_ ? updater_->PoseStepLimitDeg() : 0.0f;
}

int System::RejectedNonFiniteUpdateCount() const {
    return updater_ ? updater_->RejectedNonFiniteUpdateCount() : 0;
}

void System::resetInitWindow() {
    init_sample_count_ = 0;
    init_gyro_sum_.setZero();
    init_accel_sum_.setZero();
    init_seconds_ = 0.0;
    init_rotation_deg_ = 0.0;
}

bool System::initialize(const ImageData& image,
                        const std::vector<ImuData>& imu_samples) {
    Eigen::Vector3f interval_rotation = Eigen::Vector3f::Zero();
    Eigen::Vector3f interval_velocity = Eigen::Vector3f::Zero();
    Eigen::Vector3f interval_length = Eigen::Vector3f::Zero();

    for (const ImuData& sample : imu_samples) {
        const double dt = sample.TimeInterval;
        Eigen::Vector3f acceleration = sample.LinearAccel;
        const float norm = acceleration.norm();
        if (norm > 1e-12f)
            acceleration -= gravity_ * Eigen::Vector3f(acceleration / norm);

        interval_rotation += dt * sample.AngularVel;
        interval_velocity += dt * acceleration;
        interval_length += dt * interval_velocity +
                           0.5 * dt * dt * acceleration;
    }

    const float interval_angle_deg =
        interval_rotation.norm() * static_cast<float>(180.0 / M_PI);
    const bool interval_is_static =
        interval_angle_deg < angle_threshold_ &&
        interval_length.norm() < length_threshold_;

    if (init_first_stamp_ < 0.0)
        init_first_stamp_ = image.Timestamp;

    if (interval_is_static && !imu_samples.empty()) {
        for (const ImuData& sample : imu_samples) {
            init_gyro_sum_ += sample.AngularVel;
            init_accel_sum_ += sample.LinearAccel;
            init_seconds_ += sample.TimeInterval;
            ++init_sample_count_;
        }
        init_rotation_deg_ += interval_angle_deg;
        init_last_gyro_ = imu_samples.back().AngularVel;
        init_last_image_ = image.Image;
    }

    rvio2::StaticInitSample sample;
    sample.interval_static = interval_is_static;
    sample.has_window = init_sample_count_ > 0;
    sample.window_seconds = static_cast<float>(init_seconds_);
    sample.window_rotation_deg = static_cast<float>(init_rotation_deg_);
    sample.mean_rate_dps = init_sample_count_ > 0
        ? (init_gyro_sum_ / static_cast<float>(init_sample_count_)).norm() *
              static_cast<float>(180.0 / M_PI)
        : 0.0f;
    sample.mean_accel = init_sample_count_ > 0
        ? (init_accel_sum_ / static_cast<float>(init_sample_count_)).norm()
        : 0.0f;
    sample.elapsed_seconds = static_cast<float>(
        image.Timestamp > init_first_stamp_
            ? image.Timestamp - init_first_stamp_
            : 0.0);

    const rvio2::StaticInitAction action =
        rvio2::decide(init_policy_, sample, static_init_seconds_, gravity_);

    if (action == rvio2::StaticInitAction::Wait)
        return false;

    if (action == rvio2::StaticInitAction::Reset) {
        resetInitWindow();
        return false;
    }

    const bool verified = action == rvio2::StaticInitAction::Commit;

    if (init_sample_count_ == 0 && !imu_samples.empty()) {
        init_gyro_sum_ = imu_samples.back().AngularVel;
        init_accel_sum_ = imu_samples.back().LinearAccel;
        init_sample_count_ = 1;
        init_last_gyro_ = imu_samples.back().AngularVel;
    }

    init_last_image_ = image.Image;
    if (!imu_samples.empty())
        init_last_gyro_ = imu_samples.back().AngularVel;

    Eigen::Vector3f gravity_direction;
    Eigen::Vector3f gyro_bias = Eigen::Vector3f::Zero();
    Eigen::Vector3f accel_bias = Eigen::Vector3f::Zero();

    if (init_sample_count_ <= 0) {
        gravity_direction = Eigen::Vector3f(0.0f, 0.0f, 1.0f);
    } else if (init_sample_count_ == 1) {
        gravity_direction = init_accel_sum_;
        if (gravity_direction.norm() > 1e-12f)
            gravity_direction.normalize();
        else
            gravity_direction = Eigen::Vector3f(0.0f, 0.0f, 1.0f);
    } else {
        init_gyro_sum_ /= static_cast<float>(init_sample_count_);
        init_accel_sum_ /= static_cast<float>(init_sample_count_);
        gravity_direction = init_accel_sum_;
        if (gravity_direction.norm() > 1e-12f)
            gravity_direction.normalize();
        else
            gravity_direction = Eigen::Vector3f(0.0f, 0.0f, 1.0f);
        gyro_bias = init_gyro_sum_;
        accel_bias = init_accel_sum_ - gravity_ * gravity_direction;
    }

    init_report_.attempted = true;
    init_report_.ok = verified;
    init_report_.disabled = static_init_seconds_ <= 0.0f;
    init_report_.window_seconds = init_seconds_;
    init_report_.window_rotation_deg = init_rotation_deg_;
    init_report_.mean_rate_dps = sample.mean_rate_dps;
    init_report_.accel_norm = sample.mean_accel;
    init_report_.elapsed_seconds = sample.elapsed_seconds;
    init_report_.bg_norm_dps =
        static_cast<double>(gyro_bias.norm()) * (180.0 / M_PI);

    if (verified) {
        std::printf("[rvio2] static init: %.3f s window, %.2f deg path, "
                    "%.2f dps mean rate\n",
                    init_seconds_, init_rotation_deg_, sample.mean_rate_dps);
    } else {
        std::fprintf(stderr,
                     "[rvio2] WARNING: static init unverified after %.2f s "
                     "(window %.2f deg, mean rate %.2f dps, |accel| %.3f)\n",
                     sample.elapsed_seconds, init_rotation_deg_,
                     sample.mean_rate_dps, sample.mean_accel);
    }

    Localx.setZero(27);

    if (enable_alignment_) {
        const Eigen::Vector3f z_axis = gravity_direction;
        const Eigen::Vector3f x_hint(1.0f, 0.0f, 0.0f);
        Eigen::Vector3f x_axis = x_hint - z_axis * z_axis.transpose() * x_hint;
        x_axis.normalize();
        Eigen::Vector3f y_axis = SkewSymm(z_axis) * x_axis;
        y_axis.normalize();

        Eigen::Matrix3f world_from_body;
        world_from_body << x_axis, y_axis, z_axis;
        Localx.head(4) = RotToQuat(world_from_body);
    } else {
        Localx.head(4) << 0.0f, 0.0f, 0.0f, 1.0f;
    }

    Localx.segment(7, 3) = gravity_direction;
    Localx.segment(10, 4) = RotToQuat(mRci);
    Localx.segment(14, 3) = mtci;
    Localx(17) = cam_time_offset_;
    Localx.tail(6) << gyro_bias, accel_bias;

    LocalFactor.setZero(25, 26);
    LocalFactor(0, 0) = 1.0f / 1e-6f;
    LocalFactor(1, 1) = 1.0f / 1e-6f;
    LocalFactor(2, 2) = 1.0f / 1e-6f;
    LocalFactor(3, 3) = 1.0f / 1e-6f;
    LocalFactor(4, 4) = 1.0f / 1e-6f;
    LocalFactor(5, 5) = 1.0f / 1e-6f;
    const float inv_sqrt_dt =
        1.0f / std::sqrt(std::max(static_cast<float>(init_seconds_), 1e-3f));
    LocalFactor(6, 6) = inv_sqrt_dt / accel_noise_;
    LocalFactor(7, 7) = inv_sqrt_dt / accel_noise_;
    LocalFactor(8, 8) = inv_sqrt_dt / accel_noise_;

    LocalFactor(9, 9) = use_gt_calib_ ? 1.0f / 2e-2f : 1.0f / 2e-1f;
    LocalFactor(10, 10) = LocalFactor(9, 9);
    LocalFactor(11, 11) = LocalFactor(9, 9);
    LocalFactor(12, 12) = use_gt_calib_ ? 1.0f / 1e-2f : 1.0f / 1e-1f;
    LocalFactor(13, 13) = LocalFactor(12, 12);
    LocalFactor(14, 14) = LocalFactor(12, 12);
    LocalFactor(15, 15) = use_gt_calib_ ? 10.0f * imu_rate_ : cam_rate_;

    LocalFactor(16, 16) = 1.0f / 1e-3f;
    LocalFactor(17, 17) = 1.0f / 1e-3f;
    LocalFactor(18, 18) = 1.0f / 1e-3f;
    LocalFactor(19, 19) = inv_sqrt_dt / gyro_bias_walk_;
    LocalFactor(20, 20) = LocalFactor(19, 19);
    LocalFactor(21, 21) = LocalFactor(19, 19);
    LocalFactor(22, 22) = inv_sqrt_dt / accel_bias_walk_;
    LocalFactor(23, 23) = LocalFactor(22, 22);
    LocalFactor(24, 24) = LocalFactor(22, 22);

    const Eigen::Vector3f velocity = Localx.segment(18, 3);
    const Eigen::Vector3f angular_rate =
        init_last_gyro_ - Localx.segment(21, 3);

    mqLocalv.push_back(velocity);
    mqLocalw.push_back(angular_rate);

    initialized_ = true;

    const Eigen::Matrix3f body_from_world = QuatToRot(Localx.head(4));
    const Eigen::Matrix3f camera_from_world = mRci * body_from_world;
    const Eigen::Vector3f camera_position =
        mRci * Localx.segment(4, 3) + mtci;
    tracker_->track(0, init_last_image_, camera_from_world, camera_position,
                    0, mmFeatures);

    init_last_image_.release();
    return true;
}

bool System::run(PoseOutput* output) {
    if (fatal_)
        return false;

    if (!std::isfinite(cam_time_offset_)) {
        std::fprintf(stderr,
                     "[rvio2] fatal: camera time offset is not finite before "
                     "image %d\n", image_id_);
        fatal_ = true;
        return false;
    }

    std::pair<ImageData, std::vector<ImuData> > measurement;
    if (!buffer_->GetMeasurements(cam_time_offset_, measurement))
        return false;

    if (!initialized_) {
        if (!initialize(measurement.first, measurement.second))
            return true;
    }

    ++image_id_;

    propagator_->propagate(image_id_, measurement.second, Localx, LocalFactor);

    const Eigen::VectorXf predicted = Localx.tail(16);
    const Eigen::Matrix3f Rk = QuatToRot(predicted.head(4));
    const Eigen::Vector3f tk = predicted.segment(4, 3);
    const Eigen::Matrix3f RkG = Rk * QuatToRot(Localx.head(4));
    const Eigen::Vector3f tkG = Rk * (Localx.segment(4, 3) - tk);

    const Eigen::Matrix3f camera_from_world = mRci * RkG;
    const Eigen::Vector3f camera_position = mRci * tkG + mtci;
    const int points_needed =
        max_slam_points_ - static_cast<int>(mvActiveFeatureIDs.size());

    tracker_->track(image_id_, measurement.first.Image, camera_from_world,
                    camera_position, points_needed, mmFeatures);

    const Eigen::Vector3f local_rate =
        measurement.second.back().AngularVel - Localx.tail(6).head(3);
    const Eigen::Vector3f local_velocity = Localx.tail(9).head(3);
    mqLocalw.push_back(local_rate);
    mqLocalv.push_back(local_velocity);
    if (image_id_ > local_window_size_) {
        mqLocalw.pop_front();
        mqLocalv.pop_front();
    }

    updater_->update(image_id_, mmFeatures,
                     tracker_->mvFeatMeasForExploration,
                     tracker_->mvFeatInfoForInitSlam,
                     tracker_->mvvFeatMeasForInitSlam,
                     tracker_->mvFeatInfoForPoseOnly,
                     tracker_->mvvFeatMeasForPoseOnly,
                     mvActiveFeatureIDs, mqLocalw, mqLocalv,
                     Localx, LocalFactor);

    const Eigen::Vector4f qkG = Localx.head(4);
    const Eigen::Vector3f pGk =
        -QuatToRot(QuatInv(qkG)) * Localx.segment(4, 3);

    mRci = QuatToRot(Localx.segment(10, 4));
    mtci = Localx.segment(14, 3);
    cam_time_offset_ = Localx(17);

    if (!Localx.allFinite() || !std::isfinite(cam_time_offset_)) {
        std::fprintf(stderr,
                     "[rvio2] fatal: non-finite state after image %d\n",
                     image_id_);
        fatal_ = true;
        return false;
    }

    if (output) {
        output->Timestamp = measurement.first.Timestamp;
        output->pGk = pGk;
        output->qkG = qkG;
    }
    return true;
}

}  // namespace RVIO2

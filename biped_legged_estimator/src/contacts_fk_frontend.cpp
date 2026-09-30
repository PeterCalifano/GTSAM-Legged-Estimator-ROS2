// Copyright (c) 2026, DFKI HyPer-2.
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file contacts_fk_frontend.cpp
 * @brief Pinocchio FK and force-gated physical-foot contact implementation.
 */

#include "biped_legged_estimator/contacts_fk_frontend.hpp"

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics-derivatives.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

namespace biped_legged_estimator
{

    namespace
    {

        void RequireUniqueNames(const std::vector<std::string> &names, std::size_t expected_size,
                                const char *parameter_name)
        {
            if (names.size() != expected_size)
            {
                throw std::invalid_argument(std::string(parameter_name) + " must contain " +
                                            std::to_string(expected_size) + " entries");
            }
            std::unordered_set<std::string> unique;
            for (const std::string &name : names)
            {
                if (name.empty())
                {
                    throw std::invalid_argument(std::string(parameter_name) +
                                                " contains an empty name");
                }
                if (!unique.insert(name).second)
                {
                    throw std::invalid_argument(std::string(parameter_name) +
                                                " contains duplicate name '" + name + "'");
                }
            }
        }

        RigidTransform ToRigidTransform(const pinocchio::SE3 &transform)
        {
            return {
                .rotation = Eigen::Quaterniond(transform.rotation()).normalized(),
                .translation = transform.translation(),
            };
        }

    } // namespace

    ContactDetector::ContactDetector(std::size_t filter_size, double force_threshold)
        : filter_size_(filter_size), force_threshold_(force_threshold)
    {
        if (filter_size_ == 0)
        {
            throw std::invalid_argument("contact_filter_size must be positive");
        }
        if (!std::isfinite(force_threshold_) || force_threshold_ < 0.0)
        {
            throw std::invalid_argument(
                "contact_z_force_threshold must be finite and non-negative");
        }
        Reset();
    }

    FootContactState ContactDetector::Update(const std::array<double, kPhysicalFootCount> &force_z)
    {
        for (const double sample : force_z)
        {
            if (!std::isfinite(sample))
            {
                throw std::invalid_argument("Contact force samples must be finite");
            }
        }

        state_.touchdown.fill(false);
        for (std::size_t foot = 0; foot < kPhysicalFootCount; ++foot)
        {
            const double sample = force_z.at(foot);
            auto &window = windows_.at(foot);
            window.push_back(sample);
            sums_.at(foot) += sample;
            if (window.size() > filter_size_)
            {
                sums_.at(foot) -= window.front();
                window.pop_front();
            }
            state_.filtered_force_z.at(foot) = sums_.at(foot) / static_cast<double>(window.size());

            const bool above = state_.filtered_force_z.at(foot) >= force_threshold_;
            if (!above)
            {
                state_.active.at(foot) = false;
                continue;
            }

            if (!state_.active.at(foot))
            {
                if (episodes_.at(foot) >= kMaxEpisodesPerContact)
                {
                    throw std::overflow_error(
                        "Contact episode count reached the GTSAM foothold-key limit");
                }
                ++episodes_.at(foot);
                state_.active.at(foot) = true;
                state_.touchdown.at(foot) = true;
            }
        }
        return state_;
    }

    FootContactState ContactDetector::Preview(
        const std::vector<std::array<double, kPhysicalFootCount>> &future_force_z) const
    {
        ContactDetector preview = *this;
        for (const auto &force_z : future_force_z)
        {
            preview.Update(force_z);
        }
        return preview.GetContactState();
    }

    const FootContactState &ContactDetector::GetContactState() const
    {
        return state_;
    }

    void ContactDetector::Reset()
    {
        for (auto &window : windows_)
        {
            window.clear();
        }
        sums_.fill(0.0);
        episodes_.fill(0);
        state_ = FootContactState{};
    }

    ContactFrontend::ContactFrontend(const ContactFrontendConfig &config)
        : model_(std::make_unique<pinocchio::Model>())
    {
        if (config.robot_urdf_path.empty())
        {
            throw std::invalid_argument("robot_urdf_path must not be empty");
        }
        if (config.joint_names.empty())
        {
            throw std::invalid_argument("joint_names must not be empty");
        }
        RequireUniqueNames(config.joint_names, config.joint_names.size(), "joint_names");
        if (!config.contact_frames.empty())
        {
            RequireUniqueNames(config.contact_frames, kContactCount, "contact_frames");
        }
        corner_frames_configured_ = !config.contact_frames.empty();

        RequireUniqueNames(config.contact_anchor_frames, kPhysicalFootCount,
                           "contact_anchor_frames");
        if (config.base_frame.empty() || config.imu_frame.empty() || config.camera_frame.empty())
        {
            throw std::invalid_argument("base, IMU, and camera frame names must not be empty");
        }

        pinocchio::urdf::buildModel(config.robot_urdf_path, pinocchio::JointModelFreeFlyer(),
                                    *model_);
        data_ = std::make_unique<pinocchio::Data>(*model_);
        neutral_configuration_ = pinocchio::neutral(*model_);

        if (!model_->existFrame(config.base_frame))
        {
            throw std::invalid_argument("Base frame '" + config.base_frame +
                                        "' is missing from the URDF");
        }
        if (!model_->existFrame(config.imu_frame))
        {
            throw std::invalid_argument("IMU frame '" + config.imu_frame +
                                        "' is missing from the URDF");
        }
        if (!model_->existFrame(config.camera_frame))
        {
            throw std::invalid_argument("Camera frame '" + config.camera_frame +
                                        "' is missing from the URDF");
        }
        base_frame_id_ = model_->getFrameId(config.base_frame);
        imu_frame_id_ = model_->getFrameId(config.imu_frame);
        camera_frame_id_ = model_->getFrameId(config.camera_frame);

        joint_q_indices_.resize(config.joint_names.size());
        joint_v_indices_.resize(config.joint_names.size());
        for (std::size_t index = 0; index < config.joint_names.size(); ++index)
        {
            const std::string &name = config.joint_names.at(index);
            if (!model_->existJointName(name))
            {
                throw std::invalid_argument("Joint '" + name + "' is missing from the URDF");
            }
            const pinocchio::JointIndex joint_id = model_->getJointId(name);
            if (model_->nqs.at(joint_id) != 1)
            {
                throw std::invalid_argument("Joint '" + name +
                                            "' does not have one configuration coordinate");
            }
            joint_q_indices_.at(index) = static_cast<Eigen::Index>(model_->idx_qs.at(joint_id));
            joint_v_indices_.at(index) = static_cast<Eigen::Index>(model_->idx_vs.at(joint_id));
        }

        for (std::size_t index = 0; index < config.contact_frames.size(); ++index)
        {
            const std::string &name = config.contact_frames.at(index);
            if (!model_->existFrame(name))
            {
                throw std::invalid_argument("Contact frame '" + name +
                                            "' is missing from the URDF");
            }
            contact_frame_ids_.at(index) = model_->getFrameId(name);
        }
        for (std::size_t index = 0; index < config.contact_anchor_frames.size(); ++index)
        {
            const std::string &name = config.contact_anchor_frames.at(index);
            if (!model_->existFrame(name))
            {
                throw std::invalid_argument("Contact anchor frame '" + name +
                                            "' is missing from the URDF");
            }
            contact_anchor_frame_ids_.at(index) = model_->getFrameId(name);
        }

        UpdatePlacements(neutral_configuration_);
        const pinocchio::SE3 world_P_base = data_->oMf.at(base_frame_id_);
        base_P_imu_ = ToRigidTransform(world_P_base.inverse() * data_->oMf.at(imu_frame_id_));
        base_P_camera_link_ =
            ToRigidTransform(world_P_base.inverse() * data_->oMf.at(camera_frame_id_));
    }

    ContactFrontend::~ContactFrontend() = default;

    std::size_t ContactFrontend::GetJointCount() const
    {
        return joint_q_indices_.size();
    }

    void ContactFrontend::UpdatePlacements(const Eigen::VectorXd &configuration)
    {
        pinocchio::forwardKinematics(*model_, *data_, configuration);
        pinocchio::updateFramePlacements(*model_, *data_);
    }

    std::array<RigidFootKinematics, kPhysicalFootCount>
    ContactFrontend::ComputeRigidFootKinematics(const std::vector<double> &joint_positions,
                                                const std::vector<double> &joint_velocities)
    {
        if (!corner_frames_configured_)
        {
            throw std::logic_error("Rigid-foot corner kinematics require contact_frames");
        }
        if (joint_q_indices_.size() != kJointCount || joint_positions.size() != kJointCount ||
            joint_velocities.size() != kJointCount)
        {
            throw std::invalid_argument(
                "Joint position and velocity vectors must contain exactly 20 values");
        }
        Eigen::VectorXd configuration = neutral_configuration_;
        Eigen::VectorXd velocity = Eigen::VectorXd::Zero(model_->nv);
        for (std::size_t index = 0; index < kJointCount; ++index)
        {
            if (!std::isfinite(joint_positions.at(index)) ||
                !std::isfinite(joint_velocities.at(index)))
            {
                throw std::invalid_argument("Joint position and velocity vectors must be finite");
            }
            configuration(joint_q_indices_.at(index)) = joint_positions.at(index);
            velocity(joint_v_indices_.at(index)) = joint_velocities.at(index);
        }

        pinocchio::computeForwardKinematicsDerivatives(*model_, *data_, configuration, velocity,
                                                       Eigen::VectorXd::Zero(model_->nv));
        pinocchio::updateFramePlacements(*model_, *data_);
        const pinocchio::SE3 world_P_imu = data_->oMf.at(imu_frame_id_);
        const Eigen::Matrix3d imu_R_world = world_P_imu.rotation().transpose();

        std::array<RigidFootKinematics, kPhysicalFootCount> result;
        for (std::size_t foot = 0; foot < kPhysicalFootCount; ++foot)
        {
            RigidFootKinematics &kinematics = result.at(foot);
            kinematics.foot_index = foot;
            const pinocchio::FrameIndex foot_frame_id = contact_anchor_frame_ids_.at(foot);
            const pinocchio::SE3 world_P_foot = data_->oMf.at(foot_frame_id);
            kinematics.measured_imu_P_foot = ToRigidTransform(world_P_imu.inverse() * world_P_foot);

            // Left composition by the fixed base-to-IMU transform preserves the
            // right-local foot tangent. Pinocchio orders its rows linear then angular.
            Eigen::Matrix<double, 6, Eigen::Dynamic> foot_jacobian(6, model_->nv);
            foot_jacobian.setZero();
            pinocchio::getFrameJacobian(*model_, *data_, foot_frame_id, pinocchio::LOCAL,
                                        foot_jacobian);
            for (std::size_t joint = 0; joint < kJointCount; ++joint)
            {
                const Eigen::Index velocity_index = joint_v_indices_.at(joint);
                kinematics.body_pose_jacobian.topRows<3>().col(joint) =
                    foot_jacobian.bottomRows<3>().col(velocity_index);
                kinematics.body_pose_jacobian.bottomRows<3>().col(joint) =
                    foot_jacobian.topRows<3>().col(velocity_index);
            }

            for (std::size_t corner = 0; corner < kCornersPerFoot; ++corner)
            {
                const std::size_t contact_index = foot * kCornersPerFoot + corner;
                const pinocchio::FrameIndex corner_frame_id = contact_frame_ids_.at(contact_index);
                const pinocchio::SE3 world_P_corner = data_->oMf.at(corner_frame_id);
                kinematics.foot_corner_offsets.at(corner) =
                    (world_P_foot.inverse() * world_P_corner).translation();
                kinematics.measured_corners_imu.at(corner) =
                    (world_P_imu.inverse() * world_P_corner).translation();

                Eigen::Matrix<double, 6, Eigen::Dynamic> frame_jacobian(6, model_->nv);
                frame_jacobian.setZero();
                pinocchio::getFrameJacobian(*model_, *data_, corner_frame_id,
                                            pinocchio::LOCAL_WORLD_ALIGNED, frame_jacobian);
                for (std::size_t joint = 0; joint < kJointCount; ++joint)
                {
                    const Eigen::Index velocity_index = joint_v_indices_.at(joint);
                    kinematics.corner_position_jacobian.block<3, 1>(
                        3 * static_cast<Eigen::Index>(corner), static_cast<Eigen::Index>(joint)) =
                        imu_R_world * frame_jacobian.topRows<3>().col(velocity_index);
                }
            }

            // The position and no-slip velocity reference is the physical-foot frame
            // origin, where the leg kinematic chain terminates.
            const pinocchio::Frame &foot_frame = model_->frames.at(foot_frame_id);
            Eigen::Matrix<double, 3, Eigen::Dynamic> velocity_partial_q(3, model_->nv);
            Eigen::Matrix<double, 3, Eigen::Dynamic> velocity_partial_v(3, model_->nv);
            velocity_partial_q.setZero();
            velocity_partial_v.setZero();
            pinocchio::getPointVelocityDerivatives(
                *model_, *data_, foot_frame.parentJoint, foot_frame.placement,
                pinocchio::LOCAL_WORLD_ALIGNED, velocity_partial_q, velocity_partial_v);
            kinematics.measured_anchor_position_imu = kinematics.measured_imu_P_foot.translation;
            kinematics.measured_anchor_velocity_imu = imu_R_world * velocity_partial_v * velocity;
            for (std::size_t joint = 0; joint < kJointCount; ++joint)
            {
                const Eigen::Index velocity_index = joint_v_indices_.at(joint);
                kinematics.anchor_velocity_position_jacobian.col(joint) =
                    imu_R_world * velocity_partial_q.col(velocity_index);
                kinematics.anchor_velocity_rate_jacobian.col(joint) =
                    imu_R_world * velocity_partial_v.col(velocity_index);
                kinematics.anchor_position_jacobian.col(joint) =
                    imu_R_world * velocity_partial_v.col(velocity_index);
            }
        }
        return result;
    }

    std::array<PointFootKinematics, kPhysicalFootCount>
    ContactFrontend::ComputePointFootKinematics(const std::vector<double> &joint_positions)
    {
        return ComputePointFootKinematics(joint_positions, std::vector<double>(kJointCount, 0.0));
    }

    std::array<PointFootKinematics, kPhysicalFootCount>
    ContactFrontend::ComputePointFootKinematics(const std::vector<double> &joint_positions,
                                                const std::vector<double> &joint_velocities)
    {
        const auto rigid_kinematics = ComputeRigidFootKinematics(joint_positions, joint_velocities);
        std::array<PointFootKinematics, kPhysicalFootCount> result;
        for (std::size_t foot = 0; foot < kPhysicalFootCount; ++foot)
        {
            PointFootKinematics &point = result.at(foot);
            point.foot_index = foot;
            const RigidFootKinematics &rigid = rigid_kinematics.at(foot);
            point.measured_point_imu = rigid.measured_anchor_position_imu;
            point.point_position_jacobian = rigid.anchor_position_jacobian;
            point.measured_point_velocity_imu = rigid.measured_anchor_velocity_imu;
            point.point_velocity_position_jacobian = rigid.anchor_velocity_position_jacobian;
            point.point_velocity_rate_jacobian = rigid.anchor_velocity_rate_jacobian;
        }
        return result;
    }

    std::array<ContactAnchorKinematics, kPhysicalFootCount>
    ContactFrontend::ComputeContactAnchorKinematics(const std::vector<double> &joint_positions,
                                                    const std::vector<double> &joint_velocities)
    {
        const std::size_t joint_count = joint_q_indices_.size();
        if (joint_positions.size() != joint_count || joint_velocities.size() != joint_count)
        {
            throw std::invalid_argument(
                "Joint position and velocity vectors must match joint_names");
        }

        Eigen::VectorXd configuration = neutral_configuration_;
        Eigen::VectorXd velocity = Eigen::VectorXd::Zero(model_->nv);
        for (std::size_t joint = 0; joint < joint_count; ++joint)
        {
            if (!std::isfinite(joint_positions.at(joint)) ||
                !std::isfinite(joint_velocities.at(joint)))
            {
                throw std::invalid_argument("Joint position and velocity vectors must be finite");
            }
            configuration(joint_q_indices_.at(joint)) = joint_positions.at(joint);
            velocity(joint_v_indices_.at(joint)) = joint_velocities.at(joint);
        }

        pinocchio::computeForwardKinematicsDerivatives(*model_, *data_, configuration, velocity,
                                                       Eigen::VectorXd::Zero(model_->nv));
        pinocchio::updateFramePlacements(*model_, *data_);
        const pinocchio::SE3 world_P_imu = data_->oMf.at(imu_frame_id_);
        const Eigen::Matrix3d imu_R_world = world_P_imu.rotation().transpose();

        std::array<ContactAnchorKinematics, kPhysicalFootCount> result;
        for (std::size_t foot = 0; foot < kPhysicalFootCount; ++foot)
        {
            ContactAnchorKinematics &kinematics = result.at(foot);
            kinematics.foot_index = foot;
            kinematics.body_pose_jacobian = Eigen::MatrixXd::Zero(6, joint_count);
            kinematics.anchor_position_jacobian = Eigen::MatrixXd::Zero(3, joint_count);
            kinematics.anchor_velocity_position_jacobian = Eigen::MatrixXd::Zero(3, joint_count);
            kinematics.anchor_velocity_rate_jacobian = Eigen::MatrixXd::Zero(3, joint_count);

            const pinocchio::FrameIndex anchor_frame_id = contact_anchor_frame_ids_.at(foot);
            const pinocchio::SE3 world_P_anchor = data_->oMf.at(anchor_frame_id);
            kinematics.measured_imu_P_anchor =
                ToRigidTransform(world_P_imu.inverse() * world_P_anchor);
            kinematics.measured_anchor_position_imu = kinematics.measured_imu_P_anchor.translation;

            Eigen::Matrix<double, 6, Eigen::Dynamic> anchor_jacobian(6, model_->nv);
            anchor_jacobian.setZero();
            pinocchio::getFrameJacobian(*model_, *data_, anchor_frame_id, pinocchio::LOCAL,
                                        anchor_jacobian);

            const pinocchio::Frame &anchor_frame = model_->frames.at(anchor_frame_id);
            Eigen::Matrix<double, 3, Eigen::Dynamic> velocity_partial_q(3, model_->nv);
            Eigen::Matrix<double, 3, Eigen::Dynamic> velocity_partial_v(3, model_->nv);
            velocity_partial_q.setZero();
            velocity_partial_v.setZero();
            pinocchio::getPointVelocityDerivatives(
                *model_, *data_, anchor_frame.parentJoint, anchor_frame.placement,
                pinocchio::LOCAL_WORLD_ALIGNED, velocity_partial_q, velocity_partial_v);
            kinematics.measured_anchor_velocity_imu = imu_R_world * velocity_partial_v * velocity;

            for (std::size_t joint = 0; joint < joint_count; ++joint)
            {
                const Eigen::Index velocity_index = joint_v_indices_.at(joint);
                kinematics.body_pose_jacobian.topRows<3>().col(joint) =
                    anchor_jacobian.bottomRows<3>().col(velocity_index);
                kinematics.body_pose_jacobian.bottomRows<3>().col(joint) =
                    anchor_jacobian.topRows<3>().col(velocity_index);
                kinematics.anchor_position_jacobian.col(joint) =
                    imu_R_world * velocity_partial_v.col(velocity_index);
                kinematics.anchor_velocity_position_jacobian.col(joint) =
                    imu_R_world * velocity_partial_q.col(velocity_index);
                kinematics.anchor_velocity_rate_jacobian.col(joint) =
                    imu_R_world * velocity_partial_v.col(velocity_index);
            }
        }
        return result;
    }

    const RigidTransform &ContactFrontend::GetBasePImu() const
    {
        return base_P_imu_;
    }

    const RigidTransform &ContactFrontend::GetBasePCameraLink() const
    {
        return base_P_camera_link_;
    }

} // namespace biped_legged_estimator

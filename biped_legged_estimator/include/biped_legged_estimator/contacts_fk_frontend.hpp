// Copyright (c) 2026, DFKI HyPer-2.
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file contacts_fk_frontend.hpp
 * @brief Pinocchio foot kinematics and force-based contact detection.
 * @note This implementation uses two physical feet and four corners per foot. Rigid-foot
 *       and point-foot Jacobians have 20 joint columns; contact-anchor Jacobians are variable-size.
 */

#pragma once

#include <Eigen/Core>
#include <pinocchio/multibody/fwd.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "biped_legged_estimator/estimator_core.hpp"

namespace biped_legged_estimator
{

    /** Filtered force and transition state in physical-foot index order. */
    struct FootContactState
    {
        std::array<bool, kPhysicalFootCount> active{};
        std::array<bool, kPhysicalFootCount> touchdown{};
        std::array<double, kPhysicalFootCount> filtered_force_z{};
    };

    /** Own independent force windows and episode counters for the two physical feet. */
    class ContactDetector
    {
      public:
        /**
         * Configure a moving-force filter and non-negative vertical-force threshold.
         * @throws std::invalid_argument If the window is empty or the threshold is invalid.
         */
        ContactDetector(std::size_t filter_size, double force_threshold);

        /**
         * Filter one force sample per physical foot and report contact transitions.
         * @param force_z Vertical forces in physical-foot index order.
         * @return Current filtered forces, active contacts, and touchdown flags.
         * @throws std::invalid_argument If any force is non-finite; state is unchanged.
         */
        FootContactState Update(const std::array<double, kPhysicalFootCount> &force_z);
        /** Evaluate future force samples without changing the live detector state. */
        FootContactState
        Preview(const std::vector<std::array<double, kPhysicalFootCount>> &future_force_z) const;
        /** Return the latest filtered contact state, owned by this detector. */
        const FootContactState &GetContactState() const;
        /** Clear the force windows and contact-episode counts. */
        void Reset();

      private:
        static constexpr std::uint64_t kMaxEpisodesPerContact = 999;

        std::size_t filter_size_;
        double force_threshold_;
        std::array<std::deque<double>, kPhysicalFootCount> windows_;
        std::array<double, kPhysicalFootCount> sums_{};
        std::array<std::uint64_t, kPhysicalFootCount> episodes_{};
        FootContactState state_;
    };

    /** Frame names and URDF used to resolve foot, IMU, and camera kinematics. */
    struct ContactFrontendConfig
    {
        std::string robot_urdf_path;
        std::vector<std::string> joint_names;
        /** Optional corner frames used only by the point-contact replay utility. */
        std::vector<std::string> contact_frames;
        std::vector<std::string> contact_anchor_frames;
        std::string base_frame{"base_link"};
        std::string imu_frame{"link_imu"};
        std::string camera_frame{"camera_link"};
    };

    /** Own a Pinocchio model and compute FK in the configured joint order. */
    class ContactFrontend
    {
      public:
        /**
         * Load the URDF and resolve the configured joint, contact, and sensor frames.
         * @throws std::invalid_argument If a required name or frame is missing or duplicated.
         */
        explicit ContactFrontend(const ContactFrontendConfig &config);
        ~ContactFrontend();
        ContactFrontend(const ContactFrontend &) = delete;
        ContactFrontend &operator=(const ContactFrontend &) = delete;

        /**
         * Compute four-corner geometry for each foot using the fixed 20-joint replay layout.
         *
         * @param joint_positions Joint positions in configured order, in radians.
         * @param joint_velocities Joint rates in configured order, in radians per second.
         * @return Corner positions, anchor velocities, and their joint Jacobians.
         * @throws std::logic_error If corner frames were not configured.
         */
        std::array<RigidFootKinematics, kPhysicalFootCount>
        ComputeRigidFootKinematics(const std::vector<double> &joint_positions,
                                   const std::vector<double> &joint_velocities);
        /** Compute each physical-foot frame origin in the IMU frame. */
        std::array<PointFootKinematics, kPhysicalFootCount>
        ComputePointFootKinematics(const std::vector<double> &joint_positions);
        /** Compute point position, velocity, and their native joint Jacobians. */
        std::array<PointFootKinematics, kPhysicalFootCount>
        ComputePointFootKinematics(const std::vector<double> &joint_positions,
                                   const std::vector<double> &joint_velocities);
        /** Compute both 6D contact anchors and their variable-size joint Jacobians. */
        std::array<ContactAnchorKinematics, kPhysicalFootCount>
        ComputeContactAnchorKinematics(const std::vector<double> &joint_positions,
                                       const std::vector<double> &joint_velocities);
        /** Return the number of configured actuated joints. */
        std::size_t GetJointCount() const;
        /** Return the fixed IMU pose expressed in the base frame. */
        const RigidTransform &GetBasePImu() const;
        /** Return the fixed camera-link pose expressed in the base frame. */
        const RigidTransform &GetBasePCameraLink() const;

      private:
        void UpdatePlacements(const Eigen::VectorXd &configuration);

        std::unique_ptr<pinocchio::Model> model_;
        std::unique_ptr<pinocchio::Data> data_;
        Eigen::VectorXd neutral_configuration_;
        std::vector<Eigen::Index> joint_q_indices_;
        std::vector<Eigen::Index> joint_v_indices_;
        std::array<pinocchio::FrameIndex, kContactCount> contact_frame_ids_{};
        std::array<pinocchio::FrameIndex, kPhysicalFootCount> contact_anchor_frame_ids_{};
        bool corner_frames_configured_{false};
        pinocchio::FrameIndex base_frame_id_{0};
        pinocchio::FrameIndex imu_frame_id_{0};
        pinocchio::FrameIndex camera_frame_id_{0};
        RigidTransform base_P_imu_;
        RigidTransform base_P_camera_link_;
    };

} // namespace biped_legged_estimator

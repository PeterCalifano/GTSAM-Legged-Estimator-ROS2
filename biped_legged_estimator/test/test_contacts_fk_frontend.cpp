// Copyright (c) 2026, DFKI HyPer-2.
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file test_contacts_fk_frontend.cpp
 * @brief Contact detection and Pinocchio FK regression tests.
 */

#include <gtest/gtest.h>

#include <Eigen/Cholesky>

#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "biped_legged_estimator/contacts_fk_frontend.hpp"

namespace biped_legged_estimator
{
    namespace
    {

        TEST(ContactDetector, FiltersAndDetectsPerPhysicalFootWithoutSecondDebounce)
        {
            ContactDetector detector(5, 10.0);
            const FootContactState touchdown = detector.Update({50.0, 0.0});
            EXPECT_TRUE(touchdown.active.at(0));
            EXPECT_TRUE(touchdown.touchdown.at(0));
            EXPECT_FALSE(touchdown.active.at(1));
            EXPECT_FALSE(touchdown.touchdown.at(1));

            const FootContactState held = detector.Update({50.0, 0.0});
            EXPECT_TRUE(held.active.at(0));
            EXPECT_FALSE(held.touchdown.at(0));
            for (int sample = 0; sample < 5; ++sample)
            {
                detector.Update({0.0, 0.0});
            }
            EXPECT_FALSE(detector.GetContactState().active.at(0));
        }

        TEST(ContactDetector, RejectsMalformedConfigurationAndSamples)
        {
            EXPECT_THROW(ContactDetector(0, 10.0), std::invalid_argument);
            EXPECT_THROW(ContactDetector(5, -1.0), std::invalid_argument);
            ContactDetector detector(5, 10.0);
            EXPECT_THROW(detector.Update({std::numeric_limits<double>::quiet_NaN(), 0.0}),
                         std::invalid_argument);

            const FootContactState before = detector.GetContactState();
            EXPECT_THROW(detector.Update({50.0, std::numeric_limits<double>::quiet_NaN()}),
                         std::invalid_argument);
            EXPECT_EQ(detector.GetContactState().active, before.active);
            EXPECT_EQ(detector.GetContactState().filtered_force_z, before.filtered_force_z);
            EXPECT_TRUE(detector.Update({50.0, 0.0}).touchdown.at(0));
        }

        TEST(ContactDetector, PreviewDoesNotMutateTheLiveDetector)
        {
            ContactDetector detector(5, 10.0);
            detector.Update({0.0, 0.0});
            const FootContactState preview = detector.Preview(
                {{{100.0, 0.0}}, {{100.0, 0.0}}, {{100.0, 0.0}}, {{100.0, 0.0}}, {{100.0, 0.0}}});
            EXPECT_TRUE(preview.active.at(0));
            EXPECT_FALSE(detector.GetContactState().active.at(0));
        }

        std::string MinimalUrdf(std::size_t extra_joint_count = 0)
        {
            std::string urdf = R"(<robot name="test_robot">
  <link name="base_link"/>
  <link name="link_imu"/>
  <joint name="joint_imu" type="fixed">
    <parent link="base_link"/><child link="link_imu"/>
    <origin xyz="0.03 -0.001 0.0225" rpy="0 0 0"/>
  </joint>
  <link name="camera_link"/>
  <joint name="joint_camera" type="fixed">
    <parent link="base_link"/><child link="camera_link"/>
    <origin xyz="0.1 0 0.2" rpy="0 0 0"/>
  </joint>
)";
            const std::array<std::string, 3> axes{"0 0 1", "0 1 0", "1 0 0"};
            for (std::size_t foot = 0; foot < kPhysicalFootCount; ++foot)
            {
                const std::string side = foot == 0 ? "l" : "r";
                std::string parent = "base_link";
                for (std::size_t local_joint = 0; local_joint < kJointCount / 2; ++local_joint)
                {
                    const std::size_t joint = foot * (kJointCount / 2) + local_joint;
                    const std::string child =
                        local_joint + 1 == kJointCount / 2
                            ? "link_" + side + "_foot"
                            : "link_" + side + "_" + std::to_string(local_joint);
                    const double lateral_offset =
                        local_joint == 0 ? (foot == 0 ? 0.12 : -0.12) : 0.0;
                    urdf += "<link name=\"" + child + "\"/>\n";
                    urdf += "<joint name=\"joint_" + std::to_string(joint) +
                            "\" type=\"revolute\"><parent link=\"" + parent + "\"/><child link=\"" +
                            child + "\"/><origin xyz=\"0.025 " + std::to_string(lateral_offset) +
                            " -0.055\" rpy=\"0 0 0\"/><axis xyz=\"" +
                            axes.at(local_joint % axes.size()) +
                            "\"/><limit lower=\"-3\" upper=\"3\" effort=\"1\" "
                            "velocity=\"1\"/></joint>\n";
                    parent = child;
                }

                const std::array<std::string, kCornersPerFoot> corner_positions{
                    "0.1 0.05 0.0", "0.1 -0.05 0.0", "-0.06 0.05 0.0", "-0.06 -0.05 0.0"};
                for (std::size_t corner = 0; corner < kCornersPerFoot; ++corner)
                {
                    const std::size_t index = foot * kCornersPerFoot + corner;
                    const std::string frame = "contact_" + std::to_string(index);
                    urdf += "<link name=\"" + frame + "\"/>\n";
                    urdf += "<joint name=\"contact_joint_" + std::to_string(index) +
                            "\" type=\"fixed\"><parent link=\"link_" + side +
                            "_foot\"/><child link=\"" + frame + "\"/><origin xyz=\"" +
                            corner_positions.at(corner) + "\" rpy=\"0 0 0\"/></joint>\n";
                }
            }
            for (std::size_t extra = 0; extra < extra_joint_count; ++extra)
            {
                const std::size_t joint = kJointCount + extra;
                const std::string link = "extra_link_" + std::to_string(extra);
                urdf += "<link name=\"" + link + "\"/>\n";
                urdf += "<joint name=\"joint_" + std::to_string(joint) +
                        "\" type=\"revolute\"><parent link=\"base_link\"/><child link=\"" + link +
                        "\"/><origin xyz=\"0 0 0.1\" rpy=\"0 0 0\"/>"
                        "<axis xyz=\"0 0 1\"/><limit lower=\"-3\" upper=\"3\" "
                        "effort=\"1\" velocity=\"1\"/></joint>\n";
            }
            urdf += "</robot>\n";
            return urdf;
        }

        class UrdfFixture : public ::testing::Test
        {
          protected:
            void SetUp() override
            {
                path_ = std::filesystem::temp_directory_path() /
                        ("biped_contacts_fk_frontend_" +
                         std::to_string(reinterpret_cast<std::uintptr_t>(this)) + ".urdf");
                std::ofstream stream(path_);
                stream << MinimalUrdf();
            }

            void TearDown() override
            {
                std::filesystem::remove(path_);
            }

            ContactFrontendConfig GetConfig() const
            {
                ContactFrontendConfig config;
                config.robot_urdf_path = path_.string();
                for (std::size_t index = 0; index < kJointCount; ++index)
                {
                    config.joint_names.push_back("joint_" + std::to_string(index));
                }
                for (std::size_t index = 0; index < kContactCount; ++index)
                {
                    config.contact_frames.push_back("contact_" + std::to_string(index));
                }
                config.contact_anchor_frames = {"link_l_foot", "link_r_foot"};
                return config;
            }

            std::filesystem::path path_;
        };

        TEST_F(UrdfFixture, ResolvesMounts)
        {
            ContactFrontend frontend(GetConfig());
            EXPECT_TRUE(frontend.GetBasePImu().translation.isApprox(
                Eigen::Vector3d(0.03, -0.001, 0.0225), 1e-12));
            EXPECT_TRUE(frontend.GetBasePCameraLink().translation.isApprox(
                Eigen::Vector3d(0.1, 0.0, 0.2), 1e-12));
        }

        TEST_F(UrdfFixture, RigidFootJacobiansMatchFiniteDifferences)
        {
            ContactFrontend frontend(GetConfig());
            std::vector<double> positions(kJointCount);
            std::vector<double> velocities(kJointCount);
            for (std::size_t joint = 0; joint < kJointCount; ++joint)
            {
                positions.at(joint) = 0.015 * static_cast<double>(joint + 1);
                velocities.at(joint) = -0.02 + 0.003 * static_cast<double>(joint);
            }

            const auto analytic = frontend.ComputeRigidFootKinematics(positions, velocities);
            constexpr double kStep = 1.0e-7;
            constexpr double kTolerance = 2.0e-6;
            const Eigen::Map<const Eigen::Matrix<double, kJointCount, 1>> joint_velocity_vector(
                velocities.data());
            for (std::size_t foot = 0; foot < kPhysicalFootCount; ++foot)
            {
                EXPECT_LT(
                    ((analytic.at(foot).anchor_velocity_rate_jacobian * joint_velocity_vector) -
                     analytic.at(foot).measured_anchor_velocity_imu)
                        .norm(),
                    kTolerance);
            }
            for (std::size_t joint = 0; joint < kJointCount; ++joint)
            {
                std::vector<double> positions_plus = positions;
                std::vector<double> positions_minus = positions;
                positions_plus.at(joint) += kStep;
                positions_minus.at(joint) -= kStep;
                const auto position_plus =
                    frontend.ComputeRigidFootKinematics(positions_plus, velocities);
                const auto position_minus =
                    frontend.ComputeRigidFootKinematics(positions_minus, velocities);

                std::vector<double> velocities_plus = velocities;
                std::vector<double> velocities_minus = velocities;
                velocities_plus.at(joint) += kStep;
                velocities_minus.at(joint) -= kStep;
                const auto velocity_plus =
                    frontend.ComputeRigidFootKinematics(positions, velocities_plus);
                const auto velocity_minus =
                    frontend.ComputeRigidFootKinematics(positions, velocities_minus);

                for (std::size_t foot = 0; foot < kPhysicalFootCount; ++foot)
                {
                    const Eigen::Vector3d anchor_position_numeric =
                        (position_plus.at(foot).measured_anchor_position_imu -
                         position_minus.at(foot).measured_anchor_position_imu) /
                        (2.0 * kStep);
                    // Compare the direct FK tangent in the unperturbed foot frame.
                    const Eigen::Quaterniond foot_R_imu =
                        analytic.at(foot).measured_imu_P_foot.rotation.conjugate();
                    const Eigen::AngleAxisd rotation_delta(
                        position_minus.at(foot).measured_imu_P_foot.rotation.conjugate() *
                        position_plus.at(foot).measured_imu_P_foot.rotation);
                    const Eigen::Vector3d attitude_numeric =
                        rotation_delta.axis() * rotation_delta.angle() / (2.0 * kStep);
                    EXPECT_LT((analytic.at(foot).body_pose_jacobian.topRows<3>().col(joint) -
                               attitude_numeric)
                                  .norm(),
                              kTolerance);
                    EXPECT_LT((analytic.at(foot).body_pose_jacobian.bottomRows<3>().col(joint) -
                               foot_R_imu * anchor_position_numeric)
                                  .norm(),
                              kTolerance);
                    const Eigen::Vector3d anchor_velocity_position_numeric =
                        (position_plus.at(foot).measured_anchor_velocity_imu -
                         position_minus.at(foot).measured_anchor_velocity_imu) /
                        (2.0 * kStep);
                    const Eigen::Vector3d anchor_velocity_position_from_rate_numeric =
                        ((position_plus.at(foot).anchor_velocity_rate_jacobian -
                          position_minus.at(foot).anchor_velocity_rate_jacobian) *
                         joint_velocity_vector) /
                        (2.0 * kStep);
                    const Eigen::Vector3d anchor_velocity_rate_numeric =
                        (velocity_plus.at(foot).measured_anchor_velocity_imu -
                         velocity_minus.at(foot).measured_anchor_velocity_imu) /
                        (2.0 * kStep);

                    EXPECT_LT((analytic.at(foot).anchor_position_jacobian.col(joint) -
                               anchor_position_numeric)
                                  .norm(),
                              kTolerance);
                    EXPECT_LT((analytic.at(foot).anchor_velocity_position_jacobian.col(joint) -
                               anchor_velocity_position_numeric)
                                  .norm(),
                              kTolerance)
                        << "foot=" << foot << " joint=" << joint << " analytic="
                        << analytic.at(foot)
                               .anchor_velocity_position_jacobian.col(joint)
                               .transpose()
                        << " numeric=" << anchor_velocity_position_numeric.transpose();
                    EXPECT_LT((anchor_velocity_position_from_rate_numeric -
                               anchor_velocity_position_numeric)
                                  .norm(),
                              kTolerance);
                    EXPECT_LT((analytic.at(foot).anchor_velocity_rate_jacobian.col(joint) -
                               anchor_velocity_rate_numeric)
                                  .norm(),
                              kTolerance);
                    for (std::size_t corner = 0; corner < kCornersPerFoot; ++corner)
                    {
                        const Eigen::Vector3d corner_numeric =
                            (position_plus.at(foot).measured_corners_imu.at(corner) -
                             position_minus.at(foot).measured_corners_imu.at(corner)) /
                            (2.0 * kStep);
                        EXPECT_LT((analytic.at(foot).corner_position_jacobian.block<3, 1>(
                                       3 * static_cast<Eigen::Index>(corner),
                                       static_cast<Eigen::Index>(joint)) -
                                   corner_numeric)
                                      .norm(),
                                  kTolerance);
                    }
                }
            }
        }

        TEST_F(UrdfFixture, PointContactUsesPhysicalFootOrigin)
        {
            ContactFrontend frontend(GetConfig());
            std::vector<double> positions(kJointCount);
            for (std::size_t joint = 0; joint < kJointCount; ++joint)
            {
                positions.at(joint) = 0.01 * static_cast<double>(joint + 1);
            }
            const auto points = frontend.ComputePointFootKinematics(positions);
            const auto rigid = frontend.ComputeRigidFootKinematics(
                positions, std::vector<double>(kJointCount, 0.0));
            constexpr double kStep = 1.0e-7;
            constexpr double kTolerance = 2.0e-6;
            for (std::size_t foot = 0; foot < kPhysicalFootCount; ++foot)
            {
                EXPECT_TRUE(rigid.at(foot).measured_anchor_position_imu.isApprox(
                    points.at(foot).measured_point_imu, 1.0e-12));
                EXPECT_TRUE(rigid.at(foot).anchor_position_jacobian.isApprox(
                    points.at(foot).point_position_jacobian, 1.0e-12));
                Eigen::Vector3d corner_average = Eigen::Vector3d::Zero();
                for (const Eigen::Vector3d &corner : rigid.at(foot).measured_corners_imu)
                {
                    corner_average += corner;
                }
                corner_average /= static_cast<double>(kCornersPerFoot);
                EXPECT_GT((points.at(foot).measured_point_imu - corner_average).norm(), 1.0e-3);
            }

            for (std::size_t joint = 0; joint < kJointCount; ++joint)
            {
                std::vector<double> plus = positions;
                std::vector<double> minus = positions;
                plus.at(joint) += kStep;
                minus.at(joint) -= kStep;
                const auto point_plus = frontend.ComputePointFootKinematics(plus);
                const auto point_minus = frontend.ComputePointFootKinematics(minus);
                for (std::size_t foot = 0; foot < kPhysicalFootCount; ++foot)
                {
                    const Eigen::Vector3d numeric = (point_plus.at(foot).measured_point_imu -
                                                     point_minus.at(foot).measured_point_imu) /
                                                    (2.0 * kStep);
                    EXPECT_LT((points.at(foot).point_position_jacobian.col(joint) - numeric).norm(),
                              kTolerance);
                }
            }
        }

        TEST_F(UrdfFixture, PointFootOriginVelocityJacobiansMatchFiniteDifferences)
        {
            ContactFrontend frontend(GetConfig());
            std::vector<double> positions(kJointCount);
            std::vector<double> velocities(kJointCount);
            for (std::size_t joint = 0; joint < kJointCount; ++joint)
            {
                positions.at(joint) = 0.01 * static_cast<double>(joint + 1);
                velocities.at(joint) = -0.02 + 0.003 * static_cast<double>(joint);
            }
            const auto analytic = frontend.ComputePointFootKinematics(positions, velocities);
            const auto rigid = frontend.ComputeRigidFootKinematics(positions, velocities);
            const Eigen::Map<const Eigen::Matrix<double, kJointCount, 1>> joint_velocity_vector(
                velocities.data());
            constexpr double kStep = 1.0e-7;
            constexpr double kTolerance = 2.0e-6;
            for (std::size_t foot = 0; foot < kPhysicalFootCount; ++foot)
            {
                EXPECT_TRUE(rigid.at(foot).measured_anchor_velocity_imu.isApprox(
                    analytic.at(foot).measured_point_velocity_imu, 1.0e-12));
                EXPECT_TRUE(rigid.at(foot).anchor_velocity_position_jacobian.isApprox(
                    analytic.at(foot).point_velocity_position_jacobian, 1.0e-12));
                EXPECT_TRUE(rigid.at(foot).anchor_velocity_rate_jacobian.isApprox(
                    analytic.at(foot).point_velocity_rate_jacobian, 1.0e-12));
                EXPECT_LT((analytic.at(foot).point_velocity_rate_jacobian * joint_velocity_vector -
                           analytic.at(foot).measured_point_velocity_imu)
                              .norm(),
                          kTolerance);
            }

            for (std::size_t joint = 0; joint < kJointCount; ++joint)
            {
                std::vector<double> positions_plus = positions;
                std::vector<double> positions_minus = positions;
                positions_plus.at(joint) += kStep;
                positions_minus.at(joint) -= kStep;
                const auto position_plus =
                    frontend.ComputePointFootKinematics(positions_plus, velocities);
                const auto position_minus =
                    frontend.ComputePointFootKinematics(positions_minus, velocities);

                std::vector<double> velocities_plus = velocities;
                std::vector<double> velocities_minus = velocities;
                velocities_plus.at(joint) += kStep;
                velocities_minus.at(joint) -= kStep;
                const auto velocity_plus =
                    frontend.ComputePointFootKinematics(positions, velocities_plus);
                const auto velocity_minus =
                    frontend.ComputePointFootKinematics(positions, velocities_minus);

                for (std::size_t foot = 0; foot < kPhysicalFootCount; ++foot)
                {
                    const Eigen::Vector3d velocity_position_numeric =
                        (position_plus.at(foot).measured_point_velocity_imu -
                         position_minus.at(foot).measured_point_velocity_imu) /
                        (2.0 * kStep);
                    const Eigen::Vector3d velocity_rate_numeric =
                        (velocity_plus.at(foot).measured_point_velocity_imu -
                         velocity_minus.at(foot).measured_point_velocity_imu) /
                        (2.0 * kStep);
                    EXPECT_LT((analytic.at(foot).point_velocity_position_jacobian.col(joint) -
                               velocity_position_numeric)
                                  .norm(),
                              kTolerance);
                    EXPECT_LT((analytic.at(foot).point_velocity_rate_jacobian.col(joint) -
                               velocity_rate_numeric)
                                  .norm(),
                              kTolerance);
                }
            }
        }

        Eigen::Vector3d RotationLog(const Eigen::Matrix3d &rotation)
        {
            const Eigen::AngleAxisd angle_axis(rotation);
            if (std::abs(angle_axis.angle()) < 1.0e-14)
            {
                return Eigen::Vector3d::Zero();
            }
            return angle_axis.axis() * angle_axis.angle();
        }

        Eigen::Matrix<double, 6, 1> RightLocalDifference(const RigidTransform &reference,
                                                         const RigidTransform &value)
        {
            Eigen::Matrix<double, 6, 1> result;
            const Eigen::Matrix3d reference_rotation =
                reference.rotation.normalized().toRotationMatrix();
            result.head<3>() = RotationLog(reference_rotation.transpose() *
                                           value.rotation.normalized().toRotationMatrix());
            result.tail<3>() =
                reference_rotation.transpose() * (value.translation - reference.translation);
            return result;
        }

        TEST_F(UrdfFixture, ContactAnchorBodyJacobiansMatchCentralDifferences)
        {
            ContactFrontend frontend(GetConfig());
            std::vector<double> positions(kJointCount);
            const std::vector<double> velocities(kJointCount, 0.0);
            for (std::size_t joint = 0; joint < kJointCount; ++joint)
            {
                positions.at(joint) = 0.012 * static_cast<double>(joint + 1);
            }
            const auto analytic = frontend.ComputeContactAnchorKinematics(positions, velocities);
            constexpr double kStep = 1.0e-7;
            constexpr double kTolerance = 3.0e-6;
            for (std::size_t joint = 0; joint < kJointCount; ++joint)
            {
                std::vector<double> plus = positions;
                std::vector<double> minus = positions;
                plus.at(joint) += kStep;
                minus.at(joint) -= kStep;
                const auto plus_kinematics =
                    frontend.ComputeContactAnchorKinematics(plus, velocities);
                const auto minus_kinematics =
                    frontend.ComputeContactAnchorKinematics(minus, velocities);
                for (std::size_t foot = 0; foot < kPhysicalFootCount; ++foot)
                {
                    const auto plus_delta =
                        RightLocalDifference(analytic.at(foot).measured_imu_P_anchor,
                                             plus_kinematics.at(foot).measured_imu_P_anchor);
                    const auto minus_delta =
                        RightLocalDifference(analytic.at(foot).measured_imu_P_anchor,
                                             minus_kinematics.at(foot).measured_imu_P_anchor);
                    const Eigen::Matrix<double, 6, 1> numeric =
                        (plus_delta - minus_delta) / (2.0 * kStep);
                    EXPECT_LT((analytic.at(foot).body_pose_jacobian.col(joint) - numeric).norm(),
                              kTolerance)
                        << "foot=" << foot << " joint=" << joint << " analytic="
                        << analytic.at(foot).body_pose_jacobian.col(joint).transpose()
                        << " numeric=" << numeric.transpose();
                }
            }
        }

        TEST_F(UrdfFixture, SharedEncoderCovarianceMatchesMonteCarloPropagation)
        {
            ContactFrontend frontend(GetConfig());
            std::vector<double> positions(kJointCount);
            const std::vector<double> velocities(kJointCount, 0.0);
            for (std::size_t joint = 0; joint < kJointCount; ++joint)
            {
                positions.at(joint) = 0.012 * static_cast<double>(joint + 1);
            }
            const auto nominal = frontend.ComputeContactAnchorKinematics(positions, velocities);
            constexpr double kJointSigma = 1.0e-4;
            const Eigen::MatrixXd joint_covariance =
                Eigen::MatrixXd::Identity(kJointCount, kJointCount) * (kJointSigma * kJointSigma);
            const Eigen::Matrix<double, 6, 6> analytic_fk =
                nominal.at(0).body_pose_jacobian * joint_covariance *
                nominal.at(0).body_pose_jacobian.transpose();

            constexpr std::size_t kSamples = 8000;
            std::mt19937 generator(23051990U);
            std::normal_distribution<double> standard_normal;
            Eigen::Matrix<double, 6, 1> fk_sum = Eigen::Matrix<double, 6, 1>::Zero();
            Eigen::Matrix<double, 6, 6> fk_second = Eigen::Matrix<double, 6, 6>::Zero();
            for (std::size_t sample = 0; sample < kSamples; ++sample)
            {
                std::vector<double> perturbed = positions;
                for (double &position : perturbed)
                {
                    position += kJointSigma * standard_normal(generator);
                }
                const auto sample_kinematics =
                    frontend.ComputeContactAnchorKinematics(perturbed, velocities);
                const Eigen::Matrix<double, 6, 1> fk_error =
                    RightLocalDifference(nominal.at(0).measured_imu_P_anchor,
                                         sample_kinematics.at(0).measured_imu_P_anchor);
                fk_sum += fk_error;
                fk_second.noalias() += fk_error * fk_error.transpose();
            }

            const double sample_count = static_cast<double>(kSamples);
            const Eigen::Matrix<double, 6, 1> fk_mean = fk_sum / sample_count;
            const Eigen::Matrix<double, 6, 6> empirical_fk =
                (fk_second - sample_count * fk_mean * fk_mean.transpose()) /
                static_cast<double>(kSamples - 1);

            EXPECT_LT((empirical_fk - analytic_fk).norm() / analytic_fk.norm(), 0.08);
        }

        TEST_F(UrdfFixture, SupportsG1SizedJointVectorsWithoutChangingFootRank)
        {
            constexpr std::size_t kG1JointCount = 29;
            {
                std::ofstream stream(path_);
                stream << MinimalUrdf(kG1JointCount - kJointCount);
            }
            ContactFrontendConfig config = GetConfig();
            for (std::size_t joint = kJointCount; joint < kG1JointCount; ++joint)
            {
                config.joint_names.push_back("joint_" + std::to_string(joint));
            }

            ContactFrontend frontend(config);
            const std::vector<double> positions(kG1JointCount, 0.01);
            const std::vector<double> velocities(kG1JointCount, -0.02);
            const auto kinematics = frontend.ComputeContactAnchorKinematics(positions, velocities);
            ASSERT_EQ(frontend.GetJointCount(), kG1JointCount);
            for (const ContactAnchorKinematics &anchor : kinematics)
            {
                ASSERT_EQ(anchor.body_pose_jacobian.rows(), 6);
                ASSERT_EQ(anchor.body_pose_jacobian.cols(), kG1JointCount);
                EXPECT_TRUE(anchor.body_pose_jacobian.rightCols(kG1JointCount - kJointCount)
                                .isZero(1.0e-12));
                const Eigen::Matrix<double, 6, 6> covariance =
                    anchor.body_pose_jacobian * anchor.body_pose_jacobian.transpose();
                const Eigen::LLT<Eigen::Matrix<double, 6, 6>> decomposition(covariance);
                EXPECT_EQ(decomposition.info(), Eigen::Success);
            }
        }

        TEST_F(UrdfFixture, RejectsDuplicateNamesAndMalformedJointVectors)
        {
            ContactFrontendConfig duplicate = GetConfig();
            duplicate.joint_names.at(1) = duplicate.joint_names.at(0);
            EXPECT_THROW((void)ContactFrontend(duplicate), std::invalid_argument);

            ContactFrontend frontend(GetConfig());
            EXPECT_THROW(
                frontend.ComputeRigidFootKinematics(std::vector<double>(kJointCount - 1, 0.0),
                                                    std::vector<double>(kJointCount, 0.0)),
                std::invalid_argument);
            EXPECT_THROW(
                frontend.ComputePointFootKinematics(std::vector<double>(kJointCount, 0.0),
                                                    std::vector<double>(kJointCount - 1, 0.0)),
                std::invalid_argument);
        }

        TEST_F(UrdfFixture, RejectsCornerKinematicsWithoutCornerFrames)
        {
            ContactFrontendConfig config = GetConfig();
            config.contact_frames.clear();
            ContactFrontend frontend(config);
            EXPECT_THROW(frontend.ComputeRigidFootKinematics(std::vector<double>(kJointCount, 0.0),
                                                             std::vector<double>(kJointCount, 0.0)),
                         std::logic_error);
        }

    } // namespace
} // namespace biped_legged_estimator

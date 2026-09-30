// Copyright (c) 2026, DFKI HyPer-2.
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file test_estimator_core.cpp
 * @brief Numerical contracts for estimator state and covariance conversion.
 */

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <limits>
#include <stdexcept>

#include "biped_legged_estimator/estimator_core.hpp"

namespace biped_legged_estimator
{
    namespace
    {

        Eigen::Matrix3d Skew(const Eigen::Vector3d &vector)
        {
            Eigen::Matrix3d result;
            result << 0.0, -vector.z(), vector.y(), vector.z(), 0.0, -vector.x(), -vector.y(),
                vector.x(), 0.0;
            return result;
        }

        Eigen::Quaterniond QuaternionFromRotationVector(const Eigen::Vector3d &rotation_vector)
        {
            const double angle = rotation_vector.norm();
            if (angle < 1.0e-16)
            {
                return Eigen::Quaterniond::Identity();
            }
            return Eigen::Quaterniond(Eigen::AngleAxisd(angle, rotation_vector / angle));
        }

        Eigen::Vector3d RotationVectorFromQuaternion(const Eigen::Quaterniond &quaternion)
        {
            const Eigen::AngleAxisd angle_axis(quaternion.normalized());
            return angle_axis.angle() * angle_axis.axis();
        }

        EstimatorState PerturbNavigationState(const EstimatorState &state,
                                              const Eigen::Matrix<double, 15, 1> &perturbation)
        {
            EstimatorState perturbed = state;
            const Eigen::Matrix3d world_R_imu = state.world_R_imu.normalized().toRotationMatrix();
            perturbed.world_R_imu =
                (state.world_R_imu * QuaternionFromRotationVector(perturbation.head<3>()))
                    .normalized();
            perturbed.world_p_imu += world_R_imu * perturbation.segment<3>(3);
            perturbed.world_v_imu += world_R_imu * perturbation.segment<3>(6);
            perturbed.accelerometer_bias += perturbation.segment<3>(9);
            perturbed.gyroscope_bias += perturbation.tail<3>();
            return perturbed;
        }

        Eigen::Matrix<double, 12, 1> BaseOutputDifference(const BaseOutputState &reference,
                                                          const BaseOutputState &value)
        {
            Eigen::Matrix<double, 12, 1> difference;
            difference.segment<3>(0) = value.world_p_base - reference.world_p_base;
            difference.segment<3>(3) = RotationVectorFromQuaternion(
                reference.world_R_base.conjugate() * value.world_R_base);
            difference.segment<3>(6) = value.world_v_base - reference.world_v_base;
            difference.segment<3>(9) =
                value.world_angular_velocity - reference.world_angular_velocity;
            return difference;
        }

        TEST(TimestampAssociation, UsesAnInclusiveIntegerNanosecondTolerance)
        {
            constexpr std::int64_t kCanonicalTimestamp = 1'000'000'000;
            constexpr std::int64_t kTolerance = 10'000;

            EXPECT_TRUE(TimestampsWithinTolerance(kCanonicalTimestamp,
                                                  kCanonicalTimestamp - kTolerance, kTolerance));
            EXPECT_TRUE(TimestampsWithinTolerance(kCanonicalTimestamp,
                                                  kCanonicalTimestamp + kTolerance, kTolerance));
            EXPECT_FALSE(TimestampsWithinTolerance(
                kCanonicalTimestamp, kCanonicalTimestamp - kTolerance - 1, kTolerance));
            EXPECT_FALSE(TimestampsWithinTolerance(
                kCanonicalTimestamp, kCanonicalTimestamp + kTolerance + 1, kTolerance));
            EXPECT_FALSE(TimestampsWithinTolerance(kCanonicalTimestamp, kCanonicalTimestamp, -1));
        }

        TEST(ContactOnlySchedule, ConvertsRateOnceToExactNanoseconds)
        {
            EXPECT_EQ(ContactOnlyKeyframePeriodNanoseconds(5.0), 200'000'000);
            EXPECT_EQ(ContactOnlyKeyframePeriodNanoseconds(30.0), 33'333'333);
            EXPECT_THROW(ContactOnlyKeyframePeriodNanoseconds(0.0), std::invalid_argument);
            EXPECT_THROW(
                ContactOnlyKeyframePeriodNanoseconds(std::numeric_limits<double>::infinity()),
                std::invalid_argument);
            EXPECT_THROW(ContactOnlyKeyframePeriodNanoseconds(2.1e9), std::invalid_argument);
            EXPECT_THROW(ContactOnlyKeyframePeriodNanoseconds(1.0e9 / std::ldexp(1.0, 63)),
                         std::invalid_argument);
        }

        TEST(VisualKeyframeSchedule, ConvertsRateOnceToExactNanoseconds)
        {
            EXPECT_EQ(VisualKeyframePeriodNanoseconds(5.0), 200'000'000);
            EXPECT_THROW(VisualKeyframePeriodNanoseconds(0.0), std::invalid_argument);
            EXPECT_THROW(VisualKeyframePeriodNanoseconds(2.1e9), std::invalid_argument);
        }

        TEST(KeyframeSchedule, AdmitsOnceAndCountsSkippedIntegralPeriods)
        {
            constexpr std::int64_t kPeriod = 200'000'000;
            const KeyframeScheduleAdvance on_time =
                AdvanceKeyframeSchedule(1'200'000'000, 1'200'000'000, kPeriod);
            EXPECT_EQ(on_time.next_boundary_nanoseconds, 1'400'000'000);
            EXPECT_EQ(on_time.scheduled_boundaries, 1U);
            EXPECT_EQ(on_time.skipped_periods, 0U);

            const KeyframeScheduleAdvance delayed =
                AdvanceKeyframeSchedule(on_time.next_boundary_nanoseconds, 1'850'000'000, kPeriod);
            EXPECT_EQ(delayed.next_boundary_nanoseconds, 2'000'000'000);
            EXPECT_EQ(delayed.scheduled_boundaries, 3U);
            EXPECT_EQ(delayed.skipped_periods, 2U);
            EXPECT_THROW(AdvanceKeyframeSchedule(2'000'000'000, 1'999'999'999, kPeriod),
                         std::invalid_argument);
        }

        TEST(ContactCovariance, IncludesCompleteJointPositionVelocityDerivative)
        {
            RigidFootKinematics kinematics;
            kinematics.foot_index = 0;
            kinematics.measured_anchor_position_imu = {0.1, -0.04, -0.6};
            kinematics.anchor_position_jacobian.setRandom();
            kinematics.anchor_velocity_position_jacobian.setRandom();
            kinematics.anchor_velocity_rate_jacobian.setRandom();
            kinematics.corner_position_jacobian.setRandom();
            for (std::size_t corner = 0; corner < kCornersPerFoot; ++corner)
            {
                kinematics.foot_corner_offsets.at(corner) =
                    Eigen::Vector3d(0.02 * static_cast<double>(corner), 0.03, -0.01);
                kinematics.measured_corners_imu.at(corner) =
                    kinematics.measured_anchor_position_imu +
                    kinematics.foot_corner_offsets.at(corner);
            }

            const Eigen::Vector3d angular_velocity(0.4, -0.3, 0.2);
            const Eigen::Vector3d gyroscope_bias(0.03, -0.02, 0.01);
            constexpr double kJointPositionSigma = 1.0e-3;
            constexpr double kJointRateSigma = 1.0e-2;
            constexpr double kGyroSampleSigma = 5.0e-3;
            constexpr double kPositionFloor = 1.0e-3;
            constexpr double kVelocityFloor = 1.0e-1;
            const RigidFootMeasurement measurement = BuildRigidFootMeasurement(
                kinematics, angular_velocity, gyroscope_bias, kJointPositionSigma, kJointRateSigma,
                kGyroSampleSigma, kPositionFloor, kVelocityFloor);

            const FootVelocityJacobian total_velocity_position_jacobian =
                kinematics.anchor_velocity_position_jacobian +
                Skew(angular_velocity - gyroscope_bias) * kinematics.anchor_position_jacobian;
            const Eigen::Matrix<double, kJointCount, kJointCount> position_covariance =
                Eigen::Matrix<double, kJointCount, kJointCount>::Identity() *
                (kJointPositionSigma * kJointPositionSigma);
            // Derive the expectation from the residual convention rather than from the
            // production expression, so this pins the sign instead of confirming whatever the
            // implementation happens to do. The corner rows are prediction - measurement, so a
            // joint-position error dq moves them by -J_corner*dq. The no-slip rows *add* the
            // measured anchor velocity, so the same dq moves them by +J_velocity*dq. One shared
            // dq through both therefore gives a negative cross-covariance; the diagonal blocks
            // are unaffected because their two sign flips cancel.
            const Eigen::Matrix<double, 12, kJointCount> position_sensitivity =
                -kinematics.corner_position_jacobian;
            const Eigen::Matrix<double, 3, kJointCount> velocity_sensitivity =
                total_velocity_position_jacobian;
            const Eigen::Matrix<double, 12, 3> expected_cross_covariance =
                position_sensitivity * position_covariance * velocity_sensitivity.transpose();

            EXPECT_TRUE((measurement.covariance.topRightCorner<12, 3>().isApprox(
                expected_cross_covariance, 1.0e-14)));
            EXPECT_TRUE(
                measurement.covariance.isApprox(measurement.covariance.transpose(), 1.0e-14));
        }

        TEST(ContactCovariance, CorrelatesCornersThroughSharedEncoderNoise)
        {
            RigidFootKinematics kinematics;
            kinematics.foot_index = 0;
            kinematics.measured_anchor_position_imu = {0.1, 0.0, -0.6};
            kinematics.corner_position_jacobian.setZero();
            kinematics.corner_position_jacobian.block<3, 1>(0, 0) << 1.0, 2.0, 3.0;
            kinematics.corner_position_jacobian.block<3, 1>(3, 0) << -2.0, 1.0, 0.5;
            for (std::size_t corner = 0; corner < kCornersPerFoot; ++corner)
            {
                kinematics.foot_corner_offsets.at(corner).setZero();
                kinematics.measured_corners_imu.at(corner).setZero();
            }

            const RigidFootMeasurement measurement = BuildRigidFootMeasurement(
                kinematics, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 1.0e-3, 1.0e-2,
                5.0e-3, 1.0e-3, 1.0e-1);

            const Eigen::Matrix3d shared_corner_covariance =
                measurement.covariance.block<3, 3>(0, 3);
            EXPECT_FALSE(shared_corner_covariance.isZero(1.0e-15));
            EXPECT_TRUE(shared_corner_covariance.isApprox(
                kinematics.corner_position_jacobian.block<3, 1>(0, 0) * 1.0e-6 *
                    kinematics.corner_position_jacobian.block<3, 1>(3, 0).transpose(),
                1.0e-15));
        }

        TEST(ContactCovariance, AcceptsAnisotropicCornerBaselineWithoutDroppingVelocityCrossTerms)
        {
            RigidFootKinematics kinematics;
            kinematics.foot_index = 0;
            kinematics.measured_anchor_position_imu = {0.02, 0.0, -0.6};
            kinematics.anchor_position_jacobian.setRandom();
            kinematics.anchor_velocity_position_jacobian.setRandom();
            kinematics.anchor_velocity_rate_jacobian.setRandom();
            kinematics.corner_position_jacobian.setRandom();
            for (std::size_t corner = 0; corner < kCornersPerFoot; ++corner)
            {
                kinematics.foot_corner_offsets.at(corner).setZero();
                kinematics.measured_corners_imu.at(corner).setZero();
            }
            const Eigen::Matrix3d baseline =
                Eigen::Vector3d(0.03 * 0.03, 0.03 * 0.03, 0.02 * 0.02).asDiagonal();

            const RigidFootMeasurement measurement = BuildRigidFootMeasurement(
                kinematics, Eigen::Vector3d(0.2, -0.1, 0.3), Eigen::Vector3d(0.01, 0.02, -0.01),
                1.0e-3, 1.0e-2, 5.0e-3, baseline, 1.0e-1);

            Eigen::Matrix<double, 12, 12> expected_position =
                1.0e-6 * kinematics.corner_position_jacobian *
                kinematics.corner_position_jacobian.transpose();
            for (std::size_t corner = 0; corner < kCornersPerFoot; ++corner)
            {
                expected_position.block<3, 3>(3 * static_cast<Eigen::Index>(corner),
                                              3 * static_cast<Eigen::Index>(corner)) += baseline;
            }
            EXPECT_TRUE((measurement.covariance.topLeftCorner<12, 12>().isApprox(expected_position,
                                                                                 1.0e-14)));
            EXPECT_FALSE((measurement.covariance.topRightCorner<12, 3>().isZero(1.0e-15)));
            EXPECT_EQ(Eigen::LLT<ContactCovariance>(measurement.covariance).info(), Eigen::Success);
        }

        TEST(ContactCovariance, RelativeFootPoseUsesDirectFkAndSharedVelocityNoise)
        {
            RigidFootKinematics kinematics;
            kinematics.measured_anchor_position_imu = {0.1, -0.04, -0.6};
            kinematics.measured_imu_P_foot.rotation = Eigen::Quaterniond(
                Eigen::AngleAxisd(0.3, Eigen::Vector3d(0.2, -0.5, 0.84).normalized()));
            kinematics.measured_imu_P_foot.translation = kinematics.measured_anchor_position_imu;
            kinematics.body_pose_jacobian.setRandom();
            kinematics.anchor_position_jacobian.setRandom();
            kinematics.anchor_velocity_position_jacobian.setRandom();
            kinematics.anchor_velocity_rate_jacobian.setRandom();
            for (std::size_t corner = 0; corner < kCornersPerFoot; ++corner)
            {
                kinematics.foot_corner_offsets.at(corner).setZero();
                kinematics.measured_corners_imu.at(corner).setZero();
            }

            const Eigen::Matrix3d baseline = Eigen::Vector3d(0.0009, 0.0009, 0.0004).asDiagonal();
            const Eigen::Vector3d omega(0.2, -0.1, 0.3);
            const auto build = [&](double floor)
            {
                return BuildRigidFootMeasurement(kinematics, omega, Eigen::Vector3d::Zero(), 0.001,
                                                 0.01, 0.005, baseline, 0.1,
                                                 ContactPositionGeometry::RelativeFootPose, floor);
            };
            const RigidFootMeasurement pose = build(0.0);
            kinematics.corner_position_jacobian.setConstant(
                std::numeric_limits<double>::quiet_NaN());
            EXPECT_TRUE(build(0.0).covariance.isApprox(pose.covariance, 1.0e-14));
            const Eigen::Matrix3d rotation =
                kinematics.measured_imu_P_foot.rotation.toRotationMatrix();
            Eigen::Matrix<double, 6, 6> expected =
                1.0e-6 * kinematics.body_pose_jacobian * kinematics.body_pose_jacobian.transpose();
            expected.bottomRightCorner<3, 3>() += rotation.transpose() * baseline * rotation;
            EXPECT_TRUE((pose.covariance.topLeftCorner<6, 6>().isApprox(expected, 1.0e-12)));
            const Eigen::Matrix<double, 6, 3> expected_cross =
                -1.0e-6 * kinematics.body_pose_jacobian *
                (kinematics.anchor_velocity_position_jacobian +
                 Skew(omega) * kinematics.anchor_position_jacobian)
                    .transpose();
            EXPECT_TRUE((pose.covariance.block<6, 3>(0, 6).isApprox(expected_cross, 1.0e-12)));

            // The optional floor affects only attitude variance, not shared encoder noise.
            ContactCovariance increment = ContactCovariance::Zero();
            increment.topLeftCorner<3, 3>().diagonal().setConstant(0.0004);
            EXPECT_TRUE((build(0.02).covariance - pose.covariance).isApprox(increment, 1.0e-12));
            EXPECT_THROW(build(-0.01), std::invalid_argument);
            EXPECT_THROW(build(std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
            kinematics.body_pose_jacobian.setZero();
            EXPECT_THROW(build(0.0), std::runtime_error);
            EXPECT_NO_THROW(build(0.02));
        }

        TEST(ContactCovariance, FootOriginPointUsesOnlyObservablePositionRows)
        {
            RigidFootKinematics kinematics;
            kinematics.foot_index = 0;
            kinematics.measured_anchor_position_imu = {0.1, -0.02, -0.6};
            kinematics.anchor_position_jacobian.setRandom();
            kinematics.anchor_velocity_position_jacobian.setRandom();
            kinematics.anchor_velocity_rate_jacobian.setRandom();
            kinematics.corner_position_jacobian.setRandom();
            for (std::size_t corner = 0; corner < kCornersPerFoot; ++corner)
            {
                kinematics.foot_corner_offsets.at(corner).setZero();
                kinematics.measured_corners_imu.at(corner).setZero();
            }

            constexpr double kJointPositionSigma = 1.0e-3;
            constexpr double kPositionFloor = 2.0e-3;
            const RigidFootMeasurement measurement = BuildRigidFootMeasurement(
                kinematics, Eigen::Vector3d(0.2, -0.1, 0.3), Eigen::Vector3d(0.01, 0.02, -0.01),
                kJointPositionSigma, 1.0e-2, 5.0e-3, kPositionFloor, 1.0e-1,
                ContactPositionGeometry::FootOriginPoint);

            const Eigen::Matrix<double, kJointCount, kJointCount> joint_covariance =
                Eigen::Matrix<double, kJointCount, kJointCount>::Identity() *
                (kJointPositionSigma * kJointPositionSigma);
            const Eigen::Matrix3d expected_position =
                kinematics.anchor_position_jacobian * joint_covariance *
                    kinematics.anchor_position_jacobian.transpose() +
                Eigen::Matrix3d::Identity() * (kPositionFloor * kPositionFloor);
            const Eigen::Matrix3d actual_position = measurement.covariance.topLeftCorner<3, 3>();
            const Eigen::Matrix<double, 9, 9> unused_rows =
                measurement.covariance.bottomRightCorner<9, 9>();
            EXPECT_TRUE(actual_position.isApprox(expected_position, 1.0e-14));
            EXPECT_TRUE(unused_rows.isZero(1.0e-14));
        }

        TEST(NoiseConventions, ConvertsContinuousDensitiesWithoutRateAssumptions)
        {
            constexpr double kGyroscopeDensity = 4.120916289e-5;
            constexpr double kSampleInterval = 1.0e-3;
            EXPECT_DOUBLE_EQ(WhiteNoiseDensityCovariance(kGyroscopeDensity),
                             kGyroscopeDensity * kGyroscopeDensity);
            EXPECT_DOUBLE_EQ(WhiteNoiseDensityToSampleSigma(kGyroscopeDensity, kSampleInterval),
                             kGyroscopeDensity / std::sqrt(kSampleInterval));
            EXPECT_THROW(WhiteNoiseDensityToSampleSigma(kGyroscopeDensity, 0.0),
                         std::invalid_argument);
        }

        TEST(NoiseConventions, MatchesOneSecondFogmWithRandomWalkDensity)
        {
            constexpr double kGyroscopeStationarySigma = 4.834562028e-6;
            constexpr double kAccelerometerStationarySigma = 1.172875340e-4;
            EXPECT_NEAR(FirstOrderGaussMarkovToRandomWalkDensity(kGyroscopeStationarySigma, 1.0),
                        6.837e-6, 1.0e-9);
            EXPECT_NEAR(
                FirstOrderGaussMarkovToRandomWalkDensity(kAccelerometerStationarySigma, 1.0),
                1.659e-4, 5.0e-8);
        }

        TEST(ImuToBaseConversion, SelectsSimulationGravityConvention)
        {
            EXPECT_TRUE(EffectiveGravity(false, 9.81).isZero(0.0));
            EXPECT_TRUE(
                EffectiveGravity(true, 9.81).isApprox(Eigen::Vector3d(0.0, 0.0, -9.81), 1.0e-15));
            EXPECT_THROW(EffectiveGravity(false, 0.0), std::invalid_argument);
            EXPECT_THROW(EffectiveGravity(true, std::numeric_limits<double>::quiet_NaN()),
                         std::invalid_argument);
        }

        TEST(ImuToBaseConversion, ConvertsImuStateToBaseWithLeverArmAndBiasCorrection)
        {
            EstimatorState state;
            state.world_p_imu = {2.0, 0.0, 0.0};
            state.world_v_imu = {0.0, 2.0, 0.0};
            state.gyroscope_bias = {0.0, 0.0, 1.0};
            RigidTransform base_P_imu;
            base_P_imu.translation = {1.0, 0.0, 0.0};

            const BaseOutputState output =
                ConvertImuStateToBase(state, base_P_imu, {0.0, 0.0, 3.0});
            EXPECT_TRUE(output.world_R_base.isApprox(Eigen::Quaterniond::Identity(), 1.0e-15));
            EXPECT_TRUE(output.world_p_base.isApprox(Eigen::Vector3d(1.0, 0.0, 0.0), 1.0e-15));
            EXPECT_TRUE(
                output.world_angular_velocity.isApprox(Eigen::Vector3d(0.0, 0.0, 2.0), 1.0e-15));
            EXPECT_TRUE(output.world_v_base.isZero(1.0e-15));
        }

        TEST(ImuToBaseConversion, ConvertsFullImuCovarianceToBaseWithoutDroppingLeverArm)
        {
            EstimatorState state;
            RigidTransform base_P_imu;
            base_P_imu.translation = {1.0, 0.0, 0.0};
            NavigationStateCovariance covariance = NavigationStateCovariance::Zero();
            covariance.block<3, 3>(12, 12) = 9.0 * Eigen::Matrix3d::Identity();

            const BaseOutputCovariance output = ConvertImuCovarianceToBase(
                state, covariance, base_P_imu, Eigen::Vector3d::Zero(), 2.0);

            Eigen::Matrix3d lever_map;
            lever_map << 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0;
            Eigen::Matrix<double, 6, 6> expected_twist = Eigen::Matrix<double, 6, 6>::Zero();
            Eigen::Matrix<double, 6, 3> bias_map = Eigen::Matrix<double, 6, 3>::Zero();
            bias_map.topRows<3>() = -lever_map;
            bias_map.bottomRows<3>() = -Eigen::Matrix3d::Identity();
            Eigen::Matrix<double, 6, 3> noise_map = Eigen::Matrix<double, 6, 3>::Zero();
            noise_map.topRows<3>() = lever_map;
            noise_map.bottomRows<3>() = Eigen::Matrix3d::Identity();
            expected_twist =
                bias_map * (9.0 * Eigen::Matrix3d::Identity()) * bias_map.transpose() +
                noise_map * (4.0 * Eigen::Matrix3d::Identity()) * noise_map.transpose();
            EXPECT_TRUE(output.pose.isZero(1.0e-15));
            EXPECT_TRUE(output.twist.isApprox(expected_twist, 1.0e-14));
            EXPECT_FALSE((output.twist.topLeftCorner<3, 3>().isZero(1.0e-15)));
            EXPECT_FALSE((output.twist.topRightCorner<3, 3>().isZero(1.0e-15)));
        }

        TEST(ImuToBaseConversion, CovarianceTransformMatchesFiniteDifferenceJacobians)
        {
            EstimatorState state;
            state.world_R_imu = QuaternionFromRotationVector(Eigen::Vector3d(0.2, -0.1, 0.3));
            state.world_p_imu = {1.0, -0.4, 0.7};
            state.world_v_imu = {0.3, -0.2, 0.1};
            state.gyroscope_bias = {0.02, -0.01, 0.03};
            RigidTransform base_P_imu;
            base_P_imu.rotation = QuaternionFromRotationVector(Eigen::Vector3d(-0.1, 0.05, 0.2));
            base_P_imu.translation = {0.12, -0.03, 0.08};
            const Eigen::Vector3d measured_angular_velocity{0.4, -0.2, 0.3};

            NavigationStateCovariance covariance_factor = NavigationStateCovariance::Identity();
            covariance_factor(0, 12) = 0.25;
            covariance_factor(4, 14) = -0.15;
            covariance_factor(7, 13) = 0.2;
            NavigationStateCovariance tangent_variances = NavigationStateCovariance::Zero();
            tangent_variances.diagonal() << 2.0e-4, 3.0e-4, 4.0e-4, 5.0e-4, 6.0e-4, 7.0e-4, 8.0e-4,
                9.0e-4, 1.0e-3, 1.1e-4, 1.2e-4, 1.3e-4, 1.4e-4, 1.5e-4, 1.6e-4;
            const NavigationStateCovariance covariance =
                covariance_factor * tangent_variances * covariance_factor.transpose();
            constexpr double kGyroscopeSampleSigma = 0.03;
            const BaseOutputCovariance output = ConvertImuCovarianceToBase(
                state, covariance, base_P_imu, measured_angular_velocity, kGyroscopeSampleSigma);
            const BasePvaCovariance pva_output = ConvertImuNavigationCovarianceToBasePva(
                state, covariance, base_P_imu, measured_angular_velocity, kGyroscopeSampleSigma);

            const BaseOutputState nominal =
                ConvertImuStateToBase(state, base_P_imu, measured_angular_velocity);
            Eigen::Matrix<double, 12, 15> output_H_state;
            constexpr double kStep = 1.0e-7;
            for (Eigen::Index column = 0; column < 15; ++column)
            {
                Eigen::Matrix<double, 15, 1> perturbation = Eigen::Matrix<double, 15, 1>::Zero();
                perturbation(column) = kStep;
                const BaseOutputState plus =
                    ConvertImuStateToBase(PerturbNavigationState(state, perturbation), base_P_imu,
                                          measured_angular_velocity);
                const BaseOutputState minus =
                    ConvertImuStateToBase(PerturbNavigationState(state, -perturbation), base_P_imu,
                                          measured_angular_velocity);
                output_H_state.col(column) =
                    (BaseOutputDifference(nominal, plus) - BaseOutputDifference(nominal, minus)) /
                    (2.0 * kStep);
            }

            Eigen::Matrix<double, 12, 3> output_H_gyroscope;
            for (Eigen::Index column = 0; column < 3; ++column)
            {
                Eigen::Vector3d perturbation = Eigen::Vector3d::Zero();
                perturbation(column) = kStep;
                const BaseOutputState plus = ConvertImuStateToBase(
                    state, base_P_imu, measured_angular_velocity + perturbation);
                const BaseOutputState minus = ConvertImuStateToBase(
                    state, base_P_imu, measured_angular_velocity - perturbation);
                output_H_gyroscope.col(column) =
                    (BaseOutputDifference(nominal, plus) - BaseOutputDifference(nominal, minus)) /
                    (2.0 * kStep);
            }

            const Eigen::Matrix<double, 12, 12> expected =
                output_H_state * covariance * output_H_state.transpose() +
                output_H_gyroscope *
                    (kGyroscopeSampleSigma * kGyroscopeSampleSigma * Eigen::Matrix3d::Identity()) *
                    output_H_gyroscope.transpose();
            const Eigen::Matrix<double, 6, 6> expected_pose = expected.topLeftCorner<6, 6>();
            const Eigen::Matrix<double, 6, 6> expected_twist = expected.bottomRightCorner<6, 6>();
            EXPECT_TRUE(output.pose.isApprox(expected_pose, 1.0e-8))
                << "pose difference norm: " << (output.pose - expected_pose).norm()
                << "\nanalytic:\n"
                << output.pose << "\nfinite difference:\n"
                << expected_pose;
            EXPECT_TRUE(output.twist.isApprox(expected_twist, 1.0e-8))
                << "twist difference norm: " << (output.twist - expected_twist).norm()
                << "\nanalytic:\n"
                << output.twist << "\nfinite difference:\n"
                << expected_twist;

            Eigen::Matrix<double, 9, 12> pva_selection = Eigen::Matrix<double, 9, 12>::Zero();
            pva_selection.block<3, 3>(0, 0).setIdentity();
            pva_selection.block<3, 3>(3, 6).setIdentity();
            pva_selection.block<3, 3>(6, 3).setIdentity();
            const BasePvaCovariance expected_pva =
                pva_selection * expected * pva_selection.transpose();
            EXPECT_TRUE(pva_output.isApprox(expected_pva, 1.0e-8))
                << "PVA difference norm: " << (pva_output - expected_pva).norm();
        }

        TEST(ImuToBaseConversion, RejectsInvalidStateConversionInputs)
        {
            EstimatorState state;
            state.world_p_imu.x() = std::numeric_limits<double>::infinity();
            EXPECT_THROW(ConvertImuStateToBase(state, RigidTransform{}, Eigen::Vector3d::Zero()),
                         std::invalid_argument);
        }

    } // namespace
} // namespace biped_legged_estimator

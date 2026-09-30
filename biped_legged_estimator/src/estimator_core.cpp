// Copyright (c) 2026, DFKI HyPer-2.
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file estimator_core.cpp
 * @brief Contact covariance, state conversion, and data-time schedule utilities.
 */

#include "biped_legged_estimator/estimator_core.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace biped_legged_estimator
{
    namespace
    {

        void RequirePositiveFinite(double value, const char *name)
        {
            if (!std::isfinite(value) || value <= 0.0)
            {
                throw std::invalid_argument(std::string(name) + " must be finite and positive");
            }
        }

        std::int64_t KeyframePeriodNanoseconds(double rate_hz, const char *parameter_name)
        {
            RequirePositiveFinite(rate_hz, parameter_name);
            const double period_nanoseconds = 1.0e9 / rate_hz;
            // Converting INT64_MAX to double rounds it to 2^63, outside llround's range.
            if (!std::isfinite(period_nanoseconds) || period_nanoseconds < 0.5 ||
                period_nanoseconds >= static_cast<double>(std::numeric_limits<std::int64_t>::max()))
            {
                throw std::invalid_argument(
                    std::string(parameter_name) +
                    " does not map to a positive integer-nanosecond period");
            }

            const std::int64_t rounded_period =
                static_cast<std::int64_t>(std::llround(period_nanoseconds));
            if (rounded_period <= 0)
            {
                throw std::invalid_argument(
                    std::string(parameter_name) +
                    " does not map to a positive integer-nanosecond period");
            }
            return rounded_period;
        }

        Eigen::Matrix3d Skew(const Eigen::Vector3d &vector)
        {
            Eigen::Matrix3d result;
            result << 0.0, -vector.z(), vector.y(), vector.z(), 0.0, -vector.x(), -vector.y(),
                vector.x(), 0.0;
            return result;
        }

        NavigationStateCovariance
        ValidateNavigationCovariance(const NavigationStateCovariance &covariance)
        {
            if (!covariance.allFinite() || !covariance.isApprox(covariance.transpose(), 1.0e-10))
            {
                throw std::invalid_argument(
                    "Navigation-state covariance must be finite and symmetric");
            }
            const NavigationStateCovariance symmetric_covariance =
                0.5 * (covariance + covariance.transpose());
            const double scale = std::max(1.0, symmetric_covariance.cwiseAbs().maxCoeff());
            const Eigen::SelfAdjointEigenSolver<NavigationStateCovariance> eigenvalues(
                symmetric_covariance, Eigen::EigenvaluesOnly);
            if (eigenvalues.info() != Eigen::Success ||
                eigenvalues.eigenvalues().minCoeff() < -1.0e-12 * scale)
            {
                throw std::invalid_argument(
                    "Navigation-state covariance must be positive semidefinite");
            }
            return symmetric_covariance;
        }

    } // namespace

    RigidTransform InvertRigidTransform(const RigidTransform &a_P_b)
    {
        if (!a_P_b.rotation.coeffs().allFinite() || a_P_b.rotation.norm() <= 1.0e-12 ||
            !a_P_b.translation.allFinite())
        {
            throw std::invalid_argument("Inverted transform must be finite");
        }
        const Eigen::Quaterniond b_R_a = a_P_b.rotation.normalized().conjugate();
        return {.rotation = b_R_a, .translation = -(b_R_a.toRotationMatrix() * a_P_b.translation)};
    }

    RigidTransform ComposeRigidTransforms(const RigidTransform &a_P_b, const RigidTransform &b_P_c)
    {
        if (!a_P_b.rotation.coeffs().allFinite() || a_P_b.rotation.norm() <= 1.0e-12 ||
            !a_P_b.translation.allFinite() || !b_P_c.rotation.coeffs().allFinite() ||
            b_P_c.rotation.norm() <= 1.0e-12 || !b_P_c.translation.allFinite())
        {
            throw std::invalid_argument("Composed transforms must be finite");
        }
        const Eigen::Quaterniond a_R_b = a_P_b.rotation.normalized();
        const Eigen::Quaterniond b_R_c = b_P_c.rotation.normalized();
        return {.rotation = (a_R_b * b_R_c).normalized(),
                .translation = a_P_b.translation + a_R_b.toRotationMatrix() * b_P_c.translation};
    }

    RigidTransform MakeCameraLinkPCameraOptical()
    {
        Eigen::Matrix3d camera_link_R_camera_optical;
        camera_link_R_camera_optical << 0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0;
        return {.rotation = Eigen::Quaterniond(camera_link_R_camera_optical),
                .translation = Eigen::Vector3d::Zero()};
    }

    ContactMeasurementScheduler::ContactMeasurementScheduler(std::int64_t period_nanoseconds)
        : period_nanoseconds_(period_nanoseconds)
    {
        if (period_nanoseconds_ <= 0)
        {
            throw std::invalid_argument("Contact measurement schedule period must be positive");
        }
    }

    bool ContactMeasurementScheduler::Schedule(
        std::int64_t timestamp_nanoseconds,
        const std::array<bool, kPhysicalFootCount> &touchdown_state)
    {
        if (timestamp_nanoseconds < 0 ||
            (last_input_timestamp_ && timestamp_nanoseconds <= *last_input_timestamp_))
        {
            throw std::invalid_argument("Contact measurement packets must have strictly increasing "
                                        "non-negative timestamps");
        }
        last_input_timestamp_ = timestamp_nanoseconds;
        const bool touchdown = std::any_of(touchdown_state.begin(), touchdown_state.end(),
                                           [](bool value) { return value; });
        const bool period_due =
            !last_scheduled_timestamp_ ||
            timestamp_nanoseconds - *last_scheduled_timestamp_ >= period_nanoseconds_;
        if (!touchdown && !period_due)
        {
            return false;
        }
        last_scheduled_timestamp_ = timestamp_nanoseconds;
        return true;
    }

    std::optional<std::int64_t> ContactMeasurementScheduler::GetLastScheduledTimestamp() const
    {
        return last_scheduled_timestamp_;
    }

    bool TimestampsWithinTolerance(std::int64_t first_nanoseconds, std::int64_t second_nanoseconds,
                                   std::int64_t tolerance_nanoseconds)
    {
        if (tolerance_nanoseconds < 0)
        {
            return false;
        }

        std::uint64_t difference = 0;
        if (first_nanoseconds >= second_nanoseconds)
        {
            difference = static_cast<std::uint64_t>(first_nanoseconds) -
                         static_cast<std::uint64_t>(second_nanoseconds);
        }
        else
        {
            difference = static_cast<std::uint64_t>(second_nanoseconds) -
                         static_cast<std::uint64_t>(first_nanoseconds);
        }
        return difference <= static_cast<std::uint64_t>(tolerance_nanoseconds);
    }

    std::int64_t ContactOnlyKeyframePeriodNanoseconds(double rate_hz)
    {
        return KeyframePeriodNanoseconds(rate_hz, "contact_only_keyframe_rate_hz");
    }

    std::int64_t VisualKeyframePeriodNanoseconds(double rate_hz)
    {
        return KeyframePeriodNanoseconds(rate_hz, "vision_keyframe_rate_hz");
    }

    KeyframeScheduleAdvance AdvanceKeyframeSchedule(std::int64_t next_boundary_nanoseconds,
                                                    std::int64_t admitted_endpoint_nanoseconds,
                                                    std::int64_t period_nanoseconds)
    {
        if (next_boundary_nanoseconds < 0 ||
            admitted_endpoint_nanoseconds < next_boundary_nanoseconds || period_nanoseconds <= 0)
        {
            throw std::invalid_argument(
                "Keyframe schedule advancement requires a due non-negative boundary "
                "and positive period");
        }

        const std::int64_t elapsed_nanoseconds =
            admitted_endpoint_nanoseconds - next_boundary_nanoseconds;
        const std::uint64_t scheduled_boundaries =
            1 + static_cast<std::uint64_t>(elapsed_nanoseconds / period_nanoseconds);
        const std::uint64_t maximum_advance = static_cast<std::uint64_t>(
            (std::numeric_limits<std::int64_t>::max() - next_boundary_nanoseconds) /
            period_nanoseconds);
        if (scheduled_boundaries > maximum_advance)
        {
            throw std::overflow_error("Keyframe schedule exceeds the timestamp range");
        }

        return {
            .next_boundary_nanoseconds =
                next_boundary_nanoseconds +
                static_cast<std::int64_t>(scheduled_boundaries) * period_nanoseconds,
            .scheduled_boundaries = scheduled_boundaries,
            .skipped_periods = scheduled_boundaries - 1,
        };
    }

    RigidFootMeasurement BuildRigidFootMeasurement(
        const RigidFootKinematics &kinematics, const Eigen::Vector3d &measured_angular_velocity_imu,
        const Eigen::Vector3d &estimated_gyroscope_bias, double joint_position_sigma,
        double joint_rate_sigma, double gyro_sample_sigma,
        const Eigen::Matrix3d &position_residual_covariance, double velocity_residual_floor,
        ContactPositionGeometry geometry, double attitude_residual_floor)
    {
        if (!std::isfinite(attitude_residual_floor) || attitude_residual_floor < 0.0)
        {
            throw std::invalid_argument("attitude_residual_floor must be finite and nonnegative");
        }
        RequirePositiveFinite(joint_position_sigma, "joint_position_sigma");
        RequirePositiveFinite(joint_rate_sigma, "joint_rate_sigma");
        RequirePositiveFinite(gyro_sample_sigma, "gyro_sample_sigma");
        RequirePositiveFinite(velocity_residual_floor, "velocity_residual_floor");
        if (!position_residual_covariance.allFinite() ||
            !position_residual_covariance.isApprox(position_residual_covariance.transpose(),
                                                   1.0e-12) ||
            Eigen::LLT<Eigen::Matrix3d>(position_residual_covariance).info() != Eigen::Success)
        {
            throw std::invalid_argument(
                "position_residual_covariance must be finite, symmetric, and "
                "positive definite");
        }
        if (kinematics.foot_index >= kPhysicalFootCount ||
            !measured_angular_velocity_imu.allFinite() || !estimated_gyroscope_bias.allFinite() ||
            !kinematics.measured_anchor_position_imu.allFinite() ||
            !kinematics.measured_anchor_velocity_imu.allFinite() ||
            !kinematics.anchor_position_jacobian.allFinite() ||
            !kinematics.anchor_velocity_position_jacobian.allFinite() ||
            !kinematics.anchor_velocity_rate_jacobian.allFinite())
        {
            throw std::invalid_argument("Rigid-foot kinematics must be finite");
        }
        if (geometry == ContactPositionGeometry::RigidCorners)
        {
            if (!kinematics.corner_position_jacobian.allFinite())
            {
                throw std::invalid_argument("Corner Jacobian must be finite");
            }
            for (std::size_t corner = 0; corner < kCornersPerFoot; ++corner)
            {
                if (!kinematics.foot_corner_offsets.at(corner).allFinite() ||
                    !kinematics.measured_corners_imu.at(corner).allFinite())
                {
                    throw std::invalid_argument("Rigid-foot corners must be finite");
                }
            }
        }

        const double joint_position_variance = joint_position_sigma * joint_position_sigma;
        const double joint_rate_variance = joint_rate_sigma * joint_rate_sigma;

        const Eigen::Matrix3d gyro_jacobian = -Skew(kinematics.measured_anchor_position_imu);
        const Eigen::Vector3d corrected_angular_velocity =
            measured_angular_velocity_imu - estimated_gyroscope_bias;
        const FootVelocityJacobian velocity_position_jacobian =
            kinematics.anchor_velocity_position_jacobian +
            Skew(corrected_angular_velocity) * kinematics.anchor_position_jacobian;
        const Eigen::Matrix3d velocity_covariance =
            velocity_position_jacobian * joint_position_variance *
                velocity_position_jacobian.transpose() +
            kinematics.anchor_velocity_rate_jacobian * joint_rate_variance *
                kinematics.anchor_velocity_rate_jacobian.transpose() +
            gyro_jacobian * (Eigen::Matrix3d::Identity() * std::pow(gyro_sample_sigma, 2)) *
                gyro_jacobian.transpose() +
            Eigen::Matrix3d::Identity() * std::pow(velocity_residual_floor, 2);
        ContactCovariance covariance = ContactCovariance::Zero();
        Eigen::Index used_dimension = 15;
        if (geometry == ContactPositionGeometry::FootOriginPoint)
        {
            const Eigen::Matrix3d position_covariance =
                kinematics.anchor_position_jacobian * joint_position_variance *
                    kinematics.anchor_position_jacobian.transpose() +
                position_residual_covariance;
            // The position residual is prediction - measurement, so a joint-position error
            // enters it as -J_position, while the no-slip residual adds the measured anchor
            // velocity and so takes +velocity_position_jacobian. Their shared-encoder cross
            // covariance is therefore negative; the diagonal blocks are unaffected because
            // their signs cancel.
            const Eigen::Matrix3d position_velocity_covariance =
                -kinematics.anchor_position_jacobian * joint_position_variance *
                velocity_position_jacobian.transpose();
            covariance.topLeftCorner<3, 3>() = position_covariance;
            covariance.block<3, 3>(0, 3) = position_velocity_covariance;
            covariance.block<3, 3>(3, 0) = position_velocity_covariance.transpose();
            covariance.block<3, 3>(3, 3) = velocity_covariance;
            used_dimension = 6;
        }
        else if (geometry == ContactPositionGeometry::RelativeFootPose)
        {
            const Eigen::Quaterniond &rotation = kinematics.measured_imu_P_foot.rotation;
            if (!rotation.coeffs().allFinite() || std::abs(rotation.norm() - 1.0) > 1.0e-8 ||
                !kinematics.body_pose_jacobian.allFinite())
            {
                throw std::invalid_argument(
                    "Foot pose requires a unit quaternion and finite Jacobian");
            }

            // FK supplies the right-local pose tangent directly. Express the positional
            // residual floor in that foot-local chart; the attitude floor is in radians.
            const Eigen::Matrix3d imu_R_foot = rotation.toRotationMatrix();
            Eigen::Matrix<double, 6, 6> pose_covariance = kinematics.body_pose_jacobian *
                                                          joint_position_variance *
                                                          kinematics.body_pose_jacobian.transpose();
            pose_covariance.topLeftCorner<3, 3>().diagonal().array() +=
                attitude_residual_floor * attitude_residual_floor;
            pose_covariance.bottomRightCorner<3, 3>() +=
                imu_R_foot.transpose() * position_residual_covariance * imu_R_foot;

            // Pose residual noise is -J_pose dq; no-slip noise is +J_velocity dq.
            const Eigen::Matrix<double, 6, 3> pose_velocity_covariance =
                -kinematics.body_pose_jacobian * joint_position_variance *
                velocity_position_jacobian.transpose();
            covariance.topLeftCorner<6, 6>() = pose_covariance;
            covariance.block<6, 3>(0, 6) = pose_velocity_covariance;
            covariance.block<3, 6>(6, 0) = pose_velocity_covariance.transpose();
            covariance.block<3, 3>(6, 6) = velocity_covariance;
            used_dimension = 9;
        }
        else if (geometry == ContactPositionGeometry::RigidCorners)
        {
            // Retained for correlated point-filter measurements, not graph pose factors.
            covariance.topLeftCorner<12, 12>() = kinematics.corner_position_jacobian *
                                                 joint_position_variance *
                                                 kinematics.corner_position_jacobian.transpose();
            for (std::size_t corner = 0; corner < kCornersPerFoot; ++corner)
            {
                covariance.block<3, 3>(3 * static_cast<Eigen::Index>(corner),
                                       3 * static_cast<Eigen::Index>(corner)) +=
                    position_residual_covariance;
            }
            covariance.topRightCorner<12, 3>() = -kinematics.corner_position_jacobian *
                                                 joint_position_variance *
                                                 velocity_position_jacobian.transpose();
            covariance.bottomLeftCorner<3, 12>() = covariance.topRightCorner<12, 3>().transpose();
            covariance.bottomRightCorner<3, 3>() = velocity_covariance;
        }
        else
        {
            throw std::invalid_argument("Unsupported contact-position geometry");
        }
        covariance = 0.5 * (covariance + covariance.transpose());
        Eigen::LLT<Eigen::MatrixXd> cholesky(
            covariance.topLeftCorner(used_dimension, used_dimension));
        if (cholesky.info() != Eigen::Success)
        {
            throw std::runtime_error("Rigid-foot covariance is not positive definite");
        }

        return {
            .foot_index = kinematics.foot_index,
            .foot_corner_offsets = kinematics.foot_corner_offsets,
            .measured_corners_imu = kinematics.measured_corners_imu,
            .measured_imu_P_foot = kinematics.measured_imu_P_foot,
            .measured_anchor_position_imu = kinematics.measured_anchor_position_imu,
            .measured_anchor_velocity_imu = kinematics.measured_anchor_velocity_imu,
            .measured_angular_velocity_imu = measured_angular_velocity_imu,
            .covariance = covariance,
        };
    }

    RigidFootMeasurement BuildRigidFootMeasurement(
        const RigidFootKinematics &kinematics, const Eigen::Vector3d &measured_angular_velocity_imu,
        const Eigen::Vector3d &estimated_gyroscope_bias, double joint_position_sigma,
        double joint_rate_sigma, double gyro_sample_sigma, double position_residual_floor,
        double velocity_residual_floor, ContactPositionGeometry geometry,
        double attitude_residual_floor)
    {
        RequirePositiveFinite(position_residual_floor, "position_residual_floor");
        return BuildRigidFootMeasurement(
            kinematics, measured_angular_velocity_imu, estimated_gyroscope_bias,
            joint_position_sigma, joint_rate_sigma, gyro_sample_sigma,
            Eigen::Matrix3d::Identity() * std::pow(position_residual_floor, 2),
            velocity_residual_floor, geometry, attitude_residual_floor);
    }

    RigidFootMeasurement BuildImuConditionedContactMeasurement(
        const ContactAnchorKinematics &kinematics,
        const Eigen::Vector3d &measured_angular_velocity_imu,
        const Eigen::Vector3d &estimated_gyroscope_bias,
        const Eigen::MatrixXd &joint_position_covariance, double joint_rate_sigma,
        double gyro_sample_sigma, const Eigen::Matrix3d &position_residual_covariance,
        double velocity_residual_floor, double attitude_residual_floor,
        bool enable_velocity_constraint)
    {
        RequirePositiveFinite(joint_rate_sigma, "joint_rate_sigma");
        RequirePositiveFinite(gyro_sample_sigma, "gyro_sample_sigma");
        RequirePositiveFinite(velocity_residual_floor, "velocity_residual_floor");
        if (!std::isfinite(attitude_residual_floor) || attitude_residual_floor < 0.0)
        {
            throw std::invalid_argument("attitude_residual_floor must be finite and nonnegative");
        }
        if (!position_residual_covariance.allFinite() ||
            !position_residual_covariance.isApprox(position_residual_covariance.transpose(),
                                                   1.0e-12) ||
            Eigen::LLT<Eigen::Matrix3d>(position_residual_covariance).info() != Eigen::Success)
        {
            throw std::invalid_argument(
                "position_residual_covariance must be finite, symmetric, and positive definite");
        }

        const Eigen::Index joint_count = joint_position_covariance.rows();
        const bool valid_dimensions =
            joint_count > 0 && joint_position_covariance.cols() == joint_count &&
            kinematics.body_pose_jacobian.rows() == 6 &&
            kinematics.body_pose_jacobian.cols() == joint_count &&
            kinematics.anchor_position_jacobian.rows() == 3 &&
            kinematics.anchor_position_jacobian.cols() == joint_count &&
            kinematics.anchor_velocity_position_jacobian.rows() == 3 &&
            kinematics.anchor_velocity_position_jacobian.cols() == joint_count &&
            kinematics.anchor_velocity_rate_jacobian.rows() == 3 &&
            kinematics.anchor_velocity_rate_jacobian.cols() == joint_count;
        if (!valid_dimensions)
        {
            throw std::invalid_argument(
                "Contact-anchor Jacobians must match the shared joint covariance");
        }
        if (kinematics.foot_index >= kPhysicalFootCount ||
            !kinematics.measured_imu_P_anchor.rotation.coeffs().allFinite() ||
            std::abs(kinematics.measured_imu_P_anchor.rotation.norm() - 1.0) > 1.0e-8 ||
            !kinematics.measured_imu_P_anchor.translation.allFinite() ||
            !kinematics.measured_anchor_position_imu.allFinite() ||
            !kinematics.measured_anchor_velocity_imu.allFinite() ||
            !kinematics.body_pose_jacobian.allFinite() ||
            !kinematics.anchor_position_jacobian.allFinite() ||
            !kinematics.anchor_velocity_position_jacobian.allFinite() ||
            !kinematics.anchor_velocity_rate_jacobian.allFinite() ||
            !measured_angular_velocity_imu.allFinite() || !estimated_gyroscope_bias.allFinite() ||
            !joint_position_covariance.allFinite() ||
            !joint_position_covariance.isApprox(joint_position_covariance.transpose(), 1.0e-12) ||
            Eigen::LLT<Eigen::MatrixXd>(joint_position_covariance).info() != Eigen::Success)
        {
            throw std::invalid_argument(
                "Contact-anchor kinematics and joint covariance must be finite and valid");
        }

        const Eigen::Vector3d corrected_angular_velocity =
            measured_angular_velocity_imu - estimated_gyroscope_bias;
        const Eigen::MatrixXd velocity_position_jacobian =
            kinematics.anchor_velocity_position_jacobian +
            Skew(corrected_angular_velocity) * kinematics.anchor_position_jacobian;
        const Eigen::Matrix3d gyro_jacobian = -Skew(kinematics.measured_anchor_position_imu);
        const Eigen::Matrix3d velocity_covariance =
            velocity_position_jacobian * joint_position_covariance *
                velocity_position_jacobian.transpose() +
            kinematics.anchor_velocity_rate_jacobian *
                (Eigen::MatrixXd::Identity(joint_count, joint_count) *
                 std::pow(joint_rate_sigma, 2)) *
                kinematics.anchor_velocity_rate_jacobian.transpose() +
            gyro_jacobian * (Eigen::Matrix3d::Identity() * std::pow(gyro_sample_sigma, 2)) *
                gyro_jacobian.transpose() +
            Eigen::Matrix3d::Identity() * std::pow(velocity_residual_floor, 2);

        Eigen::Matrix<double, 6, 6> pose_covariance = kinematics.body_pose_jacobian *
                                                      joint_position_covariance *
                                                      kinematics.body_pose_jacobian.transpose();
        pose_covariance.topLeftCorner<3, 3>().diagonal().array() +=
            attitude_residual_floor * attitude_residual_floor;
        const Eigen::Matrix3d imu_R_anchor =
            kinematics.measured_imu_P_anchor.rotation.toRotationMatrix();
        pose_covariance.bottomRightCorner<3, 3>() +=
            imu_R_anchor.transpose() * position_residual_covariance * imu_R_anchor;

        ContactCovariance covariance = ContactCovariance::Zero();
        covariance.topLeftCorner<6, 6>() = pose_covariance;
        if (enable_velocity_constraint)
        {
            const Eigen::Matrix<double, 6, 3> pose_velocity_covariance =
                -kinematics.body_pose_jacobian * joint_position_covariance *
                velocity_position_jacobian.transpose();
            covariance.block<6, 3>(0, 6) = pose_velocity_covariance;
            covariance.block<3, 6>(6, 0) = pose_velocity_covariance.transpose();
            covariance.block<3, 3>(6, 6) = velocity_covariance;
        }
        covariance = 0.5 * (covariance + covariance.transpose());
        const Eigen::Index active_dimension = enable_velocity_constraint ? 9 : 6;
        if (Eigen::LLT<Eigen::MatrixXd>(
                covariance.topLeftCorner(active_dimension, active_dimension))
                .info() != Eigen::Success)
        {
            throw std::runtime_error("IMU-conditioned contact covariance is not positive definite");
        }

        RigidFootMeasurement result;
        result.foot_index = kinematics.foot_index;
        result.measured_imu_P_foot = kinematics.measured_imu_P_anchor;
        result.measured_anchor_position_imu = kinematics.measured_anchor_position_imu;
        result.measured_anchor_velocity_imu = kinematics.measured_anchor_velocity_imu;
        result.measured_angular_velocity_imu = measured_angular_velocity_imu;
        result.covariance = covariance;
        return result;
    }

    double WhiteNoiseDensityCovariance(double noise_density)
    {
        RequirePositiveFinite(noise_density, "noise_density");
        return noise_density * noise_density;
    }

    double WhiteNoiseDensityToSampleSigma(double noise_density, double sample_interval_s)
    {
        RequirePositiveFinite(noise_density, "noise_density");
        RequirePositiveFinite(sample_interval_s, "sample_interval_s");
        return noise_density / std::sqrt(sample_interval_s);
    }

    double FirstOrderGaussMarkovToRandomWalkDensity(double stationary_sigma, double time_constant_s)
    {
        RequirePositiveFinite(stationary_sigma, "stationary_sigma");
        RequirePositiveFinite(time_constant_s, "time_constant_s");
        return std::sqrt(2.0 / time_constant_s) * stationary_sigma;
    }

    BaseOutputState ConvertImuStateToBase(const EstimatorState &state,
                                          const RigidTransform &base_P_imu,
                                          const Eigen::Vector3d &measured_angular_velocity)
    {
        if (!state.world_R_imu.coeffs().allFinite() || state.world_R_imu.norm() < 1e-12 ||
            !state.world_p_imu.allFinite() || !state.world_v_imu.allFinite() ||
            !state.gyroscope_bias.allFinite() || !base_P_imu.rotation.coeffs().allFinite() ||
            base_P_imu.rotation.norm() < 1e-12 || !base_P_imu.translation.allFinite() ||
            !measured_angular_velocity.allFinite())
        {
            throw std::invalid_argument("State-conversion inputs must be finite");
        }

        const Eigen::Matrix3d world_R_imu = state.world_R_imu.normalized().toRotationMatrix();
        const Eigen::Matrix3d world_R_base =
            world_R_imu * base_P_imu.rotation.normalized().toRotationMatrix().transpose();
        const Eigen::Vector3d world_r_base_imu = world_R_base * base_P_imu.translation;

        BaseOutputState result;
        result.world_R_base = Eigen::Quaterniond(world_R_base).normalized();
        result.world_p_base = state.world_p_imu - world_r_base_imu;
        result.world_angular_velocity =
            world_R_imu * (measured_angular_velocity - state.gyroscope_bias);
        result.world_v_base =
            state.world_v_imu - result.world_angular_velocity.cross(world_r_base_imu);
        return result;
    }

    BaseOutputCovariance ConvertImuCovarianceToBase(
        const EstimatorState &state, const NavigationStateCovariance &state_covariance,
        const RigidTransform &base_P_imu, const Eigen::Vector3d &measured_angular_velocity,
        double gyroscope_sample_sigma)
    {
        RequirePositiveFinite(gyroscope_sample_sigma, "gyroscope_sample_sigma");
        (void)ConvertImuStateToBase(state, base_P_imu, measured_angular_velocity);
        const NavigationStateCovariance symmetric_state_covariance =
            ValidateNavigationCovariance(state_covariance);

        const Eigen::Matrix3d world_R_imu = state.world_R_imu.normalized().toRotationMatrix();
        const Eigen::Matrix3d base_R_imu = base_P_imu.rotation.normalized().toRotationMatrix();
        const Eigen::Vector3d imu_r_base_imu = base_R_imu.transpose() * base_P_imu.translation;
        const Eigen::Vector3d unbiased_angular_velocity =
            measured_angular_velocity - state.gyroscope_bias;
        const Eigen::Vector3d lever_velocity_imu = unbiased_angular_velocity.cross(imu_r_base_imu);

        Eigen::Matrix<double, 6, 15> pose_H_state = Eigen::Matrix<double, 6, 15>::Zero();
        pose_H_state.block<3, 3>(0, 0) = world_R_imu * Skew(imu_r_base_imu);
        pose_H_state.block<3, 3>(0, 3) = world_R_imu;
        pose_H_state.block<3, 3>(3, 0) = base_R_imu;

        Eigen::Matrix<double, 6, 15> twist_H_state = Eigen::Matrix<double, 6, 15>::Zero();
        twist_H_state.block<3, 3>(0, 0) = world_R_imu * Skew(lever_velocity_imu);
        twist_H_state.block<3, 3>(0, 6) = world_R_imu;
        twist_H_state.block<3, 3>(0, 12) = -world_R_imu * Skew(imu_r_base_imu);
        twist_H_state.block<3, 3>(3, 0) = -world_R_imu * Skew(unbiased_angular_velocity);
        twist_H_state.block<3, 3>(3, 12) = -world_R_imu;

        Eigen::Matrix<double, 6, 3> twist_H_gyroscope = Eigen::Matrix<double, 6, 3>::Zero();
        twist_H_gyroscope.topRows<3>() = world_R_imu * Skew(imu_r_base_imu);
        twist_H_gyroscope.bottomRows<3>() = world_R_imu;
        const Eigen::Matrix3d gyroscope_covariance =
            Eigen::Matrix3d::Identity() * (gyroscope_sample_sigma * gyroscope_sample_sigma);

        BaseOutputCovariance result;
        result.pose = pose_H_state * symmetric_state_covariance * pose_H_state.transpose();
        result.twist = twist_H_state * symmetric_state_covariance * twist_H_state.transpose() +
                       twist_H_gyroscope * gyroscope_covariance * twist_H_gyroscope.transpose();
        result.pose = 0.5 * (result.pose + result.pose.transpose());
        result.twist = 0.5 * (result.twist + result.twist.transpose());
        if (!result.pose.allFinite() || !result.twist.allFinite())
        {
            throw std::runtime_error("Converted base covariance is non-finite");
        }
        return result;
    }

    BasePvaCovariance ConvertImuNavigationCovarianceToBasePva(
        const EstimatorState &state, const NavigationStateCovariance &state_covariance,
        const RigidTransform &base_P_imu, const Eigen::Vector3d &measured_angular_velocity,
        double gyroscope_sample_sigma)
    {
        RequirePositiveFinite(gyroscope_sample_sigma, "gyroscope_sample_sigma");
        (void)ConvertImuStateToBase(state, base_P_imu, measured_angular_velocity);
        const NavigationStateCovariance symmetric_state_covariance =
            ValidateNavigationCovariance(state_covariance);

        const Eigen::Matrix3d world_R_imu = state.world_R_imu.normalized().toRotationMatrix();
        const Eigen::Matrix3d base_R_imu = base_P_imu.rotation.normalized().toRotationMatrix();
        const Eigen::Vector3d imu_r_base_imu = base_R_imu.transpose() * base_P_imu.translation;
        const Eigen::Vector3d unbiased_angular_velocity =
            measured_angular_velocity - state.gyroscope_bias;
        const Eigen::Vector3d lever_velocity_imu = unbiased_angular_velocity.cross(imu_r_base_imu);

        Eigen::Matrix<double, 9, 15> pva_H_state = Eigen::Matrix<double, 9, 15>::Zero();
        pva_H_state.block<3, 3>(0, 0) = world_R_imu * Skew(imu_r_base_imu);
        pva_H_state.block<3, 3>(0, 3) = world_R_imu;
        pva_H_state.block<3, 3>(3, 0) = world_R_imu * Skew(lever_velocity_imu);
        pva_H_state.block<3, 3>(3, 6) = world_R_imu;
        pva_H_state.block<3, 3>(3, 12) = -world_R_imu * Skew(imu_r_base_imu);
        pva_H_state.block<3, 3>(6, 0) = base_R_imu;

        Eigen::Matrix<double, 9, 3> pva_H_gyroscope = Eigen::Matrix<double, 9, 3>::Zero();
        pva_H_gyroscope.block<3, 3>(3, 0) = world_R_imu * Skew(imu_r_base_imu);
        BasePvaCovariance result =
            pva_H_state * symmetric_state_covariance * pva_H_state.transpose() +
            pva_H_gyroscope *
                (gyroscope_sample_sigma * gyroscope_sample_sigma * Eigen::Matrix3d::Identity()) *
                pva_H_gyroscope.transpose();
        result = 0.5 * (result + result.transpose());
        if (!result.allFinite())
        {
            throw std::runtime_error("Converted base PVA covariance is non-finite");
        }
        return result;
    }

    Eigen::Vector3d EffectiveGravity(bool imu_measures_g, double gravity_magnitude)
    {
        if (!std::isfinite(gravity_magnitude) || gravity_magnitude <= 0.0)
        {
            throw std::invalid_argument("gravity_magnitude must be finite and positive");
        }
        return imu_measures_g ? Eigen::Vector3d(0.0, 0.0, -gravity_magnitude)
                              : Eigen::Vector3d::Zero();
    }

} // namespace biped_legged_estimator

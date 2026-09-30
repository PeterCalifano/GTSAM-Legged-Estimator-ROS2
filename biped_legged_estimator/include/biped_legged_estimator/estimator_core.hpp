// Copyright (c) 2026, DFKI HyPer-2.
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file estimator_core.hpp
 * @brief Contact, visual, state, covariance, and timing contracts for the ROS estimator.
 * @note The fixed-size API assumes two physical feet, four corners per foot, and 20 joint
 *       coordinates for rigid- and point-foot Jacobians. Contact-anchor kinematics accepts
 *       a variable joint count.
 */

#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace biped_legged_estimator
{

    /**
     * Check whether two integer timestamps belong to the same association window.
     *
     * @param first_nanoseconds First native or canonical timestamp.
     * @param second_nanoseconds Second native or canonical timestamp.
     * @param tolerance_nanoseconds Inclusive non-negative association tolerance.
     * @return True when the absolute timestamp difference does not exceed the
     *         tolerance. A negative tolerance always returns false.
     */
    bool TimestampsWithinTolerance(std::int64_t first_nanoseconds, std::int64_t second_nanoseconds,
                                   std::int64_t tolerance_nanoseconds);

    inline constexpr std::size_t kJointCount = 20;
    inline constexpr std::size_t kPhysicalFootCount = 2;
    inline constexpr std::size_t kCornersPerFoot = 4;
    inline constexpr std::size_t kContactCount = kPhysicalFootCount * kCornersPerFoot;

    /** Data-time scheduler for touchdown-or-period contact observations. */
    class ContactMeasurementScheduler
    {
      public:
        explicit ContactMeasurementScheduler(std::int64_t period_nanoseconds = 100'000'000);

        /** Observe one strictly newer packet and return whether to admit it. */
        bool Schedule(std::int64_t timestamp_nanoseconds,
                      const std::array<bool, kPhysicalFootCount> &touchdown);

        /** Return the preceding admitted data timestamp, if any. */
        std::optional<std::int64_t> GetLastScheduledTimestamp() const;

      private:
        std::int64_t period_nanoseconds_;
        std::optional<std::int64_t> last_input_timestamp_;
        std::optional<std::int64_t> last_scheduled_timestamp_;
    };

    struct RigidTransform
    {
        Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
        Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
    };

    /** Invert a finite rigid transform, normalizing its quaternion. */
    RigidTransform InvertRigidTransform(const RigidTransform &a_P_b);

    /** Compose two finite rigid transforms in frame order. */
    RigidTransform ComposeRigidTransforms(const RigidTransform &a_P_b, const RigidTransform &b_P_c);

    /** Construct the fixed ROS camera-link-to-optical rotation. */
    RigidTransform MakeCameraLinkPCameraOptical();

    using ContactCovariance = Eigen::Matrix<double, 15, 15>;
    using CornerPositionCovariance = Eigen::Matrix<double, 12, 12>;
    using CornerPositionJacobian = Eigen::Matrix<double, 3 * kCornersPerFoot, kJointCount>;
    using FootVelocityJacobian = Eigen::Matrix<double, 3, kJointCount>;
    /** Right-local physical-foot pose Jacobian in angular-then-linear order. */
    using FootPoseJacobian = Eigen::Matrix<double, 6, kJointCount>;
    using PointContactPositionVelocityCovariance = Eigen::Matrix<double, 6, 6>;

    enum class ContactPositionGeometry
    {
        RigidCorners,
        FootOriginPoint,
        /// Relative IMU-to-foot pose with a right-local angular-then-linear residual.
        RelativeFootPose,
    };

    /** Point contact at the physical-foot frame origin. */
    struct PointFootKinematics
    {
        std::size_t foot_index{0};
        Eigen::Vector3d measured_point_imu{Eigen::Vector3d::Zero()};
        Eigen::Vector3d measured_point_velocity_imu{Eigen::Vector3d::Zero()};
        FootVelocityJacobian point_position_jacobian{FootVelocityJacobian::Zero()};
        FootVelocityJacobian point_velocity_position_jacobian{FootVelocityJacobian::Zero()};
        FootVelocityJacobian point_velocity_rate_jacobian{FootVelocityJacobian::Zero()};
    };

    /** Full contact-anchor kinematics for a variable-size ordered joint vector. */
    struct ContactAnchorKinematics
    {
        std::size_t foot_index{0};
        RigidTransform measured_imu_P_anchor;
        Eigen::MatrixXd body_pose_jacobian;
        Eigen::Vector3d measured_anchor_position_imu{Eigen::Vector3d::Zero()};
        Eigen::Vector3d measured_anchor_velocity_imu{Eigen::Vector3d::Zero()};
        Eigen::MatrixXd anchor_position_jacobian;
        Eigen::MatrixXd anchor_velocity_position_jacobian;
        Eigen::MatrixXd anchor_velocity_rate_jacobian;
    };

    struct RigidFootKinematics
    {
        std::size_t foot_index{0};
        std::array<Eigen::Vector3d, kCornersPerFoot> foot_corner_offsets;
        std::array<Eigen::Vector3d, kCornersPerFoot> measured_corners_imu;
        RigidTransform measured_imu_P_foot;
        /// FK derivative in the foot-local angular-then-linear tangent, per joint radian.
        FootPoseJacobian body_pose_jacobian{FootPoseJacobian::Zero()};
        Eigen::Vector3d measured_anchor_position_imu{Eigen::Vector3d::Zero()};
        Eigen::Vector3d measured_anchor_velocity_imu{Eigen::Vector3d::Zero()};
        CornerPositionJacobian corner_position_jacobian{CornerPositionJacobian::Zero()};
        FootVelocityJacobian anchor_position_jacobian{FootVelocityJacobian::Zero()};
        FootVelocityJacobian anchor_velocity_position_jacobian{FootVelocityJacobian::Zero()};
        FootVelocityJacobian anchor_velocity_rate_jacobian{FootVelocityJacobian::Zero()};
    };

    struct RigidFootMeasurement
    {
        std::size_t foot_index{0};
        bool touchdown{false};
        bool admit_contact_factor{true};
        std::array<Eigen::Vector3d, kCornersPerFoot> foot_corner_offsets;
        std::array<Eigen::Vector3d, kCornersPerFoot> measured_corners_imu;
        RigidTransform measured_imu_P_foot;
        Eigen::Vector3d measured_anchor_position_imu{Eigen::Vector3d::Zero()};
        Eigen::Vector3d measured_anchor_velocity_imu{Eigen::Vector3d::Zero()};
        Eigen::Vector3d measured_angular_velocity_imu{Eigen::Vector3d::Zero()};
        ContactCovariance covariance{ContactCovariance::Identity()};
    };

    /** One 6D foot-pose FK observation and its encoder-position Jacobian. */
    struct KinematicFootContactMeasurement
    {
        std::size_t foot_index{0};
        RigidTransform measured_imu_P_foot;
        Eigen::MatrixXd measured_imu_P_foot_jacobian;
    };

    /** Active feet observed at one native timestamp with one shared encoder draw. */
    struct KinematicContactReading
    {
        std::vector<KinematicFootContactMeasurement> active_contacts;
        Eigen::MatrixXd joint_position_covariance;
    };

    /** IMU-conditioned contacts observed at one native timestamp. */
    struct ImuConditionedContactReading
    {
        std::vector<RigidFootMeasurement> active_contacts;
    };

    using LeggedContactReading =
        std::variant<ImuConditionedContactReading, KinematicContactReading>;

    /**
     * @brief Propagate encoder and gyro uncertainty into the selected contact residual.
     * @param position_residual_covariance Independent position covariance in IMU axes (m^2).
     * @param attitude_residual_floor Independent right-local attitude sigma (rad), pose-only.
     * Zero adds no attitude variance. The full active residual covariance must still be
     * positive definite; singular FK configurations are rejected without implicit jitter.
     * @return Measurement with the joint residual covariance in its leading block.
     * @throws std::invalid_argument For malformed kinematics or noise parameters.
     * @throws std::runtime_error If the active covariance is not positive definite.
     */
    RigidFootMeasurement BuildRigidFootMeasurement(
        const RigidFootKinematics &kinematics, const Eigen::Vector3d &measured_angular_velocity_imu,
        const Eigen::Vector3d &estimated_gyroscope_bias, double joint_position_sigma,
        double joint_rate_sigma, double gyro_sample_sigma,
        const Eigen::Matrix3d &position_residual_covariance, double velocity_residual_floor,
        ContactPositionGeometry geometry = ContactPositionGeometry::RigidCorners,
        double attitude_residual_floor = 0.0);

    /**
     * Build one relative-pose conditioned contact from variable-size anchor FK.
     *
     * @param kinematics Pose, velocity, and joint Jacobians for one contact anchor.
     * @param measured_angular_velocity_imu Current gyroscope sample in IMU axes.
     * @param estimated_gyroscope_bias Current gyroscope-bias estimate.
     * @param joint_position_covariance Shared encoder covariance for this reading.
     * @param joint_rate_sigma Independent joint-rate standard deviation in rad/s.
     * @param gyro_sample_sigma Sampled gyroscope standard deviation in rad/s.
     * @param position_residual_covariance Independent position floor in IMU axes.
     * @param velocity_residual_floor Independent no-slip velocity floor in m/s.
     * @param attitude_residual_floor Independent right-local attitude floor in rad.
     * @param enable_velocity_constraint Whether the native factor uses no-slip rows.
     * @return A full relative-foot-pose measurement with preserved pose/velocity
     *         cross-covariance from the shared encoder draw.
     */
    RigidFootMeasurement BuildImuConditionedContactMeasurement(
        const ContactAnchorKinematics &kinematics,
        const Eigen::Vector3d &measured_angular_velocity_imu,
        const Eigen::Vector3d &estimated_gyroscope_bias,
        const Eigen::MatrixXd &joint_position_covariance, double joint_rate_sigma,
        double gyro_sample_sigma, const Eigen::Matrix3d &position_residual_covariance,
        double velocity_residual_floor, double attitude_residual_floor,
        bool enable_velocity_constraint);

    /** @brief Isotropic position-floor overload; position sigma is in metres. */
    RigidFootMeasurement BuildRigidFootMeasurement(
        const RigidFootKinematics &kinematics, const Eigen::Vector3d &measured_angular_velocity_imu,
        const Eigen::Vector3d &estimated_gyroscope_bias, double joint_position_sigma,
        double joint_rate_sigma, double gyro_sample_sigma, double position_residual_floor,
        double velocity_residual_floor,
        ContactPositionGeometry geometry = ContactPositionGeometry::RigidCorners,
        double attitude_residual_floor = 0.0);

    /** Convert a continuous white-noise density to covariance density. */
    double WhiteNoiseDensityCovariance(double noise_density);

    /** Convert a continuous white-noise density to sampled standard deviation. */
    double WhiteNoiseDensityToSampleSigma(double noise_density, double sample_interval_s);

    /** Match a first-order Gauss-Markov stationary sigma with a random walk. */
    double FirstOrderGaussMarkovToRandomWalkDensity(double stationary_sigma,
                                                    double time_constant_s);

    /** IMU navigation estimate and physical-foot positions in world coordinates. */
    struct EstimatorState
    {
        Eigen::Quaterniond world_R_imu{Eigen::Quaterniond::Identity()};
        Eigen::Vector3d world_p_imu{Eigen::Vector3d::Zero()};
        Eigen::Vector3d world_v_imu{Eigen::Vector3d::Zero()};
        Eigen::Vector3d gyroscope_bias{Eigen::Vector3d::Zero()};
        Eigen::Vector3d accelerometer_bias{Eigen::Vector3d::Zero()};
        std::vector<Eigen::Vector3d> world_footholds;
    };

    /**
     * Joint IMU-state covariance in `(R, p_local, v_local, b_a, b_g)` order.
     *
     * The navigation blocks use the right-local GTSAM NavState tangent and the
     * bias blocks use additive IMU-frame coordinates.
     */
    using NavigationStateCovariance = Eigen::Matrix<double, 15, 15>;

    /** Navigation covariance associated with one exact estimator timestamp. */
    struct TimestampedNavigationStateCovariance
    {
        std::int64_t timestamp_nanoseconds{0};
        NavigationStateCovariance covariance{NavigationStateCovariance::Zero()};
    };

    struct VisualTrackObservation
    {
        std::int64_t timestamp_nanoseconds{0};
        Eigen::Vector2d pixel{Eigen::Vector2d::Zero()};
    };

    struct ClosedVisualTrack
    {
        // Stable identity supplied by the geometric measurement source.
        std::uint64_t track_id{0};
        // Unique identity of this closed, one-shot smart-factor segment.
        std::uint64_t factor_id{0};
        std::vector<VisualTrackObservation> observations;
    };

    /** Graph representation selected for geometric feature observations. */
    enum class VisualFactorMode
    {
        TransientLandmark,
        SmartFactorReference,
    };

    /** One observation of an already promoted transient feature generation. */
    struct TransientVisualObservation
    {
        std::uint64_t generation_id{0};
        VisualTrackObservation observation;
    };

    /** Provisional-frontend output consumed by one transient graph update. */
    struct TransientVisualUpdate
    {
        std::vector<ClosedVisualTrack> candidates;
        std::vector<TransientVisualObservation> active_observations;
        std::vector<std::uint64_t> ended_generation_ids;
    };

    /** Initial point returned for diagnostics without becoming a persistent map. */
    struct InitializedVisualLandmark
    {
        std::uint64_t generation_id{0};
        std::uint64_t feature_key{0};
        std::int64_t timestamp_nanoseconds{0};
        Eigen::Vector3d initial_world_point{Eigen::Vector3d::Zero()};
        std::size_t views{0};
        double maximum_parallax_angle_rad{0.0};
        double condition_number{0.0};
        double normalized_reprojection_rms{0.0};
    };

    struct SmartProjectionSettings
    {
        double fx{0.0};
        double fy{0.0};
        double skew{0.0};
        double cx{0.0};
        double cy{0.0};
        RigidTransform imu_P_camera_optical;
        double pixel_sigma{1.0};
        std::size_t minimum_views{3};
        double rank_tolerance{1.0};
        double minimum_parallax_angle_rad{0.002617993877991494};
        double landmark_distance_threshold{15.0};
        double dynamic_outlier_rejection_threshold{5.0};
    };

    /** LOST initialization and explicit-point projection settings. */
    struct TransientProjectionSettings
    {
        double fx{0.0};
        double fy{0.0};
        double skew{0.0};
        double cx{0.0};
        double cy{0.0};
        RigidTransform imu_P_camera_optical;
        double pixel_sigma{1.0};
        std::size_t minimum_views{3};
        double lost_rank_tolerance{1.0e-9};
        double minimum_parallax_angle_rad{0.002617993877991494};
        double landmark_distance_threshold{15.0};
        double maximum_condition_number{1.0e10};
        double maximum_normalized_reprojection_error{5.0};
    };

    struct VisualUpdateStats
    {
        std::size_t received{0};
        std::size_t accepted{0};
        std::size_t promoted{0};
        std::size_t accepted_active_observations{0};
        std::size_t retired{0};
        std::size_t ended_before_promotion{0};
        std::size_t too_few_views{0};
        std::size_t duplicate_timestamp{0};
        std::size_t duplicate_track{0};
        std::size_t stale_timestamp{0};
        std::size_t degenerate{0};
        std::size_t low_parallax{0};
        std::size_t behind_camera{0};
        std::size_t far_point{0};
        std::size_t ill_conditioned{0};
        std::size_t outlier{0};
        std::size_t unknown_active_generation{0};
        std::vector<InitializedVisualLandmark> initialized_landmarks;
    };

    /** Integer-nanosecond advancement after one admitted graph keyframe. */
    struct KeyframeScheduleAdvance
    {
        std::int64_t next_boundary_nanoseconds{0};
        std::uint64_t scheduled_boundaries{0};
        std::uint64_t skipped_periods{0};
    };

    /**
     * Convert a contact-only endpoint rate into an exact integer period.
     *
     * @param rate_hz Finite positive schedule rate in hertz.
     * @return Rounded positive period in integer nanoseconds.
     * @throws std::invalid_argument If the rate is invalid or cannot map to a
     *         positive signed 64-bit nanosecond period.
     */
    std::int64_t ContactOnlyKeyframePeriodNanoseconds(double rate_hz);

    /**
     * Convert a visual-keyframe rate into an exact integer period.
     *
     * @param rate_hz Finite positive schedule rate in hertz.
     * @return Rounded positive period in integer nanoseconds.
     * @throws std::invalid_argument If the rate is invalid or cannot map to a
     *         positive signed 64-bit nanosecond period.
     */
    std::int64_t VisualKeyframePeriodNanoseconds(double rate_hz);

    /**
     * Advance a due data-time keyframe schedule after one admitted endpoint.
     *
     * @param next_boundary_nanoseconds Current scheduled boundary.
     * @param admitted_endpoint_nanoseconds Exact admitted IMU boundary.
     * @param period_nanoseconds Positive schedule period.
     * @return Next boundary and counts of reached and skipped periods.
     * @throws std::invalid_argument If the boundary is not due or inputs are
     *         invalid.
     * @throws std::overflow_error If the next boundary exceeds the timestamp
     *         range.
     */
    KeyframeScheduleAdvance AdvanceKeyframeSchedule(std::int64_t next_boundary_nanoseconds,
                                                    std::int64_t admitted_endpoint_nanoseconds,
                                                    std::int64_t period_nanoseconds);

    /** Counters returned by the native smoother after graph updates. */
    struct GraphDiagnostics
    {
        std::size_t integrated_imu_intervals{0};
        std::size_t joint_events{0};
        std::size_t rigid_contact_measurements{0};
        std::size_t unadmitted_contact_measurements{0};
        std::size_t qualified_contact_measurements{0};
        std::size_t discarded_contact_measurements{0};
        std::size_t submitted_contact_measurements{0};
        std::size_t pending_contact_candidate_measurements{0};
        std::size_t pending_qualified_contact_measurements{0};
        std::size_t contact_switches{0};
        std::size_t contact_gap_starts{0};
        std::size_t contact_chain_restarts{0};
        std::size_t active_values{0};
        std::size_t active_factors{0};
        std::size_t pending_values{0};
        std::size_t pending_factors{0};
        std::size_t smart_projection_factors{0};
        std::size_t transient_projection_factors{0};
        std::size_t active_transient_landmarks{0};
        std::size_t retiring_transient_landmarks{0};
        std::size_t initialized_transient_landmarks{0};
        std::size_t retired_transient_landmarks{0};
        std::size_t last_relinearized{0};
        std::size_t last_reeliminated{0};
        std::size_t last_marginalized{0};
        std::size_t total_marginalized{0};
        std::size_t optimizer_updates{0};
        std::size_t confirmed_contact_candidates{0};
        std::size_t discarded_contact_candidates{0};
        std::size_t delayed_contact_intervals{0};
        std::size_t peak_delayed_contact_intervals{0};
        std::size_t hartley_continuous_contact_intervals{0};
        std::size_t hartley_contact_switches{0};
        std::size_t hartley_contact_gap_starts{0};
        std::size_t hartley_contact_chain_restarts{0};
        std::size_t hartley_inserted_contact_states{0};
        std::size_t hartley_forward_kinematics_factors{0};
        std::size_t hartley_hybrid_contact_factors{0};
        std::optional<std::size_t> hartley_selected_foot;
    };

    struct BaseOutputState
    {
        Eigen::Quaterniond world_R_base{Eigen::Quaterniond::Identity()};
        Eigen::Vector3d world_p_base{Eigen::Vector3d::Zero()};
        Eigen::Vector3d world_v_base{Eigen::Vector3d::Zero()};
        Eigen::Vector3d world_angular_velocity{Eigen::Vector3d::Zero()};
    };

    /** ROS pose/twist covariance blocks for the converted base output. */
    struct BaseOutputCovariance
    {
        Eigen::Matrix<double, 6, 6> pose{Eigen::Matrix<double, 6, 6>::Zero()};
        Eigen::Matrix<double, 6, 6> twist{Eigen::Matrix<double, 6, 6>::Zero()};
    };

    /** Full base-state covariance in `(position_world, velocity_world,
     * attitude_base_local)` order. */
    using BasePvaCovariance = Eigen::Matrix<double, 9, 9>;

    BaseOutputState ConvertImuStateToBase(const EstimatorState &state,
                                          const RigidTransform &base_P_imu,
                                          const Eigen::Vector3d &measured_angular_velocity);

    /**
     * Transform one native IMU covariance into the published base pose and twist.
     *
     * Pose covariance uses ROS `(position_world, orientation_base_local)` order;
     * twist covariance uses `(linear_world, angular_world)` order. The sampled
     * gyroscope draw belongs to the output timestamp and is independent of the
     * preceding preintegrated interval.
     *
     * @param state Predicted IMU state at the output timestamp.
     * @param state_covariance Covariance for exactly `state` and its timestamp.
     * @param base_P_imu Fixed IMU pose in the base frame.
     * @param measured_angular_velocity Gyroscope sample at the output timestamp.
     * @param gyroscope_sample_sigma Standard deviation of that sampled gyroscope
     *        measurement.
     * @return Pose and twist covariance blocks in the published ROS conventions.
     * @throws std::invalid_argument If an input is non-finite, the covariance is
     *         not symmetric/positive semidefinite, or the sample sigma is invalid.
     * @throws std::runtime_error If the converted covariance is non-finite.
     */
    BaseOutputCovariance ConvertImuCovarianceToBase(
        const EstimatorState &state, const NavigationStateCovariance &state_covariance,
        const RigidTransform &base_P_imu, const Eigen::Vector3d &measured_angular_velocity,
        double gyroscope_sample_sigma);

    /**
     * Transform the native 15D graph marginal into the graph-posterior PVA
     * contract.
     *
     * All position, velocity, and attitude cross-blocks are preserved. The rigid
     * IMU-to-base lever arm and the independent endpoint gyroscope sample both
     * contribute to base velocity uncertainty.
     */
    BasePvaCovariance ConvertImuNavigationCovarianceToBasePva(
        const EstimatorState &state, const NavigationStateCovariance &state_covariance,
        const RigidTransform &base_P_imu, const Eigen::Vector3d &measured_angular_velocity,
        double gyroscope_sample_sigma);

    Eigen::Vector3d EffectiveGravity(bool imu_measures_g, double gravity_magnitude);

    enum class ISAM2Optimization
    {
        Dogleg,
        GaussNewton,
    };

    /** Contact formulation selected once for an estimator session. */
    enum class ContactFormulation
    {
        ImuConditioned,
        HartleyHybrid,
    };

    /** Native smoother and measurement-noise settings for one estimator session. */
    struct EstimatorParams
    {
        std::size_t num_physical_feet{kPhysicalFootCount};
        Eigen::Vector3d gravity{Eigen::Vector3d::Zero()};
        ContactFormulation contact_formulation{ContactFormulation::ImuConditioned};

        double sigma_gyro{8e-4};
        double sigma_acc{2e-2};
        double sigma_integration{1e-3};
        std::vector<double> joint_position_noise_std;
        Eigen::Matrix<double, 6, 6> contact_twist_covariance_density{
            Eigen::Matrix<double, 6, 6>::Zero()};
        double bias_acc_random_walk_sigma{5e-3};
        double bias_gyro_random_walk_sigma{1e-4};
        double initial_bias_acc_sigma{1.17287534e-4};
        double initial_bias_gyro_sigma{4.83456203e-6};
        Eigen::Vector3d prior_gyroscope_bias{Eigen::Vector3d::Zero()};
        Eigen::Vector3d prior_accelerometer_bias{Eigen::Vector3d::Zero()};
        double lag_seconds{1.0};
        std::size_t minimum_contact_episode_samples{3};
        bool enable_contact_velocity_constraint{true};
        bool enable_contact_pose_evolution{false};
        std::size_t contact_pose_evolution_endpoint_stride{1};

        double initial_rotation_sigma{0.1};
        double initial_position_sigma{0.1};
        double initial_velocity_sigma{0.1};
        std::size_t maximum_active_values{5000};
        std::size_t maximum_active_factors{5000};
        std::size_t maximum_pending_values{1000};
        std::size_t maximum_pending_factors{2000};
        ISAM2Optimization isam2_optimization{ISAM2Optimization::GaussNewton};
        std::size_t isam2_relinearize_skip{2};
        double isam2_relinearize_threshold{0.1};
        bool isam2_enable_partial_relinearization_check{true};
        std::string graph_inspection_output_directory;
        std::size_t graph_inspection_start_update{1};
        std::size_t graph_inspection_update_count{2};
        bool graph_inspection_print_to_console{false};
    };

} // namespace biped_legged_estimator

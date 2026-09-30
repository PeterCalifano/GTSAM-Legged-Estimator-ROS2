# Graph estimator consolidation

This plan tracks the native graph library and its ROS wrapper as separate review batches. Each
batch is built and checked against its own dependency boundary before staging. A staged batch
requires a separate commit review.

## `gtsam-space-nav`

- [x] Remove Hartley names from general contact and pose APIs (`2fc6f9f`).
- [ ] Review the remaining native graph and ROS interface changes in coherent batches.

## `GTSAM-Legged-Estimator-ROS2`

- [x] Review and stage the estimator-facing feature and health message package.
- [x] Commit the approved message package batch (`5764788`).
- [x] Reject the 42-file replacement-package batch after reviewing its file ownership,
  public headers, linkage, and formatting. It mixed runtime code with two sensor sources
  and a separate point-contact replay tool.
- [x] Review and stage the contact frontend, shared covariance/timing utilities, and
  numerical tests as the package foundation.
- [ ] Commit the approved foundation batch.
- [ ] Review and stage the lifecycle ROS node, private native smoother conversions,
  visual track manager, configuration, launch files, and focused behavior tests.
- [ ] Commit the approved lifecycle batch.
- [ ] Review and stage the synthetic and image feature sources with their direct tests.
- [ ] Review and stage the point-contact estimator and CSV replay separately.
- [ ] Review the legacy root-package removal and repository documentation against the
  installed replacement package. Keep focused tests and essential build/run docs;
  remove legacy code and benchmark artifacts that neither HyPer-2 nor Unitree G1 needs.
- [ ] Verify Unitree G1 joint mapping, frame names, launch parameters, and Cyclone DDS
  startup before claiming that repository cleanup preserves those runtime paths.
- [ ] Replace the temporary local interface package with `slam-primitives` contracts soon after
  the wrapper migration. Migrate publishers, subscribers, tests, and build dependencies together;
  remove local messages only after no consumer needs them.

The existing `slam_primitives_interfaces` feature messages are not wire-compatible with the
temporary `FeatureObservation` and `FeatureFrame`: they use 32-bit track IDs, have no quality
field, and represent termination on tracks rather than as frame-level ended IDs. Preserve the
current 64-bit generation identity, optical-frame timestamp, detector score, and explicit terminal
events when designing the replacement. `slam-primitives` has no graph or visual health messages
today; decide their destination before retiring the local package.

The wrapper currently builds against `gtsam_spacenav_interfaces` from the dirty native checkout.
Commit that native interface package before treating the ROS wrapper as releasable from clean
checkouts.

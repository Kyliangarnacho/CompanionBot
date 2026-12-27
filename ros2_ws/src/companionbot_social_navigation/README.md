# CompanionBot social navigation

One Jazzy Nav2 `Layer` consumes `/companionbot/rgbd/persons`. It has no camera,
tracker, TF publisher, motion publisher or actuator authority. Observation
positions remain visible torso surfaces. The bounded preference field does not
estimate a body centre or certify a personal-space boundary.

BASELINE retains the original Nav2 parameters. SHADOW adds the layer after
Inflation, publishes `social_layer/surface_costs` and `social_layer/status`, and
does not write the master. SOCIAL writes only max-combined costs <=252, preserves
unknown/physical occupancy, and marks the costmap non-current when observations
are unavailable. The bringup qualification gate currently blocks SOCIAL motion.

Each new frame replaces all surfaces. Both acquisition ROS age and same-boot
monotonic age must be <=200ms. Epoch/source/sequence, covariance, anchor and
acquisition-time TF are checked. Old and new world bounds are both updated;
TTL, invalidity, reset and rolling-window movement cannot keep old preferences.
Directional code additionally requires four consecutive valid samples and
speed >3 times the largest velocity sigma. It is disabled in the actual profile.

The policy extents are experimental distances from measured surfaces, including
robot footprint and uncertainty, rather than borrowed human-radius defaults.
See [the contract](../../../docs/SOCIAL_NAVIGATION.md) and the unique engineering
report in `models/minisegway/social_navigation/` for acceptance and limitations.

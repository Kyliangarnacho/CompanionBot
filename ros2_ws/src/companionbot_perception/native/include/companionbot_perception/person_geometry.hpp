#pragma once

#include <companionbot_interfaces/msg/person_detection.hpp>
#include <companionbot_interfaces/msg/person_observation.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

namespace companionbot::perception {
// Conservative visible-torso depth association. No actor/scene/truth input.
companionbot_interfaces::msg::PersonObservation associate_depth(
    const companionbot_interfaces::msg::PersonDetection& detection,
    const sensor_msgs::msg::Image& depth,
    const sensor_msgs::msg::CameraInfo& camera);
bool ambiguous_overlap(const companionbot_interfaces::msg::PersonDetection& a,
                       const companionbot_interfaces::msg::PersonDetection& b);
}  // namespace companionbot::perception

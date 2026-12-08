// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include <simple_planner/simple_planner.hpp>
#include <tf2_perception_msgs/tf2_perception_msgs.hpp>

// Object-handling part of SimplePlannerNode: turning the perceived object list into a stop point (slow objects)
// or a speed cap (all other objects) on the route-following trajectory, plus the RViz visualization of the
// explaining conflict.
// The pure geometry helpers used here live in simple_planner/object_geometry.hpp.

namespace simple_planner {

void SimplePlannerNode::resetObjectState(const std_msgs::msg::Header& target_header) {
  last_object_speed_cap_.reset();
  object_conflict_free_cycles_ = 0;
  clearObjectInteractionMarkers(target_header);
}

void SimplePlannerNode::clearObjectInteractionMarkers(const std_msgs::msg::Header& target_header) {
  if (!object_interaction_marker_pub_) {
    return;
  }

  visualization_msgs::msg::MarkerArray marker_array;
  const std::array<std::string, 3> namespaces = {"object_interaction_ego_safety_box", "object_interaction_ego_box",
                                                 "object_interaction_object_box"};
  int marker_id = 0;
  for (const auto& marker_namespace : namespaces) {
    visualization_msgs::msg::Marker marker;
    marker.header = target_header;
    marker.ns = marker_namespace;
    marker.id = marker_id++;
    marker.action = visualization_msgs::msg::Marker::DELETE;
    marker_array.markers.push_back(marker);
  }
  object_interaction_marker_pub_->publish(marker_array);
}

void SimplePlannerNode::publishObjectInteractionMarkers(const std_msgs::msg::Header& target_header,
                                                        const std::optional<ConflictSample>& conflict) {
  if (!object_interaction_marker_pub_) {
    return;
  }

  if (!publish_object_interaction_markers_ || !conflict.has_value()) {
    clearObjectInteractionMarkers(target_header);
    return;
  }

  visualization_msgs::msg::MarkerArray marker_array;
  auto make_box_marker = [&](const std::string& ns, int marker_id, const geometry_msgs::msg::Pose& pose, double length,
                             double width, double z, float r, float g, float b, float a) {
    visualization_msgs::msg::Marker marker;
    marker.header = target_header;
    marker.ns = ns;
    marker.id = marker_id;
    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose = pose;
    marker.pose.position.z = z;
    marker.scale.x = length;
    marker.scale.y = width;
    marker.scale.z = 0.08;
    marker.lifetime.sec = 0;
    marker.lifetime.nanosec = 500000000;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = a;
    marker_array.markers.push_back(marker);
  };

  const geometry_msgs::msg::Pose ego_pose = toPose(conflict->ego_box);
  const OrientedBox2D& ego_safety_box = conflict->ego_safety_box;
  const double ego_length = 2.0 * conflict->ego_box.half_length;
  const double ego_width = 2.0 * conflict->ego_box.half_width;
  make_box_marker("object_interaction_ego_safety_box", 0, toPose(ego_safety_box), 2.0 * ego_safety_box.half_length,
                  2.0 * ego_safety_box.half_width, 0.12, 1.0F, 0.55F, 0.0F, 0.28F);
  make_box_marker("object_interaction_ego_box", 1, ego_pose, ego_length, ego_width, 0.18, 1.0F, 0.0F, 0.0F, 0.55F);
  make_box_marker("object_interaction_object_box", 2, toPose(conflict->object_box), 2.0 * conflict->object_box.half_length,
                  2.0 * conflict->object_box.half_width, 0.24, 0.0F, 0.45F, 1.0F, 0.55F);

  object_interaction_marker_pub_->publish(marker_array);
}

std::vector<ObjectTrajectory> SimplePlannerNode::buildObjectTrajectories(const perception_msgs::msg::ObjectList& tf_object_list,
                                                                         const rclcpp::Time& stamp) const {
  std::vector<ObjectTrajectory> object_trajectories;
  for (const auto& object : tf_object_list.objects) {
    double object_width = 0.0;
    double object_length = 0.0;
    try {
      object_width = perception_msgs::object_access::getWidth(object);
      object_length = perception_msgs::object_access::getLength(object);
    } catch (const std::exception&) {
      object_width = 0.0;
      object_length = 0.0;
    }
    if (!std::isfinite(object_width) || object_width < kMinObjectWidth) object_width = kMinObjectWidth;
    if (!std::isfinite(object_length) || object_length < kMinObjectLength) object_length = kMinObjectLength;

    // Slow objects and objects without velocity information get a stop point instead of a speed cap.
    bool is_slow = true;
    try {
      is_slow = perception_msgs::object_access::getVelocityMagnitude(object.state) < object_stop_speed_threshold_;
    } catch (const std::exception&) {  // no velocity in state model -> keep is_slow
    }
    const TimedBox2D current = buildObjectSample(object.state, tf_object_list.header, stamp, object_length, object_width);

    auto add_static_object = [&]() {
      ObjectTrajectory trajectory;
      trajectory.id = object.id;
      trajectory.is_static = true;
      trajectory.stop_relevant = true;
      trajectory.current = current;
      trajectory.samples.push_back(current);
      object_trajectories.push_back(trajectory);
    };

    // Select predictions strictly above the probability threshold, or fall back to the single most likely one.
    std::vector<const perception_msgs::msg::ObjectStatePrediction*> selected_predictions;
    for (const auto& prediction : object.state_predictions) {
      if (prediction.probability > min_prediction_probability_) selected_predictions.push_back(&prediction);
    }
    if (selected_predictions.empty() && !object.state_predictions.empty()) {
      selected_predictions.push_back(
          &*std::max_element(object.state_predictions.begin(), object.state_predictions.end(),
                             [](const auto& lhs, const auto& rhs) { return lhs.probability < rhs.probability; }));
    }

    if (selected_predictions.empty()) {
      add_static_object();
      continue;
    }

    for (const auto* prediction : selected_predictions) {
      if (prediction == nullptr || prediction->states.empty()) {
        add_static_object();
        continue;
      }
      ObjectTrajectory trajectory;
      trajectory.id = object.id;
      trajectory.is_static = false;
      trajectory.current = current;
      trajectory.samples.reserve(prediction->states.size());
      for (const auto& state : prediction->states) {
        trajectory.samples.push_back(buildObjectSample(state, tf_object_list.header, stamp, object_length, object_width));
      }
      // Objects predicted to be slow on average (e.g. static predictions) get a stop point as well: a speed cap would only
      // shift the conflict beyond the trajectory horizon.
      const double predicted_distance = (trajectory.samples.back().box.center - current.box.center).norm();
      const double predicted_duration = trajectory.samples.back().t - current.t;
      trajectory.stop_relevant = is_slow || predicted_distance < object_stop_speed_threshold_ * predicted_duration;
      object_trajectories.push_back(trajectory);
    }
  }
  return object_trajectories;
}

std::optional<ConflictSample> SimplePlannerNode::firstConflict(const std::vector<SimplePathPoint>& ego_path,
                                                               const std::vector<ObjectTrajectory>& object_trajectories) const {
  if (ego_path.empty()) return std::nullopt;

  const auto& ego_offset_msg = ego_data_.state.reference_point.translation_to_geometric_center;
  const Eigen::Vector2d ego_center_offset(ego_offset_msg.x, ego_offset_msg.y);

  // Interpolates the ego bounding box and path coordinate along the (time-equidistant) path at relative time ego_t.
  auto ego_sample_at = [&](double ego_t) -> std::pair<OrientedBox2D, double> {
    const size_t idx = std::min(static_cast<size_t>(std::floor(std::max(ego_t, 0.0) / dt_)), ego_path.size() - 1);
    const size_t next_idx = std::min(idx + 1, ego_path.size() - 1);
    const double segment_start_t = dt_ * static_cast<double>(idx);
    const double alpha = next_idx > idx ? std::clamp((ego_t - segment_start_t) / dt_, 0.0, 1.0) : 0.0;
    const Eigen::Vector2d position = ego_path[idx].position + alpha * (ego_path[next_idx].position - ego_path[idx].position);
    Eigen::Vector2d heading = ego_path[next_idx].position - ego_path[idx].position;
    if (heading.squaredNorm() < 1e-9 && idx > 0) heading = ego_path[idx].position - ego_path[idx - 1].position;
    const double yaw = heading.squaredNorm() > 1e-9 ? wrap_angle_rad(std::atan2(heading.y(), heading.x())) : 0.0;
    const double s = ego_path[idx].s + alpha * (ego_path[next_idx].s - ego_path[idx].s);
    return {buildOrientedBox(position + rotate(ego_center_offset, yaw), yaw, ego_data_.length, ego_data_.width), s};
  };

  // Interpolates the ego bounding box at path coordinate s, clamped to the end of the path (requires two path points).
  auto ego_box_at_s = [&](double s) {
    const auto next = std::lower_bound(ego_path.begin() + 1, ego_path.end() - 1, s,
                                       [](const SimplePathPoint& point, double value) { return point.s < value; });
    const size_t next_idx = static_cast<size_t>(next - ego_path.begin());
    const size_t idx = next_idx - 1;
    const double ds = ego_path[next_idx].s - ego_path[idx].s;
    const double alpha = ds > 1e-9 ? std::clamp((s - ego_path[idx].s) / ds, 0.0, 1.0) : 1.0;
    const Eigen::Vector2d position = ego_path[idx].position + alpha * (ego_path[next_idx].position - ego_path[idx].position);
    Eigen::Vector2d heading = ego_path[next_idx].position - ego_path[idx].position;
    if (heading.squaredNorm() < 1e-9 && idx > 0) heading = ego_path[idx].position - ego_path[idx - 1].position;
    const double yaw = heading.squaredNorm() > 1e-9 ? wrap_angle_rad(std::atan2(heading.y(), heading.x())) : 0.0;
    return buildOrientedBox(position + rotate(ego_center_offset, yaw), yaw, ego_data_.length, ego_data_.width);
  };

  // Safety boxes of the ego vehicle at path coordinate ego_s. A positive longitudinal margin is applied along the path
  // instead of extending the box straight ahead: it follows curves and does not reach beyond the end of the path, i.e.
  // beyond a stop point the ego vehicle waits at. Negative margins shrink the box.
  auto safety_boxes_at = [&](const OrientedBox2D& ego_box, double ego_s) {
    std::vector<OrientedBox2D> safety_boxes = {expandBoxWithSafetyMargins(
        ego_box, std::min(object_longitudinal_safety_distance_, 0.0), object_lateral_safety_distance_)};
    if (object_longitudinal_safety_distance_ <= 0.0 || ego_path.size() < 2) return safety_boxes;

    // Boxes ahead at most one vehicle length apart cover the margin without gaps.
    const int n_ahead =
        ego_data_.length > 0.0 ? static_cast<int>(std::ceil(object_longitudinal_safety_distance_ / ego_data_.length)) : 1;
    for (int k = 1; k <= n_ahead; ++k) {
      const double s_ahead = std::min(ego_s + object_longitudinal_safety_distance_ * k / n_ahead, ego_path.back().s);
      if (s_ahead <= ego_s) break;
      safety_boxes.push_back(expandBoxWithSafetyMargins(ego_box_at_s(s_ahead), 0.0, object_lateral_safety_distance_));
    }
    return safety_boxes;
  };

  // Returns the first safety box that overlaps the object box, if any.
  auto overlapping_box = [](const std::vector<OrientedBox2D>& safety_boxes,
                            const OrientedBox2D& object_box) -> std::optional<OrientedBox2D> {
    for (const auto& safety_box : safety_boxes) {
      if (overlaps(safety_box, object_box)) return safety_box;
    }
    return std::nullopt;
  };

  const double check_dt = std::clamp(kObjectCollisionCheckDt, 0.01, dt_);
  const size_t last_segment_idx = ego_path.size() > 1 ? ego_path.size() - 2 : 0;
  double last_safe_t = 0.0;
  double last_safe_s = ego_path.front().s;

  // Moves last_safe_s towards the conflicting sample by bisection (down to the numerical tolerance also used for comparing
  // stop points), so that it follows the contact with the object box instead of the sampling grid (which moves with the
  // ego vehicle).
  auto refine_last_safe_s = [&](double conflict_t, double conflict_s, const OrientedBox2D& object_box) {
    while (conflict_s - last_safe_s > 1e-6) {
      const double mid_t = 0.5 * (last_safe_t + conflict_t);
      const auto [mid_box, mid_s] = ego_sample_at(mid_t);
      if (overlapping_box(safety_boxes_at(mid_box, mid_s), object_box)) {
        conflict_t = mid_t;
        conflict_s = mid_s;
      } else {
        last_safe_t = mid_t;
        last_safe_s = mid_s;
      }
    }
  };

  for (size_t i = 0; i <= last_segment_idx; ++i) {
    const double segment_start_t = dt_ * static_cast<double>(i);
    if (segment_start_t > trajectory_horizon_) break;
    const double segment_end_t = std::min(dt_ * static_cast<double>(i + 1), trajectory_horizon_);
    const int steps = std::max(1, static_cast<int>(std::ceil((segment_end_t - segment_start_t) / check_dt)));

    for (int step = 0; step <= steps; ++step) {
      const double ego_t =
          segment_start_t + (segment_end_t - segment_start_t) * static_cast<double>(step) / static_cast<double>(steps);
      const auto [ego_box, ego_s] = ego_sample_at(ego_t);
      const std::vector<OrientedBox2D> safety_boxes = safety_boxes_at(ego_box, ego_s);

      for (size_t trajectory_idx = 0; trajectory_idx < object_trajectories.size(); ++trajectory_idx) {
        const auto& object_trajectory = object_trajectories[trajectory_idx];
        if (object_trajectory.samples.empty()) continue;

        if (object_trajectory.is_static) {
          const auto& object_sample = object_trajectory.samples.front();
          if (const auto safety_box = overlapping_box(safety_boxes, object_sample.box)) {
            refine_last_safe_s(ego_t, ego_s, object_sample.box);
            return ConflictSample{object_trajectory.id, ego_box, *safety_box, object_sample.box,
                                  trajectory_idx,       ego_t,   last_safe_s};
          }
          continue;
        }

        for (size_t sample_idx = 0; sample_idx < object_trajectory.samples.size(); ++sample_idx) {
          const auto& object_sample = object_trajectory.samples[sample_idx];
          const TimedBox2D* next_sample =
              sample_idx + 1 < object_trajectory.samples.size() ? &object_trajectory.samples[sample_idx + 1] : nullptr;

          TimedBox2D timed_object_sample = object_sample;
          if (next_sample != nullptr && ego_t >= object_sample.t - object_interaction_time_window_ &&
              ego_t <= next_sample->t + object_interaction_time_window_) {
            if (ego_t >= object_sample.t && ego_t <= next_sample->t) {
              timed_object_sample = interpolateTimedBox(object_sample, *next_sample, ego_t);
            } else if (std::abs(ego_t - next_sample->t) < std::abs(ego_t - object_sample.t)) {
              timed_object_sample = *next_sample;
            }
          } else if (std::abs(ego_t - object_sample.t) > object_interaction_time_window_) {
            continue;
          }

          if (const auto safety_box = overlapping_box(safety_boxes, timed_object_sample.box)) {
            refine_last_safe_s(ego_t, ego_s, timed_object_sample.box);
            return ConflictSample{object_trajectory.id, ego_box, *safety_box, timed_object_sample.box,
                                  trajectory_idx,       ego_t,   last_safe_s};
          }
        }
      }
      last_safe_t = ego_t;
      last_safe_s = ego_s;
    }
  }
  return std::nullopt;
}

double SimplePlannerNode::objectStopS(const std::vector<SimplePathPoint>& ego_path,
                                      const ObjectTrajectory& object_trajectory,
                                      const ConflictSample& conflict) const {
  // Object boxes from the conflict back to the current object state.
  std::vector<TimedBox2D> boxes;
  for (auto sample = object_trajectory.samples.rbegin(); sample != object_trajectory.samples.rend(); ++sample) {
    if (sample->t <= conflict.t) boxes.push_back(*sample);
  }
  boxes.push_back(object_trajectory.current);

  // Move the stop point in front of each box as long as the box blocks the ego path up to the current stop point.
  double stop_s = conflict.last_safe_s;
  for (const auto& box : boxes) {
    ObjectTrajectory box_only;
    box_only.is_static = true;
    box_only.samples = {box};
    const std::optional<ConflictSample> spatial_conflict = firstConflict(ego_path, {box_only});
    if (!spatial_conflict.has_value() || spatial_conflict->last_safe_s > stop_s) break;
    stop_s = spatial_conflict->last_safe_s;
  }
  return stop_s;
}

void SimplePlannerNode::applyObjectConstraints(const std_msgs::msg::Header& target_header,
                                               std::vector<SimplePathPoint>& base_path_points,
                                               FollowRoutePlan& route_plan) {
  if (!consider_objects_ || !object_list_init_ || route_plan.path.points.empty() || base_path_points.empty()) {
    // Only forget the remembered speed cap if objects are disabled / never received; otherwise keep it
    // across cycles in which the route path happens to be empty.
    if (!consider_objects_ || !object_list_init_) {
      last_object_speed_cap_.reset();
      object_conflict_free_cycles_ = 0;
    }
    clearObjectInteractionMarkers(target_header);
    return;
  }

  const rclcpp::Time stamp(target_header.stamp);
  if (isMessageOutdated(object_list_.header, object_timeout_, stamp)) {
    std::string msg =
        "Object list is older than " + std::to_string(object_timeout_) + " seconds. Ignoring objects for this planning cycle.";
    setHealth(diagnostic_msgs::msg::DiagnosticStatus::WARN, msg, health_.key_value_pairs);
    RCLCPP_DEBUG(this->get_logger(), "%s", msg.c_str());
    resetObjectState(target_header);
    return;
  }
  if (object_list_.objects.empty()) {
    resetObjectState(target_header);
    return;
  }

  perception_msgs::msg::ObjectList tf_object_list = object_list_;
  if (requiresTransform(object_list_.header, target_header)) {
    try {
      tf_object_list = tf2_buffer_->transform(object_list_, target_header.frame_id, tf2_ros::fromMsg(target_header.stamp),
                                              fixed_over_time_frame_id_, tf2::durationFromSec(1.0));
    } catch (tf2::TransformException& ex) {
      std::string msg =
          "Object transformation is not available: " + std::string(ex.what()) + ". Ignoring objects for this planning cycle.";
      setHealth(diagnostic_msgs::msg::DiagnosticStatus::WARN, msg, health_.key_value_pairs);
      RCLCPP_WARN(this->get_logger(), "%s", msg.c_str());
      resetObjectState(target_header);
      return;
    }
  }

  // Optionally ignore objects whose center is behind the ego vehicle (vehicle frame, +x ahead).
  if (ignore_objects_behind_ego_) {
    tf_object_list.objects.erase(std::remove_if(tf_object_list.objects.begin(), tf_object_list.objects.end(),
                                                [](const auto& object) {
                                                  return perception_msgs::object_access::getCenterPosition(object.state).x < 0.0;
                                                }),
                                 tf_object_list.objects.end());
  }

  const std::vector<ObjectTrajectory> object_trajectories = buildObjectTrajectories(tf_object_list, stamp);
  if (object_trajectories.empty()) {
    resetObjectState(target_header);
    return;
  }

  double initial_speed_cap = 0.0;
  for (const auto& point : route_plan.path.points) initial_speed_cap = std::max(initial_speed_cap, point.v);
  if (v_ref_ >= 0.0) initial_speed_cap = std::max(initial_speed_cap, v_ref_ + v_offset_);

  // Start the search at the remembered cap and allow a single release step upwards once enough
  // conflict-free cycles have passed (hysteresis to avoid oscillating between speeds).
  const rclcpp::Time iteration_begin = rclcpp::Clock(RCL_SYSTEM_TIME).now();
  const double remembered_speed_cap = std::clamp(last_object_speed_cap_.value_or(initial_speed_cap), 0.0, initial_speed_cap);
  double search_start_speed_cap = remembered_speed_cap;
  bool attempted_release = false;
  if (last_object_speed_cap_.has_value() && search_start_speed_cap < initial_speed_cap &&
      object_conflict_free_cycles_ >= object_velocity_release_hysteresis_cycles_) {
    search_start_speed_cap = std::min(search_start_speed_cap + object_velocity_release_step_, initial_speed_cap);
    attempted_release = search_start_speed_cap > remembered_speed_cap + 1e-6;
  }

  // Step the speed cap down until the resampled path is conflict-free (or reaches zero). Conflicts with slow objects
  // instead truncate the path at a stop point in front of the conflict, like at a stop line.
  double speed_cap = search_start_speed_cap;
  size_t iteration_count = 0;
  std::optional<ConflictSample> last_conflict;
  std::optional<ConflictSample> stop_conflict;
  while (speed_cap > 0.0) {
    ++iteration_count;
    std::vector<SimplePathPoint> candidate_path =
        resamplePath(base_path_points, route_plan.stop_at_end, route_plan.offset_to_stop_line, &speed_cap);
    const std::optional<ConflictSample> conflict = firstConflict(candidate_path, object_trajectories);
    if (conflict.has_value()) {
      const ObjectTrajectory& conflict_trajectory = object_trajectories[conflict->trajectory_idx];
      if (conflict_trajectory.stop_relevant) {
        // Only if no existing stop (stop line, grid map, object) is closer; terminates, as the stop point only moves closer.
        const double stop_s = objectStopS(candidate_path, conflict_trajectory, *conflict);
        if (stop_s < base_path_points.back().s - (route_plan.stop_at_end ? route_plan.offset_to_stop_line : 0.0) - 1e-6) {
          base_path_points = truncatePathAtS(base_path_points, stop_s);
          route_plan.stop_at_end = true;
          route_plan.offset_to_stop_line = 0.0;
          route_plan.reason_to_stop = "Object stop point";
          stop_conflict = conflict;
          continue;
        }
      }
      last_conflict = conflict;
      speed_cap = std::max(speed_cap - object_velocity_reduction_step_, 0.0);
      continue;
    }

    const rclcpp::Time iteration_end = rclcpp::Clock(RCL_SYSTEM_TIME).now();
    publishObjectInteractionMarkers(target_header, speed_cap < initial_speed_cap ? last_conflict : stop_conflict);
    RCLCPP_DEBUG(this->get_logger(), "Object velocity iteration took %f ms (%zu iterations)",
                 (iteration_end - iteration_begin).seconds() * 1e3, iteration_count);

    last_object_speed_cap_ = speed_cap < initial_speed_cap ? std::optional<double>(speed_cap) : std::nullopt;

    // Hold a reduced cap for a few stable cycles before allowing the next release step upwards.
    if (speed_cap >= initial_speed_cap - 1e-6 || speed_cap + 1e-6 < search_start_speed_cap || attempted_release) {
      object_conflict_free_cycles_ = 0;
    } else {
      object_conflict_free_cycles_ = std::min(object_conflict_free_cycles_ + 1, object_velocity_release_hysteresis_cycles_);
    }

    if (speed_cap <= object_standstill_speed_threshold_) {
      health_.key_value_pairs.insert_or_assign("ObjectSpeedCap", std::to_string(speed_cap));
      if (last_conflict.has_value()) {
        health_.key_value_pairs.insert_or_assign("ReasonToStop", "Object conflict");
        health_.key_value_pairs.insert_or_assign("ObjectConflictId", std::to_string(last_conflict->object_id));
      }
      route_plan.path.points.clear();
      const std::string msg = "Object avoidance speed cap " + std::to_string(speed_cap) +
                              " m/s is at or below standstill threshold " + std::to_string(object_standstill_speed_threshold_) +
                              " m/s. Publishing standstill.";
      setHealth(diagnostic_msgs::msg::DiagnosticStatus::WARN, msg, health_.key_value_pairs);
      RCLCPP_WARN(this->get_logger(), "%s", msg.c_str());
      return;
    }

    route_plan.path.points = candidate_path;
    if (speed_cap < initial_speed_cap) {
      health_.key_value_pairs.insert_or_assign("ObjectSpeedCap", std::to_string(speed_cap));
      if (last_conflict.has_value()) {
        health_.key_value_pairs.insert_or_assign("ObjectConflictId", std::to_string(last_conflict->object_id));
      }
      RCLCPP_DEBUG(this->get_logger(), "Reduced reference speed cap to %f m/s to avoid object conflict", speed_cap);
    }
    return;
  }

  // Speed cap reached zero while still conflicting: publish standstill.
  route_plan.path.points = resamplePath(base_path_points, route_plan.stop_at_end, route_plan.offset_to_stop_line, &speed_cap);
  const rclcpp::Time iteration_end = rclcpp::Clock(RCL_SYSTEM_TIME).now();
  RCLCPP_DEBUG(this->get_logger(), "Object velocity iteration took %f ms (%zu iterations)",
               (iteration_end - iteration_begin).seconds() * 1e3, iteration_count);
  last_object_speed_cap_ = speed_cap;
  const std::optional<ConflictSample> standstill_conflict = firstConflict(route_plan.path.points, object_trajectories);
  if (standstill_conflict.has_value()) {
    health_.key_value_pairs.insert_or_assign("ObjectSpeedCap", std::to_string(speed_cap));
    health_.key_value_pairs.insert_or_assign("ReasonToStop", "Object conflict");
    health_.key_value_pairs.insert_or_assign("ObjectConflictId", std::to_string(standstill_conflict->object_id));
    last_conflict = standstill_conflict;
    object_conflict_free_cycles_ = 0;
    const std::string msg = "Reduced reference speed cap to 0.0 m/s; object " + std::to_string(standstill_conflict->object_id) +
                            " still conflicts at standstill. Publishing standstill.";
    setHealth(diagnostic_msgs::msg::DiagnosticStatus::WARN, msg, health_.key_value_pairs);
    RCLCPP_WARN(this->get_logger(), "%s", msg.c_str());
  } else {
    object_conflict_free_cycles_ = std::min(object_conflict_free_cycles_ + 1, object_velocity_release_hysteresis_cycles_);
    health_.key_value_pairs.insert_or_assign("ObjectSpeedCap", std::to_string(speed_cap));
    if (last_conflict.has_value()) {
      health_.key_value_pairs.insert_or_assign("ReasonToStop", "Object conflict");
      health_.key_value_pairs.insert_or_assign("ObjectConflictId", std::to_string(last_conflict->object_id));
    }
    const std::string msg = "Reduced reference speed cap to 0.0 m/s to avoid object conflict. Publishing standstill.";
    setHealth(diagnostic_msgs::msg::DiagnosticStatus::WARN, msg, health_.key_value_pairs);
    RCLCPP_WARN(this->get_logger(), "%s", msg.c_str());
  }
  publishObjectInteractionMarkers(target_header, last_conflict);
  route_plan.path.points.clear();
}

}  // namespace simple_planner

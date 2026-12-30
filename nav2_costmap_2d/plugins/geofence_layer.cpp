// Copyright (c) 2026, Aniruddh Yelluri
// Copyright (c) 2026, Lautaro Petrigh
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "nav2_costmap_2d/geofence_layer.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

PLUGINLIB_EXPORT_CLASS(nav2_costmap_2d::GeofenceLayer, nav2_costmap_2d::Layer)

using rcl_interfaces::msg::ParameterType;

namespace nav2_costmap_2d
{

namespace
{
struct MapGeometry
{
  double origin_x;
  double origin_y;
  unsigned int size_x;
  unsigned int size_y;
};

bool isValidPolygon(const std::vector<geometry_msgs::msg::Point> & points)
{
  return points.size() >= 3 && std::all_of(
    points.begin(), points.end(),
    [](const auto & point) {return std::isfinite(point.x) && std::isfinite(point.y);});
}

/// Compute the bounding box, or std::nullopt if the polygon is invalid or has no area to cover.
std::optional<WorldBounds> computeBounds(const std::vector<geometry_msgs::msg::Point> & points)
{
  if (!isValidPolygon(points)) {
    return std::nullopt;
  }
  const auto [min_x, max_x] = std::minmax_element(
    points.begin(), points.end(), [](const auto & a, const auto & b) {return a.x < b.x;});
  const auto [min_y, max_y] = std::minmax_element(
    points.begin(), points.end(), [](const auto & a, const auto & b) {return a.y < b.y;});
  if (min_x->x == max_x->x || min_y->y == max_y->y) {
    return std::nullopt;
  }
  return WorldBounds{min_x->x, min_y->y, max_x->x, max_y->y};
}

/// Parse global-frame vertices using the costmap footprint syntax.
std::optional<WorldBounds> parsePolygon(const std::string & polygon)
{
  std::vector<geometry_msgs::msg::Point> points;
  if (!makeFootprintFromString(polygon, points)) {
    return std::nullopt;
  }
  return computeBounds(points);
}

/// Snap the bounds outward to the grid, or std::nullopt if it would exceed max_cells.
std::optional<MapGeometry> computeMapGeometry(
  const WorldBounds & bounds, double resolution, int64_t max_cells)
{
  const double first_x = std::floor(bounds.min_x / resolution);
  const double first_y = std::floor(bounds.min_y / resolution);
  const double cells_x = std::ceil(bounds.max_x / resolution) - first_x;
  const double cells_y = std::ceil(bounds.max_y / resolution) - first_y;
  // Negated so that a NaN from an unset (zero) resolution is rejected too.
  if (!(cells_x * cells_y <= static_cast<double>(max_cells))) {
    return std::nullopt;
  }
  return MapGeometry{
    first_x * resolution, first_y * resolution,
    static_cast<unsigned int>(cells_x), static_cast<unsigned int>(cells_y)};
}
}  // namespace

void
GeofenceLayer::onInitialize()
{
  global_frame_ = layered_costmap_->getGlobalFrameID();
  const auto & plugins = *layered_costmap_->getPlugins();
  if (!plugins.empty() && plugins.front().get() != this) {
    throw std::runtime_error{"GeofenceLayer must be the first costmap plugin"};
  }
  if (layered_costmap_->isRolling()) {
    throw std::runtime_error{"GeofenceLayer only supports non-rolling global costmaps"};
  }

  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"GeofenceLayer: Failed to lock node"};
  }
  enabled_ = node->declare_or_get_parameter(name_ + ".enabled", true);
  node->get_parameter("transform_tolerance", transform_tolerance_);

  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  descriptor.description = "Maximum cells per grid. Each master grid uses one byte per cell.";
  max_cells_ = node->declare_or_get_parameter<int64_t>(
    name_ + ".max_cells", 4096 * 4096, descriptor);
  if (max_cells_ <= 0 || max_cells_ > std::numeric_limits<int>::max()) {
    throw std::runtime_error{"GeofenceLayer: max_cells must fit a positive signed grid index"};
  }

  const auto polygon = node->declare_or_get_parameter(name_ + ".fence_polygon", std::string(""));
  if (polygon.empty() || polygon == "[]") {
    configured_polygon_ = polygon;
  } else {
    loadPolygon(polygon);
  }
  setCurrent(!enabled_ || !resize_pending_);
}

void
GeofenceLayer::loadPolygon(const std::string & polygon)
{
  const auto bounds = parsePolygon(polygon);
  if (!bounds) {
    throw std::runtime_error{"GeofenceLayer: Invalid fence_polygon: " + polygon};
  }
  std::lock_guard<Costmap2D::mutex_t> lock(*layered_costmap_->getCostmap()->getMutex());
  if (const auto rejection = checkFence(*bounds)) {
    throw std::runtime_error{"GeofenceLayer: Invalid fence_polygon: " + *rejection};
  }
  queueFence(*bounds);
  configured_polygon_ = polygon;
}

std::optional<std::string>
GeofenceLayer::checkFence(const WorldBounds & bounds) const
{
  if (layered_costmap_->isSizeLocked()) {
    return "the costmap size is locked by another layer";
  }
  const double resolution = layered_costmap_->getCostmap()->getResolution();
  if (!computeMapGeometry(bounds, resolution, max_cells_)) {
    return "the fence exceeds max_cells";
  }
  return std::nullopt;
}

void
GeofenceLayer::queueFence(const WorldBounds & bounds)
{
  fence_bounds_ = bounds;
  resize_pending_ = true;
  setCurrent(!enabled_);
}

void
GeofenceLayer::activate()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"GeofenceLayer: Failed to lock node"};
  }

  // Parameters may have changed while inactive, when no callback was registered.
  // Replaying an unchanged polygon would undo a later service request.
  const bool enabled = node->get_parameter(name_ + ".enabled").as_bool();
  const auto polygon = node->get_parameter(name_ + ".fence_polygon").as_string();
  if (polygon != configured_polygon_) {
    try {
      loadPolygon(polygon);
    } catch (const std::runtime_error & e) {
      RCLCPP_ERROR(logger_, "%s. Ignoring fence update.", e.what());
    }
  }
  {
    std::lock_guard<Costmap2D::mutex_t> lock(*layered_costmap_->getCostmap()->getMutex());
    enabled_ = enabled;
    setCurrent(!enabled_ || !resize_pending_);
  }

  set_fence_service_ = node->create_service<nav2_msgs::srv::SetFence>(
    name_ + "/set_fence",
    std::bind(&GeofenceLayer::setFenceCallback, this, std::placeholders::_2, std::placeholders::_3),
    callback_group_);

  // Add callbacks for dynamic parameters
  post_set_params_handler_ = node->add_post_set_parameters_callback(
    std::bind(&GeofenceLayer::updateParametersCallback, this, std::placeholders::_1));
  on_set_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(&GeofenceLayer::validateParameterUpdatesCallback, this, std::placeholders::_1));
}

void
GeofenceLayer::deactivate()
{
  set_fence_service_.reset();
  {
    std::lock_guard<Costmap2D::mutex_t> lock(*layered_costmap_->getCostmap()->getMutex());
    setCurrent(true);
  }

  auto node = node_.lock();
  if (post_set_params_handler_ && node) {
    node->remove_post_set_parameters_callback(post_set_params_handler_.get());
  }
  post_set_params_handler_.reset();
  if (on_set_params_handler_ && node) {
    node->remove_on_set_parameters_callback(on_set_params_handler_.get());
  }
  on_set_params_handler_.reset();
}

void
GeofenceLayer::setFenceCallback(
  const std::shared_ptr<nav2_msgs::srv::SetFence::Request> request,
  std::shared_ptr<nav2_msgs::srv::SetFence::Response> response)
{
  response->success = false;
  std::string error;
  const auto fence = transformToGlobalFrame(request->fence, error);
  if (!fence) {
    response->message = "Unable to transform fence: " + error;
    return;
  }
  const auto bounds = computeBounds(toPointVector(fence->polygon));
  if (!bounds) {
    response->message = "Fence needs at least three finite points spanning a non-zero area";
    return;
  }

  std::lock_guard<Costmap2D::mutex_t> lock(*layered_costmap_->getCostmap()->getMutex());
  if (!enabled_) {
    response->message = "GeofenceLayer is disabled";
    return;
  }
  if (const auto rejection = checkFence(*bounds)) {
    response->message = "Fence rejected: " + *rejection;
    return;
  }
  queueFence(*bounds);
  response->success = true;
  response->message = "Fence accepted, it will be applied on the next costmap update";
}

std::optional<geometry_msgs::msg::PolygonStamped>
GeofenceLayer::transformToGlobalFrame(
  const geometry_msgs::msg::PolygonStamped & fence, std::string & error) const
{
  const auto & frame = fence.header.frame_id;
  if (frame.empty() || frame == global_frame_) {
    return fence;
  }
  const auto transform = transform_manager_->getStampedTransform(
    global_frame_, frame, rclcpp::Time(fence.header.stamp), transform_tolerance_, &error);
  if (!transform) {
    return std::nullopt;
  }
  geometry_msgs::msg::PolygonStamped transformed;
  tf2::doTransform(fence, transformed, *transform);
  return transformed;
}

void
GeofenceLayer::matchSize()
{
  if (fence_bounds_) {
    resize_pending_ = true;
    setCurrent(!enabled_);
  }
}

void
GeofenceLayer::updateBounds(
  double, double, double,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_ || !resize_pending_) {
    return;
  }
  // Resolution and size ownership can change after a fence is accepted.
  if (const auto rejection = checkFence(*fence_bounds_)) {
    RCLCPP_ERROR(
      logger_, "Fence not applied, the costmap keeps its current bounds: %s",
      rejection->c_str());
    resize_pending_ = false;
    setCurrent(true);
    return;
  }

  auto * master = layered_costmap_->getCostmap();
  const auto geometry = computeMapGeometry(*fence_bounds_, master->getResolution(), max_cells_);
  // Grid alignment can introduce a one-ULP rounding difference.
  const auto same_origin = [resolution = master->getResolution()](double a, double b) {
      return a == b || (std::nextafter(a, b) == b && std::abs(a - b) < resolution / 2);
    };
  if (master->getSizeInCellsX() != geometry->size_x ||
    master->getSizeInCellsY() != geometry->size_y ||
    !same_origin(master->getOriginX(), geometry->origin_x) ||
    !same_origin(master->getOriginY(), geometry->origin_y))
  {
    layered_costmap_->resizeMap(
      geometry->size_x, geometry->size_y, master->getResolution(),
      geometry->origin_x, geometry->origin_y, false);
    *min_x = std::min(*min_x, geometry->origin_x);
    *min_y = std::min(*min_y, geometry->origin_y);
    *max_x = std::max(*max_x, geometry->origin_x + master->getSizeInMetersX());
    *max_y = std::max(*max_y, geometry->origin_y + master->getSizeInMetersY());
  }
  // resizeMap() calls matchSize() on this layer too.
  resize_pending_ = false;
  setCurrent(true);
}

rcl_interfaces::msg::SetParametersResult
GeofenceLayer::validateParameterUpdatesCallback(const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();
    if (param_name.find(name_ + ".") != 0) {
      continue;
    }

    if (param_name == name_ + "." + "max_cells") {
      result.successful = false;
      result.reason = "max_cells is not a dynamic parameter";
    } else if (param_type == ParameterType::PARAMETER_STRING &&  // NOLINT
      param_name == name_ + "." + "fence_polygon")
    {
      const auto bounds = parsePolygon(parameter.as_string());
      std::lock_guard<Costmap2D::mutex_t> lock(*layered_costmap_->getCostmap()->getMutex());
      if (!bounds) {
        result.successful = false;
        result.reason = "fence_polygon is not a valid polygon";
      } else if (const auto rejection = checkFence(*bounds)) {
        result.successful = false;
        result.reason = *rejection;
      }
    }
  }
  if (!result.successful) {
    RCLCPP_WARN(logger_, "Rejecting parameter update: %s.", result.reason.c_str());
  }
  return result;
}

void
GeofenceLayer::updateParametersCallback(const std::vector<rclcpp::Parameter> & parameters)
{
  std::lock_guard<Costmap2D::mutex_t> lock(*layered_costmap_->getCostmap()->getMutex());

  for (const auto & parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();
    if (param_name.find(name_ + ".") != 0) {
      continue;
    }

    if (param_type == ParameterType::PARAMETER_BOOL && param_name == name_ + "." + "enabled") {
      enabled_ = parameter.as_bool();
      setCurrent(!enabled_ || !resize_pending_);
    } else if (param_type == ParameterType::PARAMETER_STRING &&  // NOLINT
      param_name == name_ + "." + "fence_polygon")
    {
      if (const auto bounds = parsePolygon(parameter.as_string())) {
        queueFence(*bounds);
        configured_polygon_ = parameter.as_string();
      }
    }
  }
}

}  // namespace nav2_costmap_2d

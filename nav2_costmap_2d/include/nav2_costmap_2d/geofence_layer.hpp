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

#ifndef NAV2_COSTMAP_2D__GEOFENCE_LAYER_HPP_
#define NAV2_COSTMAP_2D__GEOFENCE_LAYER_HPP_

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_msgs/srv/set_fence.hpp"
#include "nav2_ros_common/service_server.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp/parameter.hpp"

namespace nav2_costmap_2d
{

/**
 * @struct WorldBounds
 * @brief Axis-aligned bounds in the global frame, in meters
 */
struct WorldBounds
{
  double min_x;
  double min_y;
  double max_x;
  double max_y;
};

/**
 * @class GeofenceLayer
 * @brief Size a non-rolling costmap to the bounding box of a supplied polygon.
 *
 * Load first so later layers see the new grid. The layer restores the fence after a resize
 * without locking its size or marking obstacles. The upper grid edges are exclusive.
 * The read-only max_cells parameter limits each grid (default 16,777,216 cells).
 * An empty startup polygon leaves the map unchanged. Changes made while inactive are
 * checked on activation, which keeps the previous fence if the polygon is invalid. The
 * set_fence service is only available while active. Disabled layers retain the fence
 * until enabled.
 */
class GeofenceLayer : public Layer
{
public:
  GeofenceLayer() = default;
  ~GeofenceLayer() override = default;

  /**
   * @brief Initialization process of layer on startup
   */
  void onInitialize() override;

  /**
   * @brief Activate this layer, offering the set_fence service
   */
  void activate() override;

  /**
   * @brief Deactivate this layer, keeping the accepted fence
   */
  void deactivate() override;

  /**
   * @brief Queue the fence again after the master costmap was resized
   */
  void matchSize() override;

  /**
   * @brief Reset this layer, which holds no costs to clear
   */
  void reset() override {}

  /**
   * @brief If clearing operations should be processed on this layer or not
   */
  bool isClearable() override {return false;}

  /**
   * @brief Resize the master costmap to a pending fence, before later layers update
   * @param robot_x X pose of robot
   * @param robot_y Y pose of robot
   * @param robot_yaw Robot orientation
   * @param min_x X min map coord of the window to update
   * @param min_y Y min map coord of the window to update
   * @param max_x X max map coord of the window to update
   * @param max_y Y max map coord of the window to update
   */
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;

  /**
   * @brief This layer writes no costs
   */
  void updateCosts(Costmap2D &, int, int, int, int) override {}

protected:
  /**
   * @brief Service callback queueing a fence for the next costmap update
   * @param request Fence polygon, in any frame TF can resolve to the global frame
   * @param response Whether the fence was accepted, and why not otherwise
   */
  void setFenceCallback(
    const std::shared_ptr<nav2_msgs::srv::SetFence::Request> request,
    std::shared_ptr<nav2_msgs::srv::SetFence::Response> response);

private:
  /**
   * @brief Queue the configured polygon for the next costmap update
   * @param polygon Global-frame vertices, format should be bracketed array of arrays of floats, like so: [[1.0, 2.2], [3.3, 4.2], ...]
   * @throws std::runtime_error if the polygon cannot be used
   */
  void loadPolygon(const std::string & polygon);

  /**
   * @brief Check whether the costmap can be resized to a fence, without changing any state
   * @note The caller must hold the master costmap mutex
   * @param bounds Fence bounds in the global frame
   * @return Why the fence cannot be applied, or std::nullopt if it can
   */
  std::optional<std::string> checkFence(const WorldBounds & bounds) const;

  /**
   * @brief Store a checked fence, to be applied on the next costmap update
   * @note The caller must hold the master costmap mutex
   * @param bounds Fence bounds in the global frame
   */
  void queueFence(const WorldBounds & bounds);

  /**
   * @brief Transform a fence to the global frame
   * @param fence Fence polygon in its own frame
   * @param error Set to the TF error on failure
   * @return The transformed fence, or std::nullopt on failure
   */
  std::optional<geometry_msgs::msg::PolygonStamped> transformToGlobalFrame(
    const geometry_msgs::msg::PolygonStamped & fence, std::string & error) const;

  /**
   * @brief Validate incoming parameter updates before applying them
   * @param parameters List of parameters that may be updated
   * @return Whether the update is accepted
   */
  rcl_interfaces::msg::SetParametersResult validateParameterUpdatesCallback(
    const std::vector<rclcpp::Parameter> & parameters);

  /**
   * @brief Apply parameter updates after validation
   * @param parameters List of parameters that have been updated
   */
  void updateParametersCallback(const std::vector<rclcpp::Parameter> & parameters);

  std::optional<WorldBounds> fence_bounds_;
  bool resize_pending_{false};
  int64_t max_cells_{0};
  std::string configured_polygon_;
  std::string global_frame_;
  double transform_tolerance_{0.0};

  nav2::ServiceServer<nav2_msgs::srv::SetFence>::SharedPtr set_fence_service_;

  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr post_set_params_handler_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_params_handler_;
};

}  // namespace nav2_costmap_2d

#endif  // NAV2_COSTMAP_2D__GEOFENCE_LAYER_HPP_

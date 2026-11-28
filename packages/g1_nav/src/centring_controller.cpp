// A local controller for the G1 that treats the global route as a suggestion.
//
// Every cycle it
//   1. takes the next couple of metres of the route,
//   2. slides each point sideways to where the local costmap is cheapest, which is the
//      middle of a corridor or doorway, and smooths the result,
//   3. walks towards a point a little way along that corrected route, sideways if need
//      be (the G1 can), while turning to face along it,
//   4. picks a speed from how sharply the route bends, how much room there is and how far
//      the goal is, and
//   5. refuses any command that would bring the body into an obstacle within a second.
//
// A route that cuts a corner therefore still gets walked through the middle of the gap.
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

namespace g1_nav
{

struct Point
{
  double x, y;
};

static double wrap(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

class CentringController : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    node_ = parent;
    auto node = node_.lock();
    name_ = name;
    tf_ = tf;
    costmap_ros_ = costmap_ros;
    logger_ = node->get_logger();
    clock_ = node->get_clock();
    auto declare = [&](const std::string & key, double value) {
        nav2_util::declare_parameter_if_not_declared(node, name_ + "." + key, rclcpp::ParameterValue(value));
        return node->get_parameter(name_ + "." + key).as_double();
      };
    max_speed_ = declare("max_speed", 0.8);              // forward cruising speed (m/s)
    min_speed_ = declare("min_speed", 0.25);             // slowest it walks while still making progress
    max_backward_ = declare("max_backward", 0.3);
    max_sideways_ = declare("max_sideways", 0.35);
    max_turn_ = declare("max_turn", 0.8);                // rad/s
    acceleration_ = declare("acceleration", 0.8);        // m/s^2 the walking policy follows
    lookahead_ = declare("lookahead", 0.6);              // aim this far along the corrected route (m)
    horizon_ = declare("horizon", 2.0);                  // length of route that is corrected (m)
    shift_range_ = declare("shift_range", 0.4);          // how far sideways a route point may slide (m)
    turn_gain_ = declare("turn_gain", 2.0);              // rad/s of turn per rad of heading error
    bend_slowdown_ = declare("bend_slowdown", 1.2);      // larger slows more for bends
    stop_slope_ = declare("stop_slope", 0.65);           // stopping distance = slope * speed - offset
    stop_offset_ = declare("stop_offset", 0.18);
    goal_deceleration_ = declare("goal_deceleration", 0.5);
    check_time_ = declare("check_time", 1.0);            // seconds of motion checked for collision
    speed_limit_ = max_speed_;
    local_plan_ = node->create_publisher<nav_msgs::msg::Path>("local_plan", 1);
  }

  void cleanup() override {local_plan_.reset();}
  void activate() override {local_plan_->on_activate();}
  void deactivate() override {local_plan_->on_deactivate();}

  void setPlan(const nav_msgs::msg::Path & path) override {plan_ = path;}

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override
  {
    if (speed_limit <= 0) {
      speed_limit_ = max_speed_;
    } else {
      speed_limit_ = percentage ? max_speed_ * speed_limit / 100.0 : speed_limit;
    }
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * /*goal_checker*/) override
  {
    costmap_ = costmap_ros_->getCostmap();
    readInflation();
    const double x = pose.pose.position.x, y = pose.pose.position.y;
    const double yaw = tf2::getYaw(pose.pose.orientation);

    std::vector<Point> route = routeAhead(pose);
    if (route.size() < 2) {
      throw nav2_core::PlannerException("G1 controller: no route ahead of the robot");
    }
    const double goal_distance = remaining_;
    std::vector<Point> centred = centre(route);
    publish(centred, pose.header);

    // Aim at the point `lookahead_` along the corrected route.
    Point target = centred.back();
    double travelled = 0, heading = yaw;
    for (size_t i = 1; i < centred.size(); ++i) {
      travelled += std::hypot(centred[i].x - centred[i - 1].x, centred[i].y - centred[i - 1].y);
      if (travelled >= lookahead_) {
        target = centred[i];
        heading = std::atan2(centred[i].y - centred[i - 1].y, centred[i].x - centred[i - 1].x);
        break;
      }
      heading = std::atan2(centred[i].y - centred[i - 1].y, centred[i].x - centred[i - 1].x);
    }

    // Speed: slower for bends, for little room and when the goal is near.
    double bend = 0, tightest = std::numeric_limits<double>::max(), along = 0;
    const double first = std::atan2(centred[1].y - centred[0].y, centred[1].x - centred[0].x);
    for (size_t i = 1; i < centred.size() && along < 1.2; ++i) {
      along += std::hypot(centred[i].x - centred[i - 1].x, centred[i].y - centred[i - 1].y);
      const double direction = std::atan2(centred[i].y - centred[i - 1].y, centred[i].x - centred[i - 1].x);
      bend = std::max(bend, std::fabs(wrap(direction - first)));
      tightest = std::min(tightest, gap(centred[i].x, centred[i].y));
    }
    double speed = std::min(speed_limit_, max_speed_) / (1.0 + bend_slowdown_ * bend);
    speed = std::min(speed, (tightest + stop_offset_) / stop_slope_);
    speed = std::min(speed, std::sqrt(2.0 * goal_deceleration_ * std::max(goal_distance, 0.0)) + 0.05);
    speed = std::max(speed, std::min(min_speed_, goal_distance));
    const double now_speed = std::hypot(velocity.linear.x, velocity.linear.y);
    speed = std::min(speed, now_speed + acceleration_ * 0.25);   // do not ask for more than the legs can add

    // Walk towards the target in the robot's own frame; turn to face along the route.
    const double bearing = wrap(std::atan2(target.y - y, target.x - x) - yaw);
    const double heading_error = wrap(heading - yaw);
    double vx = speed * std::cos(bearing), vy = speed * std::sin(bearing);
    // Keep the direction but fit inside what the legs can do in each axis.
    double fit = 1.0;
    if (vx > max_speed_) {fit = std::min(fit, max_speed_ / vx);}
    if (vx < -max_backward_) {fit = std::min(fit, max_backward_ / -vx);}
    if (std::fabs(vy) > max_sideways_) {fit = std::min(fit, max_sideways_ / std::fabs(vy));}
    vx *= fit;
    vy *= fit;
    double wz = std::clamp(turn_gain_ * heading_error, -max_turn_, max_turn_);

    // Safety: would this command put the body into an obstacle within `check_time_`?
    double scale = 1.0;
    while (scale > 0.1 && collides(x, y, yaw, vx * scale, vy * scale, wz)) {
      scale *= 0.5;
    }
    if (scale <= 0.1) {
      if (collides(x, y, yaw, 0, 0, wz)) {wz = 0;}
      blocked_cycles_++;
      if (blocked_cycles_ > 60) {   // three seconds at 20 Hz
        blocked_cycles_ = 0;
        throw nav2_core::PlannerException("G1 controller: every way forward runs into an obstacle");
      }
      vx = vy = 0;
    } else {
      blocked_cycles_ = 0;
      vx *= scale;
      vy *= scale;
    }

    geometry_msgs::msg::TwistStamped command;
    command.header.stamp = clock_->now();
    command.header.frame_id = costmap_ros_->getBaseFrameID();
    command.twist.linear.x = vx;
    command.twist.linear.y = vy;
    command.twist.angular.z = wz;
    return command;
  }

private:
  // The inflation layer's shape, needed to turn a cost back into a distance. Humble's layer
  // has no getters, so the values are read from the costmap node's parameters.
  void readInflation()
  {
    inscribed_ = costmap_ros_->getLayeredCostmap()->getInscribedRadius();
    rclcpp::Parameter value;
    if (costmap_ros_->get_parameter("inflation_layer.cost_scaling_factor", value)) {
      decay_ = value.as_double();
    }
    if (costmap_ros_->get_parameter("inflation_layer.inflation_radius", value)) {
      inflation_radius_ = value.as_double();
    }
  }

  unsigned char cost(double wx, double wy) const
  {
    unsigned int mx, my;
    if (!costmap_->worldToMap(wx, wy, mx, my)) {return nav2_costmap_2d::NO_INFORMATION;}
    return costmap_->getCost(mx, my);
  }

  // Gap between the body and the nearest obstacle at a point, from the inflated cost.
  double gap(double wx, double wy) const
  {
    const unsigned char c = cost(wx, wy);
    if (c == nav2_costmap_2d::NO_INFORMATION) {return inflation_radius_ - inscribed_;}
    if (c >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {return 0.0;}
    if (c == nav2_costmap_2d::FREE_SPACE) {return inflation_radius_ - inscribed_;}
    return -std::log(c / 252.0) / decay_;
  }

  // The route from the point nearest the robot to `horizon_` metres on, in the costmap frame.
  std::vector<Point> routeAhead(const geometry_msgs::msg::PoseStamped & pose)
  {
    std::vector<Point> route;
    remaining_ = 0;
    if (plan_.poses.empty()) {return route;}
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_->lookupTransform(pose.header.frame_id, plan_.header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException & error) {
      throw nav2_core::PlannerException(std::string("G1 controller: ") + error.what());
    }
    const double tyaw = tf2::getYaw(transform.transform.rotation);
    const double c = std::cos(tyaw), s = std::sin(tyaw);
    std::vector<Point> all;
    all.reserve(plan_.poses.size());
    for (const auto & p : plan_.poses) {
      all.push_back({transform.transform.translation.x + c * p.pose.position.x - s * p.pose.position.y,
          transform.transform.translation.y + s * p.pose.position.x + c * p.pose.position.y});
    }
    size_t nearest = 0;
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0; i < all.size(); ++i) {
      const double d = std::hypot(all[i].x - pose.pose.position.x, all[i].y - pose.pose.position.y);
      if (d < best) {best = d; nearest = i;}
    }
    for (size_t i = nearest + 1; i < all.size(); ++i) {
      remaining_ += std::hypot(all[i].x - all[i - 1].x, all[i].y - all[i - 1].y);
    }
    remaining_ += best;
    // One point every 10 cm is plenty and keeps the smoothing cheap.
    double length = 0;
    route.push_back(all[nearest]);
    for (size_t i = nearest + 1; i < all.size() && length < horizon_; ++i) {
      const double step = std::hypot(all[i].x - route.back().x, all[i].y - route.back().y);
      if (step >= 0.1 || i + 1 == all.size()) {
        length += step;
        route.push_back(all[i]);
      }
    }
    return route;
  }

  // Slide each point across the route to the cheapest place within reach, then smooth.
  std::vector<Point> centre(const std::vector<Point> & route) const
  {
    const double step = costmap_->getResolution();
    std::vector<double> shift(route.size(), 0.0);
    std::vector<Point> normal(route.size());
    for (size_t i = 0; i < route.size(); ++i) {
      const Point & a = route[i == 0 ? 0 : i - 1];
      const Point & b = route[i + 1 < route.size() ? i + 1 : i];
      const double length = std::max(1e-6, std::hypot(b.x - a.x, b.y - a.y));
      normal[i] = {-(b.y - a.y) / length, (b.x - a.x) / length};
      double best_cost = std::numeric_limits<double>::max(), best_shift = 0;
      for (double offset = -shift_range_; offset <= shift_range_ + 1e-9; offset += step) {
        const unsigned char c = cost(route[i].x + normal[i].x * offset, route[i].y + normal[i].y * offset);
        // Among equally cheap places prefer the one nearest the route.
        const double score = (c == nav2_costmap_2d::NO_INFORMATION ? 254.0 : c) + 0.5 * std::fabs(offset);
        if (score < best_cost) {best_cost = score; best_shift = offset;}
      }
      shift[i] = best_shift;
    }
    // The robot stands where it stands: no shift at its own position, growing in over half a metre.
    std::vector<double> smooth(shift.size());
    for (size_t i = 0; i < shift.size(); ++i) {
      double sum = 0;
      int count = 0;
      for (int k = -3; k <= 3; ++k) {
        const long j = static_cast<long>(i) + k;
        if (j >= 0 && j < static_cast<long>(shift.size())) {sum += shift[j]; ++count;}
      }
      smooth[i] = sum / count * std::min(1.0, i / 5.0);
    }
    std::vector<Point> centred(route.size());
    for (size_t i = 0; i < route.size(); ++i) {
      centred[i] = {route[i].x + normal[i].x * smooth[i], route[i].y + normal[i].y * smooth[i]};
    }
    return centred;
  }

  // Does holding this command for `check_time_` bring the body's centre within its own radius of an obstacle?
  bool collides(double x, double y, double yaw, double vx, double vy, double wz) const
  {
    const double dt = 0.1;
    // Already inside the margin (started next to a wall): only an actual obstacle cell counts,
    // otherwise the robot could never walk out.
    const unsigned char here = cost(x, y);
    const unsigned char limit = here != nav2_costmap_2d::NO_INFORMATION &&
      here >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE ?
      nav2_costmap_2d::LETHAL_OBSTACLE : nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    for (double t = dt; t <= check_time_ + 1e-9; t += dt) {
      yaw += wz * dt;
      x += (std::cos(yaw) * vx - std::sin(yaw) * vy) * dt;
      y += (std::sin(yaw) * vx + std::cos(yaw) * vy) * dt;
      const unsigned char c = cost(x, y);
      if (c != nav2_costmap_2d::NO_INFORMATION && c >= limit) {
        return true;
      }
    }
    return false;
  }

  void publish(const std::vector<Point> & points, const std_msgs::msg::Header & header)
  {
    if (!local_plan_ || local_plan_->get_subscription_count() == 0) {return;}
    nav_msgs::msg::Path path;
    path.header = header;
    for (const auto & point : points) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = header;
      pose.pose.position.x = point.x;
      pose.pose.position.y = point.y;
      pose.pose.orientation.w = 1.0;
      path.poses.push_back(pose);
    }
    local_plan_->publish(path);
  }

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_ = nullptr;
  rclcpp::Logger logger_{rclcpp::get_logger("G1CentringController")};
  rclcpp::Clock::SharedPtr clock_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr local_plan_;
  nav_msgs::msg::Path plan_;
  double max_speed_ = 0.8, min_speed_ = 0.25, max_backward_ = 0.3, max_sideways_ = 0.35, max_turn_ = 0.8;
  double acceleration_ = 0.8, lookahead_ = 0.6, horizon_ = 2.0, shift_range_ = 0.4, turn_gain_ = 2.0;
  double bend_slowdown_ = 1.2, stop_slope_ = 0.65, stop_offset_ = 0.18, goal_deceleration_ = 0.5, check_time_ = 1.0;
  double speed_limit_ = 0.8, remaining_ = 0;
  double inscribed_ = 0.32, decay_ = 2.0, inflation_radius_ = 0.5;
  int blocked_cycles_ = 0;
};

}  // namespace g1_nav

PLUGINLIB_EXPORT_CLASS(g1_nav::CentringController, nav2_core::Controller)

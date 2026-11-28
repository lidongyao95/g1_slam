// A local controller for the G1 that treats the global route as a suggestion.
//
// Every cycle it
//   1. takes the next couple of metres of the route,
//   2. slides each point sideways to where the local costmap is cheapest, which is the
//      middle of a corridor or doorway, and smooths the result,
//   3. walks towards a point a little way along that corrected route, sideways if need
//      be (the G1 can), while turning to face along it,
//   4. picks a speed from how sharply the route bends and how far the goal is, and
//   5. refuses any command that would bring the body into an obstacle within a second, and
//   6. looks a few seconds ahead at the people who are walking (from /g1/objects): if it
//      and one of them would be in the same place at the same time, it slows down to let
//      them pass in front, stops, or steps aside, whichever keeps the most distance.
//
// A route that cuts a corner therefore still gets walked through the middle of the gap.
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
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
#include "visualization_msgs/msg/marker_array.hpp"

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
    goal_deceleration_ = declare("goal_deceleration", 0.5);
    check_time_ = declare("check_time", 1.0);            // seconds of motion checked for collision
    predict_time_ = declare("predict_time", 2.5);        // how far ahead walking people are followed (s); 0 = off
    people_margin_ = declare("people_margin", 0.3);      // gap to keep from where a person will be (m)
    speed_limit_ = max_speed_;
    people_subscription_ = node->create_subscription<visualization_msgs::msg::MarkerArray>(
      "/g1/objects", 10,
      [this](visualization_msgs::msg::MarkerArray::SharedPtr message) {onObjects(*message);});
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
    const double x = pose.pose.position.x, y = pose.pose.position.y;
    const double yaw = tf2::getYaw(pose.pose.orientation);

    std::vector<Point> route = routeAhead(pose);
    if (route.empty()) {
      throw nav2_core::PlannerException("G1 controller: no route to follow");
    }
    if (route.size() < 2) {
      // The last stretch: only the goal is left, so walk straight to it.
      route.insert(route.begin(), {x, y});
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

    // Speed: slower for bends and when the goal is near. Walls beside the route do not slow
    // it down; the check further below stops it running into anything ahead.
    double bend = 0, along = 0;
    const double first = std::atan2(centred[1].y - centred[0].y, centred[1].x - centred[0].x);
    for (size_t i = 1; i < centred.size() && along < 1.2; ++i) {
      along += std::hypot(centred[i].x - centred[i - 1].x, centred[i].y - centred[i - 1].y);
      const double direction = std::atan2(centred[i].y - centred[i - 1].y, centred[i].x - centred[i - 1].x);
      bend = std::max(bend, std::fabs(wrap(direction - first)));
    }
    double speed = std::min(speed_limit_, max_speed_) / (1.0 + bend_slowdown_ * bend);
    speed = std::min(speed, std::sqrt(2.0 * goal_deceleration_ * std::max(goal_distance, 0.0)) + 0.05);
    speed = std::max(speed, std::min(min_speed_, goal_distance));
    const double now_speed = std::hypot(velocity.linear.x, velocity.linear.y);
    speed = std::min(speed, now_speed + acceleration_ * 0.25);   // do not ask for more than the legs can add

    // Walk towards the target in the robot's own frame; turn to face along the route.
    const double bearing = wrap(std::atan2(target.y - y, target.x - x) - yaw);
    // On the last stretch face the way the goal asks for instead of the way of travel.
    if (goal_distance < 0.3 && !plan_.poses.empty()) {
      heading = goal_yaw_;
    }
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

    yieldToPeople(pose, x, y, yaw, wz, vx, vy);

    geometry_msgs::msg::TwistStamped command;
    command.header.stamp = clock_->now();
    command.header.frame_id = costmap_ros_->getBaseFrameID();
    command.twist.linear.x = vx;
    command.twist.linear.y = vy;
    command.twist.angular.z = wz;
    return command;
  }

private:
  struct Person
  {
    std::vector<std::array<double, 3>> seen;   // time, x, y over the last second, in the map frame
    double radius = 0.25;
  };
  struct Walker
  {
    double x, y, vx, vy, radius;
  };

  // Remember where each person was over the last second, to tell how fast they walk.
  void onObjects(const visualization_msgs::msg::MarkerArray & message)
  {
    const double now = clock_->now().seconds();
    std::lock_guard<std::mutex> lock(people_mutex_);
    for (const auto & marker : message.markers) {
      if (marker.ns != "person") {continue;}
      Person & person = people_[marker.id];
      person.radius = std::max(0.2, marker.scale.x / 2);
      person.seen.push_back({now, marker.pose.position.x, marker.pose.position.y});
      people_frame_ = marker.header.frame_id;
    }
    for (auto it = people_.begin(); it != people_.end(); ) {
      auto & seen = it->second.seen;
      while (!seen.empty() && now - seen.front()[0] > 1.0) {seen.erase(seen.begin());}
      it = seen.empty() ? people_.erase(it) : std::next(it);
    }
  }

  // The people who are walking, with their velocity, in the frame the controller works in.
  std::vector<Walker> walkers(const std::string & frame)
  {
    std::vector<Walker> result;
    std::lock_guard<std::mutex> lock(people_mutex_);
    if (people_.empty()) {return result;}
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_->lookupTransform(frame, people_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return result;
    }
    const double tyaw = tf2::getYaw(transform.transform.rotation);
    const double c = std::cos(tyaw), s = std::sin(tyaw);
    const double now = clock_->now().seconds();
    for (const auto & entry : people_) {
      const auto & seen = entry.second.seen;
      if (seen.size() < 4 || now - seen.back()[0] > 0.6) {continue;}
      const double span = seen.back()[0] - seen.front()[0];
      if (span < 0.6) {continue;}
      // Velocity from a straight line fitted through the places of the last second.
      double mt = 0, mx0 = 0, my0 = 0;
      for (const auto & e : seen) {mt += e[0]; mx0 += e[1]; my0 += e[2];}
      mt /= seen.size(); mx0 /= seen.size(); my0 /= seen.size();
      double stt = 0, stx = 0, sty = 0;
      for (const auto & e : seen) {
        stt += (e[0] - mt) * (e[0] - mt);
        stx += (e[0] - mt) * (e[1] - mx0);
        sty += (e[0] - mt) * (e[2] - my0);
      }
      const double mvx = stx / stt, mvy = sty / stt;
      // How far the places lie from that line: a detection that jumps about is not a walk.
      double scatter = 0;
      for (const auto & e : seen) {
        scatter += std::hypot(e[1] - (mx0 + mvx * (e[0] - mt)), e[2] - (my0 + mvy * (e[0] - mt)));
      }
      scatter /= seen.size();
      const double pace = std::hypot(mvx, mvy);
      // Someone standing shifts about a little; only a real walk counts. The costmap
      // already keeps the robot off people who stand.
      if (pace < 0.3 || pace > 1.8 || scatter > 0.12) {continue;}
      const double age = now - seen.back()[0];
      const double mx = seen.back()[1] + mvx * age, my = seen.back()[2] + mvy * age;
      result.push_back({
          transform.transform.translation.x + c * mx - s * my,
          transform.transform.translation.y + s * mx + c * my,
          c * mvx - s * mvy, s * mvx + c * mvy, entry.second.radius});
    }
    return result;
  }

  // Smallest gap between the robot's body and any walker over the next `predict_time_`
  // seconds, if the robot keeps this command and the walkers keep walking as they are.
  double gapToWalkers(
    double x, double y, double yaw, double vx, double vy, double wz,
    const std::vector<Walker> & people, double body) const
  {
    double smallest = std::numeric_limits<double>::max();
    const double dt = 0.1;
    for (double t = 0; t <= predict_time_ + 1e-9; t += dt) {
      for (const auto & person : people) {
        const double px = person.x + person.vx * t, py = person.y + person.vy * t;
        smallest = std::min(smallest, std::hypot(px - x, py - y) - person.radius - body);
      }
      yaw += wz * dt;
      x += (std::cos(yaw) * vx - std::sin(yaw) * vy) * dt;
      y += (std::sin(yaw) * vx + std::cos(yaw) * vy) * dt;
    }
    return smallest;
  }

  // Change the command so that the robot and a walking person are not in the same place
  // at the same time. Tried in this order: carry on, slow down, stop, step to one side or
  // back. The first that keeps `people_margin_` is taken; if none does, the one that
  // keeps the most. Options that run into a wall are left out.
  void yieldToPeople(
    const geometry_msgs::msg::PoseStamped & pose, double x, double y, double yaw, double wz,
    double & vx, double & vy)
  {
    if (predict_time_ <= 0) {return;}
    const std::vector<Walker> people = walkers(pose.header.frame_id);
    if (people.empty()) {return;}
    const double body = costmap_ros_->getLayeredCostmap()->getInscribedRadius();
    const double options[][2] = {
      {vx, vy}, {0.6 * vx, 0.6 * vy}, {0.3 * vx, 0.3 * vy}, {0, 0},
      {0, 0.3}, {0, -0.3}, {-0.25, 0}, {-0.2, 0.25}, {-0.2, -0.25}};
    int chosen = 0;
    double most = -std::numeric_limits<double>::max();
    for (int i = 0; i < 9; ++i) {
      const double ovx = options[i][0], ovy = options[i][1];
      if (i > 3 && collides(x, y, yaw, ovx, ovy, wz)) {continue;}
      const double gap = gapToWalkers(x, y, yaw, ovx, ovy, wz, people, body);
      if (gap >= people_margin_) {
        chosen = i;
        break;
      }
      if (gap > most) {
        most = gap;
        chosen = i;
      }
    }
    vx = options[chosen][0];
    vy = options[chosen][1];
  }

  unsigned char cost(double wx, double wy) const
  {
    unsigned int mx, my;
    if (!costmap_->worldToMap(wx, wy, mx, my)) {return nav2_costmap_2d::NO_INFORMATION;}
    return costmap_->getCost(mx, my);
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
    goal_yaw_ = wrap(tf2::getYaw(plan_.poses.back().pose.orientation) + tyaw);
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
  double bend_slowdown_ = 1.2, goal_deceleration_ = 0.5, check_time_ = 1.0;
  double speed_limit_ = 0.8, remaining_ = 0, goal_yaw_ = 0;
  double predict_time_ = 2.5, people_margin_ = 0.3;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr people_subscription_;
  std::map<int, Person> people_;
  std::string people_frame_ = "map";
  std::mutex people_mutex_;
  int blocked_cycles_ = 0;
};

}  // namespace g1_nav

PLUGINLIB_EXPORT_CLASS(g1_nav::CentringController, nav2_core::Controller)

// Behavior tree nodes for the G1.
//
//   RememberPath         keep the last route that was found
//   ObjectBlocksPath     is a person (or an obstacle) standing on the way we were going?
//   PathUpToObject       the route we had, cut short a little before the person standing on it
//   Within               has this branch been running for less than a set time?
//   Report               say on /g1/nav_status what the robot is doing and why
//   StepAwayFromObstacle take a short step away from the nearest wall or object
//
// They take the ROS node and the TF buffer from the blackboard, as Nav2's own nodes do.
// Built and tested on ROS 2 Humble only.
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <string>

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/condition_node.h"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace g1_nav
{

// The tree's own node is spun by bt_navigator only while an action waits, so each of our
// nodes listens on a callback group that it spins itself, once per tick.
class Listener
{
public:
  explicit Listener(const rclcpp::Node::SharedPtr & node)
  : node_(node)
  {
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
  }
  rclcpp::SubscriptionOptions options() const
  {
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    return options;
  }
  void spin() {executor_.spin_some();}
  rclcpp::Node::SharedPtr node_;

private:
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

static rclcpp::Node::SharedPtr tree_node(const BT::NodeConfiguration & config)
{
  return config.blackboard->get<rclcpp::Node::SharedPtr>("node");
}

// Where the robot is in the frame of `frame`. False when TF does not know yet.
static bool robot_pose(
  const BT::NodeConfiguration & config, const std::string & frame, double & x, double & y, double & yaw)
{
  auto buffer = config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
  std::string base = "base_footprint";
  tree_node(config)->get_parameter_or<std::string>("robot_base_frame", base, base);
  try {
    auto transform = buffer->lookupTransform(frame, base, tf2::TimePointZero);
    x = transform.transform.translation.x;
    y = transform.transform.translation.y;
    yaw = tf2::getYaw(transform.transform.rotation);
    return true;
  } catch (const tf2::TransformException &) {
    return false;
  }
}

// Copies a route to another blackboard entry when it is not empty. The planner clears its
// output when it fails, and the tree needs the last good route to see what is in the way.
class RememberPath : public BT::SyncActionNode
{
public:
  RememberPath(const std::string & name, const BT::NodeConfiguration & config)
  : BT::SyncActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("path", "The route just planned"),
      BT::OutputPort<nav_msgs::msg::Path>("remembered", "The last route that was not empty"),
    };
  }

  BT::NodeStatus tick() override
  {
    nav_msgs::msg::Path path;
    if (getInput("path", path) && !path.poses.empty()) {
      setOutput("remembered", path);
    }
    return BT::NodeStatus::SUCCESS;
  }
};

// SUCCESS when an object of one of the classes in `kinds` (comma-separated) stands within
// `margin` of the path, no further than `lookahead` metres ahead of the robot along it.
class ObjectBlocksPath : public BT::ConditionNode
{
public:
  ObjectBlocksPath(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config), listener_(tree_node(config))
  {
    subscription_ = listener_.node_->create_subscription<visualization_msgs::msg::MarkerArray>(
      "/g1/objects", 10,
      [this](visualization_msgs::msg::MarkerArray::SharedPtr message) {
        objects_ = message;
        received_ = listener_.node_->now();
      }, listener_.options());
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("path", "The last route that was found"),
      BT::InputPort<double>("lookahead", 100.0, "How far ahead along the route to look (m)"),
      BT::InputPort<double>("margin", 0.7, "How close to the route counts as standing on it (m)"),
      BT::InputPort<std::string>("kinds", "person", "Classes of object to look for, comma-separated"),
      BT::InputPort<double>("memory", 1.5, "Keep saying yes this long after it was last seen there (s)"),
    };
  }

  // What is seen flickers: a person in a doorway is hidden by the frame for a moment, or is
  // named an obstacle for one cycle. One miss must not end the waiting.
  BT::NodeStatus tick() override
  {
    double memory = 1.5;
    getInput("memory", memory);
    const auto now = listener_.node_->now();
    if (look() == BT::NodeStatus::SUCCESS) {
      last_yes_ = now;
      said_yes_ = true;
      return BT::NodeStatus::SUCCESS;
    }
    return said_yes_ && (now - last_yes_).seconds() < memory ?
           BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  BT::NodeStatus look()
  {
    listener_.spin();
    nav_msgs::msg::Path path;
    if (!getInput("path", path) || path.poses.empty() || !objects_) {
      return BT::NodeStatus::FAILURE;
    }
    // A detection older than two seconds says nothing about now.
    if ((listener_.node_->now() - received_).seconds() > 2.0) {
      return BT::NodeStatus::FAILURE;
    }
    double lookahead = 100.0, margin = 0.7;
    std::string kinds = "person";
    getInput("lookahead", lookahead);
    getInput("margin", margin);
    getInput("kinds", kinds);
    kinds = "," + kinds + ",";

    double x = 0, y = 0, yaw = 0;
    size_t start = 0;
    if (robot_pose(config(), path.header.frame_id, x, y, yaw)) {
      double best = std::numeric_limits<double>::max();
      for (size_t i = 0; i < path.poses.size(); ++i) {
        const auto & p = path.poses[i].pose.position;
        const double d = std::hypot(p.x - x, p.y - y);
        if (d < best) {best = d; start = i;}
      }
    }
    double travelled = 0;
    for (size_t i = start; i < path.poses.size() && travelled <= lookahead; ++i) {
      const auto & p = path.poses[i].pose.position;
      if (i > start) {
        const auto & q = path.poses[i - 1].pose.position;
        travelled += std::hypot(p.x - q.x, p.y - q.y);
      }
      for (const auto & marker : objects_->markers) {
        if (kinds.find("," + marker.ns + ",") == std::string::npos) {continue;}
        const double reach = margin + marker.scale.x / 2;
        if (std::hypot(marker.pose.position.x - p.x, marker.pose.position.y - p.y) <= reach) {
          return BT::NodeStatus::SUCCESS;
        }
      }
    }
    return BT::NodeStatus::FAILURE;
  }

  Listener listener_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr subscription_;
  visualization_msgs::msg::MarkerArray::SharedPtr objects_;
  rclcpp::Time received_;
  rclcpp::Time last_yes_;
  bool said_yes_ = false;
};

// Writes to `approach` the part of `path` from the robot up to `keep` metres before the first
// place where an object of one of `kinds` stands on it. With it the robot walks up to the
// person in its way and waits there, instead of stopping wherever it was when it noticed.
// FAILURE when there is no such object, or the robot is already that close.
class PathUpToObject : public BT::SyncActionNode
{
public:
  PathUpToObject(const std::string & name, const BT::NodeConfiguration & config)
  : BT::SyncActionNode(name, config), listener_(tree_node(config))
  {
    subscription_ = listener_.node_->create_subscription<visualization_msgs::msg::MarkerArray>(
      "/g1/objects", 10,
      [this](visualization_msgs::msg::MarkerArray::SharedPtr message) {
        // Keep the last sighting of each object (a person hidden for a moment is still there)
        // and where it was when first seen in the last few seconds, to tell standing from walking.
        const double now = listener_.node_->now().seconds();
        for (const auto & marker : message->markers) {
          auto & seen = last_[marker.ns + "/" + std::to_string(marker.id)];
          if (now - seen.since > 3.0 || seen.since == 0) {
            seen.since = now;
            seen.x0 = marker.pose.position.x;
            seen.y0 = marker.pose.position.y;
          }
          seen.marker = marker;
          seen.at = now;
        }
      }, listener_.options());
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("path", "The last route that was found"),
      BT::InputPort<double>("margin", 0.7, "How close to the route counts as standing on it (m)"),
      BT::InputPort<double>("keep", 0.8, "Stop this far before that place (m)"),
      BT::InputPort<std::string>("kinds", "person", "Classes of object to look for, comma-separated"),
      BT::OutputPort<nav_msgs::msg::Path>("approach", "The route up to the waiting place"),
    };
  }

  BT::NodeStatus tick() override
  {
    listener_.spin();
    nav_msgs::msg::Path path;
    if (!getInput("path", path) || path.poses.size() < 2 || last_.empty()) {
      return BT::NodeStatus::FAILURE;
    }
    double margin = 0.7, keep = 0.8;
    std::string kinds = "person";
    getInput("margin", margin);
    getInput("keep", keep);
    const double now = listener_.node_->now().seconds();
    getInput("kinds", kinds);
    kinds = "," + kinds + ",";
    double x = 0, y = 0, yaw = 0;
    if (!robot_pose(config(), path.header.frame_id, x, y, yaw)) {return BT::NodeStatus::FAILURE;}
    size_t start = 0;
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0; i < path.poses.size(); ++i) {
      const auto & p = path.poses[i].pose.position;
      const double d = std::hypot(p.x - x, p.y - y);
      if (d < best) {best = d; start = i;}
    }
    size_t blocked = path.poses.size();
    for (size_t i = start; i < path.poses.size() && blocked == path.poses.size(); ++i) {
      const auto & p = path.poses[i].pose.position;
      for (const auto & entry : last_) {
        const auto & marker = entry.second.marker;
        if (kinds.find("," + marker.ns + ",") == std::string::npos) {continue;}
        if (now - entry.second.at > 5.0) {continue;}       // not seen for a while: gone
        if (std::hypot(marker.pose.position.x - p.x, marker.pose.position.y - p.y) <=
          margin + marker.scale.x / 2)
        {
          // Someone walking through is not someone to go and stand in front of: they
          // would have to stop for the robot, and each would wait for the other.
          if (std::hypot(marker.pose.position.x - entry.second.x0, marker.pose.position.y - entry.second.y0) > 0.3) {
            return BT::NodeStatus::FAILURE;
          }
          blocked = i;
          break;
        }
      }
    }
    if (blocked == path.poses.size()) {return BT::NodeStatus::FAILURE;}
    // Walk back `keep` metres from there.
    size_t end = blocked;
    double back = 0;
    while (end > start && back < keep) {
      const auto & a = path.poses[end].pose.position;
      const auto & b = path.poses[end - 1].pose.position;
      back += std::hypot(a.x - b.x, a.y - b.y);
      --end;
    }
    const auto & last = path.poses[end].pose.position;
    if (end <= start || std::hypot(last.x - x, last.y - y) < 0.3) {
      return BT::NodeStatus::FAILURE;      // already there
    }
    nav_msgs::msg::Path approach;
    approach.header = path.header;
    approach.header.stamp = listener_.node_->now();
    approach.poses.assign(path.poses.begin() + start, path.poses.begin() + end + 1);
    setOutput("approach", approach);
    return BT::NodeStatus::SUCCESS;
  }

private:
  Listener listener_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr subscription_;
  struct Seen
  {
    visualization_msgs::msg::Marker marker;
    double at = 0, since = 0, x0 = 0, y0 = 0;
  };
  std::map<std::string, Seen> last_;
};

// SUCCESS while the branch it sits in has been ticked for less than `seconds` in a row.
// If nothing ticks it for `idle_reset` seconds the count starts again, so each new
// blockage gets the full time.
class Within : public BT::ConditionNode
{
public:
  Within(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config), node_(tree_node(config)) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("seconds", 60.0, "How long the branch may keep running"),
      BT::InputPort<double>("idle_reset", 5.0, "Seconds without a tick after which the count restarts"),
    };
  }

  BT::NodeStatus tick() override
  {
    double seconds = 60.0, idle_reset = 5.0;
    getInput("seconds", seconds);
    getInput("idle_reset", idle_reset);
    const rclcpp::Time now = node_->now();
    if (!started_ || (now - last_tick_).seconds() > idle_reset) {
      begin_ = now;
      started_ = true;
    }
    last_tick_ = now;
    return (now - begin_).seconds() < seconds ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Time begin_, last_tick_;
  bool started_ = false;
};

// Publishes `message` on /g1/nav_status and logs it when it changes. Always SUCCESS.
class Report : public BT::SyncActionNode
{
public:
  Report(const std::string & name, const BT::NodeConfiguration & config)
  : BT::SyncActionNode(name, config), node_(tree_node(config))
  {
    publisher_ = node_->create_publisher<std_msgs::msg::String>("/g1/nav_status", 10);
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("message", "What the robot is doing and why")};
  }

  BT::NodeStatus tick() override
  {
    std_msgs::msg::String status;
    getInput("message", status.data);
    static std::string last;
    if (status.data != last) {
      RCLCPP_INFO(node_->get_logger(), "G1: %s", status.data.c_str());
      last = status.data;
    }
    publisher_->publish(status);
    return BT::NodeStatus::SUCCESS;
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
};

// If something is closer than `trigger` metres to the robot's body, walk away from it.
// The direction is the sum of the pushes from everything nearby, so next to one wall the
// robot steps straight away from it and between two it moves towards the middle. It stops
// when the gap reaches `clear`, or stops growing (there may be no more room to gain), or
// after `timeout` seconds. FAILURE when nothing is that close or there is nowhere to go,
// so a fallback can try something else.
class StepAwayFromObstacle : public BT::StatefulActionNode
{
public:
  StepAwayFromObstacle(const std::string & name, const BT::NodeConfiguration & config)
  : BT::StatefulActionNode(name, config), listener_(tree_node(config))
  {
    subscription_ = listener_.node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "local_costmap/costmap", rclcpp::QoS(1).transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr message) {grid_ = message;}, listener_.options());
    publisher_ = listener_.node_->create_publisher<geometry_msgs::msg::Twist>("cmd_vel_nav", 10);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("trigger", 0.10, "Step away when the gap to the body is below this (m)"),
      BT::InputPort<double>("clear", 0.20, "Stop once the gap has grown to this (m)"),
      BT::InputPort<double>("speed", 0.2, "Walking speed while stepping away (m/s)"),
      BT::InputPort<double>("body_half_width", 0.32, "How far the walking body reaches from its centre (m)"),
      BT::InputPort<double>("timeout", 4.0, "Give up after this long (s)"),
    };
  }

  BT::NodeStatus onStart() override
  {
    getInput("trigger", trigger_);
    getInput("clear", clear_);
    getInput("speed", speed_);
    getInput("body_half_width", half_width_);
    getInput("timeout", timeout_);
    listener_.spin();
    double gap = 0, push_x = 0, push_y = 0;
    if (!surroundings(gap, push_x, push_y) || gap >= trigger_ || std::hypot(push_x, push_y) < 0.2) {
      return BT::NodeStatus::FAILURE;
    }
    started_ = improved_ = listener_.node_->now();
    first_gap_ = best_gap_ = gap;
    RCLCPP_INFO(listener_.node_->get_logger(), "G1: %.2f m from an obstacle, stepping away", gap);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    listener_.spin();
    double gap = 0, push_x = 0, push_y = 0;
    const bool known = surroundings(gap, push_x, push_y);
    const rclcpp::Time now = listener_.node_->now();
    if (known && gap > best_gap_ + 0.01) {
      best_gap_ = gap;
      improved_ = now;
    }
    const double size = std::hypot(push_x, push_y);
    const bool done = !known || gap >= clear_ || size < 0.2 ||
      (now - improved_).seconds() > 0.8 || (now - started_).seconds() > timeout_;
    if (done) {
      publisher_->publish(geometry_msgs::msg::Twist());
      // Worth it if the gap is now comfortable or at least two centimetres wider.
      return known && (gap >= clear_ || best_gap_ >= first_gap_ + 0.02) ?
             BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
    geometry_msgs::msg::Twist command;
    command.linear.x = speed_ * push_x / size;
    command.linear.y = speed_ * push_y / size;
    publisher_->publish(command);
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    publisher_->publish(geometry_msgs::msg::Twist());
  }

private:
  // Gap between the body and the nearest occupied cell of the local costmap, and the sum of
  // the pushes away from everything within reach, in the robot's frame. Each of sixteen
  // directions contributes one push from its nearest cell: full strength when touching,
  // none at `clear`.
  bool surroundings(double & gap, double & push_x, double & push_y)
  {
    if (!grid_) {return false;}
    double x = 0, y = 0, yaw = 0;
    if (!robot_pose(config(), grid_->header.frame_id, x, y, yaw)) {return false;}
    const auto & info = grid_->info;
    const int sectors = 16;
    std::array<double, 16> nearest;
    std::array<double, 16> bearing;
    nearest.fill(std::numeric_limits<double>::max());
    bearing.fill(0.0);
    const double reach = half_width_ + clear_ + 0.1;
    for (unsigned int row = 0; row < info.height; ++row) {
      for (unsigned int column = 0; column < info.width; ++column) {
        if (grid_->data[row * info.width + column] < 100) {continue;}
        const double cx = info.origin.position.x + (column + 0.5) * info.resolution;
        const double cy = info.origin.position.y + (row + 0.5) * info.resolution;
        const double d = std::hypot(cx - x, cy - y);
        if (d > reach) {continue;}
        double angle = std::atan2(cy - y, cx - x) - yaw;
        angle = std::fmod(std::fmod(angle, 2 * M_PI) + 2 * M_PI, 2 * M_PI);
        const int sector = std::min(sectors - 1, static_cast<int>(angle / (2 * M_PI / sectors)));
        if (d < nearest[sector]) {nearest[sector] = d; bearing[sector] = angle;}
      }
    }
    gap = std::numeric_limits<double>::max();
    push_x = push_y = 0;
    for (int sector = 0; sector < sectors; ++sector) {
      if (nearest[sector] == std::numeric_limits<double>::max()) {continue;}
      const double sector_gap = nearest[sector] - half_width_;
      gap = std::min(gap, sector_gap);
      const double weight = std::clamp((clear_ - sector_gap) / clear_, 0.0, 1.0);
      push_x -= weight * std::cos(bearing[sector]);
      push_y -= weight * std::sin(bearing[sector]);
    }
    return true;
  }

  Listener listener_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  nav_msgs::msg::OccupancyGrid::SharedPtr grid_;
  rclcpp::Time started_, improved_;
  double first_gap_ = 0, best_gap_ = 0;
  double trigger_ = 0.10, clear_ = 0.20, speed_ = 0.2, half_width_ = 0.32, timeout_ = 4.0;
};

}  // namespace g1_nav

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<g1_nav::RememberPath>("RememberPath");
  factory.registerNodeType<g1_nav::ObjectBlocksPath>("ObjectBlocksPath");
  factory.registerNodeType<g1_nav::PathUpToObject>("PathUpToObject");
  factory.registerNodeType<g1_nav::Within>("Within");
  factory.registerNodeType<g1_nav::Report>("Report");
  factory.registerNodeType<g1_nav::StepAwayFromObstacle>("StepAwayFromObstacle");
}

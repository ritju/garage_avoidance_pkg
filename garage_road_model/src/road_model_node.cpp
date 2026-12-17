#include "garage_road_model/road_end_edges_from_centerlines.hpp"
#include "garage_road_model/centerlines.hpp"

#include <garage_utils_msgs/msg/road_model_array.hpp>
#include <garage_utils_msgs/msg/polygons.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/parameter_event_handler.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <iomanip>
#include <sstream>

namespace garage_road_model
{

capella_ros_msg::msg::LaneCenterPaths fitCenterlines(
  const RoadPolyline & boundary, const ModelConfig & config);

// 把道路模型画成标记，实现在 visualization.cpp。
visualization_msgs::msg::MarkerArray makeMarkers(
  const std::vector<RoadModelData> & roads,
  const capella_ros_msg::msg::LaneCenterPaths * lines,
  const std::vector<CenterlineAssignment> & assignments,
  const std::string & frame_id,
  int64_t stamp_sec,
  uint32_t stamp_nanosec);

namespace
{

// 把点列转成 ROS 多边形。
geometry_msgs::msg::Polygon toPolygon(const std::vector<Eigen::Vector2d> & points)
{
  geometry_msgs::msg::Polygon polygon;
  for (const auto & point : points) {
    geometry_msgs::msg::Point32 p;
    p.x = static_cast<float>(point.x());
    p.y = static_cast<float>(point.y());
    polygon.points.push_back(p);
  }
  return polygon;
}

// 把一条侧边转成道路消息。
garage_utils_msgs::msg::SideBoundary toSide(const SideBoundary & side)
{
  garage_utils_msgs::msg::SideBoundary message;
  message.raw = toPolygon(side.raw);
  message.length = side.length;
  for (const auto & sample : side.samples) {
    garage_utils_msgs::msg::RoadSample out;
    out.x = sample.x;
    out.y = sample.y;
    out.yaw = sample.yaw;
    out.s = sample.s;
    out.corner = sample.corner;
    message.samples.push_back(out);
  }
  return message;
}

using RoadPaths = std::vector<nav_msgs::msg::Path>;

// 按原始通道下标取中心线，建模失败的通道不占发布数组的位置。
garage_utils_msgs::msg::RoadModelArray toMessage(
  const std::vector<RoadModelData> & roads,
  const std::vector<RoadPaths> & paths,
  const std::string & frame_id,
  uint64_t revision)
{
  garage_utils_msgs::msg::RoadModelArray message;
  message.header.frame_id = frame_id;
  message.revision = revision;
  message.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();
  for (const auto & road : roads) {
    if (!road.valid) {continue;}
    auto & item = message.roads.emplace_back();
    item.source_index = road.source_index;
    item.start_cap = toPolygon(road.start_cap);
    item.end_cap = toPolygon(road.end_cap);
    item.side_a = toSide(road.side_a);
    item.side_b = toSide(road.side_b);
    item.centerlines = paths[road.source_index];
  }
  return message;
}

// 从节点参数读出建模配置。
ModelConfig configFrom(rclcpp::Node & node)
{
  ModelConfig config;
  config.collinear_tolerance = node.get_parameter("collinear_tolerance").as_double();
  config.corner_angle_rad = node.get_parameter("corner_angle_rad").as_double();
  config.piece_angle_rad = node.get_parameter("piece_angle_rad").as_double();
  config.output_sample_spacing = node.get_parameter("output_sample_spacing").as_double();
  config.frame_id = node.get_parameter("frame_id").as_string();
  return config;
}

}  // namespace

class RoadModelNode : public rclcpp::Node
{
public:
  // 声明建模参数，订阅通道并发布道路模型。
  RoadModelNode()
  : Node("garage_road_model")
  {
    declare_parameter("collinear_tolerance", 0.05);
    declare_parameter("corner_angle_rad", 0.9);
    declare_parameter("piece_angle_rad", 0.5);
    declare_parameter("output_sample_spacing", 0.5);
    end_tolerance_ = declare_parameter("centerline_end_tolerance", 0.5);
    if (!std::isfinite(end_tolerance_) || end_tolerance_ <= 0.0) {
      throw std::invalid_argument("centerline_end_tolerance 必须是有限正数");
    }
    cached_frame_id_ = declare_parameter<std::string>("frame_id", "map");

    const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    declare_parameter("generate_missing_centerlines", true);
    parameter_events_ = std::make_shared<rclcpp::ParameterEventHandler>(this);
    generation_callback_ = parameter_events_->add_parameter_callback("generate_missing_centerlines",
      [this](const rclcpp::Parameter &) {rebuild(false);});
    centerlines_pub_ = create_publisher<Centerlines>("/centerlines", qos);
    model_pub_ = create_publisher<garage_utils_msgs::msg::RoadModelArray>("/garage_road_models", qos);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/garage_road_model_markers", qos);
    polygon_sub_ = create_subscription<garage_utils_msgs::msg::Polygons>(
      "/garage_polygons", qos,
      [this](const garage_utils_msgs::msg::Polygons & msg) {onPolygons(msg);});
    centerlines_sub_ = create_subscription<Centerlines>(
      "/centerlines", qos, [this](Centerlines::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        if (*centerlines_pub_ == info.get_rmw_message_info().publisher_gid) {return;}
        latest_centerline_message_ = std::move(msg);
        rebuild(false);
      });
  }

private:
  void onPolygons(const garage_utils_msgs::msg::Polygons & msg)
  {
    std::vector<std::vector<Eigen::Vector2d>> polygons;
    for (const auto & polygon : msg.polygons) {
      auto & points = polygons.emplace_back();
      for (const auto & point : polygon.points) {
        points.emplace_back(point.x, point.y);
      }
    }

    if (have_polygons_ && polygons == polygons_) {return;}
    polygons_ = std::move(polygons);
    have_polygons_ = true;
    // 两个地图话题分别到达，给启动时已经发布的中心线留一个接收窗口。
    if (!latest_centerline_message_ && !initial_wait_ &&
      get_parameter("generate_missing_centerlines").as_bool()) {
      initial_wait_ = create_wall_timer(std::chrono::milliseconds(300), [this]() {
        initial_wait_->cancel();
        if (!latest_centerline_message_) {rebuild(false);}
      });
    }
    rebuild(true);
  }

  // 按旧归属淘汰改动或删除的通道上的人工线。只换通道顺序时仍保留原线。
  bool discardChangedRoadCenterlines()
  {
    if (!latest_centerline_message_ || previous_polygons_.empty()) {return false;}
    const auto & paths = latest_centerline_message_->paths;
    std::vector<bool> discard(paths.size(), polygons_.empty());
    for (const auto & match : external_assignments_) {
      const auto & old = previous_polygons_[match.road_polygon_index];
      if (std::find(polygons_.begin(), polygons_.end(), old) == polygons_.end()) {
        discard[match.centerline_path_index] = true;
      }
    }
    if (std::find(discard.begin(), discard.end(), true) == discard.end()) {return false;}

    auto retained = std::make_shared<Centerlines>();
    for (size_t i = 0; i < paths.size(); ++i) {
      if (!discard[i]) {retained->paths.push_back(paths[i]);}
    }
    latest_centerline_message_ = std::move(retained);
    return true;
  }

  void rebuild(bool polygons_changed)
  {
    if (!have_polygons_) {return;}
    const auto config = configFrom(*this);
    std::vector<RoadModelData> outlines(polygons_.size());
    for (size_t i = 0; i < polygons_.size(); ++i) {
      outlines[i].source_index = static_cast<uint32_t>(i);
      outlines[i].boundary = polygons_[i];
    }
    const bool removed_external = polygons_changed && discardChangedRoadCenterlines();
    Centerlines effective = latest_centerline_message_ ? *latest_centerline_message_ : Centerlines{};
    external_assignments_ = assignCenterlines(effective, outlines, config.frame_id);
    auto assignments = external_assignments_;
    std::vector<bool> external(polygons_.size(), false);
    for (const auto & match : assignments) {external[match.road_polygon_index] = true;}
    auto covered = external;
    const size_t external_path_count = effective.paths.size();
    const bool generate = get_parameter("generate_missing_centerlines").as_bool();
    const bool waiting = !latest_centerline_message_ && initial_wait_ && !initial_wait_->is_canceled();
    fit_cache_.resize(polygons_.size());
    for (size_t i = 0; i < polygons_.size(); ++i) {
      if (i >= previous_polygons_.size() || previous_polygons_[i] != polygons_[i] ||
        cached_frame_id_ != config.frame_id)
      {
        fit_cache_[i].reset();
      }
      if (covered[i] || !generate || waiting) {continue;}
      auto & cached = fit_cache_[i];
      if (!cached) {
        cached.emplace();
        try {
          *cached = fitCenterlines(polygons_[i], config);
          RCLCPP_INFO(get_logger(), "通道 %zu 自动生成 %zu 条中心线", i, cached->paths.size());
        } catch (const std::exception & e) {
          RCLCPP_WARN(get_logger(), "通道 %zu 中心线生成失败，跳过该通道：%s", i, e.what());
        }
      }
      const size_t offset = effective.paths.size();
      for (auto match : assignCenterlines(*cached, outlines, config.frame_id)) {
        if (external[match.road_polygon_index]) {continue;}
        covered[match.road_polygon_index] = true;
        match.centerline_path_index += offset;
        match.centerline_id = assignments.size() + 1;
        assignments.push_back(match);
      }
      effective.paths.insert(effective.paths.end(), cached->paths.begin(), cached->paths.end());
    }
    // /centerlines 的每条消息都是整张地图的中心线。补线被替换或关闭时也要更新持久样本。
    if (removed_external || effective.paths.size() > external_path_count || have_published_centerlines_) {
      centerlines_pub_->publish(effective);
      have_published_centerlines_ = true;
    }
    std::vector<RoadPaths> paths(polygons_.size());
    for (const auto & match : assignments) {
      paths[match.road_polygon_index].push_back(effective.paths[match.centerline_path_index]);
    }
    bool changed = polygons_changed;
    cached_roads_.resize(polygons_.size());
    cached_paths_.resize(polygons_.size());
    for (size_t i = 0; i < polygons_.size(); ++i) {
      const bool same_polygon = i < previous_polygons_.size() && polygons_[i] == previous_polygons_[i] &&
        cached_frame_id_ == config.frame_id;
      auto & previous = cached_roads_[i];
      // 自动补线时，等待中或拟合失败的通道不发布无中心线的模型。
      if (generate && paths[i].empty()) {
        changed |= previous.valid;
        previous = std::move(outlines[i]);
        continue;
      }
      // 同一份输入也复用建模失败的结果，避免其他通道换线时反复重算。
      const bool attempted = previous.valid || !previous.reason.empty();
      if (same_polygon && attempted && paths[i] == cached_paths_[i]) {continue;}
      changed = true;  // 中心线变化时，即使两条端边未变也要发布。
      std::vector<RoadPolyline> lines;
      for (const auto & path : paths[i]) {
        auto & line = lines.emplace_back();
        for (const auto & pose : path.poses) {
          line.emplace_back(pose.pose.position.x, pose.pose.position.y);
        }
      }
      RoadEndDecision decision;
      auto road = buildRoadModelFromCenterlines(polygons_[i], static_cast<uint32_t>(i), config,
        lines, same_polygon ? &previous : nullptr, decision, end_tolerance_);
      std::ostringstream summary;
      summary << std::fixed << std::setprecision(2);
      for (size_t j = 0; j < decision.lines.size(); ++j) {
        const auto & match = decision.lines[j];
        summary << " 线" << j + 1 << "(" << match.length << "m, " << match.matched_ends << "端)";
      }
      if (road.valid) {
        const auto mid = [](const RoadPolyline & edge) -> Eigen::Vector2d {
          return (edge.front() + edge.back()) * 0.5;
        };
        const auto a = mid(road.start_cap), b = mid(road.end_cap);
        summary << " 起边中点(" << a.x() << ", " << a.y() << ") 终边中点("
                << b.x() << ", " << b.y() << ")";
        RCLCPP_INFO(get_logger(), "道路 %zu 有效 %s%s", i,
          decision.source.c_str(), summary.str().c_str());
      } else {
        RCLCPP_WARN(get_logger(), "跳过通道 %zu，%s失败，%s", i,
          road.stage.c_str(), road.reason.c_str());
      }
      previous = std::move(road);
    }
    if (polygons_changed) {previous_polygons_ = polygons_;}
    cached_paths_ = std::move(paths);
    cached_frame_id_ = config.frame_id;
    if (changed) {
      model_pub_->publish(toMessage(cached_roads_, cached_paths_, cached_frame_id_, ++revision_));
    }
    const builtin_interfaces::msg::Time stamp = now();
    marker_pub_->publish(makeMarkers(cached_roads_, &effective, assignments,
      cached_frame_id_, stamp.sec, stamp.nanosec));
  }

  using Centerlines = capella_ros_msg::msg::LaneCenterPaths;
  rclcpp::Publisher<garage_utils_msgs::msg::RoadModelArray>::SharedPtr model_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<garage_utils_msgs::msg::Polygons>::SharedPtr polygon_sub_;
  rclcpp::Subscription<Centerlines>::SharedPtr centerlines_sub_;
  Centerlines::ConstSharedPtr latest_centerline_message_;
  std::vector<CenterlineAssignment> external_assignments_;
  rclcpp::TimerBase::SharedPtr initial_wait_;
  std::vector<std::optional<Centerlines>> fit_cache_;
  rclcpp::Publisher<Centerlines>::SharedPtr centerlines_pub_;
  bool have_published_centerlines_{false};
  std::shared_ptr<rclcpp::ParameterEventHandler> parameter_events_;
  rclcpp::ParameterCallbackHandle::SharedPtr generation_callback_;
  bool have_polygons_{false};
  double end_tolerance_{0.5};
  std::vector<RoadPolyline> polygons_;
  std::vector<RoadPolyline> previous_polygons_;
  std::vector<RoadPaths> cached_paths_;
  std::vector<RoadModelData> cached_roads_;
  std::string cached_frame_id_;
  uint64_t revision_{0};
};

}  // namespace garage_road_model

// 初始化并运行道路模型节点。
int runRoadModelNode(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<garage_road_model::RoadModelNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

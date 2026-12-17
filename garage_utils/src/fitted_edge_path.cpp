#include "garage_utils/generate_path.hpp"
#include "start_polygon.hpp"
#include "tf2/utils.h"

#include <cmath>
#include <limits>
#include <numeric>
#include <optional>

namespace garage_utils_pkg
{
namespace
{
using Vec = Eigen::Vector2d;
using Ring = std::vector<Vec>;
using Road = garage_road_model::RoadModelData;
using garage_road_model::pointInsidePolygon;

// 请求可能只包含地图中的部分通道。按完整闭环匹配，允许顶点起点和绕向不同。
bool matchesBoundary(const garage_utils_msgs::msg::RoadModel & model, const Ring & ring)
{
  Ring perimeter;
  auto append = [&](const auto & point) {
    Vec p(point.x, point.y);
    if (perimeter.empty() || p != perimeter.back()) {perimeter.push_back(p);}
  };
  for (const auto & p : model.start_cap.points) {append(p);}
  for (const auto & p : model.side_a.raw.points) {append(p);}
  for (const auto & p : model.end_cap.points) {append(p);}
  const auto & side = model.side_b.raw.points;
  for (auto it = side.rbegin(); it != side.rend(); ++it) {append(*it);}
  if (perimeter.size() > 1 && perimeter.back() == perimeter.front()) {perimeter.pop_back();}
  if (ring.size() != perimeter.size() || ring.empty()) {return false;}
  const auto start = std::find(perimeter.begin(), perimeter.end(), ring.front());
  if (start == perimeter.end()) {return false;}
  const size_t offset = static_cast<size_t>(start - perimeter.begin());
  bool forward = true, reverse = true;
  for (size_t i = 1; i < ring.size(); ++i) {
    forward &= ring[i] == perimeter[(offset + i) % ring.size()];
    reverse &= ring[i] == perimeter[(offset + ring.size() - i) % ring.size()];
  }
  return forward || reverse;
}

Road roadForPath(const Ring & ring, size_t index,
  const garage_utils_msgs::msg::RoadModelArray * models)
{
  if (models && models->header.frame_id == "map") {
    for (const auto & item : models->roads) {
      if (!matchesBoundary(item, ring)) {continue;}
      Road road;
      road.source_index = item.source_index;
      road.boundary = ring;
      auto points = [](const auto & polygon) {
        Ring result;
        for (const auto & p : polygon.points) {result.emplace_back(p.x, p.y);}
        return result;
      };
      auto load = [&](const auto & msg) {
        garage_road_model::SideBoundary side;
        side.raw = points(msg.raw);
        side.length = msg.length;
        for (const auto & p : msg.samples) {
          side.samples.push_back({p.x, p.y, p.yaw, p.s, p.corner});
        }
        return side;
      };
      road.start_cap = points(item.start_cap);
      road.end_cap = points(item.end_cap);
      road.side_a = load(item.side_a);
      road.side_b = load(item.side_b);
      road.valid = road.start_cap.size() >= 2 && road.end_cap.size() >= 2 &&
        road.side_a.samples.size() >= 2 && road.side_b.samples.size() >= 2;
      if (!road.valid) {road.reason = "已发布的道路模型缺少端边或侧边采样";}
      return road;
    }
  }
  return garage_road_model::buildRoadModel(ring, index, {});
}

Vec leftNormal(const Vec & tangent)
{
  return {-tangent.y(), tangent.x()};
}

// A follows the counterclockwise polygon from start to end. B is the right
// boundary when travelling in the reverse direction.
Ring sidePoints(const Road & road, bool forward)
{
  const auto & side = forward ? road.side_a : road.side_b;
  Ring points;
  for (const auto & sample : side.samples) {
    Vec p(sample.x, sample.y);
    if (!points.empty() && (p - points.back()).norm() < 1e-7) {continue;}
    // Collapse straight runs before offsetting. A right-angle join then trims
    // the two full segments, including when the offset exceeds the sample spacing.
    if (points.size() >= 2) {
      const Vec before = (points.back() - points[points.size() - 2]).normalized();
      const Vec after = (p - points.back()).normalized();
      if (before.dot(after) > 1.0 - 1e-10) {points.pop_back();}
    }
    points.push_back(p);
  }
  if (!forward) {std::reverse(points.begin(), points.end());}
  return points;
}

// Check the reference point only. Footprint clearance is checked against the costmap.
bool lineInside(const Vec & a, const Vec & b, const Ring & ring, const Ring * previous = nullptr)
{
  const int steps = std::max(1, static_cast<int>(std::ceil((b - a).norm() / 0.05)));
  for (int i = 1; i <= steps; ++i) {
    const Vec point = a + (static_cast<double>(i) / steps) * (b - a);
    if (!pointInsidePolygon(point, ring, 0.085) &&
        !(previous && pointInsidePolygon(point, *previous, 0.085))) {return false;}
  }
  return true;
}

struct Foot
{
  size_t segment{};
  Vec point{};
  double distance{std::numeric_limits<double>::infinity()};
  double station{};
};

Foot project(const Ring & line, const Vec & position, const Ring & corridor)
{
  Foot best;
  const bool inside = pointInsidePolygon(position, corridor, 0.085);
  double station = 0.0;
  for (size_t i = 1; i < line.size(); ++i) {
    const Vec delta = line[i] - line[i - 1];
    const double length = delta.norm();
    const double t = std::clamp((position - line[i - 1]).dot(delta) / delta.squaredNorm(), 0.0, 1.0);
    const Vec foot = line[i - 1] + t * delta;
    const double distance = (position - foot).norm();
    if (distance < best.distance && (!inside || lineInside(position, foot, corridor))) {
      best = {i - 1, foot, distance, station + t * length};
    }
    station += length;
  }
  if (!std::isfinite(best.distance)) {throw std::runtime_error("当前位置与侧边之间没有可见的投影");}
  return best;
}

struct Passage
{
  size_t index;
  bool forward;
};

Vec capMid(const Ring & cap)
{
  return 0.5 * (cap.front() + cap.back());
}

// Only continue across touching, facing ports. Two nearby U arms have the
// same outward direction and cannot be joined just because they are close.
std::optional<Passage> nextRoad(const std::vector<Road> & roads, Passage current,
  const std::vector<bool> & visited)
{
  const Road & road = roads[current.index];
  const auto & exit = current.forward ? road.end_cap : road.start_cap;
  const auto out = sidePoints(road, current.forward);
  const Vec heading = (out.back() - out[out.size() - 2]).normalized();
  double best = std::numeric_limits<double>::infinity();
  std::optional<Passage> next;
  for (size_t i = 0; i < roads.size(); ++i) {
    if (visited[i]) {continue;}
    for (bool forward : {true, false}) {
      const auto & cap = forward ? roads[i].start_cap : roads[i].end_cap;
      const double separation = (capMid(exit) - capMid(cap)).norm();
      const double width = std::min((exit.front() - exit.back()).norm(), (cap.front() - cap.back()).norm());
      if (separation > width * 0.5 || separation >= best) {continue;}
      const auto in = sidePoints(roads[i], forward);
      if (heading.dot((in[1] - in[0]).normalized()) < -0.1) {continue;}
      if (!pointInsidePolygon(capMid(exit), roads[i].boundary, 0.05) &&
          !pointInsidePolygon(capMid(cap), road.boundary, 0.05)) {continue;}
      best = separation;
      next = Passage{i, forward};
    }
  }
  return next;
}

struct EdgeStation
{
  Vec position;
  Vec normal;
  size_t road;
};

// Intersection of adjacent parallel offsets. The normal is scaled so its
// projection on either incident segment normal is one metre.
Vec joinNormal(const Ring & line, size_t i)
{
  if (i == 0) {return leftNormal((line[1] - line[0]).normalized());}
  if (i + 1 == line.size()) {return leftNormal((line[i] - line[i - 1]).normalized());}
  const Vec before = (line[i] - line[i - 1]).normalized();
  const Vec after = (line[i + 1] - line[i]).normalized();
  const double denom = 1.0 + before.dot(after);
  if (denom < 0.05) {throw std::runtime_error("侧边在单个顶点折返，无法连接偏移线");}
  return leftNormal(before + after) / denom;
}

void appendStations(const Ring & line, size_t road, const std::optional<Foot> & start,
  double spacing, std::vector<EdgeStation> & stations)
{
  for (size_t i = start ? start->segment : 0; i + 1 < line.size(); ++i) {
    const Vec edge = line[i + 1] - line[i];
    const double length = edge.norm();
    const Vec n0 = joinNormal(line, i);
    const Vec n1 = joinNormal(line, i + 1);
    const double begin = start && i == start->segment ? (start->point - line[i]).norm() : 0.0;
    const int steps = std::max(1, static_cast<int>(std::ceil((length - begin) / spacing)));
    for (int j = 0; j <= steps; ++j) {
      const double t = (begin + (length - begin) * j / steps) / length;
      EdgeStation station{line[i] + t * edge, n0 + t * (n1 - n0), road};
      if (stations.empty() || (stations.back().position - station.position).norm() > 1e-6) {
        stations.push_back(station);
      }
    }
  }
}

}  // namespace

void GeneratePath::process_fitted(const std::vector<geometry_msgs::msg::Polygon> & polygons,
  const Point & car, bool inverse, const geometry_msgs::msg::Pose & robot,
  const FootprintCheck & checker, PathSearchReport & report)
{
  process_fitted(polygons, car, inverse, robot, checker, report, nullptr);
}

void GeneratePath::process_fitted(const std::vector<geometry_msgs::msg::Polygon> & polygons,
  const Point & car, bool inverse, const geometry_msgs::msg::Pose & robot,
  const FootprintCheck & checker, PathSearchReport & report,
  const garage_utils_msgs::msg::RoadModelArray * models)
{
  init_params();
  path_.poses.clear();
  path_.header.frame_id = "map";
  report = {};
  const Vec position(robot.position.x, robot.position.y);
  const Vec vehicle(car.first, car.second);
  if (!vehicle.allFinite()) {throw std::runtime_error("来车坐标无效，无法裁剪靠右路径");}
  std::vector<Road> roads;
  StartPolygon start_polygon;
  for (const auto & polygon : polygons) {
    Ring ring;
    for (const auto & point : polygon.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y)) {throw std::runtime_error("通道坐标无效");}
      ring.emplace_back(point.x, point.y);
    }
    if (ring.size() == 4) {
      const Vec center = std::accumulate(ring.begin(), ring.end(), Vec(0, 0)) / 4.0;
      std::sort(ring.begin(), ring.end(), [&](const Vec & a, const Vec & b) {
        return std::atan2(a.y()-center.y(), a.x()-center.x()) < std::atan2(b.y()-center.y(), b.x()-center.x());
      });
    }
    ring = garage_road_model::validatePolygon(ring);
    auto road = roadForPath(ring, roads.size(), models);
    if (!road.valid) {throw std::runtime_error("通道拟合失败: " + road.reason);}
    start_polygon.consider(roads.size(), position, ring);
    roads.push_back(std::move(road));
  }

  if (!start_polygon.inside &&
    start_polygon.boundary_distance > node_->get_parameter_or<double>("dis_thr", 2.5))
  {
    throw std::runtime_error("机器人离通道太远");
  }
  const size_t first = start_polygon.index;
  const auto & road = roads.at(first);
  const Ring side_a = sidePoints(road, true);
  const Foot start_a = project(side_a, position, road.boundary);
  const Vec tangent = (side_a[start_a.segment + 1] - side_a[start_a.segment]).normalized();
  double away = tangent.dot(position - vehicle);
  if (pointInsidePolygon(vehicle, road.boundary, 0.05)) {
    away = start_a.station - project(side_a, vehicle, road.boundary).station;
  }
  if (std::abs(away) < 1e-4) {
    const double yaw = tf2::getYaw(robot.orientation);
    away = tangent.dot(Vec(std::cos(yaw), std::sin(yaw)));
  }
  std::optional<Passage> current = Passage{first, away >= 0.0};
  std::vector<bool> visited(roads.size());
  std::vector<EdgeStation> stations;
  while (current) {
    const Ring line = sidePoints(roads[current->index], current->forward);
    std::optional<Foot> start;
    if (stations.empty()) {
      start = project(line, position, roads[current->index].boundary);
      const size_t i = start->segment;
      const Vec base = line[i] + offset_ * joinNormal(line, i);
      const Vec delta = line[i+1] + offset_ * joinNormal(line, i+1) - base;
      if (delta.squaredNorm() > 1e-8) {
        const double t = std::clamp((position - base).dot(delta) / delta.squaredNorm(), 0.0, 1.0);
        start->point = line[i] + t * (line[i+1] - line[i]);
      }
    }
    appendStations(line, current->index, start, resolution_, stations);
    visited[current->index] = true;
    current = nextRoad(roads, *current, visited);
  }

  nav_msgs::msg::Path reference;
  std::vector<Point> normals;
  for (const auto & station : stations) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    const Vec base = station.position + offset_ * station.normal;
    pose.pose.position.x = base.x();
    pose.pose.position.y = base.y();
    reference.poses.push_back(pose);
    normals.emplace_back(station.normal.x(), station.normal.y());
  }
  auto connected = [&](size_t i, const auto & from, const auto & to) {
    const auto & station = stations[i];
    const auto & ring = roads[station.road].boundary;
    const Vec candidate(to.x, to.y);
    const Ring * previous = i && stations[i - 1].road != station.road ?
      &roads[stations[i - 1].road].boundary : nullptr;
    if (!lineInside(station.position, candidate, ring)) {return false;}
    if (i == 0 && !start_polygon.inside) {return true;}  // 由 costmap 检查从通道外接入的第一段。
    return lineInside({from.x, from.y}, candidate, ring, previous);
  };
  search_offsets(reference, normals, inverse, robot, checker, report, connected, &car);
}
}  // namespace garage_utils_pkg

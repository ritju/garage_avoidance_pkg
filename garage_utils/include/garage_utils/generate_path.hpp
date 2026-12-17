#ifndef GARAGE_UTILS__GENERATE_PATH_HPP_
#define GARAGE_UTILS__GENERATE_PATH_HPP_

#include "garage_utils/types.hpp"
#include "garage_utils_msgs/msg/road_model_array.hpp"
#include "rclcpp/rclcpp.hpp"

#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/polygon.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <algorithm>
#include <functional>
#include "garage_utils/footprint_check.hpp"


namespace garage_utils_pkg
{
        
        struct PathSearchReport {
          size_t planned{0}, checked{0}, attempts{0}, interrupted{0};
          double x{0}, y{0};
          std::string reason;
        };

        class GeneratePath
        {
        public:
                explicit GeneratePath(rclcpp::Node::SharedPtr node);
                ~GeneratePath();

                void process_(const std::vector<EnhancedPoint>& points, const std::vector<geometry_msgs::msg::Polygon>& polygons, bool path_inverse,
                  const geometry_msgs::msg::Pose & robot, const FootprintCheck & checker, PathSearchReport & report);
                void process_fitted(const std::vector<geometry_msgs::msg::Polygon> & polygons,
                  const Point & car, bool inverse, const geometry_msgs::msg::Pose & robot,
                  const FootprintCheck & checker, PathSearchReport & report);
                void process_fitted(const std::vector<geometry_msgs::msg::Polygon> & polygons,
                  const Point & car, bool inverse, const geometry_msgs::msg::Pose & robot,
                  const FootprintCheck & checker, PathSearchReport & report,
                  const garage_utils_msgs::msg::RoadModelArray * models);
                int find_polygon_index(const EnhancedPoint& pt1, const EnhancedPoint& pt2, const std::vector<geometry_msgs::msg::Polygon>& polygons);
                std::pair<Point, Point> find_edge(const EnhancedPoint& pt1, const EnhancedPoint& pt2, const EnhancedRect& rect);
                nav_msgs::msg::Path generate_path_for_one_segment(const EnhancedPoint& pt1, const EnhancedPoint& pt2, const geometry_msgs::msg::Polygon& polygons);
                std::pair<Point, Point> generate_path_for_one_segment2(const EnhancedPoint& pt1, const EnhancedPoint& pt2, const geometry_msgs::msg::Polygon& polygons);
                void add_orientation_for_path(nav_msgs::msg::Path &path, bool path_inverse);
                void filter_for_path(nav_msgs::msg::Path &path);
                void filter_for_path2(nav_msgs::msg::Path &path);

                bool isPointOnSegment(double px, double py, double x1, double y1, double x2, double y2);
                bool isPointInPolygon(double px, double py, const std::vector<Vertex> polygon);
                void sortVertices(EnhancedRect& rect); 
                // 找到某一个点在线段上离它最近的点  
                std::pair<double, double> find_neareast_point(double px, double py, double seg1x, double seg1y, double seg2x, double seg2y);  

                nav_msgs::msg::Path get_path()
                {
                        return path_;
                }

                void optimize_neighbored_path(std::vector<std::pair<Point, Point>>& path_all);
                void update_two_neighbored_line(std::pair<Point, Point>& line1, std::pair<Point, Point>& line2);

                void convert_polygon_to_rect(const geometry_msgs::msg::Polygon& polygon, EnhancedRect& rect);

                void init_params();
                std::vector<std::pair<double, double>> offset(double dis, std::pair<double, double> pt1, std::pair<double, double> pt2);

                // 递归函数
                
        
        private:
                using ConnectionCheck = std::function<bool(size_t, const geometry_msgs::msg::Point &,
                  const geometry_msgs::msg::Point &)>;
                void search_offsets(nav_msgs::msg::Path & reference, const std::vector<Point> & normals,
                  bool inverse, const geometry_msgs::msg::Pose & robot, const FootprintCheck & checker,
                  PathSearchReport & report, const ConnectionCheck & connected = {},
                  const Point * fitted_car_position = nullptr);
                rclcpp::Node::SharedPtr node_;
                nav_msgs::msg::Path path_;
                std::vector<EnhancedPoint> points_;
                std::vector<geometry_msgs::msg::Polygon> polygons_;

                // params
                double offset_;
                double offset_max_;
                double offset_step_;
                double resolution_;
        };
} // end of namespace

#endif






#include "garage_utils/compute_right_edge_path.hpp"
#include "start_polygon.hpp"
#include <chrono>
#include <stdexcept>

namespace garage_utils_pkg
{
        ComputeRightEdgePathActionServer::ComputeRightEdgePathActionServer(const rclcpp::NodeOptions & options)
                : Node("compute_right_edge_path_action_server", options)
        {
                RCLCPP_INFO(get_logger(), "compute_right_edge_path_action_server constructor.");
                using namespace std::placeholders;

                init_params();

                // init tf2
                this->tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
                this->tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer_);                
                
                using RoadModels = garage_utils_msgs::msg::RoadModelArray;
                road_models_sub_ = create_subscription<RoadModels>(
                    "/garage_road_models", rclcpp::QoS(1).reliable().transient_local(),
                    [this](RoadModels::ConstSharedPtr msg) {
                        std::lock_guard<std::mutex> lock(map_mutex_);
                        road_models_ = std::move(msg);
                    });
                costmap_sub_ = create_subscription<nav2_msgs::msg::Costmap>(
                    "/global_costmap/costmap_raw", rclcpp::QoS(1).best_effort(),
                    [this](nav2_msgs::msg::Costmap::ConstSharedPtr msg) {
                        std::lock_guard<std::mutex> lock(map_mutex_);
                        costmap_ = msg;
                    });
                footprint_sub_ = create_subscription<geometry_msgs::msg::PolygonStamped>(
                    "/global_costmap/published_footprint", rclcpp::QoS(1).best_effort(),
                    [this](geometry_msgs::msg::PolygonStamped::ConstSharedPtr msg) {
                        std::lock_guard<std::mutex> lock(map_mutex_);
                        footprint_ = msg;
                    });
                std::vector<geometry_msgs::msg::Polygon>().swap(polygons_);

                auto callback_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
                auto pub_ops = rclcpp::PublisherOptions();
                pub_ops.callback_group = callback_group;
                path_pub_ = this->create_publisher<nav_msgs::msg::Path>(this->path_topic_name_, rclcpp::QoS{1}.reliable(), pub_ops);

                this->action_server_ = rclcpp_action::create_server<ComputeRightEdgePath>(
                this,
                "compute_right_edge_path_action_server",
                std::bind(&ComputeRightEdgePathActionServer::handle_goal, this, _1, _2),
                std::bind(&ComputeRightEdgePathActionServer::handle_cancel, this, _1),
                std::bind(&ComputeRightEdgePathActionServer::handle_accepted, this, _1));
        }
        
        ComputeRightEdgePathActionServer::~ComputeRightEdgePathActionServer()
        {
                delete path_searcher_;
                delete model_generator_;
                delete path_generator_;
        }

        void ComputeRightEdgePathActionServer::init_params()
        {
                this->declare_parameter<std::string>("path_topic_name", "garage_path");
                this->declare_parameter<double>("dis_thr", 2.5);
                this->declare_parameter<bool>("test", false);
                this->declare_parameter<double>("robot_x_test", 0.0);
                this->declare_parameter<double>("robot_y_test", 3.5);
                this->declare_parameter<bool>("strict_mode", true);                
                this->declare_parameter<double>("offset_min", 0.7);
                this->declare_parameter<double>("offset_max", 4.0);
                this->declare_parameter<double>("offset_step", 0.5);
                this->declare_parameter<double>("resolution", 1.0);
                this->declare_parameter<bool>("allow_inverse", false);

                this->dis_thr_ = this->get_parameter_or("dis_thr", 2.5);
                this->path_topic_name_ = this->get_parameter_or("path_topic_name", std::string("garage_path"));
                this->test = this->get_parameter_or("test", false);
                this->robot_x_test = this->get_parameter_or("robot_x_test", 0.0);
                this->robot_y_test = this->get_parameter_or("robot_y_test", 3.5);
                this->strict_mode = this->get_parameter_or("strict_mode", true);
                this->offset_ = this->get_parameter_or("offset_min", 0.7);
                this->resolution_ = this->get_parameter_or("resolution", 1.0);
                this->allow_inverse_ = this->get_parameter_or("allow_inverse", false);

                RCLCPP_INFO(get_logger(), "------------ list params ------------ ");
                RCLCPP_INFO(get_logger(), "dist_thr: %f", this->dis_thr_);
                RCLCPP_INFO(get_logger(), "path_topic_name: %s", this->path_topic_name_.c_str());
                RCLCPP_INFO(get_logger(), "robot_x_test: %f", robot_x_test);
                RCLCPP_INFO(get_logger(), "robot_y_test: %f", robot_y_test);
                RCLCPP_INFO(get_logger(), "test: %s", test?"true":"false");
                RCLCPP_INFO(get_logger(), "strict_mode: %s", strict_mode?"true":"false");
                RCLCPP_INFO(get_logger(), "offset_min: %f", this->offset_);
                RCLCPP_INFO(get_logger(), "resolution: %f", this->resolution_);
                RCLCPP_INFO(get_logger(), "allow_inverse: %s", allow_inverse_?"true":"false");
                RCLCPP_INFO(get_logger(), "------------------------------------- ");
        }

        void ComputeRightEdgePathActionServer::print_polygons(const std::vector<geometry_msgs::msg::Polygon> polygons)
        {
                for (size_t i = 0; i < polygons.size(); i++)
                {
                        std::stringstream ss;
                        ss << "[";
                        geometry_msgs::msg::Polygon polygon = polygons[i];
                        for (size_t j = 0; j < polygon.points.size(); j++)
                        {
                                geometry_msgs::msg::Point32 point = polygon.points[j];
                                ss << "(" <<  point.x << ", " << point.y << ")";
                                if (j != (polygon.points.size() - 1))
                                {
                                        ss << ", ";
                                }
                        }
                        ss << "]";
                        RCLCPP_INFO(get_logger(), "polygon %zd: %s", i, ss.str().c_str());
                }
        }

        void ComputeRightEdgePathActionServer::print_rect(const EnhancedRect& rect)
        {
                auto vertices = rect.vertices;
                for (size_t i = 0; i < vertices.size(); i++)
                {
                        RCLCPP_INFO(get_logger(), "vertices %zd: (%f, %f, %f)", i, vertices[i].x, vertices[i].y, vertices[i].angle);
                }
                RCLCPP_INFO(get_logger(), "middle_long_line: (%f, %f), (%f, %f)", 
                        rect.middle_long_line[0].first, rect.middle_long_line[0].second,
                        rect.middle_long_line[1].first, rect.middle_long_line[1].second);
        }

        rclcpp_action::GoalResponse ComputeRightEdgePathActionServer::handle_goal(const rclcpp_action::GoalUUID & uuid,std::shared_ptr<const ComputeRightEdgePath::Goal> goal)
        {
                (void)uuid;

                RCLCPP_INFO(get_logger(), "Received goal with %zu polygons", goal->polygons.size());
                return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;                
        }

        rclcpp_action::CancelResponse ComputeRightEdgePathActionServer::handle_cancel(const std::shared_ptr<GoalHandleComputeRightEdgePath> goal_handle)
        {
                RCLCPP_INFO(this->get_logger(), "Received request to cancel goal");
                
                (void)goal_handle;                
                return rclcpp_action::CancelResponse::ACCEPT;
        }

        void ComputeRightEdgePathActionServer::handle_accepted(const std::shared_ptr<GoalHandleComputeRightEdgePath> goal_handle)
        {
                using namespace std::placeholders;
                // this needs to return quickly to avoid blocking the executor, so spin up a new thread
                std::thread{std::bind(&ComputeRightEdgePathActionServer::execute, this, _1), goal_handle}.detach();
        }

        void ComputeRightEdgePathActionServer::execute(const std::shared_ptr<GoalHandleComputeRightEdgePath> goal_handle)
        {
                std::lock_guard<std::mutex> execution_lock(execution_mutex_);
                const auto started = std::chrono::steady_clock::now();
                PathSearchReport report;
                path_.poses.clear();
                auto result = std::make_shared<garage_utils_msgs::action::ComputeRightEdgePath::Result>();

                try
                {
                        polygons_ = goal_handle->get_goal()->polygons;
                        car_pose_ = goal_handle->get_goal()->car_pose;
                        path_inverse_ = false;
                        auto node_ptr = shared_from_this();
                        if (!model_generator_) {model_generator_ = new GenerateModel(node_ptr);}
                        if (!path_searcher_) {path_searcher_ = new ShortestPathSearch(node_ptr);}
                        if (!path_generator_) {path_generator_ = new GeneratePath(node_ptr);}

                        garage_utils_msgs::msg::RoadModelArray::ConstSharedPtr models;
                        nav2_msgs::msg::Costmap::ConstSharedPtr map;
                        geometry_msgs::msg::PolygonStamped::ConstSharedPtr footprint;
                        {
                            std::lock_guard<std::mutex> lock(map_mutex_);
                            models = road_models_;
                            map = costmap_;
                            footprint = footprint_;
                        }
                        if (!map || !footprint) {
                            throw std::runtime_error("尚未收到代价地图或 footprint");
                        }
                        const auto local_footprint = tf_buffer_->transform(*footprint,
                            "base_link", tf2::durationFromSec(0.1));
                        FootprintCheck checker(*map, local_footprint.polygon);

                        // 检查goal的合法性
                        std::string reason;
                        if (!goal_checker(goal_handle->get_goal(), reason))
                        {
                                throw std::runtime_error(reason);
                        }
                        
                        RCLCPP_INFO(get_logger(), "Begin to compute path following right edge.");
                        const auto goal = goal_handle->get_goal();

                        // 根据car和机器人的位置，截断其所在的polygon
                        while(!get_map_robot_tf())
                        {
                                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "Waiting for get tf of robot in map.");
                                std::this_thread::sleep_for(std::chrono::duration<double>(0.2));
                        }

                        double robot_x, robot_y, robot_theta, car_x, car_y;
                        robot_x = map_robot_tf.getOrigin().getX();
                        robot_y = map_robot_tf.getOrigin().getY();
                        robot_theta = tf2::getYaw(map_robot_tf.getRotation());
                        car_x = goal->car_pose.pose.position.x;
                        car_y = goal->car_pose.pose.position.y;
                        this->robot_need_turn_ = calculate_robot_need_turn(robot_x, robot_y, robot_theta, car_x, car_y);
                        RCLCPP_INFO(get_logger(), "robot need to turn around: %s, allow inverse: %s",
                                this->robot_need_turn_ ? "true" : "false", this->allow_inverse_ ? "true" : "false");

                        if (this->allow_inverse_ && this->robot_need_turn_)
                        { 
                                this->path_inverse_ = true;    // 有一个控制是否掉头的变量
                                RCLCPP_INFO(get_logger(), "allow inverse path, will generate path in inverse direction");
                        }


                        // test
                        if (this->test)
                        {
                                robot_x = robot_x_test;
                                robot_y = robot_y_test;
                        }
                        
                        geometry_msgs::msg::Pose robot_pose;
                        robot_pose.position.x = robot_x;
                        robot_pose.position.y = robot_y;
                        robot_pose.orientation = tf2::toMsg(map_robot_tf.getRotation());
                        const bool fitted = std::any_of(polygons_.begin(), polygons_.end(),
                            [](const auto & poly) {return poly.points.size() != 4;});
                        if (fitted) {
                            path_generator_->process_fitted(polygons_, {car_x, car_y}, path_inverse_,
                                robot_pose, checker, report, models.get());
                        } else {
                            generate_rectangle_path(robot_x, robot_y, car_x, car_y, robot_pose, checker, report);
                        }
                        this->path_ = path_generator_->get_path();

                        // 给path添加时间戳
                        auto stamp = this->get_clock()->now();
                        this->path_.header.stamp = stamp;
                        for (size_t i = 0; i < this->path_.poses.size(); i++)
                        {
                                this->path_.poses[i].header.stamp = stamp;
                                this->path_.poses[i].pose.position.z = i;
                        }

                        if (goal_handle->is_canceling()) {
                            result->reason = "算路已取消";
                            goal_handle->canceled(result);
                            RCLCPP_INFO(get_logger(), "[靠边路径] 已取消，原计划 %zu 点，已检查 %zu 点，返回 0 点", report.planned, report.checked);
                            return;
                        }
                        // 4、publish path
                        this->path_pub_->publish(this->path_);

                        RCLCPP_INFO(get_logger(), "----- print path's poses -----");
                        for (size_t i = 0; i < this->path_.poses.size(); i++)
                        {
                                RCLCPP_INFO(get_logger(), "poses: (%.1f, %.1f)",
                                        this->path_.poses[i].pose.position.x,
                                        this->path_.poses[i].pose.position.y);
                        }

                        
                        if (rclcpp::ok())
                        {
                                result->success = true;
                                result->path = this->path_;
                                result->poses = this->path_.poses;
                                goal_handle->succeed(result);
                                RCLCPP_INFO(get_logger(), "Goal succeed");
                        }
                }
                catch(const std::exception& e)
                {
                        RCLCPP_ERROR(get_logger(), "catch std::exception: %s", e.what());
                        result->success = false;
                        result->reason = e.what();
                        goal_handle->abort(result);
                }
                catch(const std::string& e)
                {
                        RCLCPP_INFO(get_logger(), "catch std::string exception: %s", e.c_str());
                        result->success = false;
                        result->reason = e;
                        goal_handle->abort(result);
                }
                const double elapsed = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now()-started).count();
                const size_t returned = result->success ? result->poses.size() : 0;
                if (report.interrupted != 0) {
                    RCLCPP_WARN(get_logger(),
                        "[靠边路径] 原计划 %zu 点，已检查 %zu 点，返回前 %zu 点；第 %zu 点中断，参考位置=(%.3f, %.3f)，最大偏移=%.2f m，横向尝试 %zu 次，耗时 %.3f ms，最后失败原因=%s",
                        report.planned, report.checked, returned, report.interrupted,
                        report.x, report.y, get_parameter("offset_max").as_double(),
                        report.attempts, elapsed, report.reason.c_str());
                } else {
                    RCLCPP_INFO(get_logger(),
                        "[靠边路径] 原计划 %zu 点，已检查 %zu 点，返回 %zu 点，横向尝试 %zu 次，耗时 %.3f ms，结果=%s",
                        report.planned, report.checked, returned, report.attempts, elapsed,
                        result->success ? "完整通过，无中断" : result->reason.c_str());
                }
        }

        void ComputeRightEdgePathActionServer::generate_rectangle_path(
            double robot_x, double robot_y, double car_x, double car_y,
            const geometry_msgs::msg::Pose & robot_pose, const FootprintCheck & checker, PathSearchReport & report)
        {
                        geometry_msgs::msg::Polygon polygon_first;
                        Point p1_selected, p2_selected, p3_selected, p4_selected;
                        StartPolygon start;
                        auto cut_start = [&]() {
                            if (polygons_.empty()) {throw std::runtime_error("没有剩余可裁剪的通道");}
                            start = selectStartPolygon(robot_x, robot_y, polygons_);
                            RCLCPP_INFO(get_logger(), "current_index: %zu", start.index);
                            auto points = generate_first_polygon(robot_x, robot_y, car_x, car_y, polygons_[start.index]);
                            polygons_.erase(polygons_.begin() + start.index);
                            return points;
                        };
                        auto p_v = cut_start();
                        // 起点恰好在通道末端，沿用原来的下一通道重试。
                        if (p_v[0] == p_v[2] || p_v[1] == p_v[3])
                        {
                                p_v = cut_start();
                        }

                        p1_selected = p_v[0];
                        p2_selected = p_v[1];
                        p3_selected = p_v[2];
                        p4_selected = p_v[3];
                        
                        
                        // 更新 polygon_first   裁剪完后写回polygons_
                        polygon_first.points.clear();
                        geometry_msgs::msg::Point32 pt32;
                        
                        pt32.x = p1_selected.first;
                        pt32.y = p1_selected.second;
                        polygon_first.points.push_back(pt32);
                        
                        pt32.x = p2_selected.first;
                        pt32.y = p2_selected.second;
                        polygon_first.points.push_back(pt32);
                        
                        pt32.x = p3_selected.first;
                        pt32.y = p3_selected.second;
                        polygon_first.points.push_back(pt32);
                        
                        pt32.x = p4_selected.first;
                        pt32.y = p4_selected.second;
                        polygon_first.points.push_back(pt32);

                        this->polygons_.emplace(this->polygons_.begin(), polygon_first);

                        RCLCPP_INFO(get_logger(), "print polygons after cutting.");
                        print_polygons(this->polygons_);

                        // 1、generate model    把通道变成线
                        std::vector<std::vector<Point>> rects;
                        for (size_t i = 0; i < this->polygons_.size(); i++)
                        {
                                auto polygon = polygons_[i];
                                std::vector<Point> rect;
                                for (size_t j = 0; j < polygon.points.size(); j++)
                                {
                                        Point point;
                                        point.first = polygon.points[j].x;
                                        point.second = polygon.points[j].y;
                                        rect.push_back(point);                                
                                }
                                rects.push_back(rect);
                        }

                        model_generator_->print_rects(rects);
                        model_generator_->set_robot_and_car_pose(robot_x, robot_y, car_x, car_y);
                        model_generator_->process_(rects, dis_thr_, start.inside);
                        auto points = model_generator_->get_points();

                        // 打印 model中的points
                        RCLCPP_INFO(get_logger(), "print result");
                        RCLCPP_INFO(get_logger(), "points size: %zd", points.size());
                        for (size_t i = 0; i < points.size(); i++)
                        {
                                auto point = points[i];
                                RCLCPP_INFO(get_logger(), "---------- points %zd ----------", i);
                                RCLCPP_INFO(get_logger(), "index: %d", point.index);
                                RCLCPP_INFO(get_logger(), "visited: %s", point.visited?"true":"false");
                                RCLCPP_INFO(get_logger(), "coord: (%f, %f)", point.coord.first, point.coord.second);
                                std::stringstream ss;
                                // RCLCPP_INFO(node->get_logger(), "adjacent_vec size: %zd", point.adjacent_vec.size());
                                for (size_t j = 0; j < point.adjacent_vec.size(); j++)
                                {
                                        ss << point.adjacent_vec[j] ;
                                        if (j == point.adjacent_vec.size() - 1)
                                        {
                                                ss << " ";
                                        }
                                        else
                                        {
                                                ss << ", ";
                                        }
                                }
                                RCLCPP_INFO(get_logger(), "adjacent: [ %s]", ss.str().c_str());
                        }

                        // 2、把points排序，生成路线    DFS遍历 + 子树距离贪心排序
                        int start_index = path_searcher_->get_start_point_index(robot_x, robot_y, points);
                        path_searcher_->process_(points, start_index);

                        auto path = path_searcher_->get_path();
                        path_searcher_->filter_path(points, path);
                        std::stringstream ss;
                        for (size_t i = 0; i < path.size(); i++)
                        {
                                ss << path[i] << " ";
                        }
                        RCLCPP_INFO(get_logger(), "filtered path : [ %s]", ss.str().c_str());

                        // 3、按遍历顺序取点。重叠起点沿用裁剪方向，先去掉折回来车侧的路段，
                        // 再生成侧边偏移点，避免把折返段的第一个点也拼进路径。
                        std::vector<EnhancedPoint> points_ordered;
                        for (int id : path)
                        {
                                const auto point = std::find_if(points.begin(), points.end(),
                                    [id](const EnhancedPoint & p) {return p.index == id;});
                                if (point == points.end()) {throw std::runtime_error("路径引用了不存在的通道节点");}
                                if (strict_mode && start.overlap && !points_ordered.empty())
                                {
                                        const auto & from = points_ordered.back().coord;
                                        const auto & to = point->coord;
                                        const double along = (to.first - from.first) * (robot_x - car_x) +
                                            (to.second - from.second) * (robot_y - car_y);
                                        if (along < 0.0) {break;}
                                }
                                points_ordered.push_back(*point);
                        }
                        path_generator_->process_(points_ordered, this->polygons_, this->path_inverse_,
                            robot_pose, checker, report);
        }

        double ComputeRightEdgePathActionServer::theta_between_two_edges(Point seg1_pt1, Point seg1_pt2, Point seg2_pt1, Point seg2_pt2)
        {
              // 计算两条线段的方向向量                     //区分裁剪通道的长边还是短边
                const double vec1_x = seg1_pt2.first - seg1_pt1.first;
                const double vec1_y = seg1_pt2.second - seg1_pt1.second;
                const double vec2_x = seg2_pt2.first - seg2_pt1.first;
                const double vec2_y = seg2_pt2.second - seg2_pt1.second;

                // 计算点积
                const double dot = vec1_x * vec2_x + vec1_y * vec2_y;

                // 计算向量模长
                const double norm1 = std::hypot(vec1_x, vec1_y);
                const double norm2 = std::hypot(vec2_x, vec2_y);

                // 处理无效输入（线段退化为点）
                if (norm1 == 0.0 || norm2 == 0.0) {
                        return 0.0; // 默认返回0，实际可根据需求修改
                }

                // 计算余弦值，并限制在[0, 1]范围内
                double cos_theta = std::abs(dot) / (norm1 * norm2);
                // cos_theta = std::clamp(cos_theta, 0.0, 1.0);

                // 计算并返回夹角（弧度值）
                return std::acos(cos_theta);  
        }

        double ComputeRightEdgePathActionServer::point_to_line_distance_smart(double px, double py, double x1, double y1, double x2, double y2)
        {                
                double fx, fy; // 点到线段的垂线与线段所在的直线的交点                              // 是判断点离哪条边更"近"时做比较
                double t;      // fy = y1 + t * (y2 - y1); fx = x1 + t * (x2 - x1)
                double dx = x2 - x1;
                double dy = y2 - y1;
                // 线段的两个端点为同一个点
                if (x1 == x2 && y1 == y2)
                {
                        fx = x1;
                        fy = y1;
                        return distance(px, py, fx, fy);
                }
                else
                {
                        double vx = px - x1;
                        double vy = py - y1;
                        t = (vx * dx + vy * dy) / (dx * dx + dy * dy);
                        fx = x1 + t * (x2 - x1);
                        fy = y1 + t * (y2 - y1);
                }
                
                if (t > 0 && t <= 1.0)
                {
                        return distance(px, py, fx, fy);
                }
                else
                {
                        return (distance(px, py, x1, y1) + distance(px, py, x2, y2)) / 2.0;
                }
        }
        // 用车和机器人的相对方位算：车是否在机器人“身后一侧”、夹角是否 ≥ 90°
        bool ComputeRightEdgePathActionServer::calculate_robot_need_turn(double robot_x, double robot_y, double robot_theta,
                               double car_x, double car_y) 
        {   
                double PI = 3.14159265358979323846;
                // 1. 计算从汽车指向机器人的方向角
                double dx = robot_x - car_x;   // 注意这里是 robot - car
                double dy = robot_y - car_y;
                double direction_from_car_to_robot = std::atan2(dy, dx);   // 范围 [-π, π]

                // 2. 计算与机器人当前朝向的角度差
                double diff = direction_from_car_to_robot - robot_theta;

                // 3. 归一化到 [-π, π]
                diff = std::fmod(diff, 2 * PI);
                if (diff > PI) diff -= 2 * PI;
                if (diff < -PI) diff += 2 * PI;

                // 4. 取绝对值，若小于 π/2 则不需要调头，否则需要调头
                diff = std::fabs(diff);
                return diff >= PI / 2;
                }

        bool ComputeRightEdgePathActionServer::get_map_robot_tf()
        {
                std::string errMsg;
                std::string refFrame = "map";
                std::string childFrame = "base_link";
                geometry_msgs::msg::TransformStamped transformStamped;

                if (!this->tf_buffer_->canTransform(refFrame, childFrame, tf2::TimePointZero,
                        tf2::durationFromSec(0.5), &errMsg))
                {
                        RCLCPP_ERROR_STREAM(this->get_logger(), "Unable to get TF from " 
                                << refFrame << " to " << childFrame << ": " << errMsg);
                        return false;
                } 
                else 
                {
                        try 
                        {
                                transformStamped = this->tf_buffer_->lookupTransform( refFrame, childFrame, tf2::TimePointZero, tf2::durationFromSec(0.5));
                                tf2::fromMsg(transformStamped.transform, this->map_robot_tf);
                                return true;       
                        } 
                        catch (const tf2::TransformException & e) 
                        {
                                RCLCPP_ERROR_STREAM(
                                this->get_logger(),
                                "Error in lookupTransform of " << childFrame << " in " << refFrame << " : " << e.what());
                                return false;
                        }
                }
        }

        StartPolygon ComputeRightEdgePathActionServer::selectStartPolygon(
            double x, double y, const std::vector<geometry_msgs::msg::Polygon> & polygons)
        {
                const Eigen::Vector2d position(x, y);
                StartPolygon start;
                for (size_t i = 0; i < polygons.size(); ++i)
                {
                        std::vector<Eigen::Vector2d> boundary;
                        for (const auto & point : polygons[i].points)
                        {
                                boundary.emplace_back(point.x, point.y);
                        }
                        start.consider(i, position, boundary);
                }
                if (start.inside) {return start;}

                // 矩形通道外沿用原有的接入距离算法。
                double distance_polygon_min = std::numeric_limits<double>::max();

                for (size_t i = 0; i < polygons.size(); i++)
                {
                        const auto & polygon = polygons[i];
                        double distance_side_min = std::numeric_limits<double>::max();
                        for (size_t j = 0; j < polygon.points.size(); j++)
                        {
                                auto point1 = polygon.points[j];
                                auto point2 = polygon.points[(j+1)%(polygon.points.size())];
                                double distance = point_to_line_distance_smart(x, y, point1.x, point1.y, point2.x, point2.y);
                                if (distance < distance_side_min)
                                {
                                        distance_side_min = distance;
                                }
                        }
                        if (distance_side_min < distance_polygon_min)
                        {
                                distance_polygon_min = distance_side_min;
                                start.index = i;
                        }
                }
                start.boundary_distance = distance_polygon_min;
                return start;
        }

        std::vector<Point> ComputeRightEdgePathActionServer::generate_first_polygon(
            double robot_x, double robot_y, double car_x, double car_y,
            const geometry_msgs::msg::Polygon & polygon_first)
        {
                RCLCPP_INFO(get_logger(), "robot_pose: (%f, %f)", robot_x, robot_y);

                // 找到起点边框的middle_long_line
                EnhancedRect enhanced_rect;
                for (size_t j = 0; j < polygon_first.points.size(); j++)
                {
                        Vertex vertex;
                        vertex.x = polygon_first.points[j].x;
                        vertex.y = polygon_first.points[j].y;
                        enhanced_rect.vertices.push_back(vertex);
                }
                model_generator_->sortVertices(enhanced_rect);
                model_generator_->generate_middle_long_line(enhanced_rect);

                RCLCPP_INFO(get_logger(), "print first enhanced rect info before cutting.");
                print_rect(enhanced_rect);

                // 对起点边框进行切割        将排序后的矩形四个顶点，依次两两连接，构建出矩形的四条边
                // 找到两条长边框(和middle_long_line的夹角最小的两条边)
                std::vector<std::pair<Point, Point>> edges;
                for (size_t i = 0; i < enhanced_rect.vertices.size(); i++)
                {
                        std::pair<Point, Point> edge;
                        edge.first.first = enhanced_rect.vertices[i].x;
                        edge.first.second = enhanced_rect.vertices[i].y;
                        edge.second.first = enhanced_rect.vertices[ (i + 1) % 4].x;
                        edge.second.second = enhanced_rect.vertices[(i + 1) % 4].y;
                        edges.push_back(edge);
                }
                // 把edges按与middle_long_line的夹角按从小到大的顺序排序
                std::sort(edges.begin(), edges.end(), 
                        [enhanced_rect, this](std::pair<Point, Point>& edge1, std::pair<Point, Point>& edge2)
                        {
                                return theta_between_two_edges(edge1.first, edge1.second,
                                        enhanced_rect.middle_long_line[0], enhanced_rect.middle_long_line[1]) 
                                        <
                                        theta_between_two_edges(edge2.first, edge2.second,
                                        enhanced_rect.middle_long_line[0], enhanced_rect.middle_long_line[1]) ;
                        });
                auto long_line1 = edges[0];
                auto long_line2 = edges[1];
                RCLCPP_INFO(get_logger(), "long line1 => [ (%f, %f), (%f, %f) ]", 
                        long_line1.first.first, long_line1.first.second,
                        long_line1.second.first, long_line1.second.second);
                RCLCPP_INFO(get_logger(), "long line2 => [ (%f, %f), (%f, %f) ]", 
                        long_line2.first.first, long_line2.first.second,
                        long_line2.second.first, long_line2.second.second);
                
                // 选取原有的两个顶点
                Point p1_selected, p2_selected;
                // 保证裁剪后的矩形包含机器人前方需要通行的区域，而丢弃机器人已经走过的身后区域
                double l1_x = long_line1.second.first - long_line1.first.first;
                double l1_y = long_line1.second.second - long_line1.first.second;
                double l2_x = long_line2.second.first - long_line2.first.first;
                double l2_y = long_line2.second.second - long_line2.first.second;
                double car_robot_x = robot_x - car_x;
                double car_robot_y = robot_y - car_y;

                double dot1, dot2;

                dot1 = l1_x * car_robot_x + l1_y * car_robot_y;
                if (dot1 > 0)
                {
                        p1_selected = long_line1.second;
                }
                else
                {
                        p1_selected = long_line1.first;
                }

                dot2 = l2_x * car_robot_x + l2_y * car_robot_y;
                if (dot2 > 0)
                {
                        p2_selected = long_line2.second;
                }
                else
                {
                        p2_selected = long_line2.first;
                }

                RCLCPP_INFO(get_logger(), "dot1: %f, dot2: %f", dot1, dot2);
                RCLCPP_INFO(get_logger(), "p1_selected: (%f, %f)", p1_selected.first, p1_selected.second);
                RCLCPP_INFO(get_logger(), "p2_selected: (%f, %f)", p2_selected.first, p2_selected.second);

                // 找到切割的矩形的另外两个点
                Point p3_selected, p4_selected;
                p3_selected = find_neareast_point(robot_x, robot_y, long_line1.first.first, long_line1.first.second, long_line1.second.first, long_line1.second.second);
                p4_selected = find_neareast_point(robot_x, robot_y, long_line2.first.first, long_line2.first.second, long_line2.second.first, long_line2.second.second);

                RCLCPP_INFO(get_logger(), "p3_selected: (%f, %f)", p3_selected.first, p3_selected.second);
                RCLCPP_INFO(get_logger(), "p4_selected: (%f, %f)", p4_selected.first, p4_selected.second);

                std::vector<Point> ret;
                ret.push_back(p1_selected);
                ret.push_back(p2_selected);
                ret.push_back(p3_selected);
                ret.push_back(p4_selected);

                return ret;
        }

        bool ComputeRightEdgePathActionServer::isPointOnSegment(double px, double py, double x1, double y1, double x2, double y2)
        {
                // 判断点是否在线段端点范围内
                if ((px < std::min(x1, x2) - 1e-8) || (px > std::max(x1, x2) + 1e-8) ||
                        (py < std::min(y1, y2) - 1e-8) || (py > std::max(y1, y2) + 1e-8)) 
                        return false;

                // 共线检测‌
                double cross = (x2 - x1)*(py - y1) - (y2 - y1)*(px - x1);
                return fabs(cross) < 1e-8;
        }

        bool ComputeRightEdgePathActionServer::goal_checker(std::shared_ptr<const ComputeRightEdgePath::Goal> goal, std::string& reason)
        {
                bool ret = true;
                if (goal->polygons.empty()) {reason = "没有通道"; return false;}
                auto polygons = goal->polygons;
                for (size_t i = 0; i < polygons.size(); i++)
                {
                        auto points = polygons[i].points;
                        if (points.size() < 4)
                        {
                                reason = "通道至少需要四个顶点";
                                return false;
                        }

                        if (points.size() > 4) {continue;}  // 多点边界由道路模型统一校验。
                        for (size_t j = 0; j < points.size() - 1; j++)
                        {
                                for (size_t k = j + 1; k < points.size(); k++)
                                {
                                        auto pt1 = points[j];
                                        auto pt2 = points[k];
                                        if (pt1 == pt2)
                                        {
                                                reason = "Every point of each polycon shall different.";
                                                return false;
                                        }
                                }
                        }

                        for (size_t l = 0; l < points.size(); l++)
                        {
                                auto pt1 = points[l];
                                auto segment_pt1 = points[(l+1)%4];
                                auto segment_pt2 = points[(l+2)%4];
                                if (isPointOnSegment(pt1.x, pt1.y, segment_pt1.x, segment_pt1.y, segment_pt2.x, segment_pt2.y))
                                {
                                        reason = "Any three points cannot be on a straight line";
                                        return false;
                                }
                        }
                }

                return ret;
        }

} // end of namespace

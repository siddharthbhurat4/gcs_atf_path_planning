#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
// #include <Eigen/Core>

#include "/home/ws/src/gcs_planner/include/gcs_planner/astar_utils.hpp"
#include "/home/ws/src/gcs_planner/include/gcs_planner/corridor_builder.hpp"
#include "/home/ws/src/gcs_planner/include/gcs_planner/gcs_optimizer.hpp"

class GCSPlannerNode : public rclcpp::Node {
    public:
        GCSPlannerNode(): Node("gcs_planner"){
            map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
                "/map", 1,
                std::bind(&GCSPlannerNode::mapCallback, this, std::placeholders::_1));
            
            robot_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("/odom", 1, 
            [this](const nav_msgs::msg::Odometry::SharedPtr msg){odomCallback(msg);});

            astar_path_sub_ = create_subscription<nav_msgs::msg::Path>("/astar_planned_path", 1, 
            [this](const nav_msgs::msg::Path::SharedPtr msg){astarPathCallback(msg);});

            path_pub_ = create_publisher<nav_msgs::msg::Path>("/gcs_planned_path", 1);

            corridor_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/gcs_corridors", 10);
        }

    private:
        rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr robot_odom_sub_;
        rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr astar_path_sub_;
        rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr corridor_pub_;

        bool have_map_{false};
        nav_msgs::msg::OccupancyGrid map_;
        nav_msgs::msg::Odometry robot_pose;
        nav_msgs::msg::Path astar_path_;

        void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg){
            robot_pose.pose.pose.position.x = msg->pose.pose.position.x;
            robot_pose.pose.pose.position.y = msg->pose.pose.position.y;
        }

        void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg){
            map_ = *msg;
            have_map_ = true;
        }

        std::vector<Eigen::Vector2d> convertPathToEigen(const nav_msgs::msg::Path & path_msg){
            std::vector<Eigen::Vector2d> path_eigen;
            path_eigen.reserve(path_msg.poses.size());

            for (const auto & pose_stamped : path_msg.poses)
            {
                const auto & pos = pose_stamped.pose.position;
                path_eigen.emplace_back(pos.x, pos.y);
            }

            return path_eigen;
        }

        void astarPathCallback(const nav_msgs::msg::Path::SharedPtr msg){
            astar_path_ = *msg;
            if(!have_map_) return;

            double startX = astar_path_.poses.front().pose.position.x;
            double startY = astar_path_.poses.front().pose.position.y;
            double goalX = astar_path_.poses.back().pose.position.x;
            double goalY = astar_path_.poses.back().pose.position.y;
            Eigen::Vector2d start(startX, startY);
            Eigen::Vector2d goal_pt(goalX, goalY);

            std::vector<Eigen::Vector2d> astar_path_eigen = convertPathToEigen(astar_path_);
            std::vector<Eigen::Vector2d> sparse = SparsifyPath(astar_path_eigen, 0.5);

            std::vector<ConvexSet> corridor;

            for(auto& p : sparse){
                corridor.push_back(inFlateConvexRegion(p, map_, 1.0));
            }

            //visualize corridors:
            visualization_msgs::msg::MarkerArray marker_array;

            // Optional: clear previous markers
            visualization_msgs::msg::Marker delete_marker;
            delete_marker.action = visualization_msgs::msg::Marker::DELETEALL;
            marker_array.markers.push_back(delete_marker);

            int id = 0;
            for (const auto& convex_set : corridor) {
                auto vertices = computeConvexSetVertices(convex_set);

                if (vertices.size() < 3) continue;  // Skip degenerate sets

                // Outline (LINE_STRIP)
                visualization_msgs::msg::Marker fill;
                fill.header.frame_id = map_.header.frame_id;
                fill.header.stamp = this->get_clock()->now();
                fill.ns = "gcs_corridors";
                fill.id = id++;
                fill.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
                fill.action = visualization_msgs::msg::Marker::ADD;
                fill.pose.orientation.w = 1.0;

                // No scale needed for TRIANGLE_LIST (points are absolute)
                fill.scale.x = 1.0;
                fill.scale.y = 1.0;
                fill.scale.z = 1.0;

                fill.color.a = 0.25;      // semi-transparent
                fill.color.r = 0.3;
                fill.color.g = 0.7;
                fill.color.b = 1.0;

                if (vertices.size() >= 3) {
                    // Fan triangulation: triangles are (0, i, i+1) for i=1 to n-2
                    for (size_t i = 1; i < vertices.size() - 1; ++i) {
                        // Triangle 1: vertex 0
                        geometry_msgs::msg::Point p0;
                        p0.x = vertices[0].x();
                        p0.y = vertices[0].y();
                        p0.z = 0.05;  // slight lift
                        fill.points.push_back(p0);

                        // Triangle 2: vertex i
                        geometry_msgs::msg::Point pi;
                        pi.x = vertices[i].x();
                        pi.y = vertices[i].y();
                        pi.z = 0.05;
                        fill.points.push_back(pi);

                        // Triangle 3: vertex i+1
                        geometry_msgs::msg::Point pi1;
                        pi1.x = vertices[i + 1].x();
                        pi1.y = vertices[i + 1].y();
                        pi1.z = 0.05;
                        fill.points.push_back(pi1);
                    }
                }

                marker_array.markers.push_back(fill);
            }

            if (!marker_array.markers.empty()) {
                corridor_pub_->publish(marker_array);
            }
                std::cout << "corridor size" << std::endl;
                std::cout << corridor.size() << std::endl;

                std::vector<Eigen::Vector2d> refined = solveGCSPath(corridor, start, goal_pt);

                std::cout << "refined size" << std::endl;
                std::cout << refined.size() << std::endl;

                nav_msgs::msg::Path path;
                path.header.frame_id = map_.header.frame_id;

                for(auto & p : refined) {
                    geometry_msgs::msg::PoseStamped ps;
                    ps.pose.position.x = p.x();
                    ps.pose.position.y = p.y();
                    ps.pose.orientation.w = 1.0;
                    path.poses.push_back(ps);
                }
                path_pub_->publish(path);
            }
};

int main(int argc, char** argv){
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GCSPlannerNode>());
    rclcpp::shutdown();
}
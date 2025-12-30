#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include "/home/ws/src/planner/include/planner/global_astar_planner.hpp"

class GlobalPlannerNode: public rclcpp::Node{
    public:
        GlobalPlannerNode(): Node("global_planner"){

            map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>("/map", 1, 
            [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg){mapCallback(msg);});

            goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>("/goal_pose", 1, 
            [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg){goalCallback(msg);});

            robot_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("/odom", 1, 
            [this](const nav_msgs::msg::Odometry::SharedPtr msg){odomCallback(msg);});

            path_pub_ = create_publisher<nav_msgs::msg::Path>("/astar_planned_path", 1);
        }
    
    private:
        Costmap map_;
        AstarPlanner planner_;
        nav_msgs::msg::Odometry robot_pose;

        rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr robot_odom_sub_;
        rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

        // void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        //     map_.width = msg->info.width;
        //     map_.height = msg->info.height;
        //     map_.resolution = msg->info.resolution;
        //     map_.map_data.resize(map_.width * map_.height);
            

        //     map_.width = msg->info.width;
        //     map_.height = msg->info.height;
        //     map_.resolution = msg->info.resolution;
        //     map_.map_data.resize(map_.width * map_.height);

        //     for (size_t i = 0; i < msg->data.size(); ++i) {
        //         map_.map_data[i] = msg->data[i];//> 50 ? 1.0f : 0.0f;
        //     }
        //     // map_.inflate(6);
                

        //     // for(size_t i = 0; i < msg->data.size(); ++i) {
        //     //     // Convert occupancy grid values (-1=unknown, 0-100=occupancy) to int8_t
        //     //     if (msg->data[i] < 0) {
        //     //         map_.map_data[i] = -1;  // Unknown
        //     //     } else if (msg->data[i] > 50) {
        //     //         map_.map_data[i] = 100;  // Occupied
        //     //     } else {
        //     //         map_.map_data[i] = 0;  // Free
        //     //     }
        //     // }
        //     // map_.inflate(6);
            
        //     std::cout << "Map loaded: " << map_.width << "x" << map_.height << std::endl;
        // }

        void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
            map_.width = msg->info.width;
            map_.height = msg->info.height;
            map_.resolution = msg->info.resolution;
            map_.map_data.resize(map_.width * map_.height);
            
            for (size_t i = 0; i < msg->data.size(); ++i) {
                map_.map_data[i] = msg->data[i];
            }

            map_.inflate(4);
            
            // DEBUG: Check what we loaded
            std::cout << "=== MAP LOADED ===" << std::endl;
            std::cout << "Size: " << map_.width << "x" << map_.height << std::endl;
            std::cout << "Data size: " << msg->data.size() << std::endl;
            
            // Check the specific start cell
            int test_idx = 788 + (1045 * map_.width);
            std::cout << "Cell (788,1045) index=" << test_idx << " value=" 
                    << static_cast<int>(map_.map_data[test_idx]) << std::endl;
            
            // Sample some values around that area
            for(int dy = -2; dy <= 2; dy++) {
                for(int dx = -2; dx <= 2; dx++) {
                    int idx = (788 + dx) + ((1045 + dy) * map_.width);
                    std::cout << static_cast<int>(map_.map_data[idx]) << " ";
                }
                std::cout << std::endl;
            }
            
            // Count value distribution
            int count_neg = 0, count_0 = 0, count_100 = 0, count_other = 0;
            for(const auto& val : map_.map_data) {
                if(val < 0) count_neg++;
                else if(val == 0) count_0++;
                else if(val == 100) count_100++;
                else count_other++;
            }
            std::cout << "Unknown(-1): " << count_neg << ", Free(0): " << count_0 
                    << ", Occupied(100): " << count_100 << ", Other: " << count_other << std::endl;
        }

        void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg){
            robot_pose.pose.pose.position.x = msg->pose.pose.position.x;
            robot_pose.pose.pose.position.y = msg->pose.pose.position.y;
        }

        void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            int goalX = static_cast<int>((msg->pose.position.x + 39.9) / map_.resolution);
            int goalY = static_cast<int>((msg->pose.position.y + 54.5) / map_.resolution);
            int startX = static_cast<int>((robot_pose.pose.pose.position.x + 39.9) / map_.resolution);
            int startY = static_cast<int>((robot_pose.pose.pose.position.y + 54.5) / map_.resolution);
            
            std::cout << "Start grid: (" << startX << ", " << startY << ")" << std::endl;
            std::cout << "Goal grid: (" << goalX << ", " << goalY << ")" << std::endl;

            // DEBUG: Check the start cell and neighbors
            std::cout << "Start cell value: " << static_cast<int>(map_.at(startX, startY)) << std::endl;
            std::cout << "Start traversable: " << map_.traversable(startX, startY) << std::endl;
            
            std::array<std::pair<int, int>, 8> dirs = {{{-1, 1}, {0,1}, {1, 1}, {-1, 0}, {1, 0}, {-1, -1}, {0, -1}, {1, -1}}};
            for(int i = 0; i < 8; i++) {
                int nx = startX + dirs[i].first;
                int ny = startY + dirs[i].second;
                int val = static_cast<int>(map_.at(nx, ny));
                bool trav = map_.traversable(nx, ny);
                std::cout << "Neighbor " << i << " (" << nx << "," << ny << "): value=" << val 
                        << " traversable=" << trav << std::endl;
            }
    
            
            auto path = planner_.plan(startX, startY, goalX, goalY, map_);
            std::cout << "Path planned with " << path.size() << " points" << std::endl;
            
            nav_msgs::msg::Path path_msg;
            path_msg.header.frame_id = "map";
            path_msg.header.stamp = this->now();
            
            for(const auto& p : path) {
                geometry_msgs::msg::PoseStamped ps;
                ps.header.frame_id = "map";
                // Convert grid coordinates back to world coordinates
                ps.pose.position.x = (p.x * map_.resolution) - 39.9;  // ✓ Convert back!
                ps.pose.position.y = (p.y * map_.resolution) - 54.5;  // ✓ Convert back!
                ps.pose.position.z = 0.0;
                ps.pose.orientation.w = 1.0;
                path_msg.poses.push_back(ps);
            }
            path_pub_->publish(path_msg);
        }

};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GlobalPlannerNode>());
    rclcpp::shutdown();
    return 0;
}
#include <queue>
#include <unordered_map>
#include "common_types.hpp"
#include "costmap.hpp"

struct Node{
    int x, y;
    double g, h;
    Node* parent {nullptr};

};

struct Compare{
    bool operator() (Node* a, Node* b){
        return (a->g + a->h) > (b->g + b->h); 
    }
};

class AstarPlanner{
    public:
        std::vector<Pose2d> plan(int startX, int startY, int goalX, int goalY, const Costmap& map){
            std::priority_queue<Node*, std::vector<Node*>, Compare> open_list;
            std::unordered_map<int, double> visited_closed_list;
            std::cout << startX << std::endl;
            std::cout << startY << std::endl;
            
            auto index_hash = [&](int x, int y){ return x + (map.width * y);};

            Node* start_node = new Node{startX, startY, 0.0, std::hypot((goalX - startX), (goalY - startY))};

            open_list.push(start_node);

            std::array<std::pair<int, int>,8> neighbor_dirs = {{{-1, 1}, {0,1}, {1, 1}, {-1, 0}, {1, 0}, {-1, -1}, {0, -1}, {1, -1}}};

            while (!open_list.empty()){
                std::cout << "inside while astar" << std::endl;
                
                Node* current_node = open_list.top();
                std::cout << "before pop" << std::endl;
                std::cout << current_node->x << std::endl;
                std::cout << current_node->y << std::endl;
                
                open_list.pop();

                if(current_node->x == goalX && current_node->y == goalY){
                    //reconstuct the path
                    std::cout << "path found" << std::endl;
                    std::vector<Pose2d> path;
                    while (current_node != nullptr){
                        path.push_back(Pose2d{double(current_node->x), double(current_node->y)});
                        current_node = current_node->parent;
                    }
                    std::reverse(path.begin(), path.end());
                    return path;
                }

                for (auto direction : neighbor_dirs){
                    std::cout<< "in for, before traversable check" << std::endl;
                    int neighbor_x = current_node->x + direction.first;
                    int neighbor_y = current_node->y + direction.second;
                    
                    if (!map.traversable(neighbor_x, neighbor_y)){
                        std::cout<< "not traversable" << std::endl;
                        std::cout<< map.at(neighbor_x, neighbor_y) << std::endl;
                        continue;
                    }
                    std::cout << "in for after traversible" << std::endl;
                    std::cout << neighbor_x << std::endl;
                    std::cout << neighbor_y << std::endl;
                    
                    double neighbor_gcost = current_node->g + std::hypot(direction.first, direction.second);
                    int index = index_hash(neighbor_x, neighbor_y);
                    if (visited_closed_list.count(index) && visited_closed_list[index] <= neighbor_gcost) continue;
                     
                    visited_closed_list[index] = neighbor_gcost;
                    open_list.push(new Node{neighbor_x, neighbor_y, neighbor_gcost, std::hypot((goalX - neighbor_x), (goalY - neighbor_y)), current_node});
                }

            }
            std::cout << "path not found" << std::endl;
            return {};
        }
};
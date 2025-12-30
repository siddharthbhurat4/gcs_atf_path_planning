#pragma once
#include <Eigen/Core>
#include <vector>

inline std::vector<Eigen::Vector2d> SparsifyPath(const std::vector<Eigen::Vector2d>& path, double min_dist){
    std::vector<Eigen::Vector2d> out;
    out.push_back(path.front());
    
    for (const auto& p : path){
        if((p-out.back()).norm() > min_dist)
            out.push_back(p);
    }

    if ((out.back() - path.back()).norm() > 1e-3)
        out.push_back(path.back());
    
    return out;
}
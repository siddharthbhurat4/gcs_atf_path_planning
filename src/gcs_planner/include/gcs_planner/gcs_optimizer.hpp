#pragma once
#include <glog/logging.h>
#include <vector>
#include <Eigen/Core>
#include "convex_set.hpp"

std::vector<Eigen::Vector2d> solveGCSPath(
    const std::vector<ConvexSet>& sets,
    const Eigen::Vector2d& start,
    const Eigen::Vector2d& goal
);
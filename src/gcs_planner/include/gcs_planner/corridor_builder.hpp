#pragma once
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <Eigen/Core>
#include "convex_set.hpp"

ConvexSet inFlateConvexRegion(const Eigen::Vector2d& center,
                              const nav_msgs::msg::OccupancyGrid& map,
                              double max_radius);

std::vector<Eigen::Vector2d> computeConvexSetVertices(const ConvexSet& set);

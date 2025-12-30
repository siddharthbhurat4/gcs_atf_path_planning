#include "/home/ws/src/gcs_planner/include/gcs_planner/corridor_builder.hpp"

// Helper function to compute vertices of a 2D H-polyhedron: A x <= b
std::vector<Eigen::Vector2d> computeConvexSetVertices(const ConvexSet& set)
{
    // For each pair of lines, solve A_i x = b_i and A_j x = b_j
    const Eigen::MatrixXd& A = set.A;
    const Eigen::VectorXd& b = set.b;
    int n = A.rows();

    std::vector<Eigen::Vector2d> vertices;

    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n; ++j) {
            // Build 2x2 matrix manually
            double a00 = A(i, 0), a01 = A(i, 1);
            double a10 = A(j, 0), a11 = A(j, 1);
            double rhs0 = b(i), rhs1 = b(j);

            // Manual determinant
            double det = a00 * a11 - a01 * a10;
            if (std::abs(det) < 1e-8) continue;

            // Manual inverse + multiply by rhs
            double inv_det = 1.0 / det;
            double x = (a11 * rhs0 - a01 * rhs1) * inv_det;
            double y = (a00 * rhs1 - a10 * rhs0) * inv_det;

            Eigen::Vector2d point(x, y);

            // Check feasibility against all half-planes
            bool valid = true;
            for (int k = 0; k < n; ++k) {
                if (A.row(k).dot(point) > b(k) + 1e-6) {
                    valid = false;
                    break;
                }
            }
            if (valid) {
                vertices.push_back(point);
            }
        }
    }

    // Remove duplicates (due to numerical precision)
    std::sort(vertices.begin(), vertices.end(), [](const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
        return a.x() < b.x() || (std::abs(a.x() - b.x()) < 1e-6 && a.y() < b.y());
    });
    auto it = std::unique(vertices.begin(), vertices.end(), [](const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
        return (a - b).norm() < 1e-6;
    });
    vertices.resize(it - vertices.begin());

    // Sort in counterclockwise order (for clean visualization)
    if (vertices.size() >= 3) {
        Eigen::Vector2d center = Eigen::Vector2d::Zero();
        for (const auto& v : vertices) center += v;
        center /= vertices.size();

        std::sort(vertices.begin(), vertices.end(), [&center](const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
            return std::atan2(a.y() - center.y(), a.x() - center.x()) <
                   std::atan2(b.y() - center.y(), b.x() - center.x());
        });
    }

    return vertices;
}

static bool isFree(const nav_msgs::msg::OccupancyGrid& map, double x, double y){
    const double resolution = map.info.resolution;
    int mx = (x - map.info.origin.position.x)/resolution;
    int my = (y - map.info.origin.position.y)/resolution;
    
    if (mx < 0 || my < 0 || mx >= (int)map.info.width || my >= (int)map.info.height) return false;
    
    int index = mx + (my*map.info.width);
    return map.data[index] == 0;
}

ConvexSet inFlateConvexRegion(const Eigen::Vector2d& center, const nav_msgs::msg::OccupancyGrid& map, double max_radius){
    const double step = map.info.resolution;

    double xmin = center.x(), xmax = center.x();
    double ymin = -INFINITY, ymax = INFINITY;

    while(xmax - center.x() < max_radius && isFree(map, xmax + step, center.y())){
        xmax += step;
        double current_ymax = center.y();
        double current_ymin = center.y();
        
        while(current_ymax - center.y() < max_radius && isFree(map, xmax, current_ymax + step)) current_ymax += step;
        ymax = std::min(current_ymax, ymax);

        while(center.y() - current_ymin < max_radius && isFree(map, xmax, current_ymin - step)) current_ymin -= step;
        ymin = std::max(ymin, current_ymin);
    }
    while(center.x() - xmin < max_radius && isFree(map, xmin - step, center.y())){
        xmin -= step;
        double current_ymax = center.y();
        double current_ymin = center.y();
        
        while(current_ymax - center.y() < max_radius && isFree(map, xmin, current_ymax + step)) current_ymax += step;
        ymax = std::min(current_ymax, ymax);

        while(center.y() - current_ymin < max_radius && isFree(map, xmin, current_ymin - step)) current_ymin -= step;
        ymin = std::max(ymin, current_ymin);
    }

    return ConvexSet::Rectangle(xmin, xmax, ymin, ymax);
}
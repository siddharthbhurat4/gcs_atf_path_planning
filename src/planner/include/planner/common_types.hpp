#include <vector>
#include <cmath>

struct Pose2d{
    double x{0.0};
    double y{0.0};
    double theta{0.0};
};

struct Velocity{
    double v{0.0};
    double w{0.0};
};

struct DynamicObstacle{
    Pose2d pose;
    Velocity vel;
};

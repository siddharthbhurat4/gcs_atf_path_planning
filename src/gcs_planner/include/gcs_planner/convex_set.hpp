#pragma once
#include <Eigen/Core>

struct ConvexSet{
    Eigen::MatrixXd A;
    Eigen::VectorXd b;

    static ConvexSet Rectangle(double xmin, double xmax, double ymin, double ymax){
        ConvexSet c;
        c.A.resize(4,2);
        c.b.resize(4);

        c.A << 1,  0,
              -1,  0,
               0,  1,
               0, -1;

        c.b << xmax, -xmin, ymax, -ymin;
        return c;
    }
};
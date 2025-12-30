#include "/home/ws/src/gcs_planner/include/gcs_planner/gcs_optimizer.hpp"
#include <ceres/ceres.h>

struct SmoothnessCost{
    SmoothnessCost(double w) : w_(w) {}

    template<typename T>
    bool operator()(const T* xi, const T* xj, T* r) const{
        r[0] = w_ * (xj[0] - xi[0]);
        r[1] = w_ * (xj[1] - xi[1]);
        return true;
    }
    double w_;
};

struct ConvexPenalty {
    ConvexPenalty(const Eigen::MatrixXd& A,
                  const Eigen::VectorXd& b,
                  double w)
    : A_(A), b_(b), w_(w) {}

    template<typename T>
    bool operator()(const T* x, T* r) const{
        for(int i = 0; i < A_.rows(); ++i){
            T v = A_(i,0)*x[0] + A_(i,1)*x[1] - b_(i);
            r[i] = w_ * ceres::fmax(T(0), v);
        }
        return true;
    }

    Eigen::MatrixXd A_;
    Eigen::VectorXd b_;
    double w_;
};

std::vector<Eigen::Vector2d> solveGCSPath(const std::vector<ConvexSet>& sets,
             const Eigen::Vector2d& start,
             const Eigen::Vector2d& goal){
    int N = sets.size();
    std::vector<std::array<double, 2>> xs(N);

    for(int i = 0; i < N; ++i){
        xs[i][0] = start.x();
        xs[i][1] = start.y();
    }

    ceres::Problem problem;

    for(int i = 0; i < N -1; ++i){
        problem.AddResidualBlock(
            new ceres::AutoDiffCostFunction<SmoothnessCost, 2,2,2>(
                new SmoothnessCost(1.0)),
                nullptr, xs[i].data(), xs[i+1].data());
    }

    for(int i = 0; i < N-1; ++i) {
        problem.AddResidualBlock(
            new ceres::AutoDiffCostFunction<ConvexPenalty,
              ceres::DYNAMIC,2>(
              new ConvexPenalty(sets[i].A, sets[i].b, 1000.0),
              sets[i].A.rows()),
            nullptr, xs[i].data());
    }

    problem.SetParameterBlockConstant(xs.front().data());
    problem.SetParameterBlockConstant(xs.back().data());

    xs.front()[0] = start.x();
    xs.front()[1] = start.y();
    xs.back()[0] = goal.x();
    xs.back()[1] = goal.y();

    ceres::Solver::Options opts;
    opts.max_num_iterations = 50;
    opts.linear_solver_type = ceres::DENSE_QR;

    ceres::Solver::Summary summary;
    ceres::Solve(opts, &problem, &summary);
    std::cout << summary.FullReport() << std::endl;
    std::vector<Eigen::Vector2d> out;
    for(auto& x : xs)
        out.emplace_back(x[0], x[1]);

    return out;
}
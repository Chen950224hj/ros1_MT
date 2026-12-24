#ifndef MPC_H
#define MPC_H
#include <cmath>
#include <vector>
#include <tuple>
#include "Eigen/Core"
#include "control_data.h"
// class MpcOsqp;
class MPC
{
public:
    MPC();
    std::tuple<double, double, double, double> mpcControl(double x, double y, double yaw, double v,
                                                          double pitch, double angle, const std::vector<Point> &points, double min_v, double max_v, double prev_v, double prev_angle);

private:
    double normalizeTheta(double angle);

private:
    const double pi = acos(-1.0);
    int Np = 40;           // prediction step
    int Nc = 20;           // control step
    double dt = 0.1;         // 0.3 time
    double Length = vehicle_params::wheelbase_m; // vehicle  length
    double max_steer_left = 32 * pi / 180.0;
    double max_steer_right = -32 * pi / 180.0; // max steer angle
    double max_a = 0.12;  // 0.12/dt;//0.5  // max acc
    double max_steer_v = 20 * pi / 180.0;//17 * pi / 180.0;       // max steer angle v

    // target function related matrix
    //  vehicle state matrix
    // Eigen::MatrixXd Q;

    // Eigen::MatrixXd R;//control weight matrix
    Eigen::MatrixXd kesi;
    Eigen::MatrixXd A;
    Eigen::MatrixXd B;
    Eigen::MatrixXd C;
    Eigen::MatrixXd PHI;
    Eigen::MatrixXd THETA;
    std::vector<Eigen::MatrixXd> CA;
    // Eigen::MatrixXd CA;

    Eigen::MatrixXd H;
    Eigen::MatrixXd f;
    Eigen::MatrixXd A_I;

    // control  variables contraints
    Eigen::MatrixXd Umin;
    Eigen::MatrixXd Umax;

    Eigen::MatrixXd A_cons;
    Eigen::MatrixXd lb_cons;
    Eigen::MatrixXd ub_cons;
    // unequations contraints
    Eigen::MatrixXd Q;
    Eigen::MatrixXd R;
    // Q = Matrix::Identity(3 * Np,3 * Np);
    // R = Matrix::Identity(2 * Nc,2 * Nc);
    // MpcOsqp *mpcOsqpPtr=nullptr;
};

#endif // MPC_H

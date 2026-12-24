#include "MPC.h"
#include "Eigen/LU"
// eigen
#include <Eigen/Dense>
#include<eigen3/unsupported/Eigen/KroneckerProduct>      //视情况自己选择
// osqp-eigen
#include "OsqpEigen/OsqpEigen.h"
#include "mpc_osqp.h"
#include "ros/ros.h"
#include "SpeedCtl.h"

using Matrix = Eigen::MatrixXd;
// Matrix Q;
// Matrix R;
// Q = Matrix::Identity(3 * Np,3 * Np);
// R = Matrix::Identity(2 * Nc,2 * Nc);
// Eigen::MatrixXd Q(120,120);
// Eigen::MatrixXd R(40,40);
MPC::MPC() {
    //Q=1.2*Matrix::Identity(3*Np,3*Np);
    //R=0.4*Matrix::Identity(2*Nc,2*Nc);
    // Matrix Q;
    // Matrix R;
    Q = Matrix::Identity(3 * Np,3 * Np);
    R = Matrix::Identity(2 * Nc,2 * Nc);

    //状态矩阵
    Matrix Q_;
    Q_ = Matrix::Identity(3,3);
    Q_(0,0) = 2;//2;
    Q_(1,1) = 2;//2;
    Q_(2,2) = 8;//8;
    for (int i = 0; i < Np; ++i) {
        Q.block<3, 3>(3 * i, 3 * i) = Q_; // 在Q中填充3x3的单位矩阵
    }
    //控制矩阵
    Matrix R_;
    R_ = Matrix::Identity(2,2);
    R_(0,0) = 8000;//8000
    R_(1,1) = 800;//2000;//800;
    for (int i = 0; i < Nc; ++i) {
        R.block<2, 2>(2 * i, 2 * i) = R_; // 在Q中填充3x3的单位矩阵
    }

    kesi=Matrix::Zero(5,1);
    A=Matrix::Identity(5,5);
    B=Matrix::Zero(5,2);
    
    B.block<2, 2>(3, 0) = Matrix::Identity(2, 2);
    C=Matrix::Zero(3,5);
    
    C.block<3, 3>(0, 0) = Matrix::Identity(3, 3);

    PHI=Matrix::Zero(3*Np,5);
    THETA=Matrix::Zero(3*Np,2*Nc);
    CA.resize(Np+1,C);
    

    H=Matrix::Zero(2*Nc,2*Nc);
    f=Matrix::Zero(2*Nc,1);

    Matrix A_t = Matrix::Zero(Nc, Nc);
    for (int p = 0; p < Nc; ++p) {
        for (int q = 0; q <= p; ++q) {
            A_t(p, q) = 1;
        }
    }

    A_I=Eigen::kroneckerProduct(A_t,Matrix::Identity(2,2));
    double max_v = 15/3.6;  //max v
    double min_v=  -5/3.6;

    Matrix umin(2, 1);
    umin << min_v, max_steer_right;
    Matrix umax(2, 1);
    umax << max_v, max_steer_left;
    Umin = kroneckerProduct(Matrix::Ones(Nc, 1), umin);
    Umax = kroneckerProduct(Matrix::Ones(Nc, 1), umax);

    // control increment constraints
    // Matrix delta_umin(2, 1);
    // delta_umin << -max_a * 1.5 * dt, -max_steer_v * dt;
    // Matrix delta_umax(2, 1);
    // delta_umax << max_a * dt, max_steer_v * dt;
    //std::cout << "delta_umin:" << std::endl << delta_umin << std::endl;
    //std::cout << "delta_umax:" << std::endl << delta_umax << std::endl;
    // Matrix delta_Umin = kroneckerProduct(Matrix::Ones(Nc, 1), delta_umin);
    // Matrix delta_Umax = kroneckerProduct(Matrix::Ones(Nc, 1), delta_umax);
    //std::cout << "delta_Umin:" << std::endl << delta_Umin << std::endl;
    //std::cout << "delta_Umax:" << std::endl << delta_Umax << std::endl;

    A_cons = Matrix::Zero(4 * Nc, 2 * Nc);
    A_cons.block(0, 0, 2 * Nc, 2 * Nc) = A_I;
    A_cons.block(2 * Nc, 0, 2 * Nc, 2 * Nc) = Matrix::Identity(2 * Nc, 2 * Nc);

    // lb_cons = Matrix::Zero(4 * Nc, 1);
    // lb_cons.block(2 * Nc, 0, 2 * Nc, 1) = delta_Umin;

    // ub_cons = Matrix::Zero(4 * Nc, 1);
    // ub_cons.block(2 * Nc, 0, 2 * Nc, 1) = delta_Umax; 

}

std::tuple<double, double,double,double>  MPC::mpcControl(double x,double y,double yaw,double v,
                                                      double pitch,double angle,const std::vector<Point>& points,double min_v,double max_v, double prev_v, double prev_angle)
{
    double T=dt;
    double L=Length;
    //ROS_INFO("x is %f",x);
    //ROS_INFO("y is %f",y);
    //ROS_INFO("yaw is %f",yaw);
    //ROS_INFO("v is %f",v);
    //ROS_INFO("angle is %f",angle);
    //ROS_INFO("tar_x is %f",tar_x);
    //ROS_INFO("tar_y is %f",tar_y);
    //ROS_INFO("tar_yaw is %f",tar_yaw);
    //ROS_INFO("tar_v is %f",tar_v);
    //ROS_INFO("tar_angle is %f",tar_angle);
    //ROS_INFO("min_v is %f",min_v);
    //ROS_INFO("max_v is %f",max_v);
    if(v>0 && v>max_v)
    {
        v=max_v;
    }
    if (v<0 && v<min_v){
        v=min_v;
    }

    Matrix umin=Matrix::Zero(2,1);
    umin(0,0)=min_v;
    umin(1,0)=max_steer_right;

    Matrix umax=Matrix::Zero(2,1);
    umax(0,0)=max_v;
    umax(1,0)=max_steer_left;

    Umin=Eigen::kroneckerProduct(Matrix::Ones(Nc,1),umin);
    Umax=Eigen::kroneckerProduct(Matrix::Ones(Nc,1),umax);

    // control increment constraints
    // max_a = 0.1 * std::exp(-para_maxa*fabs(v)); //最大加速度随速度增大而衰减
    Matrix delta_umin(2, 1);
    delta_umin << -0.11 , -max_steer_v * dt;
    Matrix delta_umax(2, 1);
    delta_umax << 0.1 , max_steer_v * dt;
    
    Matrix delta_Umin = kroneckerProduct(Matrix::Ones(Nc, 1), delta_umin);
    Matrix delta_Umax = kroneckerProduct(Matrix::Ones(Nc, 1), delta_umax);
    
    lb_cons = Matrix::Zero(4 * Nc, 1);
    lb_cons.block(2 * Nc, 0, 2 * Nc, 1) = delta_Umin;

    ub_cons = Matrix::Zero(4 * Nc, 1);
    ub_cons.block(2 * Nc, 0, 2 * Nc, 1) = delta_Umax; 

    //error update
    for(int i=1;i<Np+1;i++)
    {
        //A matrix update
        A(0,2)=-points[i-1].traj_v * sin(points[i-1].traj_yaw) * T;
        A(0,3)=cos(points[i-1].traj_yaw) * T;
        A(1,2)=points[i-1].traj_v * cos(points[i-1].traj_yaw) * T;
        A(1,3)=sin(points[i-1].traj_yaw) * T;
        A(2,3)=tan(points[i-1].traj_angle) * T / L;
        A(2,4)=points[i-1].traj_v * T / (L * (pow(cos(points[i-1].traj_angle),2)));
        //ca update
        CA[i]=CA[i-1]*A;
    }

    kesi(0,0)=x-points[0].traj_x;
    kesi(1,0)=y-points[0].traj_y;
    kesi(2,0)=normalizeTheta(yaw - points[0].traj_yaw);
    kesi(3,0)=v - points[0].traj_v;
    kesi(4,0)=angle - points[0].traj_angle;

    //PHI THETA update
    for(int j=0;j<Np;j++)
    {
        PHI.block(3*j,0,3,5)=CA[j+1];
        //PHI.block(3*j,3*(j+1),0,5)=CA[j+1];
        for(int k=0;k<std::min(Nc,j+1);k++)
        {
            //B matrix update
            B(0,0)=cos(points[k].traj_yaw) * T;
            B(1,0)=sin(points[k].traj_yaw) * T;
            B(2,0)=tan(points[k].traj_angle) * T / L;
            B(2,1)= points[k].traj_v * T / (L * (pow(cos(points[k].traj_angle),2)));
            THETA.block(3*j,2*k,3,2)=CA[j-k]*B;
        }
    }

    //error update
    /*kesi(0,0)=x-tar_x;
    kesi(1,0)=y-tar_y;
    kesi(2,0)=normalizeTheta(yaw - tar_yaw);
    kesi(3,0)=v - tar_v;
    kesi(4,0)=angle - tar_angle;
    //std::cout << "kesi:" << std::endl << kesi << std::endl;


    //A matrix update
    A(0,2)=-tar_v * sin(tar_yaw) * T;
    A(0,3)=cos(tar_yaw) * T;
    A(1,2)=tar_v * cos(tar_yaw) * T;
    A(1,3)=sin(tar_yaw) * T;
    A(2,3)=tan(tar_angle) * T / L;
    A(2,4)=tar_v * T / (L * (pow(cos(tar_angle),2)));

    //B matrix update
    B(0,0)=cos(tar_yaw) * T;
    B(1,0)=sin(tar_yaw) * T;
    B(2,0)=tan(tar_angle) * T / L;
    B(2,1)= tar_v * T / (L * (pow(cos(tar_angle),2)));
    //std::cout << "tar_yaw:" << std::endl << tar_yaw << std::endl;
    //std::cout << "T:" << std::endl << T << std::endl;

    //ca update
    for(int i=1;i<Np+1;i++)
    {
        CA[i]=CA[i-1]*A;
    }

    //PHI THETA update
    for(int j=0;j<Np;j++)
    {
        PHI.block(3*j,0,3,5)=CA[j+1];
        //PHI.block(3*j,3*(j+1),0,5)=CA[j+1];
        for(int k=0;k<std::min(Nc,j+1);k++)
        {
            THETA.block(3*j,2*k,3,2)=CA[j-k]*B;
        }
    }*/

    //H update
    H=THETA.transpose()*Q*THETA+R;


    //f update
    f=2*(THETA.transpose()*Q)*(PHI*kesi);

    //constraints update
    Matrix v_angle=Matrix::Zero(2,1);
    v_angle(0,0)=prev_v;
    v_angle(1,0)=prev_angle;
    Matrix Ut=Eigen::kroneckerProduct(Matrix::Ones(Nc,1),v_angle);

    lb_cons.block(0,0,2*Nc,1)=Umin-Ut;
    ub_cons.block(0,0,2*Nc,1)=Umax-Ut;
    //std::cout << "lb_cons:" << std::endl << lb_cons << std::endl;
    //std::cout << "ub_cons:" << std::endl << ub_cons << std::endl;

    //---QP solver

    // allocate QP problem matrices and vectores
    Eigen::SparseMatrix<double> hessian; //P or H
    Eigen::VectorXd gradient;  //f or q
    Eigen::SparseMatrix<double> linearMatrix;  //A or g
    Eigen::VectorXd lowerBound(2*2*Nc); //l
    Eigen::VectorXd upperBound(2*2*Nc); //u

    hessian.resize(2*Nc,2*Nc);
    for(int i=0;i<2*Nc;i++)
        for(int j=0;j<2*Nc;j++)
        {
            hessian.insert(i,j)=H(i,j);
        }

    //std::cout << "hessian:" << std::endl << hessian << std::endl;

    gradient.resize(2*Nc);
    gradient << f.col(0);

    //std::cout << "gradient:" << std::endl << gradient << std::endl;

    linearMatrix.resize(2 * 2*Nc,2*Nc);
    for(int i=0;i<2 * 2*Nc;i++)
        for(int j=0;j<2*Nc;j++)
        {
            linearMatrix.insert(i,j) = A_cons(i,j);
        }

    /*for(int i=0;i<40;i++)
        for(int j=0;j<20;j++)
        {
            linearMatrix.insert(40+i,j) = -A_cons(i,j);
        }*/


    //std::cout << "linearMatrix:" << std::endl << linearMatrix << std::endl;

    //lowerBound.resize(80);
    /*for(int i=0;i<80;i++)
    {
        lowerBound(i)=-OsqpEigen::INFTY;
    }*/
    //lowerBound << -OsqpEigen::INFTY, -OsqpEigen::INFTY, -OsqpEigen::INFTY;
    //std::cout << "lowerBound:" << std::endl << lowerBound << std::endl;

    //upperBound.resize(80);
    for(int i=0;i<2*2*Nc;i++)
    {
        upperBound(i)=ub_cons(i,0);
    }
    for(int i=0;i<2*2*Nc;i++)
    {
        lowerBound(i)=lb_cons(i,0);
    }


    /*for(int i=0;i<40;i++)
    {
        upperBound(40+i)=-lb_cons(i,0);
    }*/
    //upperBound << 2, 2, 3;
    //std::cout << "upperBound:" << std::endl << upperBound << std::endl;
    //std::cout << "lowerBound:" << std::endl << lowerBound << std::endl;

    int NumberOfVariables = 2*Nc; //A矩阵的列数
    int NumberOfConstraints = 4*Nc; //A矩阵的行数

    // instantiate the solver
    OsqpEigen::Solver solver;

    // settings
    solver.settings()->setVerbosity(false);
    solver.settings()->setWarmStart(true);

    // set the initial data of the QP solver
    //矩阵A为m*n矩阵
    solver.data()->setNumberOfVariables(NumberOfVariables); //设置A矩阵的列数，即n
    solver.data()->setNumberOfConstraints(NumberOfConstraints); //设置A矩阵的行数，即m
    if(!solver.data()->setHessianMatrix(hessian)) return std::make_tuple(prev_v,prev_angle,1,0);//设置P矩阵
    if(!solver.data()->setGradient(gradient)) return std::make_tuple(prev_v,prev_angle,2,0); //设置q or f矩阵。当没有时设置为全0向量
    if(!solver.data()->setLinearConstraintsMatrix(linearMatrix)) return std::make_tuple(prev_v,prev_angle,3,0);//设置线性约束的A矩阵
    if(!solver.data()->setLowerBound(lowerBound)) return std::make_tuple(prev_v,prev_angle,4,0);//设置下边界
    if(!solver.data()->setUpperBound(upperBound)) return std::make_tuple(prev_v,prev_angle,5,0);//设置上边界

    // instantiate the solver
    if(!solver.initSolver()) return std::make_tuple(prev_v,prev_angle,9,0);

    Eigen::VectorXd QPSolution;

    // solve the QP problem
    if(!solver.solve()) return std::make_tuple(prev_v,prev_angle,10,0);

    // get the controller input
    QPSolution = solver.getSolution();

    //std::cout << "QPSolution:" << std::endl << QPSolution << std::endl;
    double deta_v = QPSolution(0);
    if (abs(deta_v) < 0.01){
    deta_v = 0;
    } 



    //---QP solver

    return std::make_tuple(prev_v+deta_v,prev_angle+QPSolution(1),0.0,QPSolution(0));
}

double MPC::normalizeTheta(double angle)
{
    while(angle >= pi){
        angle -= 2*pi;
    }
    while(angle < -pi){
        angle += 2*pi;
    }
    return angle;
}

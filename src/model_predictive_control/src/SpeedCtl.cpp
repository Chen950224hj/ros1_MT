#include "SpeedCtl.h"

SpeedCtl::SpeedCtl() {
    // 静态全局变量保存拟合表数据
    CalibrationTable = readCalibrationTable("./src/model_predictive_control/src/calibration.txt");
    // Dec_court = 0;

}

//读取油门插值表
std::map<int, std::map<int, double>> SpeedCtl::readCalibrationTable(const std::string& filename) {
    std::map<int, std::map<int, double>> table;
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Failed to open file: " << filename << std::endl;
        return table;
    }

    std::string line;
    while (std::getline(file, line)) { //从输入流中读取一行文本并将其存储到字符串中
        std::istringstream iss(line); //使用 std::istringstream 类创建了一个字符串输入流对象 iss，并将字符串 line 作为输入源初始化该流
        int speed, acceleration;
        double throttle;
        if (iss >> speed >> acceleration >> throttle) {
            table[speed][acceleration] = throttle;
        }
    }

    file.close();
    return table;
}

//获取油门刹车
std::tuple<double,double> SpeedCtl::getSpeedCtl(double delta_v , double gps_v , double pitch ,double tar_v)
{
   
    double a_need = delta_v / 0.1; 
    //ROS_INFO("a_need is %f" , a_need);
    double Acc;
    double Dec;

    if (a_need >= 0 && a_need < 0.25){ //加速度变化不大，油门刹车保持
        Acc = Acc_before;
        Dec = Dec_before;
    }
    else if (a_need < 0 && a_need >= -0.3){ //小减速，松油门
        Acc = 0;
        Dec = 0;
    }
    else{ //进入油门刹车插值
    	
    	// if (tar_v > 4.5){
        //     speedup_flag = 1+0.04*int(tar_v);
        //     speeddown_flag = 1 + 0.08*int(gps_v);
    	// }
    	// else{
        //     speedup_flag = 1;
        //     speeddown_flag = 1;
    	// }
        if (a_need > 0){ //加速进油门
            Acc = para_KAcc*getAcc(CalibrationTable ,fabs(gps_v) , a_need);
            Dec = 0;
            // if (pitch > 1){
            //     Acc = (Acc + 4*pitch)*speedup_flag;
            // }
            // else if (pitch < -1){
            //     if (gps_v < 2){
            //         Acc = Acc + pitch;
            //     }
            //     else{
            //           Acc = (Acc + 2.6*pitch)/speeddown_flag;
            //     }
            //     Acc = std::max(0.0 , Acc);
            // }
        }
        else { //减速进刹车    
            if (pitch > 1 && gps_v > 0 && gps_v < 1.1*tar_v && gps_v > 0.9*tar_v){
                Acc = Acc_before;
                Dec = 0;            
            }
            else{
                Dec = para_KDec*getDec(a_need);    
                Acc = 0;
                // if (pitch > 1){
                //     Dec = Dec + 0.1*pitch;
                //     Dec = std::min(0.0 , Dec);
                // }
                // else if (pitch < -1){
                //     Dec = (Dec + 0.06*pitch)*speeddown_flag;
                // }            
            }
            
        }
    }
    auto result = delay(Acc , Dec , pitch);
    Acc = std::get<0>(result);
    Dec = std::get<1>(result);

    //if (next_angle>5/57.3){
        //Acc = 0.8*Acc;
        //Dec = 0.9*Dec;
    //}
    if ((gps_v > 5.2 && pitch < -3.5) || (gps_v > 2.7 && gps_v > 0.95*tar_v && pitch < -2) ){
    	Acc = 0;
    }

    Acc_before = Acc;
    return std::make_tuple(Acc , Dec);
}

//油门刹车二次处理
std::tuple<double,double> SpeedCtl::handleCtl(double Acc , double Dec , double pitch , double a_need){

    auto result = delay(Acc , Dec,pitch);
    Acc = std::get<0>(result);
    Dec = std::get<1>(result);

    if (fabs(Acc - Acc_before) < para_AccSmooth || (a_need <= 0.25 && a_need >= 0)){
        Acc = Acc_before;
    }
    Acc_before = Acc;
    return std::make_tuple(Acc , Dec);
    
}

std::tuple<double,double> SpeedCtl::delay(double Acc, double Dec , double pitch) {
    // 1. 油门转刹车
    double decayRate;
    if (Acc_before > 0 && Acc == 0 && delayRemaining > 0 && pitch >= -0.5) { //上一步是油门，这一步要刹车或松油门，且在延迟时间内
            delayRemaining = delayRemaining - 1;
            // 延迟期间只衰减油门，不执行刹车
            decayRate = std::max(5.0 , 0.3*Acc_before); //变化率限制
            Acc = std::max(0.0, Acc_before - decayRate);
            Dec = 0;
    } 
    else { //一旦不是油门转刹车，延迟时间重置
            delayRemaining = 8;       
    }   
    return std::make_tuple(Acc , Dec);
}




// 油门双线性插值函数
double SpeedCtl::getAcc(std::map<int, std::map<int, double>> table, double v, double a) {

    //ROS_INFO("v is %f" , v);
    //ROS_INFO("a is %f" , a);
    double v_gap = 0.5;
    double a_gap = 0.2;
    double v_max = 8;
    double a_max = 1;

    //原v,a变成整型便于查表
    int temp_v = std::floor(v/v_gap);
    int temp_a = std::floor(a/a_gap);

    int v1 = temp_v;
    int v2 = (temp_v+1);
    int a1 = temp_a;
    int a2 = (temp_a+1);
    int vmax = std::floor(v_max/v_gap);
    int amax = std::floor(a_max/a_gap);

    double P;
    // 找到 speed 和 a 的最近邻点
    if (v >= v_max && a <= a_max)
    {
        P = table[vmax][a1];

    }else if (v < v_max && a >= a_max)
    {
        P = table[v1][amax];

    }else if (v > v_max && a > a_max)
    {
        P = table[vmax][amax];
    }else
    {
        double Q11 = table[v1][a1];
        double Q12 = table[v1][a2];
        double Q21 = table[v2][a1];
        double Q22 = table[v2][a2];

        double v_1 = v_gap*temp_v;
        double v_2 = v_gap*(temp_v+1);
        double a_1 = a_gap*temp_a;
        double a_2 = a_gap*(temp_a+1);

        // 计算插值
        double R1 = ((v_2-v)*Q11 + (v-v_1)*Q21) / (v_2-v_1);
        double R2 = ((v_2-v)*Q12 + (v-v_1)*Q22) / (v_2-v_1);
        P = ((a_2-a)*R1 + (a-a_1)*R2) / (a_2-a_1);

    }
    return P;
}

//找出对应速度和加速度两端的顶点，并执行一维插值(处理刹车)
double SpeedCtl::interpolateLinear(const std::vector<double>& x, const std::vector<double>& y, double xi) {
    if (x.size() != y.size() || x.empty()) {
        throw std::invalid_argument("Input vectors must have the same size and be non-empty.");
    }
 
    // 使用二分查找找到xi所在的区间
    auto it = std::lower_bound(x.begin(), x.end(), xi);
    if (it == x.end()) {
        // 如果xi大于所有x值，则返回最后一个y值（或者可以抛出异常）
        return y.back();
    } else if (it == x.begin()) {
        // 如果xi小于所有x值，则返回第一个y值（或者可以抛出异常）
        return y.front();
    }
 
    // 获取区间的两个端点
    double x0 = *(it - 1);
    double y0 = y[it - 1 - x.begin()];
    double x1 = *it;
    double y1 = y[it - x.begin()];
 
    // 执行线性插值
    return linearInterpolate(xi, x0, y0, x1, y1);
}


double SpeedCtl::getDec(double a)
{
    double Dec_ctl;
    std::vector<double> Dec = {-3,-2,-1,-0.6,-0.3};   
    std::vector<double> a_down = {-3.3,-3,-2.33,-1.24,-0.45};
    Dec_ctl = interpolateLinear(a_down , Dec , a);
    Dec_ctl = std::max(-0.6 , Dec_ctl);
    return Dec_ctl;
}

// 一维线性插值函数
double SpeedCtl::linearInterpolate(double x, double x0, double y0, double x1, double y1) {
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
}


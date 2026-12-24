#include "hybrid_a_star/hybrid_a_star_flow.h"

#include "3rd/backward.hpp"

#include <ros/ros.h>

static const char* version = "\n---------------------\nZL-DQ-KK-ZT115G-OOO-global_plan-1.3.0\n---------------------\n\n";
namespace backward {
backward::SignalHandling sh;
}

int main(int argc, char **argv) {
  printf("%s", version);
    ros::init(argc, argv, "run_hybrid_astar");
    ros::NodeHandle node_handle("~");

//    char cwd[PATH_MAX];

//    if (getcwd(cwd, sizeof(cwd)) != nullptr) {
//        std::cout << "当前工作目录: " << cwd << std::endl;
//    } else {
//        perror("getcwd() error");
//        return 1;
//    }

    HybridAStarFlow kinodynamic_astar_flow(node_handle);

    ros::Rate rate(10);

    while (ros::ok()) {
        kinodynamic_astar_flow.Run();

        ros::spinOnce();
        rate.sleep();
    }

    ros::shutdown();
    return 0;
}

#include <chrono>
#include <iostream>
namespace zpollo {
  namespace decider{
namespace vas {
//using std::cout;
//using std::endl;
class Timer{
public:
    Timer():start_time_point_(std::chrono::steady_clock::now())
    {}
    ~Timer()
    {
        std::cout<<"\telapse time:\033[34m"<<elapseSeconds()<<"\033[0m sec."<<std::endl;
    }
    void restart();
    void elapse() const;
    double elapseSeconds() const;
private:
    std::chrono::steady_clock::time_point start_time_point_;
};

}//namespace
  }
    }

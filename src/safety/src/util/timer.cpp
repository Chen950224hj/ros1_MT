#include "timer.h"
namespace zpollo {
  namespace safe{
        namespace vas {

            void Timer::restart()
            {
                start_time_point_ = std::chrono::steady_clock::now();
            }

            void vas::Timer::elapse() const
            {
                std::cout<<"\telapse time:\033[34m"<<elapseSeconds()<<"\033[0m sec."<<std::endl;
            }

            double Timer::elapseSeconds() const
            {
                std::chrono::duration<double> time_span
                        = std::chrono::steady_clock::now() - start_time_point_;
                return time_span.count();
            }

        }//namespace
    }
}

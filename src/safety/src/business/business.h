#ifndef BUSINESS_H
#define BUSINESS_H

#include "../common_data/common_data.h"

namespace zpollo
{
    namespace safe
    {
        class Business
        {
        private:
            Business() {}
            BusinessInputData business_input_data_;
            BusinessOutputData business_output_data_;


        public:
            static Business *m_pInstance;
            static Business *GetInstance();

            void ProcessObsDist();

            void Action();

            const float maxMotionlessSpeed = 0.5; /*单位 km/h*/
        };
    }
}

#endif // BUSINESS_H

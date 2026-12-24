
#ifndef SAFE_CONFIGURATION_LIST_H
#define SAFE_CONFIGURATION_LIST_H

// using namespace std;

namespace zpollo {
    namespace safe{  

        namespace parameters{

            struct Vehicle
            {
                float length;
                float width;
                float height;
                float wheelBase;
                unsigned int code; 
            };

            struct Controller
            {
                float DestinationError;


            };

            struct Threshold
            {
                unsigned int MainThreadFreq;
                unsigned int CommThreadFreq;
                unsigned int FileSaveCycles;
                unsigned int Filenum;

                
            };

            struct Version
            {

                std::string SoftwareVersion;
                
            };

        }//namespace parameters
    }
}

#endif //SAFE_CONFIGURATION_LIST_H

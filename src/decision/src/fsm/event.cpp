#include "event.h"

namespace zpollo
{
    namespace decider
    {

        std::ostream &operator<<(std::ostream &str, const Event &event)
        {
            return event.ToStream(str);
        }
    }
} // namespace zpollo

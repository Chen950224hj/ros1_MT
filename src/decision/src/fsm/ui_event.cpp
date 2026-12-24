#include "ui_event.h"
#include <sstream>

namespace zpollo
{
    namespace decider
    {

        UIEvent::UIEvent(UIEventType type) : EventTemplate<UIEventType>(type)
        {
        }

        inline std::ostream &UIEvent::ToStream(std::ostream &str) const
        {
            return str << "UIEventType | " << static_cast<underlying_type>(type_) << std::endl;
        }

        inline std::string UIEvent::ToString() const
        {
            std::ostringstream os;
            os << "UIEventType | " << static_cast<underlying_type>(type_) << std::endl;
            std::string str = os.str();
            os.str("");
            return str;
        }
    }
}

#ifndef UI_EVENT_H
#define UI_EVENT_H
#include "event.h"

namespace zpollo
{
    namespace decider
    {
        enum class UIEventType
        {
            UI_AUTO_DRIVING_CMD,
            UI_MANUAL_DRIVING_CMD,
            UI_REMOTE_AUTO_CMD,
            UI_REMOTE_MANUAL_CMD,
            UI_SIMULATION_CMD
        };

        class UIEvent : public EventTemplate<UIEventType>
        {
        public:
            using underlying_type = std::underlying_type<UIEventType>::type;
            UIEvent(UIEventType type);
            virtual std::ostream &ToStream(std::ostream &) const;
            virtual std::string ToString() const;
        };
    }
}

#endif // UI_EVENT_H

#ifndef ZPOLLO_FSMTYPE_H_
#define ZPOLLO_FSMTYPE_H_

#include <memory>
#include <vector>
#include <map>
// #include <string>

namespace zpollo
{
    namespace decider
    {

        class Event;
        class DriveModeBase;
        class Task;
        class TaskManager;
        class Narrow_road_decision;
        // class TaskState;

        typedef std::shared_ptr<Event> EventSharedPtr;

        typedef std::shared_ptr<DriveModeBase> StateSharedPtr;

        typedef std::shared_ptr<Task> TaskSharedPtr;

        typedef std::weak_ptr<Task> TaskWeakPtr;

        typedef std::shared_ptr<TaskManager> TaskManagerSharedPtr;
        
        typedef std::shared_ptr<Narrow_road_decision> Narrow_road_decisionSharedPtr;

        // typedef std::shared_ptr<TaskState> TaskStateSharedPtr;

        // typedef std::map<int,TaskStateSharedPtr> TaskStateSharedPtrMap;

        // typedef std::shared_ptr<State> StateSharedPtr;
        // typedef std::weak_ptr<State> StateWeakPtr;

    }

} // namespace zpollo

#endif // #ifndef ZPOLLO_FSMTYPE_H_

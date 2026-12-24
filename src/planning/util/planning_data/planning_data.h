#ifndef PLANNING_DATA_H
#define PLANNING_DATA_H

#include "planning_data_base.h"


namespace zpollo {
namespace planning {

class PlanningData : public PlanningDataBase
{
public:
    explicit PlanningData(const std::string &data_type)
        : PlanningDataBase(data_type) {}
    virtual ~PlanningData();

    void write(const DataRecord& data) override;
    void cleanup_logs() override;

private:
    std::string generate_file_name() override;
};

} // namespace planning
} // namespace zpollo

#endif
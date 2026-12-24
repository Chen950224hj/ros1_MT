class ScenarioInterface {
    public:
        virtual ~ScenarioInterface() = default;
        
        // Apollo流程中的Process方法
        virtual bool Process(std::shared_ptr<Frame> frame) = 0;
        
        // 场景转换条件判断
        virtual bool IsTransferable(const ScenarioType prev_scenario) const = 0;
    };
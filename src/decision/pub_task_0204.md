## 手动发任务的命令
正常发布流程只需要：
1、9（绕障）、3、5、6、7、8

## 1、从停车场出发前往装载区：（一键发车）

```
rostopic pub -1 /brain_task mqtt/BrainTask "
task_id: '1111'
msg_id: '1111'
load_status: 0
auto_diving_detour_switch: 0
auto_parking_detourswitch: 0
per_switch: 0
action_number: 2
action_data: 
  - 
    id: 1
    type: 1
    region_id: 3
    velocity_limit: 10.0
    start_position_x: 0.0
    start_position_y: 0.0
    start_position_heading: 0.0
    target_position_x: 395754.3125
    target_position_y: 3093342.0
    target_position_heading: -63.748069763183594
    target_position_type: 5
    target_area_name: ''
    road_number: 0
    road_code: []
    road_code_return: []
    road_vel_limit: []
    road_code_str: ''
    road_code_position_x: 0.0
    road_code_position_y: 0.0
    road_code_position_heading: 0.0
    traj_file: ''
  - 
    id: 2
    type: 2
    region_id: 0
    velocity_limit: 0.0
    start_position_x: 0.0
    start_position_y: 0.0
    start_position_heading: 0.0
    target_position_x: 0.0
    target_position_y: 0.0
    target_position_heading: 0.0
    target_position_type: 0
    target_area_name: ''
    road_number: 2
    road_code: ['2_1','3_1']
    road_code_return: ['3_-1','2_-1']
    road_vel_limit: [10.0, 10.0]
    road_code_str: ''
    road_code_position_x: 0.0
    road_code_position_y: 0.0
    road_code_position_heading: 0.0
    traj_file: ''
"
```

## 2、卸载区一键收车

```
rostopic pub -1 /brain_task mqtt/BrainTask "
task_id: '222'
msg_id: '222'
load_status: 0
auto_diving_detour_switch: 0
auto_parking_detourswitch: 0
per_switch: 0
action_number: 2
action_data: 
  - 
    id: 1
    type: 1
    region_id: 2
    velocity_limit: 10.0
    start_position_x: 0.0
    start_position_y: 0.0
    start_position_heading: 0.0
    target_position_x: 395858.75
    target_position_y: 3093403.5
    target_position_heading: 104.34490966796875
    target_position_type: 5
    target_area_name: ''
    road_number: 0
    road_code: []
    road_code_return: []
    road_vel_limit: []
    road_code_str: ''
    road_code_position_x: 0.0
    road_code_position_y: 0.0
    road_code_position_heading: 0.0
    traj_file: ''
  - 
    id: 2
    type: 2
    region_id: 0
    velocity_limit: 0.0
    start_position_x: 0.0
    start_position_y: 0.0
    start_position_heading: 0.0
    target_position_x: 0.0
    target_position_y: 0.0
    target_position_heading: 0.0
    target_position_type: 0
    target_area_name: ''
    road_number: 1
    road_code: ['1_1']
    road_code_return: ['1_-1']
    road_vel_limit: [10.0]
    road_code_str: ''
    road_code_position_x: 0.0
    road_code_position_y: 0.0
    road_code_position_heading: 0.0
    traj_file: ''

"
```

## 3.1、装载区入口前往装载点：(装载点1)
```
rostopic pub -1 /brain_task mqtt/BrainTask "
task_id: '333'
msg_id: '333'
load_status: 0
auto_diving_detour_switch: 0
auto_parking_detourswitch: 0
per_switch: 0
action_number: 1
action_data: 
  - 
    id: 1
    type: 1
    region_id: 1
    velocity_limit: 10.0
    start_position_x: 0.0
    start_position_y: 0.0
    start_position_heading: 0.0
    target_position_x: 395944.40625
    target_position_y: 3093365.25
    target_position_heading: -261.76
    target_position_type: 2
    target_area_name: ''
    road_number: 0
    road_code: []
    road_code_return: []
    road_vel_limit: []
    road_code_str: ''
    road_code_position_x: 0.0
    road_code_position_y: 0.0
    road_code_position_heading: 0.0
    traj_file: ''
"
```
## 3.2、装载区入口前往装载点：(装载点2)
```
rostopic pub -1 /brain_task mqtt/BrainTask "
task_id: '333'
msg_id: '333'
load_status: 0
auto_diving_detour_switch: 0
auto_parking_detourswitch: 0
per_switch: 0
action_number: 1
action_data: 
  - 
    id: 1
    type: 1
    region_id: 1
    velocity_limit: 10.0
    start_position_x: 0.0
    start_position_y: 0.0
    start_position_heading: 0.0
    target_position_x: 395933.2885473047
    target_position_y: 3093363.537145207
    target_position_heading: 98.18,
    target_position_type: 2
    target_area_name: ''
    road_number: 0
    road_code: []
    road_code_return: []
    road_vel_limit: []
    road_code_str: ''
    road_code_position_x: 0.0
    road_code_position_y: 0.0
    road_code_position_heading: 0.0
    traj_file: ''
"
```

## 4、路网/停车场 上前往卸载区：
```
rostopic pub -1 /brain_task mqtt/BrainTask "
task_id: '444'
msg_id: '444'
load_status: 0
auto_diving_detour_switch: 0
auto_parking_detourswitch: 0
per_switch: 0
action_number: 2
action_data: 
  - 
    id: 1
    type: 1
    region_id: 3
    velocity_limit: 10.0
    start_position_x: 0.0
    start_position_y: 0.0
    start_position_heading: 0.0
    target_position_x: 395756.0
    target_position_y: 3093385.25
    target_position_heading: 72.1937484741211
    target_position_type: 5
    target_area_name: ''
    road_number: 0
    road_code: []
    road_code_return: []
    road_vel_limit: []
    road_code_str: ''
    road_code_position_x: 0.0
    road_code_position_y: 0.0
    road_code_position_heading: 0.0
    traj_file: ''
  - 
    id: 2
    type: 2
    region_id: 0
    velocity_limit: 0.0
    start_position_x: 0.0
    start_position_y: 0.0
    start_position_heading: 0.0
    target_position_x: 0.0
    target_position_y: 0.0
    target_position_heading: 0.0
    target_position_type: 0
    target_area_name: ''
    road_number: 2
    road_code: ['2_-1','1_-1']
    road_code_return: ['1_1','2_1']
    road_vel_limit: [10.0, 10.0]
    road_code_str: ''
    road_code_position_x: 0.0
    road_code_position_y: 0.0
    road_code_position_heading: 0.0
    traj_file: ''
    "
```

## 5、从装载点前往卸载区：

```
rostopic pub -1 /brain_task mqtt/BrainTask "
task_id: '555'
msg_id: '555'
load_status: 0
auto_diving_detour_switch: 0
auto_parking_detourswitch: 0
per_switch: 0
action_number: 2
action_data: 
  - 
    id: 1
    type: 1
    region_id: 1
    velocity_limit: 10.0
    start_position_x: 0.0
    start_position_y: 0.0
    start_position_heading: 0.0
    target_position_x: 395949.6875
    target_position_y: 3093416.75
    target_position_heading: 82.03053283691406
    target_position_type: 5
    target_area_name: ''
    road_number: 0
    road_code: []
    road_code_return: []
    road_vel_limit: []
    road_code_str: ''
    road_code_position_x: 0.0
    road_code_position_y: 0.0
    road_code_position_heading: 0.0
    traj_file: ''
  - 
    id: 2
    type: 2
    region_id: 0
    velocity_limit: 0.0
    start_position_x: 0.0
    start_position_y: 0.0
    start_position_heading: 0.0
    target_position_x: 0.0
    target_position_y: 0.0
    target_position_heading: 0.0
    target_position_type: 0
    target_area_name: ''
    road_number: 3
    road_code: ['3_-1','2_-1','1_-1']
    road_code_return: ['1_1','2_1','3_1']
    road_vel_limit: [10.0, 10.0, 10.0]
    road_code_str: ''
    road_code_position_x: 0.0
    road_code_position_y: 0.0
    road_code_position_heading: 0.0
    traj_file: ''
"
```

## 6、卸载区入口前往卸载点：
```
rostopic pub -1 /brain_task mqtt/BrainTask "
task_id: '666'
msg_id: '666'
load_status: 0
auto_diving_detour_switch: 0
auto_parking_detourswitch: 0
per_switch: 0
action_number: 2
action_data: 
  - 
    id: 1
    type: 2
    region_id: 0
    velocity_limit: 0.0
    start_position_x: 0.0
    start_position_y: 0.0
    start_position_heading: 0.0
    target_position_x: 0.0
    target_position_y: 0.0
    target_position_heading: 0.0
    target_position_type: 0
    target_area_name: ''
    road_number: 1
    road_code: ['0_-1']
    road_code_return: ['0_1']
    road_vel_limit: [10.0]
    road_code_str: ''
    road_code_position_x: 0.0
    road_code_position_y: 0.0
    road_code_position_heading: 0.0
    traj_file: ''
  - 
    id: 2
    type: 1
    region_id: 2
    velocity_limit: 10.0
    start_position_x: 0.0
    start_position_y: 0.0
    start_position_heading: 0.0
    target_position_x: 395916.3125
    target_position_y: 3093371.5
    target_position_heading: -171.1710205078125
    target_position_type: 4
    target_area_name: ''
    road_number: 0
    road_code: []
    road_code_return: []
    road_vel_limit: []
    road_code_str: ''
    road_code_position_x: 0.0
    road_code_position_y: 0.0
    road_code_position_heading: 0.0
    traj_file: ''
    "
```

## 7、卸载：
```
rostopic pub -1 /brain_task mqtt/BrainTask "
task_id: '777'
msg_id: '777'
load_status: 0
auto_diving_detour_switch: 0
auto_parking_detourswitch: 0
per_switch: 0
action_number: 1
action_data: 
  - 
    id: 1
    type: 4
    region_id: 0
    velocity_limit: 0.0
    start_position_x: 0.0
    start_position_y: 0.0
    start_position_heading: 0.0
    target_position_x: 0.0
    target_position_y: 0.0
    target_position_heading: 0.0
    target_position_type: 0
    target_area_name: ''
    road_number: 0
    road_code: []
    road_code_return: []
    road_vel_limit: []
    road_code_str: ''
    road_code_position_x: 0.0
    road_code_position_y: 0.0
    road_code_position_heading: 0.0
    traj_file: ''
"
```

## 8、从卸载点前往装载区：
```
rostopic pub -1 /brain_task mqtt/BrainTask "
task_id: '888'
msg_id: '888'
load_status: 0
auto_diving_detour_switch: 0
auto_parking_detourswitch: 0
per_switch: 0
action_number: 2
action_data: 
  - 
    id: 1
    type: 1
    region_id: 2
    velocity_limit: 10.0
    start_position_x: 0.0
    start_position_y: 0.0
    start_position_heading: 0.0
    target_position_x: 395858.75
    target_position_y: 3093403.5
    target_position_heading: 104.34490966796875
    target_position_type: 5
    target_area_name: ''
    road_number: 0
    road_code: []
    road_code_return: []
    road_vel_limit: []
    road_code_str: ''
    road_code_position_x: 0.0
    road_code_position_y: 0.0
    road_code_position_heading: 0.0
    traj_file: ''
  - 
    id: 2
    type: 2
    region_id: 0
    velocity_limit: 0.0
    start_position_x: 0.0
    start_position_y: 0.0
    start_position_heading: 0.0
    target_position_x: 0.0
    target_position_y: 0.0
    target_position_heading: 0.0
    target_position_type: 0
    target_area_name: ''
    road_number: 4
    road_code: ['0_1','1_1','2_1','3_1']
    road_code_return: ['3_-1','2_-1','1_-1','0_-1']
    road_vel_limit: [10.0, 10.0, 10.0, 10.0]
    road_code_str: ''
    road_code_position_x: 0.0
    road_code_position_y: 0.0
    road_code_position_heading: 0.0
    traj_file: ''
    "
```

## 9、绕障：
```
rostopic pub /brain_detour mqtt/Detour "msgid: ''
action: 1
serial: 0
timestamp: 0" 
```


车位2
"heading": 98.18,
"x": 395933.2885473047,
"y": 3093363.537145207,
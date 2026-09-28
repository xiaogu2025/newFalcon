# FALCON

<div align="center">
<a href="https://arxiv.org/abs/2407.00577">
<img alt="arxiv" src="https://img.shields.io/badge/arXiv-2407.00577-004088.svg"/>
</a>
<a href="https://youtu.be/BGH5T2kPbWw?si=IhqfbJUHRwuWiWas">
<img alt="Youtube" src="https://img.shields.io/badge/Video-Youtube-red"/>
</a>
<a href="https://www.bilibili.com/video/BV1TM4m1C7yi">
<img alt="Youtube" src="https://img.shields.io/badge/Video-Bilibili-pink"/>
</a>
</div>

This is the code repository for the paper contributed to IEEE T-RO: 

**[FALCON: Fast Autonomous Aerial Exploration using Coverage Path Guidance](https://ieeexplore.ieee.org/document/10816079)**

**Authors**: [Yichen Zhang](https://yzhangec.github.io/)\*, [Xinyi Chen](https://xchencq.github.io/)\*, [Chen Feng](https://chen-albert-feng.github.io/AlbertFeng.github.io/), [Boyu Zhou](https://robotics-star.com/people), and [Shaojie Shen](https://uav.hkust.edu.hk/group/).

This paper introduces FALCON, a Fast Autonomous aerial robot expLoration planner using COverage path guidaNce. FALCON effectively harnesses the full potential of online generated coverage paths in enhancing exploration efficiency. We also introduce a lightweight exploration planner evaluation environment that allows for comparing exploration planners across a variety of testing scenarios using an identical quadrotor simulator.

<div align="center">
<img src="figure/real_indoor_105.png" alt="cover" width="640"/>
</div>

Please cite our paper if you use this project in your research:

Zhang, Y., Chen, X., Feng, C., Zhou, B., & Shen, S. (2024). FALCON: Fast Autonomous Aerial Exploration using Coverage Path Guidance. IEEE Transactions on Robotics.
```
@article{zhang2024falcon,
  title={FALCON: Fast Autonomous Aerial Exploration Using Coverage Path Guidance}, 
  author={Zhang, Yichen and Chen, Xinyi and Feng, Chen and Zhou, Boyu and Shen, Shaojie},
  journal={IEEE Transactions on Robotics}, 
  year={2024},
  volume={41},
  pages={1365-1385},
  doi={10.1109/TRO.2024.3522148}
}
```

Please kindly star :star: this project if it helps you. Thanks for your support! :sparkling_heart:

## Contents
- [FALCON](#falcon)
  - [Contents](#contents)
  - [Getting Started](#getting-started)
  - [Run](#run)
  - [Results](#results)
    - [Simulation Benchmark](#simulation-benchmark)
    - [Real-world Experiment](#real-world-experiment)
  - [Custom Exploration Scenarios](#custom-exploration-scenarios)
  - [Real-world UAV Deployment](#real-world-uav-deployment)
  - [Acknowledgements](#acknowledgements)
  - [To be included in the future](#to-be-included-in-the-future)

## Getting Started
The setup commands have been tested on Ubuntu 20.04 (ROS Noetic). If you are using a different Ubuntu distribution, please modify accordingly.

* Install dependencies
  ```
    # Install libraries
    sudo apt install libgoogle-glog-dev libdw-dev libdwarf-dev libarmadillo-dev
    sudo apt install libc++-dev libc++abi-dev
    
    # Install cmake 3.26.0-rc6 (3.20+ required)
    wget https://cmake.org/files/v3.26/cmake-3.26.0-rc6.tar.gz
    tar -xvzf cmake-3.26.0-rc6.tar.gz
    cd cmake-3.26.0-rc6
    ./bootstrap
    make 
    sudo make install
    # restart terminal

    # Install NLopt 2.7.1
    git clone --depth 1 --branch v2.7.1 https://github.com/stevengj/nlopt.git
    cd nlopt
    mkdir build && cd build
    cmake ..
    make -j
    sudo make install

    # Install Open3D 0.18.0
    cd YOUR_Open3D_PATH
    git clone --depth 1 --branch v0.18.0 https://github.com/isl-org/Open3D.git
    cd Open3D
    mkdir build && cd build
    cmake -DBUILD_PYTHON_MODULE=OFF ..    
    make -j # make -j4 if out of memory
    sudo make install
  ```
* Clone the repository
  ```
    cd ${YOUR_WORKSPACE_PATH}/src
    git clone https://github.com/HKUST-Aerial-Robotics/FALCON.git
    cd ..
    catkin_make
    source devel/setup.bash  
    # or
    source devel/setup.zsh  
  ```
## Run
* set CUDA_NVCC_FLAGS in `CMakeLists.txt` under pointcloud_render package. [More information](https://arnon.dk/matching-sm-architectures-arch-and-gencode-for-various-nvidia-cards/)
  ```
  set(CUDA_NVCC_FLAGS -gencode arch=compute_XX,code=sm_XX;)
  ```
* Config Open3D app path in mesh_render package
  ```
    # mesh_render.yaml
    mesh_render:
      open3d_resource_path: /YOUR_Open3D_PATH/Open3D/build/bin/resources
  ```
* Launch RViz visualization
  ``` 
    roslaunch exploration_manager rviz.launch
  ```
* Launch FALCON planner with predefined maps
  ```
    roslaunch exploration_manager exploration.launch map_name:="octa_maze"
  ```
  maps provided: 
  * classical_office
  * complex_office
  * darpa_tunnel
  * duplex_office
  * octa_maze
  * power_plant
  
  `auto_start` is used to start the exploration automatically, the default value is "true" in exploration_planner.yaml. If you want to start the exploration manually, please set it to "false".
  ```
    # exploration_planner.yaml
    exploration_manager:
      auto_start: true
  ```

## Results
### Simulation Benchmark
<div align="center">
<img src="figure/TRO_video_complex_office.gif" width = "600" height = "325"/>
<img src="figure/TRO_video_octa_maze.gif" width = "600" height = "325"/>
<img src="figure/TRO_video_power_plant.gif" width = "600" height = "325"/>
</div>

### Real-world Experiment
<div align="center">
<img src="figure/TRO_video_real_world.gif" width = "600" height = "325"/>
</div>

## Custom Exploration Scenarios
<div align="center">
<img src="figure/EPEE_overview.png" alt="cover" width="640"/>
</div>

The exploration planner evaluation environment (EPEE) supports custom maps input in point cloud (.pcd, .ply) or mesh (.stl) format. The provided maps are placed in the `resource` folder under the `map_render` package. This is the default relative path for the map file searching. 
You can use the provided maps or create your own maps from 3D modeling software (e.g., [SolidWorks](https://www.solidworks.com/), [OpenSCAD](https://openscad.org/), etc.) or existing contents (e.g., assets from [Unreal Fab](https://www.fab.com/), realistic maps in [MARSIM](https://github.com/hku-mars/MARSIM), etc.).
If you want to use your own maps at other locations, please put the map file under this folder or specify the full path in the map config file. 
 
The map config files are located in the `config/map` folder under the `exploration_manager` package.
For each map, you need to specify the initial pose of the UAV and the map size, task bbox size, and the visualization bbox size. Considering the map resource file may have a different corrdinate system, the `T_m_w` matrix is used to transform the map to the world frame for proper depth rendering. 

## Real-world UAV Deployment
It is recommended to use the [UniQuad](https://github.com/HKUST-Aerial-Robotics/UniQuad) platform for real-world UAV deployment. The UniQuad platform is a unified and versatile quadrotor platform series that offers high flexibility to adapt to a wide range of commontasks, excellent customizability for advanced demands, and easy maintenance in case of crashes. Our real-world UAV deployment is based on the **Uni250C** from the UniQuad platform.

## Acknowledgements
* [LKH](http://webhotel4.ruc.dk/~keld/research/LKH/): An effective implementation of the Lin-Kernighan heuristic for solving the traveling salesman problem
* [NLOpt](https://nlopt.readthedocs.io/): An open-source library for nonlinear optimization
* [Open3D](https://www.open3d.org/): An open-source library that supports rapid development of software that deals with 3D data
* [FUEL](https://github.com/HKUST-Aerial-Robotics/FUEL): a powerful framework for Fast UAV ExpLoration

## To be included in the future
- [ ] Lidar sensing from [MARSIM](https://github.com/hku-mars/MARSIM)
- [ ] Large-scale scenario (> 1e6 m^3) compatibility
- [ ] ROS2 support












从目标点到轨迹的转换过程
next_pos
  ↓
A* search(pos, next_pos)
  ↓
path_next_goal_ = {p0, p1, p2, ..., pn}
  ↓
如果路径超过 7m，截断成 truncated_path
  ↓
planExplorationPositionTraj(path, vel, acc, time_lb)
  ↓
生成 position B-spline
  ↓
发布 Bspline 控制点和 knots
  ↓
traj_server 按时间采样
  ↓
发布 PositionCommand




HGrid/TSP 先得到粗粒度的 coverage path / grid_tour2_
↓
根据下一块 grid / cell 找到里面的 frontier ids
↓
把 grid_tour2_ 上的 coverage path 节点和 frontier viewpoint 混在一起建 SOP
↓
SOP 排出“当前 coverage path 附近哪些 frontier 应该先访问”
↓
根据 SOP 输出的 frontier_ids 再做局部 viewpoint refine
↓
最后才得到真正要送给轨迹规划的 next_pos / next_yaw




1. 以 frontier.average_ 为中心；
2. 在 candidate_rmin_ 到 candidate_rmax_ 之间采样多个半径；
3. 每个半径上按 candidate_dphi_ 采样角度 phi；
4. 得到 sample_pos；
5. 检查 sample_pos 是否在地图内、是否 FREE、是否远离 UNKNOWN；
6. 计算这个 sample_pos 面向 frontier.filtered_cells_ 的平均 yaw；
7. 用 countVisibleCells(sample_pos, avg_yaw, cells) 统计能看到多少 frontier cells；
8. 如果 visib_num > min_visib_num_，生成 Viewpoint；
9. 普通安全 viewpoint 放进 viewpoints；
10. 靠近 occupied 的 viewpoint 暂存到 viewpoints_near_occupied；
11. 如果普通 viewpoints 为空，才退而使用 near occupied 的 viewpoints；
12. 再用 FOV 内 unknown voxel 数量做一次筛选；
13. 最后写入 frontier.viewpoints_。



sampleViewpoints()
1. 以 frontier.average_ 为中心；
2. 在 candidate_rmin_ 到 candidate_rmax_ 之间采样多个半径；
3. 每个半径上按 candidate_dphi_ 采样角度 phi；
4. 得到 sample_pos；
5. 检查 sample_pos 是否在地图内、是否 FREE、是否远离 UNKNOWN；
6. 计算这个 sample_pos 面向 frontier.filtered_cells_ 的平均 yaw；
7. 用 countVisibleCells(sample_pos, avg_yaw, cells) 统计能看到多少 frontier cells；
8. 如果 visib_num > min_visib_num_，生成 Viewpoint；
9. 普通安全 viewpoint 放进 viewpoints；
10. 靠近 occupied 的 viewpoint 暂存到 viewpoints_near_occupied；
11. 如果普通 viewpoints 为空，才退而使用 near occupied 的 viewpoints；
12. 再用 FOV 内 unknown voxel 数量做一次筛选；
13. 最后写入 frontier.viewpoints_。


V15-CFP
1. FrontierFinder 更新 frontier/viewpoint。
2. HGrid inputFrontiers。
3. HGrid update frontier subspace。
4. HGrid calculateCostMatrix2。
5. TSP 求 global cell/center 顺序。
6. 从 TSP 前 K 个生成 tsp_head_cells。
7. 读取上一轮未输出的 retained_cell_candidates。
8. 读取 UAV 周围 nearby_cell_candidates，默认 hop=0。
9. 三类 cell-center 合并去重，得到 cell_candidate_pool。
10. 对 cell_candidate_pool 逐个实时查询当前帧 frontier。
11. 对 frontier 做轻量排序和限额，得到 final_primary_frontier_pool。
12. V15 extra frontier 继续补充，但也受总 frontier budget 控制。
13. final_primary + extra 进入 SOP。
14. SOP/refine/trajectory。
15. 本轮没有被最终输出/采用的 cell-center，更新到 retained pool。


cfp_tsp_head_window:
    TSP 前 K 个 cell-center 作为结构候选。

cfp_local_cell_hop:
    UAV 当前 cell 周围拓扑范围，默认 0。
    0 表示只加入 UAV 所在 cell；
    1 表示加入 nearby_cells；
    2 表示 nearby 的 nearby。

cfp_retained_cell_max:
    没有输出出去的 cell-center 最多保留多少个，防止后期爆炸。

cfp_retained_cell_ttl:
    未命中/未使用超过几轮删除。

cfp_max_frontiers_per_cell:
    每个 cell-center 只给 SOP 贡献少量 frontier。

cfp_max_primary_frontiers:
    primary 候选池总 frontier 数上限。

cfp_max_total_sop_frontiers:
    primary + V15 extra 总 frontier 上限。


当前近处 cell 是否应该优先收尾；
frontier 是否生命周期短；
当前无人机运动方向是否连续；
上一次刚探索到哪里；
局部区域是否已经推进一半；
下一步目标突然变远是否会打断探索节奏。



updateFrontierStruct(pos)
    ↓
frontier_finder_->searchFrontiers()
    ↓
frontier_finder_->computeFrontiersToVisit()
    ↓
frontier_finder_->getFrontiers(ed_->frontiers_)
    ↓
frontier_finder_->getTinyFrontiers(ed_->tiny_frontiers_)
    ↓
frontier_finder_->getDormantFrontiers(ed_->dormant_frontiers_)
    ↓
frontier_finder_->getFrontierBoxes(ed_->frontier_boxes_)
    ↓
frontier_finder_->getTopViewpointsInfo(pos, ed_->points_, ed_->yaws_, ed_->averages_)


1. 清空上一轮可视化数据
2. 根据当前地图更新边界搜索 frontier
3. 获取 update bbox，告诉后续 HGrid 哪块地图变化
4. 对 frontier 做有效性过滤，并为每个 frontier 生成候选 viewpoints
5. 保存每个 frontier 的点集和空间范围
6. 判别大区域 / 小区域 / tiny / dormant
7. 判断哪些小区域适合集中探索
8. 根据区域类别，对候选 viewpoints 分别评分
9. 输出每个 frontier 的代表 viewpoint
10. 保存 tiny frontier
11. 保存 dormant frontier
12. 生成 FOV 可视化数据


Step 1：清空上一轮可视化数据

Step 2：根据当前地图边界搜索 frontier

Step 3：获取 update bbox，告诉 HGrid 哪一块地图区域发生变化

Step 4：过滤无效 frontier，并为每个 frontier 生成候选 viewpoints

Step 5：保存每个 frontier 的空间范围和基础信息

Step 6：判别 frontier 类型：
        大区域 / 小区域 / tiny / dormant

Step 7：判断小区域之间是否适合集中探索

Step 8：根据区域类型，对候选 viewpoints 使用不同评分标准排序

Step 9：给每个 frontier 输出一个代表 viewpoint

Step 10：保存不同类型 frontier 的点集和日志信息

Step 11：生成 FOV 可视化数据




约束地方太多太乱
FrontierFinder
  ↓
约束 viewpoint：可见性、yaw、运动方向、virtual attraction

Rolling TSP
  ↓
约束区域：frontier-first、window、tail、prefix

CFP
  ↓
再次约束 frontier：
TSP rank、retained penalty、local penalty、
yaw、L1距离、original order、数量预算

Forward Extra
  ↓
再次约束：
forward、lateral、move yaw、view yaw、
first-hop、insert delta

SOP
  ↓
再次约束：
真实路径、yaw、velocity、unknown penalty、
CP precedence、hybrid radius、extra entry penalty

Weighted Refine
  ↓
再次约束：
第一跳权重、第二跳权重、第三跳权重、
candidate rank

EOWI
  ↓
再次约束：
椭圆、corridor、forward progress、
距离、yaw、turn angle、time budget...





| 层                       | 当前约束/偏置                                                       | 我对必要性的判断               |
| ----------------------- | ------------------------------------------------------------- | ---------------------- |
| Frontier sampling       | FREE、clearance、FOV、raycast、visible cells                      | **必须保留，物理可行性**         |
| Region-aware            | small/large、visibility、distance、yaw、move direction、group gain | 可以保留，但应弱化运动代价重复        |
| Virtual Attraction      | visibility gate、angle error、range error、group gain            | 有价值，但与后面方向约束有重复        |
| Rolling TSP             | frontier center 优先、window=8、tail=3、prefix=10                  | 属于全局区域策略，可独立保留         |
| CFP cell                | TSP rank、retained +0.35、local +0.60、age +0.1                  | 部分必要，但不宜太重             |
| CFP frontier            | yaw×0.20、L1×0.05、order×0.01                                   | **与 SOP 重复明显**         |
| CFP budget              | per-cell=1、primary=4、total=5、CP≤12                            | **非常有价值，应保留**          |
| Forward Extra hard gate | forward、lateral、move yaw、view yaw、first-hop、delta             | **约束偏多**               |
| Forward Extra SOP       | extra entry penalty + lateral/yaw/delta                       | 和 hard gate 有重复        |
| SOP PathCost            | A*、distance、velocity、yaw                                      | **核心，应保留**             |
| SOP unknown             | unknown path penalty                                          | **核心**                 |
| SOP hybrid radius       | 太远直接 `1000+distance`                                          | 可保留但应检查门限              |
| SOP CP                  | 不允许 CP 反序                                                     | **核心结构约束**             |
| Weighted Refine         | 1.0/0.45/0.30/0.20/0.15 + rank                                | 第一目标优先有意义，但不能替代 SOP    |
| EOWI                    | ellipse/corridor/progress/PCA/visibility/turn/time            | 与 Forward Extra 功能明显重叠 |



Frontier cluster
      ↓
candidate viewpoints
      ↓
每个 frontier 选一个代表 viewpoint
ed_->points_[frontier_id]
      ↓
把代表 viewpoint 输入 HGrid
      ↓
代表 viewpoint → HGrid cell / free subspace
      ↓
激活对应的 centers_free_active_
      ↓
所有 active free/unknown centers
      ↓
cost_matrix2
      ↓
Rolling TSP
      ↓
得到有序 HGrid center 序列
grid_tour2_


核心思想：Frontier Refresh 提供“地图刚在哪里产生了新的探索边界状态”，TSP 提供“当前全局首先要处理哪个 HGrid 区域”，两者联合得到 Active Exploration Progress；EP-SOP 用偏序关系保护当前探索区域不被后续 TSP 区域提前抢占，但不改变 CFP 候选范围、不改变原运动代价、不重复求 SOP。

论文语句：
利用探索进展状态约束 SOP 的局部目标切换，使规划结果保持空间连续性，减少 frontier 目标在不同探索区域之间的非必要跳跃。



生成的.csv日志文件要能涵盖新的内容，可以通过.csv文件分析结果；修改的部分要每一行写清注释；无关内容，错误的，修改过的部分保证代码干净，注释部分对应现版本代码，不要产生歧义。


继续当前活动区域问题的处理太绝对了；



frontier_id
owner_cell_id

target_pos
target_yaw

viewpoint_index
visible_frontier_cells

motion_cost
reachable

unknown_support_cells
support_voxel_count

refresh_age
region_type

territory_index
mapping_status

filtered_component_count
filtered_sample_count
filtered_touches_cell_boundary

filtered_residual
subgrid_residual


                 TSDF / Occupancy Map
                         │
                         ▼
               searchFrontiers()
                         │
        ┌────────────────┴────────────────┐
        │                                 │
 Frontier geometry                  updated bbox
        │                                 │
        ▼                                 ▼
 sample viewpoints              HGrid update
 Region-aware                   CCL per cell
 Small groups                   FREE/UNKNOWN nodes
 Virtual attraction             FREE/PORTAL/UNKNOWN edges
        │                                 │
        ▼                                 │
 one representative viewpoint             │
        │                                 │
        ├──── cached 6-neighbor UNKNOWN ──┤
        │                                 │
        ▼                                 ▼
  FURHFrontierState            UNKNOWN graph components
        │                                 │
        └───────────┬─────────────────────┘
                    ▼
          Frontier → UNKNOWN Object
                    │
                    ▼
       choose object representative
                    │
            current motion cost
                    │
                    ▼
            compute W and H
                    │
                    ▼
           Object ATSP matrix
          current → object : raw
          object → object  : W×raw
          object → current : 0
                    │
                    ▼
                   LKH
                    │
              object order
                    │
                    ▼
             only first object
                    │
          member Frontier sorted
           by current motion cost
                    │
                    ▼
        DEFAULT/MEDIUM real A*
                    │
            ┌───────┴────────┐
            │                │
        EOWI usable       EOWI skipped
            │                │
  yaw-only / one insert      │
            └───────┬────────┘
                    ▼
          position + yaw B-spline
                    │
                    ▼
             PUB_TRAJ safety
                    │
             actual publish
                    │
                    ▼
       pending USS → commitment
                    │
                    ▼
              EXEC_TRAJ
                    │
     covered / end / 3s periodic
                    │
                    └────→ 下一轮



新版独有：
Frontier六邻域 UNKNOWN
        ↓
unknown_support_points_
        ↓
exact mapping
        ↓
9/27 fixed probe
        ↓
NEARBY_NODE
        ↓
FILTERED_COMPONENT旁路
        ↓
UNKNOWN connected component





MAN_ARM_GESTURE设置为enable。

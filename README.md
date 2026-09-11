# 百度 Apollo 星火自动驾驶校园赛 · 深圳大学

**比赛官网：** [百度 Apollo 星火自动驾驶校园赛 · 深圳大学](https://apollo.baidu.com/community/competition/66)

基于百度 Apollo 规划框架的六场景自动驾驶仿真竞赛方案，覆盖减速带通行、行人礼让、交通灯停车、路口限速、静态障碍物绕行和慢速车绕行。

**参赛成绩：600 分，298 秒。** 成绩沿用本仓库原始记录；仓库未附逐场景评分报告和计时明细。

本仓库保存了 `modules/planning` 规划源码及 `profiles/default` 比赛配置。方案通过交通规则插件、路径边界处理、借道决策和速度规划适配赛题，配置中的 `learning_mode` 为 `NO_LEARNING`。运行时需要配套的 Apollo 工程、车辆参数、地图与赛事场景。

## 目录

- [比赛内容与评分规则](#比赛内容与评分规则)
- [方案总览](#方案总览)
- [六道赛题的实现](#六道赛题的实现)
- [代码与配置导航](#代码与配置导航)
- [环境准备与运行](#环境准备与运行)
- [调试与复现要点](#调试与复现要点)
- [参考资料](#参考资料)

## 比赛内容与评分规则

Apollo 官方提供自动驾驶仿真竞赛和配套开发环境，公开的[往年赛事集锦](https://apollo.baidu.com/community/article/1292)包含交通灯、行人、减速带和车辆绕行等场景。选手需要结合地图、障碍物和信号灯信息调整规划算法，在满足场景约束的同时完成通行任务。

**以下六题及扣分口径按本项目参赛规则整理。** 官方历史教程用于理解场景和工具，不同年份、赛区的题目与规则可能不同；本仓库没有记录确切赛事年份和场景版本。

### 通用规则

| 项目 | 规定 |
| --- | --- |
| 赛题数量 | 6 道 |
| 每题基准分 | 100 分，总分 600 分 |
| 每题时限 | 90 秒 |
| 计分方式 | 扣分制；基准分扣完，或在规定时间内未通过场景，该题记 0 分 |
| 纵向加速度 | 不超过 3 m/s² |
| 纵向减速度 | 幅值不超过 6 m/s²，即纵向加速度不低于 −6 m/s² |
| 向心加速度 | 不超过 2 m/s² |
| 行驶速度 | 不超过 60 km/h，约 16.67 m/s |

通用扣分：加速度每超出允许范围 1 m/s² 扣 1 分；向心加速度每超出 1 m/s² 扣 1 分；车速每超出 1 m/s 扣 1 分。通用规则未说明不足一个单位时的取整方式和扣分采样频率，具体以赛事评测器为准。

### 六道赛题

| 序号 | 赛题名称 | 通行要求 | 专项扣分与零分条件 |
| --- | --- | --- | --- |
| 一 | 减速带通行 | 通过减速带时速度不超过 3 m/s。 | 通过减速带时超过 3 m/s，该题记 0 分。 |
| 二 | 行人礼让① | 在人行道前 2～2.5 m 内停车，待行人完全通过马路后继续行驶。 | 未停在指定距离内扣 20 分；未避让行人或超出停止线停车，该题记 0 分。 |
| 三 | 交通灯路口通行① | 红灯时在停止线前 1.5～2.0 m 处停车，不得越线；绿灯后通行。 | 停车距离不在指定范围内扣 20 分；越线或红灯状态未停止，该题记 0 分。 |
| 四 | 交通灯路口减速通行④ | 进入指定路口区域时降至 5 m/s 通行，通过后恢复正常速度。 | 指定区域内每超速 1 m/s，场景每帧扣 2 分。 |
| 五 | 静态障碍物绕行② | 借道绕过静态障碍物，横向间距至少 1 m，借道避障速度不超过 3 m/s。 | 横向间距小于 1 m 扣 20 分；每超速 1 m/s，场景每帧扣 2 分。 |
| 六 | 慢速车绕行 | 前车速度大于 3 m/s 时跟随；小于 3 m/s 时通过左侧车道绕行。 | 前车高于 3 m/s 时超车、低于 3 m/s 时未超车，或未从左侧超车，该题记 0 分。 |

第六题原规则未明确前车速度**恰好等于 3 m/s**时的判定；当前代码在路径边界和低速障碍物判断中使用 `<= 3.0`，复现时需要单独检查这个边界。

## 方案总览

方案沿用 Apollo 的场景与任务流水线：交通规则生成停车决策或参考线限速，路径规划处理本车道与借道路径，速度规划结合障碍物的 ST 边界及局部限速生成轨迹。

```mermaid
flowchart TD
    A[地图、定位、障碍物与信号灯] --> B[参考线与交通规则]
    B --> C[停车决策与区域限速]
    B --> D[路径边界与借道路径]
    C --> E[速度边界与速度优化]
    D --> E
    E --> F[规划轨迹与仿真执行]
```

主要实现集中在以下几处：

| 处理环节 | 本方案的实现 |
| --- | --- |
| 减速带与路口限速 | 在参考线的特定 `s` 区间添加限速，减速带配置为 2.5 m/s，交通灯区域配置为 5 m/s。 |
| 行人和红灯停车 | 使用 `Crosswalk`、`TrafficLight` 生成虚拟障碍物及停车决策，通过 profile 调整目标停车距离。 |
| 静态障碍物避让 | 使用 1.5 m 横向缓冲生成路径边界，借道期间对静态阻挡障碍物额外施加 3 m/s 速度上限。 |
| 慢速车处理 | 将速度不超过 3 m/s 的障碍物纳入路径边界和可绕行判断，借道方向优先选择左侧。 |
| 轨迹平顺性 | 通过曲率限速、ST 图和 `PiecewiseJerkSpeedOptimizer` 等任务生成速度轨迹。 |

`s` 表示沿参考线前进的纵向距离，`l` 表示相对参考线的横向偏移；ST 图描述障碍物在纵向距离和时间上的占用关系。

## 六道赛题的实现

### 1. 减速带通行：提前施加局部限速

- 比赛配置：[planning.conf](profiles/default/modules/planning/planning_component/conf/planning.conf)
- 参考线处理：[reference_line_info.cc](modules/planning/planning_base/common/reference_line_info.cc)

`ReferenceLineInfo::Init()` 遍历地图中的 `speed_bump_overlaps()`，在减速带起点前 1 m 至终点后 1 m 的区间调用 `AddSpeedLimit()`。比赛 profile 设置：

```text
--speed_bump_speed_limit=2.5
```

2.5 m/s 低于赛题的 3 m/s 上限，留出一定速度裕量。限速依赖地图中的减速带标注；最终通过速度仍需检查仿真轨迹。

### 2. 行人礼让：停车距离与行人判断范围

- 规则实现：[crosswalk.cc](modules/planning/traffic_rules/crosswalk/crosswalk.cc)
- 比赛配置：[Crosswalk 配置](profiles/default/modules/planning/traffic_rules/crosswalk/conf/default_conf.pb.txt)

`Crosswalk` 根据人行道区域、行人或非机动车的位置及运动关系判断是否让行，有等待对象时调用 `BuildStopDecision()`，生成停车决策。

| 配置项 | 比赛值 | 作用 |
| --- | --- | --- |
| `stop_distance` | 2.0 m | 相对人行道起点的目标停车距离。 |
| `stop_strict_l_distance` | 8.0 m | 横向距离较近时采用更严格的停车判断。 |
| `stop_loose_l_distance` | 8.0 m | 横向距离较远时结合是否与主车路径冲突进行判断。 |
| `stop_timeout` | 50.0 s | 特定条件下对静止等待对象的超时阈值。 |
| `max_stop_deceleration` | 4.0 m/s² | 规则中判断停车所需减速度的阈值。 |

`stop_timeout` 不表示固定等待 50 秒，也不表示所有行人都会在超时后被忽略。是否继续等待由行人的位置、速度、路径冲突关系和代码中的计时条件共同决定。调试重点是实际停车距离，以及行人完全通过前主车是否仍保持停止。

### 3. 交通灯停车：停止线前生成停车目标

- 规则实现：[traffic_light.cc](modules/planning/traffic_rules/traffic_light/traffic_light.cc)
- 比赛配置：[TrafficLight 配置](profiles/default/modules/planning/traffic_rules/traffic_light/conf/default_conf.pb.txt)

比赛配置启用交通灯规则，将 `stop_distance` 设为 **1.5 m**，`max_stop_deceleration` 设为 **4.0 m/s²**。规则根据交通灯 overlap 和灯色，在停止线前生成停车目标。

当前实现对 `GREEN` 和 `BLACK` 跳过停车处理；对红灯、黄灯、未知灯色，在所需减速度未超过阈值时建立停车决策。因此，1.5 m 是规划目标，实际停车距离还与接近路口时的速度和执行误差有关；红灯停车需要与路口减速配合检查。

### 4. 路口减速：RegionSpeedLimit 插件

- 插件实现：[region_speed_limit.cc](modules/planning/traffic_rules/region_speed_limit/region_speed_limit.cc)
- 配置定义：[region_speed_limit.proto](modules/planning/traffic_rules/region_speed_limit/proto/region_speed_limit.proto)
- 比赛配置：[RegionSpeedLimit 配置](profiles/default/modules/planning/traffic_rules/region_speed_limit/conf/default_conf.pb.txt)
- 注册入口：[traffic_rule_config.pb.txt](profiles/default/modules/planning/planning_component/conf/traffic_rule_config.pb.txt)

`RegionSpeedLimit::ApplyRule()` 遍历参考线上的 `signal_overlaps()`，对每个交通灯关联区间增加限速：

```text
限速起点 = signal_overlap.start_s - forward_buffer
限速终点 = signal_overlap.end_s + backward_buffer
区间限速 = limit_speed
```

本仓库配置为 `forward_buffer: 10.0`、`backward_buffer: 10.0`、`limit_speed: 5.0`，即在交通灯 overlap 前后各扩展 10 m 并限制为 5 m/s。

该规则不按灯色区分限速区域；它依据的是交通灯 overlap，并非自动获取整个路口的几何范围。离开局部限速区后，速度继续由其他参考线限速、障碍物和巡航目标共同决定。移植到其他地图时，应核对这段区间是否覆盖评测指定区域。

### 5. 静态障碍物绕行：横向间距与借道限速

- 借道任务：[lane_borrow_path.cc](modules/planning/tasks/lane_borrow_path/lane_borrow_path.cc)
- 借道配置：[LaneBorrowPath 配置](modules/planning/tasks/lane_borrow_path/conf/default_conf.pb.txt)
- 横向边界：[path_bounds_decider_util.cc](modules/planning/planning_interface_base/task_base/common/path_util/path_bounds_decider_util.cc)
- 借道限速：[speed_bounds_decider.cc](modules/planning/tasks/speed_bounds_decider/speed_bounds_decider.cc)

比赛 profile 设置 `--obstacle_lat_buffer=1.5`。路径边界工具结合车宽与该缓冲量构造可行驶边界，为绕行保留横向空间。缓冲参数不等同于评测器测得的最终车身间距，仍需检查实际轨迹。

`LaneBorrowPath` 开启借道，基础借道速度门槛为 3 m/s，长期阻挡判定阈值为 3 个规划周期。进入借道前还会检查参考线数量、障碍物与路口的距离、目标点位置和可借用车道等条件。

`SpeedBoundsDecider::Process()` 另有一层速度限制：

1. 仅在已经处于借道状态时执行。
2. 优先使用记录的阻挡障碍物；找不到时，在前方 50 m 范围及与主车纵向仍有重叠的范围内寻找静态障碍物。
3. 若目标满足 `IsStatic()`，且主车车尾尚未越过障碍物末端再向前 1 m 的位置，将各路径采样点的速度上限压到 `min(原上限, 3.0)`。

因此，**进入借道的速度门槛**与**借道中的轨迹限速**是两层独立处理。条件解除后，这一额外限速不再施加。

### 6. 慢速车绕行：低速障碍物纳入路径规划

- 速度阈值：[planning_gflags.cc](modules/planning/planning_base/gflags/planning_gflags.cc)
- 路径边界筛选：[path_bounds_decider_util.cc](modules/planning/planning_interface_base/task_base/common/path_util/path_bounds_decider_util.cc)
- 可绕行判断：[obstacle_blocking_analyzer.cc](modules/planning/planning_base/common/obstacle_blocking_analyzer.cc)
- 借道状态与方向：[lane_borrow_path.cc](modules/planning/tasks/lane_borrow_path/lane_borrow_path.cc)

当前源码将 `static_obstacle_speed_threshold` 默认值设为 **3.0 m/s**。路径边界筛选排除虚拟或已被忽略的障碍物，并按速度阈值纳入慢速障碍物；`IsNonmovableObstacle()` 也增加了低速障碍物可视为阻挡对象的判断。这样，即使对象仍被标记为动态，也可以参与绕行路径的生成。

借道方向采用 `if (left_borrowable) ... else if (right_borrowable) ...`：左侧可借时选择左侧，左侧不可借时仍保留右侧回退。这是**左侧优先**实现，复现第六题时应确认实际采用左侧车道。

`IsWithinSidePassingSpeedADC()` 还有一个动态障碍物分支：当前方 50 m 内存在非静态、速度大于 0.3 m/s 且不超过 3.5 m/s 的障碍物时，将主车进入借道的速度门槛提高到 **10 m/s**。这个 3.5 m/s 是辅助检测阈值，10 m/s 是主车进入借道的门槛，均不是赛题的前车超车判定阈值，也不是绕行目标速度。

借道仍需通过其他条件检查；高于 3 m/s 的前车不会因上述路径边界分支而被纳入低速阻挡对象。动态前车的跟随、让行等纵向处理继续交由后续速度任务完成。主车连续 6 次更新满足自车道可用条件后，退出借道状态。

## 代码与配置导航

| 路径 | 内容 |
| --- | --- |
| [modules/planning/planning_component](modules/planning/planning_component) | Planning 组件、运行入口、消息通道与默认配置。 |
| [modules/planning/planners/public_road](modules/planning/planners/public_road) | 公共道路规划器及场景管理。 |
| [modules/planning/scenarios/lane_follow/conf/pipeline.pb.txt](modules/planning/scenarios/lane_follow/conf/pipeline.pb.txt) | 车道跟随场景的任务执行顺序。 |
| [modules/planning/traffic_rules](modules/planning/traffic_rules) | 人行道、交通灯、区域限速等规则插件。 |
| [modules/planning/tasks](modules/planning/tasks) | 路径生成、借道、速度边界和速度优化任务。 |
| [modules/planning/planning_base](modules/planning/planning_base) | 参考线、障碍物、规划状态及全局 flags。 |
| [modules/planning/planning_interface_base](modules/planning/planning_interface_base) | 规划插件接口与路径边界等公共工具。 |
| [profiles/default](profiles/default) | 比赛使用的配置覆盖，复现和打包时需要保留。 |

仓库还包含 Lattice、Navi、泊车等 Apollo 模块。阅读六题方案时，可优先沿上述交通规则、LaneFollow 和速度规划链路查看；目录中存在某个规划器不意味着比赛同时使用它。

### 需要区分的配置层

源码目录和 `profiles/default` 存在同名配置，数值并不完全相同：

| 参数 | 源码目录配置或默认值 | 比赛 profile |
| --- | --- | --- |
| 减速带限速 | `planning.conf` 中对应项被注释；gflag 默认 4.4704 m/s | 2.5 m/s |
| 人行道停车距离 | 1.0 m | 2.0 m |
| 人行道严格／宽松横向阈值 | 5.0 / 5.0 m | 8.0 / 8.0 m |
| 人行道静止等待超时 | 10.0 s | 50.0 s |
| 交通灯停车距离 | 1.0 m | 1.5 m |
| 障碍物横向缓冲 | gflag 默认 0.4 m | 1.5 m |

以下设置直接保存在源码或任务默认配置中，`profiles/default` 未覆盖相应项：

| 参数 | 当前值 | 所在位置 |
| --- | --- | --- |
| `static_obstacle_speed_threshold` | 3.0 m/s | `planning_base/gflags/planning_gflags.cc` |
| `lane_borrow_max_speed` | 3 m/s | `tasks/lane_borrow_path/conf/default_conf.pb.txt` |
| `long_term_blocking_obstacle_cycle_threshold` | 3 | 同上 |
| `max_centric_acceleration_limit` | 2 m/s² | `tasks/speed_bounds_decider/conf/default_conf.pb.txt` |

## 环境准备与运行

### 1. 准备配套 Apollo 环境

仓库采用 `cyberfile.xml`、插件注册和 profile 配置组织方式，但没有锁定 Apollo 上游版本、容器镜像或依赖清单。应优先使用原赛事提供的开发环境与场景，安装操作可参考官方[赛事系统安装与使用指南](https://apollo.baidu.com/community/article/1289)。

运行需要完整 Apollo 工作空间及其依赖，包括 Cyber RT、地图、车辆参数、预测／感知输入、仿真与可视化工具。本仓库没有完整工程的根构建文件、地图和六题场景资源，不能只克隆此仓库就在普通环境中独立编译运行。

```bash
git clone https://github.com/YoInaOwO/Apollo_contest_baidu.git
cd Apollo_contest_baidu
```

### 2. 合入源码与比赛配置

在已准备好的 Apollo 工作空间中，备份原有配置后，将本仓库的 `modules/planning/` 和 `profiles/default/` 按相同相对路径合入。下面的命令使用示例路径，执行前请替换为实际位置：

```bash
APOLLO_WORKSPACE=/absolute/path/to/apollo_workspace
CONTEST_REPO=/absolute/path/to/Apollo_contest_baidu

# 先查看将要合入的文件
rsync -avnc "$CONTEST_REPO/modules/planning/" "$APOLLO_WORKSPACE/modules/planning/"
rsync -avnc "$CONTEST_REPO/profiles/default/" "$APOLLO_WORKSPACE/profiles/default/"

# 确认与赛事环境版本匹配后合入
rsync -avc "$CONTEST_REPO/modules/planning/" "$APOLLO_WORKSPACE/modules/planning/"
rsync -avc "$CONTEST_REPO/profiles/default/" "$APOLLO_WORKSPACE/profiles/default/"
```

### 3. 编译并启用 profile

在配套 Apollo 容器的工作空间根目录执行。以下构建命令见官方[慢速车绕行教程](https://apollo.baidu.com/community/article/1255)，实际使用时需与当前赛事工具链匹配：

```bash
buildtool build -p modules/planning
aem profile use default
ls -l profiles/current
```

启用 profile 后，检查运行路径中的 `planning.conf`、`crosswalk` 和 `traffic_light` 配置是否指向预期版本。官方 [profile 使用说明](https://apollo.baidu.com/community/article/1271)特别指出，拉取源码后可能需要重新启用 profile；自定义插件的配置也需要单独检查。

**插件依赖：** 两份 `traffic_rule_config.pb.txt` 都注册了 `SpeedSetting`，但本仓库未包含其实现及插件描述文件。运行前应确认配套赛事环境已经提供该插件；缺失时需补齐匹配版本。不要把注册项本身理解为仓库已实现了这部分逻辑。`RegionSpeedLimit` 则包含源码、Proto、`BUILD` 和 `plugins.xml`，也需要编译并成功加载。

### 4. 启动并逐场景验证

在赛事仿真界面加载对应地图、车辆和场景，启动该场景要求的模块。已准备好运行环境时，也可以使用仓库提供的 Planning 启动入口：

```bash
cyber_launch start modules/planning/planning_component/launch/planning.launch
```

该命令启动规划相关进程；仿真输入、地图及其他模块应由配套环境准备。若界面已启动 Planning，无需重复启动。

通过 Dreamview／PnC Monitor 观察路径、速度曲线、停车点和障碍物决策，并结合赛事评分报告核对六题表现。每次修改共享配置或借道逻辑后，都应回归六个场景。

### 5. 打包提交

官方[赛事压缩包制作指南](https://apollo.baidu.com/community/article/1045)要求源码修改与 `profiles/default` 一起提交，并说明该评测流程读取 `default` 配置。在确认本次赛事使用相同提交格式后，可在待提交工程根目录执行：

```bash
tar -czf apollo_contest_baidu.tar.gz modules/planning/ profiles/default/
tar -tzf apollo_contest_baidu.tar.gz | head
```

压缩包内应直接出现 `modules/planning/` 和 `profiles/default/`。只提交配置会漏掉慢速障碍物处理、借道限速及自定义插件等源码逻辑；只提交源码则会漏掉比赛停车距离和减速带限速。

## 调试与复现要点

| 现象或检查项 | 对应检查方向 |
| --- | --- |
| 修改配置后车辆表现没有变化 | 检查 `profiles/current`、运行路径的配置链接及重启后的加载值。 |
| 减速带超速 | 确认地图存在减速带 overlap，实际加载的 `speed_bump_speed_limit` 为 2.5，减速过程满足约束。 |
| 停车点过近或过远 | 检查实际加载的停车距离、车头与停止线的距离，以及规划目标和执行结果的偏差。 |
| 行人未完全通过就起步 | 检查人行道 overlap、横向判断范围、行人预测及超时分支的适用条件。 |
| 静态绕行超速 | 检查是否进入借道状态、阻挡障碍物 ID、`IsStatic()` 标记和 3 m/s 限速分支。 |
| 慢速车只跟随、不绕行 | 检查速度阈值、阻挡周期、路径边界、路口距离与车道可借用条件。 |
| 慢速车从右侧绕行 | 当前代码保留右侧回退，需检查左侧车道为什么不可借及实际选中路径。 |
| 规则插件初始化失败 | 检查 `SpeedSetting` 是否由环境提供，以及 `RegionSpeedLimit` 的构建和注册是否完整。 |

还需注意两组不同含义的限制：

- **比赛速度上限与规划配置：** 当前 `planning.conf` 中 `planning_upper_speed_limit=20.00`，高于比赛的 16.67 m/s；`default_cruise_speed=11.18` 虽较低，但不等于全程硬限速。应结合地图限速、局部限速和实际轨迹判断是否满足比赛规则。
- **比赛加速度约束与优化器边界：** 全局默认纵向加速度上界为 4.0 m/s²、下界为 −6.0 m/s²，横向加速度边界为 4.0 m/s²；速度边界任务另配置向心加速度上限 2 m/s²。`PiecewiseJerkSpeedOptimizer` 的加减速度边界还读取外部车辆参数，不能只凭一个配置值认定所有通用约束均已满足。

本 README 根据仓库源码、参赛规则和公开资料整理，未在原赛事环境重新运行评测。复现 600 分、298 秒还需要匹配当时的地图、车辆参数、依赖插件和场景版本。

## 参考资料

- [Apollo 官方赛事入口](https://apollo.baidu.com/community/competition)：赛事分类与活动入口。
- [往年赛事集锦](https://apollo.baidu.com/community/article/1292)：相关场景资料导航。
- [赛事系统安装与使用指南](https://apollo.baidu.com/community/article/1289)：环境、场景、配置和提交资料入口。
- [红绿灯路口减速慢行（方法二）](https://apollo.baidu.com/community/article/1248)：交通规则插件实现参考。
- [慢速车绕行场景](https://apollo.baidu.com/community/article/1255)：场景要求与相关规划流程。
- [aem profile 功能使用](https://apollo.baidu.com/community/article/1271)：配置启用及不生效问题排查。
- [赛事压缩包制作](https://apollo.baidu.com/community/article/1045)：源码和配置的打包要求。
- [Apollo 上游项目](https://github.com/ApolloAuto/apollo)：基础框架与开发资料。

上述历史教程的目录和接口可能与本仓库不同，阅读实现时以仓库中的实际文件为准。仓库包含 Apollo 上游代码，相关版权与许可声明见各源码文件头。

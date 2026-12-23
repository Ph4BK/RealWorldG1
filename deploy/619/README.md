# 619 G1 导航现场版

本目录保存 2026 年 12 月 13 日 OTA 下载前的导航源码和配置，对应 12 月 11 日粗走与末端横向纠偏 r2。参考版本为 G1 EDU+，App 显示软件 V1.4.5、硬件 V1.0。主线基准为 `cc0f340`。本目录与仓库根目录的默认导航互相独立。

**当前仅用于离线复核。** 此前在独立 SONIC 主动站立中出现过左髋告警与失撑，原因待设备负责人核实。这里保存的是原厂运控导航，未验证升级后的兼容性或控制权交接。不会自动部署、切模式或发目标。

## 在新目录还原

在仓库根目录，用 Python 3.10 或更新版本执行。以下命令无须 ROS、Docker 或机器人连接。

```bash
python3 deploy/619/assemble.py
python3 tests/test_619_snapshot.py
python3 deploy/619/assemble.py --output ../g1-619-review
```

第一条命令在临时目录校验，第二条测试还原、哈希不匹配和防覆盖，第三条保留结果。指定的目录必须不存在。输出的 `RealWorldG1/` 对应容器中的 `/workspace/RealWorldG1`，`g1_cli_r3/` 是独立的宿主机入口。需要核对参数时可以只做离线预览。

```bash
python3 ../g1-619-review/g1_cli_r3/g1_619.py --preview up
```

`assemble.py` 从默认配置的 56 项清单选文件。现场差异在 [overrides](overrides/)，其余取自同一次检出的主线文件。定位点云等五个地图文件复用 `maps/619_go2base`，只有占据栅格取自清障版。脚本保留原始 PCD 和 NPZ 字节，只对清单指定的文本做 LF 归一。另用 [sources.json](sources.json) 核对 CLI、桥接、支持文件和回归夹具。任意必需文件缺失或指纹不符都会报错。后续修改请另建版本，保留这份快照的原始指纹。

还原结果是源码与配置，未包含 Docker 镜像、FAST-LIO 编译产物、ROS 工作区缓存、原始实验日志、设备凭据或 SONIC 模型。机上旧 `package_g1_posnav.py` 仅按原指纹保留，当前目录的还原入口为 `assemble.py`。不要用现场差异目录覆盖主线。

## 可选的遇障日志版

需要区分障碍触发的重规划与正常换段时，在仓库根目录执行以下命令。日志版需要 Git。省略 `--obstacle-logs` 仍会还原 12 月 13 日原始快照。

```bash
python3 deploy/619/assemble.py --obstacle-logs --output ../g1-619-logs
python3 tests/test_619_snapshot.py
```

还原脚本先校验现场快照，再在临时目录应用 [日志差异](obstacle_logs/logging.patch)，核对[增量文件指纹](obstacle_logs/sources.json)和默认组合全部 56 项。只更新导航节点、记录器及两处配套指纹，附带只读查看工具和测试。请保留原配置与代码配对，避免覆盖现场其他改动。还原不会部署或重启服务。运行下方离线测试时，将工作目录换成 `../g1-619-logs`。

**如何看一次停车有没有触发重规划**

调用方沿用原来的 `--record-experiment` 参数。日志版已部署并重新启动后，在主机的另一个终端执行以下命令。也可用还原目录里的同名脚本读取已拷回的单个会话。

```bash
python3 ~/g1_cli_r3/watch_obstacles.py -f
python3 ~/g1_cli_r3/watch_obstacles.py /path/to/UTC-session
```

无路径时选择默认目录下最新的已记录会话，请先核对打印的目录和时间。启动行 `[OBSTACLE] trace ready` 给出障碍模式、地图话题和记录目录。关闭实验记录时仍输出 ROS INFO，但不会生成本次实验文件。`-f` 跟随该会话的 `component_logs/navigation.log`，服务重启后需要重新打开。旧会话缺少的统计显示为 `null`。

1. 用 `events.jsonl` 的 `trial_id`、`wait_id` 找同一趟的等待。首次阻塞、到期复查和结束会标记 `[OBSTACLE]`、`[RESUME]` 或 `[REPLAN]`。看 `layer`、`check_source`、`blocked_rc`、`cell_kind` 与 `map_ref` 可定位通行检查失败的位置。距离算到首个受阻格中心，可能落在膨胀带，无法直接推断物体净空或物体是否移动。
2. `replan_requested` 只表示请求。去 `trials/trial_0001/planning.jsonl` 找同一等待编号、`trigger=obstacle_persisted` 的实际调用，查看 `attempt_id`、`outcome`、`selected_stg`。请求后取消可能没有调用。选出短期目标后还需看执行结果。候选段被拒后重试单列为 `stg_blocked`，正常换段记为 `next_stg`。
3. 每趟 `result.json` 分开统计 `obstacle_checks_failed_by_layer`、`obstacle_waits`、`obstacle_replans`。旧字段 `obstacle_checks_failed` 现在含停止层和规划层的每次失败，同一次等待可检查多次。精调受阻可等待后以 `fine_passage_blocked` 结束，重规划次数仍为 0。`obstacle_log_error` 有值时，这趟诊断记录可能不完整。

## 现场用的参数

| 项目 | 实际配置及含义 |
| --- | --- |
| 启动 | [g1_619.py](g1_cli_r3/g1_619.py) 分离 up、localize、goal，坐标 x、y 用米，yaw 用度。启动不会自动下发目标。目标仍要求操作员单次确认 |
| 默认组合 | [near_ground_goalclear](g1_cli_r3/g1_619_config.json)，compat 启动，动态障碍，地图 `619_go2base_goalclear_20261210`，点云与原版一致，修改范围在静态占据层 |
| 过滤 | 默认组合仅额外传入 `--walk-lateral`。实际父节点解析结果中近地过滤关闭，配置名不能代替开关 |
| 粗走 | 步行保护、边走边转、实验记录均开启。角速度上限 0.20 rad/s。近 STG 沿锁定轴剩余 0.30 m 时停止追逐点方位，保留锁定轴航向和横偏保护。横偏 0.30 m 是独立的候选保护值 |
| 短程和精调 | 初始距离不超过 0.60 m 时跳过 pre，仍需判断位置和终向。长任务 pre 候选依次为 1.00、0.60、0.40 m，固定侧移为 0。近距大角度另有先转后走逻辑 |
| 横向纠偏 | [g1_walk_lateral.py](overrides/tools/g1_walk_lateral.py) 与 [g1_final_approach.py](overrides/tools/g1_final_approach.py) 共用开关。普通线法向纠偏上限 0.15 m/s，末端纯横移恢复候选速度 0.20 m/s，不能当作实测精度保证 |
| 停止检查 | 沿路径剔除已走点，前视 2.0 m。规划/停止膨胀分别为 7/2 格。此图分辨率 0.05 m，实际更新半径为 2.0 m |
| 任务交接 | [TCP 适配](overrides/posnav/bridge/) 含 LiveBEV 初始化与状态返回。保留原 Action 入口及 [调用端](g1_cli_r3/reviewed_call_nav.py)，未打包其他组的操作技能 |

## 已知差异和验证范围

- 默认组合按现场 CLI 复算 56/56，工具目录 46 份 Python 文件。历史组合 `near_ground` 为 52/56，`stock` 为 49/56 且缺少其专用启动脚本。保留原始失败保护，不能把它们当成可直接回退的部署。
- 现场规划器对终点附近的局部格子有放行逻辑，某些情况下规划层与执行层对被占目标的判定不一致。主线使用有界连接并保留停止带。见 [边界回归](checks/case_policy_boundaries.py)。这是隔离现场源码的主要原因。
- 本次离线验证覆盖现场版的路径、短程、走转、横向纠偏、保护、记录、CLI 清单与参数转发。使用配套的 Linux ROS 2 Python 环境、nav_interfaces、unitree_api 和数值库，运行下列命令。测试阻断真实 ROS 初始化或使用模拟对象，未验证真机行走或固件升级。
- `checks/` 中的用例只适用于还原后的源码。旧候选中依赖未部署的 CLI 分阶段诊断或补丁安装器的测试未计入。CLI 夹具按现场默认组合、关闭固定 pre 偏移、横向开关回读更新。

```bash
cd ../g1-619-review
export PYTHONPATH="$PWD/RealWorldG1/tools:$PWD/RealWorldG1/tests:$PWD/g1_cli_r3:${PYTHONPATH:-}"
ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider RealWorldG1/tests g1_cli_r3
```

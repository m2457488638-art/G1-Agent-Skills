---
name: g1d-redblock-sim
description: 当用户要求通过 Skill 控制 Isaac Lab 仿真 G1 + Dex1 观察、接近、抓起红方块、搬运、放下、换手、调位置、连接或关闭常驻仿真时使用。支持分步控制和完整视觉抓放，仅限仿真。
---

# G1 红方块操作

以本文件真实路径所在目录为工作目录。只用本技能工具，不调用真机、DDS、象棋服务或旧 demo。按用户要求的动作范围执行。用户要求完整抓放时，自主查看每步图像并调用下一步，无需用户输入像素和确认。仅要求抓起时保留夹持，放下后继续等待。禁止在任务完成、空闲、超时、故障或聊天结束时关闭、重启或重置仿真。

## 连接常驻窗口

默认加载宇树注册任务 `Isaac-PickPlace-RedBlock-G129-Dex1-Joint`，确认 status.task 一致。复用任务自带桌面、红块和传感器，不额外生成场景。坐标以机器人为基准，Z 为世界高度。

先执行 `python3 scripts/client.py current status`。没有会话时按需执行 `./resident.sh`，通过桌面用户的 systemd 启动或复用同一窗口。仅查询或关闭时不要新建。首次 RTX 编译可能需要几分钟。无响应先检查 `systemctl --user status unitree-redblock-sim.service` 和日志，不另开实例。等待指令期间暂停物理步进，保留窗口和场景。

每条新指令先查 status。以下各行均以 `python3 scripts/client.py current` 开头。用最新回执的 token 替换 T，按用户意图从 allowed 中选择，next 仅供参考。查看 images 中的 PNG 原图。已完成的阶段不要重做。

## 观察和动作

1. `observe "$T"` 获取头部及双腕图。为每张 640×480 图选择红色方块内部像素 [u,v]，左上原点，向右下递增。完全遮挡的视角填 null。不可使用真值或上轮坐标。
2. `prepare "$T" --pixels "$P"` 只做定位。P 为包含 head、left、right 三个键的 JSON 对象。按需加 --target-y 指定落点，单位米，范围 [-0.28,-0.23]，默认 -0.252。检查回执 pick、drop。定位失败可依据当前图重新选点。
3. `approach "$T"` 移至抓取上方。核对右腕和头图，方块处于夹口之间且两侧无障碍才继续。
4. `grasp "$T" --review "$R"` 下降、闭爪、抬升。R 填上一步的实际视觉判断。核实 passed 为真且 lift_m 超过 0.05，结合头部和双腕新图确认方块在指间且已离桌。验收失败不可继续搬运或报告成功。
5. `transport "$T" --review "$R"` 用夹持判断提交搬运。检查头部和腕部图，确认仍夹住方块且目标下方空闲。
6. `release "$T" --review "$R"` 用落点判断提交下降、释放和撤手。查看 finished 图及 passed、lift_m、error_m。只有图像与物理验收都通过才报告成功。从 lifted 直接 release 可原地放下。finished 可继续 observe 或调整位置。

每次 R 都必须基于本阶段图像重新填写。视觉判断失败或无法确认时停止推进，报告具体原因。超时用 status 和 runs/会话ID/请求ID.reply 复查，不盲目重发。fault 时保留现场并报告。仅当用户明确要求“关闭仿真”时执行 `python3 scripts/client.py current stop --confirm-close 关闭仿真`，在动作间生效。用户也可直接点击 Isaac Sim 主窗口右上角的 × 退出常驻仿真，无需再发送 stop。放下、停止动作、暂停均不代表关闭。

## 右手放下后左手抓起

从 lifted 或 over_target 检查中间桌面空闲后调用 `center "$T" --review "$R"`，检查新图后 release。仅当进入 on_table 且 right_release_passed 为真，依据新三图重新选点并提交 `left_approach "$T" --pixels "$P"`。核对头图和侧视图，左夹口已对齐且右手撤开时提交 `left_grasp "$T" --review "$R"`。检查 passed、图像和抬升高度。换手后停在 left_lifted。要求放下时检查下方桌面并调用 `left_release "$T" --review "$R"`，复核图像与 passed。

## 调整方块

ready、observed、prepared、on_table、finished 可在 Red Block Setup 拖动滑块，或按用户指定执行 `place "$T" --xy 391 -171`（示例，毫米，X 向前 230 至 460，Y 向左 -330 至 330。摆放范围不保证可抓，prepare 会预检抓取轨迹）。这是直接摆放场景物体，要求机器人搬运时使用抓放流程。aligned 或 left_aligned 需要调整时先 `retreat "$T"`。运动中等待完成，夹持中须先按用户指令放下。调整会清除旧计划并更新 token。用户自行摆放时等其表示摆好或要求开始，再 observe 并从新图选点，不能使用滑块值定位。

## 右手视觉目标放置

用户要求放入黄框、放到指定空地或平移时，在本轮 observe 查看头图，记录目标。lifted 验收通过后执行下列一种预览（命令前缀同上），不要使用 place 搬运。目标基于本轮抓取前的头图，防止手臂遮挡。

- 黄框用 `target "$T" --goal '{"kind":"yellow"}'`。
- 头图桌面像素用 `target "$T" --goal '{"kind":"pixel","uv":[320,320]}'`，替换为实际选点。
- 相对抓取中心的米偏移用 `target "$T" --goal '{"kind":"offset","meters":[0,-0.1]}'`，示例向机器人右侧 10 cm。

检查回执 goal、drop、revision 和新 token，再 transport 并查看新图。预览失败不得沿用原计划。搬运后确认仍持物、目标可放再 release。检查 finished 图、passed，黄框另要求 inside_yellow 为真。直接从 lifted 调 release 仍为原地放下。右手目标域 X 0.23–0.41 m，Y -0.28–0.025 m，仅用于本平桌。未验证全路径避障。

每次 target 在静止时加载受信任的 scripts/placement_actions.py。修改后重新 target 核对 revision，已确认的动作不在执行途中更新。调用参数仅传数据，不接收脚本路径。底层服务、相机、物理控制及协议变更仍需重启。

## 避障验收

检查 safety.self_collision、filters、min_gap_m、peak_contact_n 及头图的肘腕位置。若自碰撞未开启、接触监测不完整、间隙低于 1 mm、出现躯干接触或可见穿模，停止推进并保留现场。机械臂姿态异常时即使红块位置通过也不能报成功。

## 左侧直接抓取

用户指定左手或目标在机器人左侧时，observe 后直接依据新三图执行 left_approach "$T" --pixels "$P"，无须右手交接。左手预检通过后才接近。查看头部和左腕确认对齐，再 left_grasp 并复核抬升。要求放下时用 left_release。Y 正向为左侧，超过 +60 mm 时使用左手，右手不跨过身体取物。摆放域不等于可达域。

若 observed 阶段头图被左腕遮挡，先检查左外侧路径空闲，再调用 `left_view "$T"` 并用返回的新三图定位。左手抓起后，用户要求放到黄框时，在 left_lifted 确认 passed、夹持和落点，再执行 `target "$T" --goal '{"kind":"yellow"}'`。确认 left_targeted 预览通过，使用新 token 调 transport，复核 left_over_target 的图像和避障指标，再调 release 并核对 inside_yellow、passed 和最终图。left_release 仅用于原地放下。

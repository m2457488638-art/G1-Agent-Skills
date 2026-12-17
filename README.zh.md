# G1-D 红方块仿真技能

按 [SKILL.md](SKILL.md) 让多模态 Agent 调用工具，例如“使用 g1d-redblock-sim，在仿真中抓起红方块，移到 y=-0.265 米并放下”。如果只要求观察或抓起，Agent 可以在该阶段暂停。每个动作结束后保持当前场景，服务不会自动执行下一步。

在本目录运行 `./resident.sh` 启动或复用桌面用户的 systemd 服务。通过 `python3 scripts/client.py current status` 接回当前场景。无空闲超时，任务结束后保留窗口。可在空闲、未夹持且机械手撤开时反复拖动 Red Block Setup 的 X、Y 滑块。调整后要重新观察。只有明确要求“关闭仿真”时才按 SKILL.md 关闭。退出桌面、程序崩溃或重启后无法恢复内存中的场景。

本机使用 Isaac Sim 5.0、Isaac Lab 0.44.9 和宇树固定基座 USD。可用 PROJECT_ROOT 指定 unitree_sim_isaaclab 根目录，用 ISAAC_PYTHON 指定安装 torch、OpenCV、NumPy 和 Isaac Lab 的解释器。启动器默认路径见 start.sh。无需启动 sim_main.py。多模态 Agent 在进程外读取图片并提交判断，服务只检查判断非空。服务端没有内置模型。

在本目录执行以下命令可验证定位与状态转换。
```bash
bash -n start.sh && bash -n resident.sh
~/anaconda3/envs/unitree_sim_env/bin/python -m unittest discover -s scripts
```

本技能独立实现仿真控制，参照象棋的观察、规划、凭证执行、视觉检查点和复盘流程。prepare 校验目标几何与工作区，不做全轨迹碰撞验证。固定基座关闭机器人重力并开启 PhysX 自碰撞，方块受重力。头视角相对躯干固定，双腕跟随实际关节位姿。桌高约 0.794 m，红方块边长 0.06 m、质量 1 kg，近似轴对齐。机器人水平坐标系 x 向前、y 向左、z 向上。默认落点 [0.38,-0.252,0.824] m。默认右手，可在夹持时选择右手移至中线放下、左手重新抓起。无法自动纠偏。

runs/会话ID 保存请求、响应、图像、RGB-D 数组及最终 result.json。物理验收要求抬升和搬运后均高于初始位置 5 cm，搬运后 y 偏差小于 2 cm，释放后三维误差小于 15 mm、速度低于 1 cm/s 且张爪撤手。结果只适用于此场景。

默认使用 gym.make 加载宇树 Isaac-PickPlace-RedBlock-G129-Dex1-Joint。使用官方 scene.robot、object 和三路相机，在当前进程添加深度通道、调整裁剪距离、手臂刚度与阻尼（550、18）和夹爪驱动参数，优先解析本地 PackingTable 纹理。不会保存或修改源 USD。用 action_manager 提交扣除默认关节角的动作，在 240 Hz 物理层步进，不调用训练回合的自动重置和外部观测发布。初始位置来自任务配置，摆放滑块使用机器人前向、左向毫米坐标。首次启动可能需要数分钟。

避障使用当前官方 G129 Dex1 固定基座的关节几何。每段先解带肘部和躯干间隙约束的 IK，插值并按关节速度限幅，逐点检查躯干近似包围盒和肘腕高度。右手近身落点通过外侧过渡点转腕。safety 是会话累计统计，min_gap_m 是活动臂简化几何对躯干的估计间隙，peak_contact_n 是躯干与双臂指定连杆接触力的最大值。异常停止推进。此模型没有为任意新增障碍物做全场景规划。更换机器人、基座或桌面需重新校准。

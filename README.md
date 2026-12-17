# G1 Agent Skills

**用自然语言控制 Unitree G1 + Dex1 在 Isaac Lab 中抓放红方块。**  
Vision-guided pick and place for a fixed-base Unitree G1 with Dex1 grippers. Simulation only.

[![G1 右手夹持红块移向黄框，点击查看演示](assets/preview.jpg)](assets/g1-demo.mp4)

[观看演示 · 1 分 10 秒](assets/g1-demo.mp4) · [技能说明](SKILL.md) · [控制与验收细节](README.zh.md) · [作者作品集](https://github.com/m2457488638-art/Embodied-AI-Portfolio)

> 抓起红色方块，把它放到黄色方框里。

外部多模态 Agent 查看头部和双腕图像，在可见视角中选取红块像素。程序结合深度、相机参数与已知尺寸定位方块，通过逆运动学和关节控制执行抓放。每个阶段返回图像和状态，Agent 复核后再继续。可以只抓起并保持，也可以放在桌面中间让另一只手重新抓取。

## Quick start

在支持 NVIDIA Isaac Sim 的 Linux 图形桌面上运行，需要用户级 systemd。请先按上游说明安装仿真环境并准备官方任务资产。本地开发环境使用 Python 3.11、Isaac Sim 5.0、[Isaac Lab 0.44.9](https://github.com/isaac-sim/IsaacLab/tree/46dff135f44683f031edf346e544fcfd8456b2bb) 和 [unitree_sim_isaaclab](https://github.com/unitreerobotics/unitree_sim_isaaclab/tree/623cefa5b1839c18d0b13d23dc93af2f8227118d)。解释器需包含 PyTorch、NumPy、SciPy、OpenCV、Pinocchio 和上游任务依赖。

```bash
git clone https://github.com/m2457488638-art/G1-Agent-Skills.git g1d-redblock-sim
cd g1d-redblock-sim
# 按实际安装位置修改
export PROJECT_ROOT="$HOME/unitree_sim_isaaclab"
export ISAAC_PYTHON="$HOME/anaconda3/envs/unitree_sim_env/bin/python"
"$ISAAC_PYTHON" -m unittest discover -s scripts
./resident.sh
python3 scripts/client.py current status
```

确认状态中的任务为 `Isaac-PickPlace-RedBlock-G129-Dex1-Joint`。在此目录打开支持终端和看图的 Agent（如 Codex），请它读取 `SKILL.md` 并执行上面的示例指令。服务不内置大模型，无需另启 sim_main.py 或连接真机。任务完成后窗口保留，点击右上角 × 可退出。

## 验证范围

- 仅针对已知平桌和边长 60 mm 的红色方块。可调整初始位置，超出可达范围时可能无法抓取。
- 使用 RGB-D 定位，使用仿真物体状态评估抬升、放置误差、静止状态与入框情况。黄框验收考虑旋转后方块在桌面上的完整投影。
- 仅检查指定连杆接触与近似几何间隙。视觉判断由 Agent 负责。运行记录写入本地 `runs/`。

## Credits & license

技能参考 [Unitree RobotSkills](https://github.com/unitreerobotics/unitree_robotskills) 的分阶段交互方式，复用宇树官方仿真任务。代码采用 [Apache-2.0](LICENSE)。演示视频与封面仅供项目展示，不包含在代码许可内。第三方仿真软件、模型与场景资产按各自许可获取。

# 重装 · 轮腿机器人离线实验

**解压后双击 [demo.html](demo.html)**，浏览器本地计算 V91 学生网络的六路动作。无需联网、安装依赖、显卡或连接控制板。请先解压整个目录，GitHub 网页只显示源码。

[下载精简 ZIP](https://github.com/XUJACK123/zhongzhuang/archive/refs/heads/main.zip) · [交接与研究结论](HANDOFF.md) · [配对复评数据](results/replicate_decision.json)

## 有 Python 就能校验

在解压目录打开终端，运行 `python run.py`。Windows 也可以双击 `check.cmd`。仅使用 Python 标准库，校验六个二进制文件，重算 16 帧速度和动作。应显示 `PASS V91 warm020` 和小于 0.0001 的最大误差。后续表格为已保存的历史仿真结果。

## CPU 回放和训练

建议使用 64 位 Python 3.12。首次安装需要联网，PyTorch 的安装体积远大于源码包。无需外部模型或原作者目录。

Windows PowerShell

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe run.py replay
.\.venv\Scripts\python.exe run.py train --steps 100
.\.venv\Scripts\python.exe run.py ppo --steps 2
```

Linux / WSL

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python run.py replay
python run.py train --steps 100
python run.py ppo --steps 2
```

| 入口 | 实际执行 | 如何核对 |
|---|---|---|
| replay | 四个模型逐拍读取 12 条固定仿真轨迹 | 每个输出形状为 12 × 999 × 6，V87 回放 RMSE 低于 0.001 |
| train | 从 warm020 继续小样本监督蒸馏 | 打印留出损失，写入 `output/student.pt` |
| ppo | 使用随包 MJCF 从头运行独立的 CPU MuJoCo PPO 示例 | 打印参数变化并写入 `output/ppo/model_last.pt` |

PPO 示例与 V91 学生的观测和训练管线不同。三条命令可分别运行，重复运行会覆盖对应示例输出。**完整 V91 实车对齐训练仍需本地标定和原始日志，当前无实车放行版本。**

## 只取当前版本

```bash
git clone --depth 1 https://github.com/XUJACK123/zhongzhuang.git
cd zhongzhuang
python run.py
```

历史提交含大文件。需要不含旧历史的独立快照可克隆 `codex/v91-handoff` 分支。旧工程可查 [整理前的版本](https://github.com/XUJACK123/zhongzhuang/tree/c5f0ea18848d43002e5cc21f4a25456ddcbb720f)。

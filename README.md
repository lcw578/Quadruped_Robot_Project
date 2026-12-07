# 四足机器人项目

第 4 组四足机器人实验项目。样机有四条腿，每条腿包含肩关节、大腿关节和小腿关节，共 12 个自由度。仓库收录整机 CAD、运动学与步态仿真、Arduino 固件、网页调试控制器和实验报告。

## 当前进度

| 项目 | 参数与验证状态 |
| --- | --- |
| Walk | 已接入真机网页控制器。左前 → 右后 → 右前 → 左后依次摆腿，2.5 s/轮，设计前移量 60 mm/轮，抬腿设定可选 10、20、30、35 mm。点击暂停后保持最后下发的目标角。 |
| Trot | 离线运动学仿真。两组对角腿相差半周期，仿真周期 1 s，足端支撑相行程 30 mm，抬腿 20 mm。 |
| 整机调试 | 记录了 12 路机械零位与方向，验证了控制器的 Walk 指令序列。承载初调中出现抬脚困难，连续承载行走与舵机端带载电压、电流仍待实测。 |

下图是 Trot 运动学仿真。

![Trot 步态仿真预览](四组机器狗项目代码/trot_animation.gif)

## 项目目录

| 路径 | 内容 |
| --- | --- |
| [四组机器狗项目代码/quad_sim](四组机器狗项目代码/quad_sim) | 正逆运动学、单腿足端轨迹、Walk / Trot 轨迹及可视化。 |
| [四组机器狗项目代码/tests](四组机器狗项目代码/tests) | 运动学、足端轨迹及动画测试。 |
| [四组机器狗项目代码/机器狗模型](四组机器狗项目代码/机器狗模型) | SolidWorks 装配体与零件、整机 STEP。整机文件为 `狗.SLDASM` 和 `狗.STEP`。 |
| [ServoConsole](ServoConsole) | 本地网页、Python 串口服务、UNO 固件和标定记录。 |
| [S9ServoTest](S9ServoTest) / [S9UartTest](S9UartTest) | 早期单路舵机调试程序。 |
| [output/week3](output/week3) / [output/crawl](output/crawl) | 单腿和 Walk 基准仿真数据、图示及单腿示例固件。 |
| [output/pdf](output/pdf) / [output/week4](output/week4) | 第三周实验报告、第四周整机设计报告及其可编辑源文件。 |
| 仓库根目录 | 课程任务书、参考讲义和物料清单。 |

## 安装与运行仿真

在仓库根目录运行以下命令。推荐 Python 3.11，示例使用 Windows PowerShell。

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
Set-Location '四组机器狗项目代码'
..\.venv\Scripts\python.exe -m pytest -q
..\.venv\Scripts\python.exe -m quad_sim.animate_gait
..\.venv\Scripts\python.exe -m quad_sim.visualize_gait
```

- `animate_gait` 生成 Trot GIF，`visualize_gait` 生成站姿、足端轨迹及关节角图。
- `python -m quad_sim.crawl --out <输出目录>` 导出离线 Walk 基准轨迹的 CSV 和支撑裕度图。该入口的默认参数用于离线验证。
- 控制器的 2.5 s Walk 参数在 `quad_sim/walk.py` 的 `CONTROLLER_*` 常量中。从仿真目录运行 `python -m quad_sim.walk --controller ../ServoConsole/index.html` 可重新生成网页内四个抬腿档位的指令序列。这里的 `python` 应使用已安装项目依赖的解释器。

## 连接真机控制器

1. 通过 Arduino IDE 将 [DualServoConsole.ino](ServoConsole/DualServoConsole/DualServoConsole.ino) 烧录至 Arduino UNO R3。批量 Walk 使用 `SERVO-CONSOLE 6` 固件。
2. UNO 的 D9（TX）接亚博 16 路舵机驱动板的 RXD，D8（RX）接 TXD，两板共地。PC 与 UNO 的串口为 115200 bit/s，UNO 与驱动板的 UART 为 9600 bit/s。舵机动力由独立电源供给，调试前检查极性、带载供电、紧固件和机械行程。
3. 回到仓库根目录运行下方命令。将 `COM6` 改成接入 UNO 后实际显示的串口。服务地址为 `http://127.0.0.1:8765`。
4. 托起机身，先逐路确认方向和机械零位。网页连接 UNO 后可填入并下发整机参考角，再执行「从零位站立」「开始 Walk」。初次联调从低抬腿档开始。网页暂停会保持舵机的目标角，紧急情况使用动力侧断电。

```powershell
.\.venv\Scripts\python.exe ServoConsole/server.py --serial-port COM6 --open
```

| 腿位 | 肩关节 | 大腿关节 | 小腿关节 |
| --- | --- | --- | --- |
| 左前 | S11 | S10 | S9 |
| 右前 | S14 | S13 | S12 |
| 左后 | S3 | S2 | S1 |
| 右后 | S6 | S5 | S4 |

以上为本组装配的端口分配。各关节的参考角度和方向系数见[关节标定记录](ServoConsole/关节标定记录.md)。更换舵机或调整舵盘后应重新校准。

## 实验资料

- [第三周实验报告](output/pdf/第3周_第4组%28陈思越%29_实验报告.pdf)记录单腿设计、轨迹规划和调试。
- [第四周整机设计报告](output/week4/第4周_第4组（陈思越）_设计报告.pdf)收录样机照片、尺寸与质心估算、两种步态相位图、供电校核及 12 路标定表。
- [第三周任务书](第三周实验任务书%281%29.pdf)和[第四周任务书](第四周实验任务书.pdf)列出各周实验与提交要求。

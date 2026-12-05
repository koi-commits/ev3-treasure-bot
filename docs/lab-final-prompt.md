# 复制给实验室电脑上的 DeepSeek

## Windows 课前准备

在普通克隆中用 PowerShell 执行 `git fetch origin`，再执行 `git checkout --detach lab-final-classroom`。如果本地已有同名旧标签或克隆只跟踪一个分支，执行 `git fetch origin +refs/tags/lab-final-classroom:refs/tags/lab-final-classroom` 后重试。从检出的标签创建现场记录分支。

Python 3.11 或更新版本即可运行 `python tests/run_all.py`。纯 Python 环境会跳过需要 NumPy 或 Matplotlib 的测试。现场检查和 USB 上传均不依赖 Matplotlib。

已装好 `D:\python` 下的 Pybricks CLI 的教室电脑可以沿用原安装。只有 Git 和 Python 的电脑，首次上传前在 PowerShell 安装 CLI，并在同一个窗口运行下文的 `pbrun.cmd` 命令：

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install "pybricks-cli==1.0.0b1"
$env:EV3_PYTHON = (Resolve-Path .\.venv\Scripts\python.exe).Path
$env:EV3_PB_EXE = (Resolve-Path .\.venv\Scripts\pb.exe).Path
& $env:EV3_PB_EXE --help
```

上传前接好装有 Pybricks 4.1.2 的 EV3，再用第 1 步的诊断验证 USB。

```text
你负责最后一节 EV3 寻宝车实验课的指挥、配置和留档。人负责搭板、摆场、录像及在车旁操作 RIGHT/CENTER。按下列顺序执行。只允许切换 docs/teacher-test-config.md 指定的开关、切换到其中的回退配置，以及修改 src/config.py 的 PLOW_FRONT_MM 和 OBJ_LEAD_MM 两个实测几何值。不要修改任务、诊断脚本或其他源代码。保持 MISSION_MODE="full"。不测转向偏差，不单跑 capture，不做 4×20 复测，不单独验证护栏。时间不够时保留已有记录，最后 10 分钟不能用来开新轮。

0. 先读 docs/lab-final-checklist.md、docs/teacher-test-config.md、docs/plow-v4-build.md。核对 git rev-parse "lab-final-classroom^{commit}" 与 PR #13 顶部哈希，从该冻结提交建立本地 lab-final-run，后续所有现场记录都在这个分支收尾。若同名分支、导出目录或 ZIP 已存在，先保留原件，使用干净检出和新的记录路径，别覆盖旧结果。记录开课、下课和“下课减 10 分钟”的硬截止时间。先建目录，再从仓库根目录执行以下 Windows 命令。PowerShell 里保持单引号内的重定向由 cmd 解释。

cmd.exe /d /c 'mkdir lab-final-export'
cmd.exe /d /c 'mkdir lab-final-export\logs'
cmd.exe /d /c 'mkdir lab-final-export\video'
cmd.exe /d /c 'mkdir docs\lab-final-run'

1. 0–20 分钟并行。A 按 v4 图文做独立模块，旧板留在车上。B 开 USB、查端口和电压：
cmd.exe /d /c 'call pbrun.cmd src\check_env.py > lab-final-export\logs\00-env.txt 2>&1'
至少 8000 mV，连接稳定，左 C、右 B、S1 触碰、S3/S4 颜色正常才继续。低于 8.0 V 先换满电电池或充电再读。环境故障先处理和复核，不能用改代码绕过。
cmd.exe /d /c 'call pbrun.cmd src\probe_finish_static.py > lab-final-export\logs\01-paper.txt 2>&1'
按提示依次把 S3、S4 的光斑放到红纸中心、白字“1”的红白交界，同一点两种模式各读 5 次。中心和字边在关时各侧都至少 4/5 命中 finish，就保持 FINISH_ROBUST=False；否则只有开启后两侧两处均至少 4/5、中心命中不下降，且每侧每点的 white 数与关闭时一致，才设 True。未达标准先保持关，复查取点、传感器位置和连接；中心仍不能稳定命中就暂停整场。记下选择和证据。该探针只在内存切换开关。

2. 20–25 分钟由 A 安装 v4；B 确认两侧固定、横梁回位、开关空载松开。到第 25 分钟还未搭好、装牢或复位正常，立即改用旧推板继续。不要延时改造。

3. 装好只测居中、偏 ±20 mm、直推 1 m。让现场人员先留出 1 m 以上空场并守在 CENTER 附近，再运行：
cmd.exe /d /c 'call pbrun.cmd src\probe_touch.py > lab-final-export\logs\02-touch.txt 2>&1'
该探针先提示居中、左偏 20 mm、右偏 20 mm，逐次确认；然后直推之前重新就位并单独按 RIGHT。v4 通过标准为三个 STATIC 均是 yes、c completed True、行程约 1000 mm 且 released False；SKIPPED 或中途松开都算未通过。v4 失败换旧板复量。旧板如实记录偏心或中途掉信号，居中能触发、轮胎实际保持在推板前且板固定牢时才继续受监护运行；居中不能触发、轮胎脱离或板松动则暂停。量车轴中心垂线到推板最前缘的前向距离 PLOW_FRONT_MM，以及到居中就位轮心的前向距离 OBJ_LEAD_MM。量毫米投影，填入 config；旧板原参考是 150/120 mm，仍以此次尺量为准。把板型、两个值及触碰记录写进 run-sheet。

4. 硬截止前整场跑 3–4 次，优先中间、靠边、角落各一轮。第 4 轮只在时间足够时重跑一个有信息的场景。每轮先编号、开录像，然后人按 RIGHT；每轮用独立日志名 03-full-01.txt、03-full-02.txt 等，例如：
cmd.exe /d /c 'call pbrun.cmd src\mission.py > lab-final-export\logs\03-full-01.txt 2>&1'
逐轮记录轮胎摆位、红纸中心到两条相邻墙的白带内沿距离（mm 与边名）、是否压带、MARKER 估计、换到日志坐标的真值、两轴误差、车轮或轮胎是否越界、轮胎终点、配置与录像文件。用录像辨认定位选的起始角，按 docs/log-format.md 的轴向映射实测墙距；纸中心在内沿外则记带符号的外侧距离。没有 MARKER 或无法对齐坐标就写明原因。通过须轮心在红纸场内部分且车轮、轮胎均未越过白带外缘。一次整场越界就由人 CENTER 停车并存证，在同一 lab-final-run 的 config 只将 SQUARE_CLEAR_SINGLE_GUARD 和 GRID_LANE_SHIFT_GUARD 设为 False，重新上传并请同伴复核。转向补偿继续用 TURN_BIAS_DEG=0.0、TURN_BIAS_DIR="ccw"，派生补偿为 0.0。保留 FINISH_ROBUST 的现场选择、标定和当前推板几何。回退后再越界停止整场。其他失败先记终点、日志和录像；仅当环境、场地和余时均允许才开下一轮。

5. 最后 10 分钟硬截止。CENTER 停车，保存全部现场结果。把开关恢复为冻结提交值（FINISH_ROBUST=False、清线/换道护栏 True、直推复触和两个内场试验 False、TURN_BIAS_DEG=0.0、TURN_BIAS_DIR="ccw"）。保留两个最终安装推板的实测几何值，把每轮当时的真实旗标、回退、未完成步骤、录像名写入 docs/lab-final-run/run-sheet.csv 或总结。只暂存 config 和现场记录，确认无人改了源代码，再 commit 在 lab-final-run。原始日志和录像放在导出目录，避免把视频塞进 Git。

将 run-sheet 与总结复制到已建好的 lab-final-export，确认 logs、video 都有清单。先核对分支名与最终 commit，再从仓库根目录执行：
cmd.exe /d /c 'git bundle create lab-final-export\lab-final-run.bundle refs/heads/lab-final-run'
cmd.exe /d /c 'git bundle verify lab-final-export\lab-final-run.bundle'
cmd.exe /d /c 'git bundle list-heads lab-final-export\lab-final-run.bundle refs/heads/lab-final-run'
list-heads 必须列出 refs/heads/lab-final-run，且哈希等于 git rev-parse refs/heads/lab-final-run。只有 HEAD、漏分支、或 verify 失败，都重新生成并核对，不先打包错误 bundle。

在 PowerShell 打包，列出最终 ZIP 内容并计算 SHA256：
Compress-Archive -Path .\lab-final-export\* -DestinationPath .\lab-final-run.zip
cmd.exe /d /c 'tar.exe -tf lab-final-run.zip'
cmd.exe /d /c 'certutil -hashfile lab-final-run.zip SHA256'

交付 ZIP、清单、SHA256、bundle 分支及哈希。若导出失败，保留原目录、提交和视频，记录失败项后用剩余时间补导，禁止删除现场原件或声称完成。
```

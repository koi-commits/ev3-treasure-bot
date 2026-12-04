# 下次上机验收清单

按 [老师测试配置](teacher-test-config.md) 准备本地部署，记录 commit、轮胎直径、推板前缘和就位轮心实测位置。每次移动前由看护者确认场地和急停可用。保留最后 **10 分钟**，开始新一轮前先看时间。

| 顺序 | 操作与通过标准 | 失败时回退 |
|---|---|---|
| 1．满电 | 电池充满，开机测电压并记录。开场至少 **8000 mV**，沿用上次暂停整场的现场门槛。S1 触碰松开，S3/S4 读数正常，左 C 右 B，按 RIGHT 前无电机运动。 | 充电或换已充满电池。诊断端口、方向或色感，复测后再解锁移动。任何 ARM REFUSED 都先查日志。 |
| 2．新推板 touch a–e | 用 `pbrun.cmd src\probe_touch.py`。先将 `SECTIONS="ab"`，a 验证开关按下、松开各有对应读数，b 验证居中及左右 **±20 mm** 都触发。清空直线和转向空间，改 `"cde"`。c 直推 1 m 完成且无 RELEASE，d +90° 完成、开关保持按下且目视轮胎未滑出，e 30° 斜撞在 250 mm 检查行程内触发，从左右方向各验证一次。另确认侧臂触发之后轮胎能进兜。 | CENTER 停车。调挡板/侧挡/兜深，只重测相应段，改动后重新从 b 开始。任何 c/d 的 SKIPPED 都算未完成。几何变化后重测并更新 `PLOW_FRONT_MM`/`OBJ_LEAD_MM`；a–e 未通过则停在台架验收。 |
| 3．红纸白字边缘 | 将真实红纸放在比赛白带上，标出白字边缘固定取样点，选择白色约占光斑四分之一的混色位置。左右光斑各做 `FINISH_ROBUST` 关/开各 20 次，并在红底、完整白带及深色地板复查。通过条件是开时边缘各侧 ≥18/20 判为 finish、红底各侧至少 19/20，白带 20/20 为边界，白带及地板 0 次误报 finish，边界布尔值和关时一致。候选整场按配置恢复为关。 | 停止移动，固定同一高度、现场光线和取点重测。先恢复关；纯红、白带或地板也失败时重标双侧，尚未通过则停在静态检查。 |
| 4．看护定位和换道 | 两道护栏及红纸滑移护栏开，先移走轮胎，监护下运行网格定位及换道。先用常规起点建立 W1–W4 并核对边所在方位，再用一侧容易连续见白、横移会提前遇带的起点，观察相应护栏停车或正常清线。核对实际双轮始终留在白带外缘以内；有故障时应显式刹车或中止，无继续盲退。 | CENTER 停车，保存视频与日志。复核端口、轮距、场地图和红纸摆放。修正后重做本步骤，先不放轮胎，也不关闭护栏绕过反例。 |
| 5．capture ×1 | 按老师配置，只临时将 `MISSION_MODE="capture"`。从合法起始格放轮胎，运行一次。看到 CAPTURED 后实际轮胎在兜内、开关保持压住、车已停车。轮胎和双轮均在白带外缘内。 | 停车并检查接触点、推板就位距离和侧臂。假捕获或碰歪重复 touch b/e；推行松开重复 c/d。未复验通过不进入 full。 |
| 6．full ×2 | 将模式恢复 `"full"`，核对两道护栏仍开、实验开关仍关。两轮各使用一个合法起点，可分别放中间和靠边。每轮须安全停车，轮胎及双轮均未越界，且用目视确认轮心在红纸的场内部分。记录屏幕结果与实际落点。 | 立即停止本轮并记录相位、起点、白线和红纸位置。仅在查明可复现原因且还剩足够时间时重新排完整两轮。否则保留人工监护下已通过的 capture 展示。 |
| 7．留 10 分钟 | CENTER 停车，取出轮胎，确认驱动停止。归档日志、视频、起始摆位、标定版本、旗标、推板几何、电量和通过项。 | 有缺失就标为待复测，保存最后一份通过的本地配置和 commit。收尾时段不追加未开始的整场。 |

### 静态 RGB 读数

静态对照直接调用与 mission 相同的 `Sensing`。旧标定脚本的 LIVE 盒分类不会体现 `FINISH_ROBUST`。可临时在 `src/` 创建下列探针，用 `pbrun.cmd src\probe_finish_static.py` 在每个固定位置执行。分别把左、右光斑放上标记点。探针只采样传感器。

```python
import config
from hardware import color, color_right
from pybricks.tools import run_task, wait
from sensing import Sensing

async def main():
    for robust in (False, True):
        config.FINISH_ROBUST = robust
        sense = Sensing(color, "rgb", color_right)
        for i in range(20):
            left = await sense.read()
            for side, spot in (("L", left), ("R", left.right)):
                print(robust, i, side, spot.rgb, spot.bright, spot.label, spot.white)
            await wait(50)

run_task(main())
```

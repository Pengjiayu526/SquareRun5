# SquareRun3 最简单直角转弯方案（推荐）

> 目标：不要追求最快，只追求稳定、容易实现、容易调试。

## 一、设计思想

放弃复杂预测、边缘PID、轨迹历史等算法。

采用最简单四状态：

FOLLOW
↓
WHITE_DETECT
↓
FIXED_TURN
↓
FOLLOW

---

## 二、FOLLOW

正常执行 PID_Update()。

---

## 三、WHITE_DETECT

连续3帧全白。

记录最后一次 RawPosition。

LastPosition<0 左转。

LastPosition>0 右转。

进入 FIXED_TURN。

---

## 四、FIXED_TURN

关闭PID。

两轮都前进，不原地旋转。

左转：
Left=10
Right=35

右转：
Left=35
Right=10

每5ms读取灰度。

---

## 五、重新找到黑线

左转：

检测 CH3~CH6。

右转：

检测 CH5~CH8。

连续检测到黑线2帧：

PID_Reset();

恢复 FOLLOW。

---

## 六、推荐参数

FOLLOW_SPEED=35

TURN_INNER=10

TURN_OUTER=35

WHITE_FRAME=3

CAPTURE_FRAME=2

---

## 七、优点

- 代码量最少
- 调试简单
- 不依赖陀螺仪
- 不计算角度
- 不需要预测算法
- 转弯慢但稳定
- 找到黑线立即恢复循迹

## 八、Claude要求

仅新增 corner.c 状态机。

不要修改 PID 核心算法。

TURN 状态直接调用 Motor_SetSpeed()。

检测到黑线立即 PID_Reset() 后恢复 FOLLOW。

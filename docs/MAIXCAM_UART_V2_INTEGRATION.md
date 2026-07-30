# MaixCAM UART v2 接入说明

本分支按视觉仓库的 UART v2 接口接入 MSPM0。协议帧定义以
`keil/USER/Module/Board_Driver/nudec_uart_protocol.[ch]` 为准。

## 已接入

- 115200、8N1、固定 14 字节、小端、CRC16-CCITT-FALSE。
- 观测、命令、ACK 三类帧及噪声/坏帧恢复。
- START、STOP、PING 共用非零 16 位 request ID。
- 同一命令最多发送三次，间隔 20 ms；重发保持 request ID 不变。
- ACK 必须同时匹配 command、task、request ID。
- 每秒 PING；最近 2 秒内收到精确 OK ACK 才满足启动条件。
- READY 使用 MSPM0 本地接收时间判断 200 ms 新鲜度，只对新的
  observation sequence 计数。
- T2 不检查钢珠；T3/T4/T5 要求连续三帧球有效且位于中心 ±5 mm；
  T6 要求连续三帧有效且位于当前标定的安全范围。
- KEY4 仅在 READY 时启动；同一按键事件内开始本地计时、启动路线并
  立即发送 START，不等待 ACK。
- 启动后 UART、钢珠、Pi 或命令故障只锁存报警，不会使车辆自动停车。
- T3 以 MSPM0 本地 5 秒计时为准；收到 TASK_DONE 提前完成，否则超时
  发送 STOP。其他题由车辆路线调用 `Competition_NotifyRouteDone()`。
- STOP 即使在 START 未确认时也会发送。
- 视觉外环只对新的有效 sequence 更新；失球 100 ms 内保持上次输出，
  之后平滑回中；恢复时需要连续三帧可信位置。
- LCD 以 100 ms 周期显示题号、READY/运行状态、原因码、故障位、球位置、
  控制误差、UART 状态和 MSPM0 本地计时，不在 10 ms 周期刷整屏。

## 硬件

- MaixCAM A19 `UART1_TX` 接 MSPM0 PA22 `UART2_RX`。
- MaixCAM A18 `UART1_RX` 接 MSPM0 PA21 `UART2_TX`。
- 两端共地，3.3 V TTL，禁止接 5 V 电平。

实际接线如需更换 MSPM0 引脚，修改 `Uart_CAM.h` 后必须同时核对 IOMUX
和中断号；不要占用 UART0 调试口、UART1 JY62 或 UART3 电机口。

## 车辆队仍需完成

这次改动不猜测机械参数，也不重写既有路线：

1. `move.c` 的 `balance_profiles` 和 `t3_hold_profile` 当前保持零增益，
   仅维持原有中性角。支架完成后按 T3 MOVE/HOLD、T4、T5、T6 真机调参。
2. T2、T5、T6 路线完成时调用 `Competition_NotifyRouteDone()`；T4 当前
   沿用工程里 `Distance > 150` 的既有完成点，T3 不由路线伪造完成。
3. 当前 TI 本地 READY 只确认摆杆命令队列已创建。若增加步进零点、电池、
   循迹传感器等检查，把汇总结果传给 `Competition_Process()` 和
   `Competition_TryStart()`，不要加入 UART 协议。
4. KEY4 运行中再次按下被定义为本地紧急停止。若车辆已有独立急停键，
   可将 `Competition_EmergencyStop()` 迁移到该键，但不得让远端链路故障
   触发急停。

## 上板验收

Keil 成功编译和烧录后，至少逐项验证：

1. 无 PING ACK、旧观测、任务不一致、Pi 未 ARM 或球不满足条件时，
   KEY4 无效且本地计时为零。
2. READY 后按 KEY4，车辆动作、计时和 START 首帧在同一按键事件发生。
3. 拔掉 MaixCAM TX、拔掉 Pi 网络、让钢珠短时丢失，车辆均继续运行；
   LCD 只显示对应故障。
4. START ACK 丢失时仍跑完，结束后仍发 STOP。
5. T3 的 TASK_DONE 与本地 5 秒超时分别验证，不能伪造 TASK_DONE。
6. T4/T5/T6 各自由本地路线完成后 STOP；Pi 完成封装前不进入下一轮。
7. 用逻辑分析仪确认 PING/START/STOP 的三次重发 request ID 相同、间隔
   约 20 ms，并确认没有 10 ms PING 洪泛。

# BMI088 自然温变与无刷电机标定

## 1. 标定对象

本流程把参数分成两组，禁止混用数据：

- 静止温度段：估计 `gyro_bias(T)` 的三轴温漂斜率。
- 电机稳速段：扣除温度 bias 后估计三轴 gyro scale。
- 留出多圈段：不参与拟合，只评价候选参数的累计角误差。

没有环境箱不影响温度自变量。回归使用 BMI088 通道 9 的芯片温度，不使用估算的室温。环境温度只需帮助获得足够覆盖。

## 2. 机械与安全条件

- BMI088 必须刚性固定，待标定轴尽量与电机转轴同轴；柔性连接、偏心和结构共振会形成不可辨识误差。
- 电机转速真值必须来自编码器、驱动器闭环反馈或可靠转速计，不能用 PWM 占空比代替。
- 设置机械防护、限速和急停。先低速确认旋转正方向与 BMI088 轴符号一致。
- X/Y 比例因子需要把对应传感器轴重新对准电机轴。只具备 yaw 转台时只标定 Z，X/Y 保持 `1.0f`。

## 3. 自然温变静止数据

1. 冷机上电后固定不动，等待姿态开始上报，再记录至少 30 s 静止段。
2. 可利用电路自热、外壳保温或电机运行后的热量改变温度，但记录静止段时电机必须停稳且无明显振动。
3. 在低、中、高三个温区各保留至少 30 s 静止数据。温区设定不需要准确，最终以 BMI088 实测温度为准。
4. 总温度跨度 `<3 degC` 时工具禁用离线 slope；`3..5 degC` 为中等置信度，`>=5 degC` 为高置信度。
5. 每次静止段开始前丢弃停机后的前 5~10 s，避免余振和温度瞬态污染窗口。

工具把静止数据分成 0.5 s 均值窗口，检查加速度模长和角速度，再以鲁棒线性回归拟合：

`bias(T) = bias_at_reference + slope * (T - reference_temperature)`

固件不会固化离线 bias 截距。每次上电仍用 5 s 静止样本建立当前温度 bias 锚点，仅固化 slope 和有效温区。

## 4. 无刷电机角速度数据

每个可标定轴建议使用 `30, 90, 180, 360 deg/s` 中至少三个速度绝对值，并各做正反向：

1. 每段包含加速、稳速、减速，但 JSON 中只标注中间连续 8~15 s 稳速区。
2. 同一速度的正反向数据必须在接近温度下采集，降低温漂拟合误差对 scale 的影响。
3. 工具至少要求每轴四段数据、正反方向齐全、两个不同速度绝对值；不满足时该轴输出 `1.0f`。
4. 拟合关系为 `reference_rate = scale * (measured_rate - predicted_bias)`。
5. 若不同速度得到的残差随速度明显弯曲，不要改成高阶补偿；先检查电机速度真值、安装同轴度、振动和 BMI088 量程。

## 5. 多圈留出验收

- Z/yaw 建议另采 `+10`、`-10` 圈，并至少使用一个未参与 scale 拟合的速度。
- `validation_segments` 只做报告，不进入温漂或 scale 拟合。
- yaw 为 `[-180,180]` 包角，工具会逐帧 unwrap。20 Hz 上报在 BMI088 当前 `+/-2000 deg/s` 量程内每帧变化小于 180 deg，可无歧义解包。
- X/Y 多圈欧拉角存在表示奇异性，当前工具不使用 roll/pitch 做多圈真值；X/Y 以正反稳速残差验收。

## 6. 文件和命令

历史实测数据与报告位于 `references/bmi088_calibration/`。VOFA CSV 使用 10 通道，允许最前面额外带一列数值时间戳。复制并修改：

`tools/attitude_calibration_plan.example.json`

所有 `start_s/end_s` 均相对 CSV 第一条有效数据，采用 `[start_s,end_s)`。运行：

```powershell
python tools/calibrate_attitude.py `
  --csv references/bmi088_calibration/capture.csv `
  --plan attitude_calibration_plan.json `
  --output references/bmi088_calibration/calibration_report_new.json
```

把报告 `config_macros` 中通过置信度门槛的候选值人工写入 `Config/config_params.h`，重新构建并用全新的多圈数据复验。不要使用参与拟合的数据声明最终精度。

## 7. 固件接管规则

- `ATTITUDE_TEMP_PRIOR_ENABLED=0U` 时行为与原算法一致。
- 启用先验后，上电 5 s bias 作为当前温度锚点，离线 slope 立即生效并限制在离线标定温区附近。
- 本次运行的在线静止数据达到 5 degC、20 个窗口和方差门槛后，在线模型替换离线先验。
- `ATTITUDE_GYRO_SCALE_X/Y/Z` 只乘在温度 bias 扣除后的角速度上，不改变 bias 学习的数据域。

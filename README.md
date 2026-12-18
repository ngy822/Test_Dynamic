# Test_Dynamic ｜K 点悬挂砝码静态辨识

## Watch 快速读数

只在 MAIN.Dyn.Code=0 且 Valid=TRUE 时读 PayloadMass_kg。ResultantForce_N = 9.81 × |PayloadMass_kg|，只适用于静止竖直悬挂。无效时两项清零。Valid 只表示采样与计算通过。负值和卸载残差应保留用于分析。

**装载中需要移动 AC、AF、BD 时**，建议先在计划称重姿态空载采基准，锁定后将 Phase 置 0，保持采集开关 Dyn.Enable=TRUE 和 Python 运行。完成装载、回到称重位置并完全停稳后设 Phase=2。Phase=0 仅暂停采集。运动期间不估计质量，程序不自动移动机器人。

|EstimateMode|PayloadMass_kg 的来源|适用条件|
|---|---|---|
|1|Mass_Corrected，扣除同姿态空载残差|PoseMatched，未启用静态权重|
|2|Mass_Static，使用两次 5 kg 实验得到的轴权重|PoseMatched 且 StaticActive|
|3|Mass_PINN，仅用当前姿态的重力残差与 K 点雅可比估算|CrossPose，AC、AF、BD 至少一轴超过同姿态容差，Yaw 仍匹配|

ShiftAC_deg、ShiftAF_deg、ShiftBD_mm 为当前姿态减空载姿态。容差依次为 0.05°、0.05°、0.20 mm，Yaw 容差为 0.05°。方式 3 下 Mass_Diff、Mass_Corrected、Mass_Static、Delta 三项和相应差分、补偿误差均为无效占位零。回到原姿态后自动恢复方式 1 或 2。

**70 kg 尚未标定。** KnownMass=70 用于计算误差和范围提示，不影响质量估计。未启用静态权重、已知质量超过 5 kg 或估计绝对值超过 5 kg 时，结果有效期间 OutsideCalibration=TRUE。结合 AxisSpread_kg、AxisWarning 和卸载回零判断重复性。装载前需由现场负责人确认含工装在内的承载和运动条件。读数不能用于超载保护或载荷许可。

**PLC 和 Python 要成套更新。** 协议 26121603 的采集帧为 5010 个 LREAL，Reply 为 46 个 LREAL。旧协议 26121602、26121601 和 26121301 的 --replay 按原协议复核原显示。两组 5 kg 记录见 [标定与交叉检验](analysis_20261216/report.md)。

## 2026-12-16 静态标定

|MAIN.Dyn 下的变量|解释|
|---|---|
|Mass_AC、Mass_AF、Mass_BD|逐轴用当前重力残差（同姿态时再扣空载残差），除以该轴每 kg 理论增量。AxisMask 按位 1、2、4 分别表示可用，7 表示三轴均可用。缺失轴的 0 是占位值|
|DeltaAC、DeltaAF、DeltaBD|相对原基准的实测增量，单位 N·m、N·m、N|
|WeightAC、WeightAF、WeightBD|当前主显示采用的质量权重，合计为 1|
|Mass_AF_BD、Mass_Static|AF 和 BD 单轴质量的均值，以及静态标定候选值。后者在三轴可用时计算，只有 StaticActive 为真才用于主显示|
|Error_Payload_kg|加载时读数减 KnownMass，需 ErrorValid=TRUE。卸载阶段显示相对 0 kg 的有符号回零误差|
|AxisSpread_kg、AxisWarning|可用单轴最大值减最小值。初始提示阈值 1 kg，超过阈值或有不可用轴时提示。不要把分歧大的读数用作精确称重|
|ReferenceShift|基准锁定后在 Phase=1 检测到某个可用轴相对锁定值的等效变化超过 1 kg 时锁存。确认无额外负载后用 Phase=0 再回 1 重采。后续不自动更新基准|

静态权重为 AC 8.965%、AF 42.054%、BD 48.981%。两组均为 5 kg，当前仅限研究。静态权重只在 AC 编码器 45.944° 到 73.625°、AF −2.457°、BD 317.526 mm、Yaw 1.733° 附近，几何为 200、130、11.4、−1 且三轴灵敏度合格时启用。位置边界按 settings.json 中的基准姿态容差放宽，各轴灵敏度下限取 1 N·m/kg、0.15 N·m/kg、1 N/kg。区间内部尚未独立验证。改变偏置或超出范围后按姿态选方式 1 或 3，StaticActive 为假。超出标定范围不要直接套用静态权重。

**修改偏置**　先置 Phase=0，在 Watch 正常写入 MAIN.Dyn.K_Offset_mm（默认 200.0，单位 mm，非负）。该值沿 E→J 的右法线，EJ 竖直向上时指向右侧。改动会自动清除原基准，先用 Phase=1 重采基准再用 Phase=2 测量。Watch 写值不保证重新初始化后保留。要永久更改默认值，修改 Untitled1/POUs/FB_KStatic.TcPOU 中 K_Offset_mm 的初值并重新编译。K_Along_mm 自动取 EJ 的一半，不能用它改垂距。

本工程基于 LNG1206/LNG1206_1/LNG0312。原 MAIN 末尾调用被动采集块 MAIN.Dyn，未改动轴控制、抱闸、急停、点动和导纳逻辑。**原控制程序仍能驱动机器人**。测试块和 Python 均不发送运动、使能、抱闸或力控指令。质量估计仅供实验观察。

## 运行前核对

- 使用 Test_Dynamic.sln。原控制器目标为 5.135.119.211.1.1，PLC 端口 851，与原工程占用同一个运行时。不能作为同一端口的第二个独立任务直接并行运行。由现场负责人确认目标、当前可恢复版本、I/O 与安全条件后再按现场流程部署。
- 继承的原版中 AC、AF 抱闸分别受各自状态控制。原 tsproj 还保留一条 MAIN.bOutput_axis4jogbw → Channel 4^Output 的 ANotFound 映射。不要据此猜测端子或改线。先核对与已验证的实机版本是否一致。
- 核对基准末端组件、原有负载和训练时相同。无新增砝码、无外界接触。严格按现场机器人防护、能量隔离和吊载规程进行装卸，不在使能中的机器人工作区手工加卸砝码，不靠本程序的 Valid 或 Phase 判断人身安全。挂钩、绳索相对基准新增的质量也应计入评价。K 点竖直自由悬挂，等待摆动完全停止，避免绳索接触支架。Phase=0 仅暂停记录，不能停止设备或隔离能量。
- 源项目任务周期为 2 ms。不要沿用训练采集工程的 1 ms 设置。确认现场 ActTorque 为额定力矩百分数，三轴符号与训练一致。检查 PLC 任务超时及周期抖动。编译通过不代表现场控制和负载精度已经验证。
- 本机使用 F:\conda_envs\Python310\python.exe、PyTorch、NumPy 和 TwinCAT 自带的 TcAdsDll.dll。无需 pyads。先运行不连接现场的自检。

~~~powershell
Set-Location 'G:\Project_File\LNG\model\Test_Dynamic'
& 'F:\conda_envs\Python310\python.exe' -B .\Dynamics\check_static.py
~~~

## 采集一组实验

1. 将机器人按现场已验证流程置于固定姿态，保持原工程手动模式，四轴状态正常、无点动、未进入外部设定值与力控模式。程序不会替你改变任何控制状态。确认 TwinCAT 工程已是本版本，ADS 路由已配置。先让 MAIN.Dyn.Enable=FALSE、Phase=0。
2. 在以上目录启动 Python，核对 Net ID 后使用下方命令。每次启动产生一个 recordings 子目录，控制台显示路径。只允许一个 Python 实例连接此采集块。看到 Waiting 后再采基准。

~~~powershell
& 'F:\conda_envs\Python310\python.exe' -B .\Dynamics\run.py --online 5.135.119.211.1.1
~~~

3. 在 Watch 中添加 MAIN.Dyn 并展开，以下名称均在 MAIN.Dyn 下。使用正常写值，勿强制值。核对 K_Offset_mm 后，常规实验只操作 Enable、Phase、KnownMass。

|步骤|Enable|Phase|KnownMass / kg|观察|
|---|---|---|---|---|
|无新增负载，记录基准|TRUE|1|0|约 3 秒后 Code=15 且 BaselineOK=TRUE，首个稳定窗口锁定|
|准备装载和调整姿态|TRUE|0|如 70|按现场规程完成装载和三轴调整。优先回到空载姿态，Yaw 保持匹配|
|测量砝码|TRUE|2|如 70|完全停稳后重新积累 3 秒，等 Code=0、Valid=TRUE。核对 EstimateMode，建议保留至少 10 个有效窗口|
|准备卸载|TRUE|0|0|按现场流程卸载，恢复原姿态|
|回零检验|TRUE|3|0|Code=0，检查差分与补偿结果是否回到 0 附近|
|结束|FALSE|0|0|基准清除，控制台 Ctrl+C 结束记录|

正常点动不会清除已锁定的基准。Phase=2 或 3 期间若发生点动，旧窗口作废，停稳后自动重采。装卸前先切换 Phase=0，可在 PLC 与 Python 持续运行时跨越驱动断使能。保持 Dyn.Enable 仅指采集开关，与驱动使能无关。暂停期间、失去就绪时不记录样本。

PLC 或 Python 重启、Dyn.Enable=FALSE、几何改变、非暂停阶段失去就绪或采样周期异常时，需在无新增负载时重新采基准。重新进入 Phase=1 会重新锁定空载基准，严禁带载置 1。卸载回零应尽量回到空载姿态，并单独记录回差。

## 看哪些数值

- **Mass_PINN** 是直接用训练模型预测的增量质量，检验静态重力预测。**Mass_Diff** 用同姿态下实测驱动力之差。**Mass_Corrected** 扣除基准时 PINN 的残差。严格同姿态下后两项数学上相同，不能用它们代替模型本身的精度。
- Error_PINN、Error_Diff、Error_Corrected 为估计减已知质量，单位 kg。只有 ErrorValid 为真才读误差。KnownMass 只用于评分。负的估计值不会被裁掉。ActualAC/AF/BD、GravityAC/AF/BD、ResidualAC/AF/BD 分别为实际值、模型重力、两者差值，单位 N·m、N·m、N。H_AC/AF/BD 为每 kg 增量。FitResidual 是参与轴补偿后残差中未被估计负载解释的加权范数，不能解释为置信度。
- **只在 Valid=TRUE 时读质量**。每秒返回一次，使用最近 3 秒、1500 个同步点。相邻结果重叠，不能当作独立样本。暂停、离线或失效时显示区可能保留旧数值，Online 仅表示近期有本次采集的回写。切换阶段后重新等待。结果约有一秒刷新间隔，失联超过 2.2 s 后失效。

|Code|含义及处理|
|---|---|
|0|结果有效，仍需人工确认砝码静止和接触条件|
|1 / 2 / 3|暂停或未启用 / 原控制状态或几何未就绪 / 阶段号错误|
|4 / 5|尚无首个回复 / 回写超时。检查 Python、ADS、Published、idx 以及 PLC 任务周期|
|10 / 11|数据非有限或时间戳异常 / 等待连续三帧|
|12 / 13|位置跨度过大 / 驱动力漂移，等待稳定并检查原始数据|
|14|竖直载荷灵敏度过低或计算异常|
|15|基准已锁定，先暂停再装载|
|16 / 17|无基准，需空载重采 / Yaw 不匹配或 Phase=1 时偏离已锁定姿态。已装载且基准仍在时检查 Yaw 并使用 Phase=2|
|18|三轴力矩反馈全零，检查实际反馈与映射|
|19|K 点垂距、沿杆距离或方向参数错误。纠正后重新采基准|
|20|点动、运动指令、力控或外部设定值期间暂停测量。退出相关模式、停稳后重新积累窗口|
|21|原控制程序的雅可比无效，检查姿态及 bValidJ，不使用旧结果|

## 离线复算

选择一次完整记录目录。停止写入后执行，不需要 PLC 或 ADS 连接。

~~~powershell
$session = Get-ChildItem .\recordings -Directory | Sort-Object Name -Descending | Select-Object -First 1
& 'F:\conda_envs\Python310\python.exe' -B .\Dynamics\run.py --replay $session.FullName
~~~

- raw.csv 保存每个 2 ms 采样点的编码器、力矩百分数、J21、J22、PLC 时间戳和阶段。online.csv 保存每帧在线计算值，包括未通过筛选的状态。session.json 保存参数、目标和模型哈希。
- replay_*.csv 从 raw.csv 逐帧重算并与 online.csv 比较。summary_*.csv 按测次和算法统计有效窗口数、质量中位数、标准差、偏差和 MAE。卸载阶段以 0 kg 评分。已知质量未填时不计算加载误差。多次重放不覆盖原记录。
- 发生 ADS 错误时该次程序退出，先检查目标和路由再重新启动、重新采基准。不要将未完整写入的一秒帧作为有效数据。

### 移动后恢复估算的历史回放

[逐帧对照](pose_replay_152136.csv) 使用 20261216_152136_484783 的原始数据，保留原会话边界，按新协议重新计算。第 119–138 帧与第 144–160 帧由 Code=17 转为方式 3，中位数分别为 74.94 kg 和 8.83 kg。两段均标记 70 kg，三轴读数有明显分歧，尚未核实每段实际悬挂状态。该记录中主要是 AC 变化，三轴同时改变由合成测试覆盖。旧记录中已经丢失的基准不能从暂停期间恢复。

## 几何与模型

静止时使用基础 PINN 的 G(q)，因为模型在速度和加速度为零时惯性、科氏力和 Stribeck 摩擦项全为零。实机静摩擦仍可能很大。此实验不能验证惯性矩阵或运动中的摩擦精度。未采用包含当前驱动力输入的 TCN。

三轴顺序为 AC、AF、BD。q 为 (111.5−AC)°、(−1−AF)° 转弧度和 (1010+BD)/1000 m。三轴 ActTorque 百分数分别乘 −92、−19.12、2.39×2π/(0.0025×100)。效率沿用训练约定 1。

机构尺寸来自原工程 MAIN 与 FB_Calc_CEHI_Geo。AC=1000、CD=1000、CE=1400、DQ=105、BD 零位销距=1010、A=(0,225)、B=(200,0)，单位 mm。EJ 对应 PLC 的 EI，与 CH 平行等长。用户确认 EJ=260 mm，K 的垂足在 EJ 中点，沿杆 a=130 mm，垂距 d=200 mm。B 点横坐标与 K 点垂距相互独立。

双平行四边形使 EJ 方向只随 AF 变化，K 对 AC、BD 的高度偏导仍为 E 的 J21、J22。PLC 原参数给出 θ=11.4°+q_AF（统一角度单位），即 AF 编码器为 −1° 时 EJ 与 +X 夹角 11.4°。沿 E→J 的单位向量为 (cosθ,sinθ)，右法线为 (sinθ,−cosθ)。用米及弧度计算 zK=zE+a sinθ−d cosθ，因此 ∂zK/∂qAF=a cosθ+d sinθ。当前三轴融合 UsesAF=TRUE。EJ 竖直向上时 H_AF=1.962 N·m/kg。首次实测建议在已知姿态核对 EJ 方向及 AF 力矩增量符号。

H = 9.81 × [J21, ∂zK/∂qAF, J22]。原算法用 sum(H·r/σ²)/sum(H²/σ²)，σ 来自动态测试 RMSE。静态法用三个单轴质量与静态权重的点积。采集与诊断阈值见 settings.json。请通过独立砝码实验评估。

通信使用 [Beckhoff ADS 符号句柄](https://infosys.beckhoff.com/content/1031/tc3_ads.net/12209198859.html)，写回仅限 MAIN.Dyn.Reply。现场风险评估可参考 [OSHA 工业机器人技术手册](https://www.osha.gov/otm/section-4-safety-hazards/chapter-4)。

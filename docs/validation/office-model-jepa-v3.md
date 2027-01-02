# R7i 公司环境模型与离线验证

2027-01-02 · Windows / RTX 4060 · 主线隔离实验

**v3 完成已知地图仿真验收，v6 保留为离线候选，建议暂缓合入机载固件。** v6 在公司留出片段上减少了 93 次误报，但该片段没有碰撞正例。四类留出合成障碍的漏报由 122 次增至 425 次，历史银色转椅腿也被判为低风险。没有依据把公司片段的改善解释为实飞避障更安全。

[探索与返航录像](../../records/videos/jepa_office_v3_sim_demo.mp4) · [深度与净空图](../../jepa/office_data/office_depth_preview.jpg) · [俯视图与六个机位](../../jepa/office_data/office_map_preview.jpg) · [逐项 SHA-256](../../jepa/office_data/sha256.txt)

| 验证对象 | 实际结果 | 证据范围 |
|---|---|---|
| v3 当前净空 MAE | 仿真验证 8.17 cm，公司留出 45.07 cm | 同一仿真图的新轨迹、手机单目伪标签 |
| v6 公司留出 | 42.20 cm，风险准确率 89.42% | 104 帧全为负类，不能估计召回率 |
| v6 四类留出 | 37.40 cm，风险准确率 65.13% | 1,600 张合成图，非真实飞行成功率 |
| v6 导出 | 6,828 个输出与按序计算的参考逐位相同 | Windows x64，未运行 ESP32-S3 |
| 探索与返航 | 覆盖 5,464 / 5,464 个可达安全格，碰撞 0 次，返航 4.10 m | 已知栅格和仿真位姿，非纯视觉建图 |
| 离线单测 | 6 项全部通过 | 本机含权重、缓存和录像 |

## 1. 数据边界与时间切分

原片位于 `D:\HONOR Share\Honor Share\VID_20270102_154044.mp4`。实读 184,214,643 字节，1080×1920，3,831 帧，平均 59.321169 fps。按总帧数除平均帧率得到 64.580656 s，以 **51.664524 s** 为界。逐帧读取显示时间并验证严格递增，分段以后才计算运动分数、分窗和构造配对。帧号从 0 开始。

| 数据 | 训练 | 盲测 |
|---|---:|---:|
| 原始帧号 | 0–3061 | 3062–3830 |
| 分界两侧时间 | 最后 51.657767 s | 最早 51.674678 s |
| 实际选中时间 | 0.016678–51.657767 s | 51.775311–64.547156 s |
| 选中时刻 / 裁切数 | 414 / 1,242 | 104 / 104 |
| 相邻选帧最大间隔 | 0.236089 s | 0.235044 s |
| 拉普拉斯方差中位数 | 1138.45 | 1302.83 |
| 风险伪标签正例 | 12 张裁切 | 0 张 |

- 在等比缩小至 432×768 的竖图上，按每段独立起算的 125 ms 窗选帧。标准裁切上求灰度拉普拉斯方差 V，96×72 灰度图上计算相邻帧平均绝对差 D。每窗取 `log(1+V) + 0.32 log(1+min(D,12))` 最高者，分界时清空前帧。运动奖励封顶，模糊窗口也留最清晰的一帧。全程各时间窗均有覆盖，未测量相机绝对朝向，无法保证每个物理角度都可辨识。
- 三个 4∶3 居中视窗采用宽×高和中心行 `432×324 @446`、`384×288 @477`、`320×240 @502`。缩放为 192×144 RGB，保留相同视域的深度。盲测每个时刻只计标准窗一次，不做镜像扩充。偏下裁切可增加地面与桌脚比例，仍保留手机拍摄高度、焦距和俯仰偏差。
- 二进制帧缓存分开保存。色板、尺度估计、阈值、训练及选模均未使用盲测图。仅读取训练段拼图设计场景。v6 冻结于 15:53:02，v3 冻结于 15:54:49，盲测教师结果与标签分别于 15:55:17、15:55:18 落盘。冻结后才运行评估，没有按盲测结果调参。训练与盲测的 RGB 裁切逐张散列，完全相同的图像数为 0。同一办公室相邻时段仍可能出现相似内容。
- [抽帧清单](../../jepa/office_data/split.json)及 `{train,blind}_frames.npz` 记录源帧号、时间、清晰度、帧差和竖图。`{train,blind}.npz` 的字段为 `rgb, depth_mm, clear, risk, time, frame, scale`。深度仅为抽中帧生成，原片未拷入仓库。

## 2. 从单目深度到三扇区净空

本机 Hugging Face 与 Torch 缓存中未发现可用深度权重。已取回官方普通相对深度版和[室内米制 Depth Anything V2 Small](https://huggingface.co/depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf)，**实际采用后者**，权重文件 99,173,660 字节。未使用光流替代深度。原 Python 的 transformers 缺依赖，补在 `jepa/office_data/vendor/`，未更改全局包。推理强制离线，只读本地 safetensors，未上传实拍素材。

1. 取竖图第 248–679 行的 432×432 联合视窗，按模型配置缩放至 518×518，归一化并在 CUDA 上推理。原图和水平翻转图反向对齐取平均，输出裁切前深度并保存两份毫米量化预测。毫米为存储单位，无法据此推断精度。
2. 采用训练段的六个物宽先验。假设缩小图等效焦距 440 px，用 `440 × 假定实宽 / 像素宽` 估算轴向距离，除以锚点附近教师深度，取中位比 **0.795749** 做全局乘数。训练时窗序号 0、57、185、313、370、342 分别选易拉罐、椅背、垃圾桶、圆桌、椅背、净化器。估计宽度依次为 6.6、46、24、80、46、33 cm，对应 39、140、71、146、101、175 px。尺寸及焦距均属假设，六个比值横跨 0.511–0.874。见 [标尺记录](../../jepa/office_data/calibration.json)。
3. 根据平滑深度及梯度估算局部法向，抑制第 54 行以下朝上分量超过 0.74 的疑似地面并闭运算。第 31–116 行内取每列有效点的约第 20 百分位，有效点少于 8 时取该列第 31–54 行中位数。均分为三组 64 列，取组内第 15 百分位，除以 2 m 后截断至 0..1。风险判定沿用 v5 的米制条件，中间小于 0.42 m 或任一扇区小于 0.30 m。
4. 翻转前后净空差的中位数 / P90 / P95 为训练 1.40 / 9.11 / 14.12 cm、盲测 3.82 / 12.62 / 15.95 cm。把留出净空统一乘以 0.8、1.0、1.2，仅作事后敏感性分析，风险帧分别为 3、0、0 张。正式结果始终采用 1.0。该差值衡量模型稳定性，不能给出真实测距误差上界。透明箱、玻璃、反射、细杆和被裁掉的地面接触点可能造成系统性偏差，没有带测距真值的同步数据。

![训练段深度与净空抽查](../../jepa/office_data/office_depth_preview.jpg)

## 3. OfficeCompanySim 的几何与取色

`jepa/office_sim.py` 继承 `IndoorDroneSim`。保留 `reset()`、`render(add_noise=True)`、`step(df,dr,dyaw)`、`get_clearances()` 和原地图、位姿属性。普通重置随机选择安全起点，`reset(home=True)` 固定到 (1.55, 4.05) m，航向为 0。每步先在机体系平移，再偏航，返回 RGB float32、碰撞标志及归一化净空。

训练段约 2–18 s 可见工程工作台、蓝色料盒、纸箱和透明箱，23–25 s 可见木门、玻璃百叶，26–32 s 和 44–51 s 可见工位、绿植、转椅和挡板，34–41 s 可见黄椅洽谈区及墙边包裹。将功能区围绕主通道排列，**12×8 m、邻接关系、家具尺寸与机位均为建模假设**。没有做测绘级位姿重建。

| 训练段取样区域 | RGB 中位数 | 训练段取样区域 | RGB 中位数 |
|---|---|---|---|
| 灰地毯 | 164,159,159 | 白墙 | 209,214,217 |
| 黑椅 | 31,33,38 | 金属 | 112,118,118 |
| 纸箱 | 180,134,94 | 玻璃百叶 | 142,146,142 |
| 绿叶 | 29,44,26 | 木门 | 113,77,54 |
| 工位挡板 | 188,90,49 | 木桌 | 226,188,161 |
| 洽谈椅 | 215,148,25 | 地毯 P10 / P90 | 125,125,126 / 188,181,181 |

取样坐标固化在 `REGIONS` 中，可用 `--measure` 复核。视觉采用高 0.32 m、水平视场 72° 的针孔投影，绘制桌腿、挡板、五根椅脚和脚轮、叶片、透明面片、接触阴影与固定地毯纹理。碰撞采用 120×80 个 10 cm 网格，整桌及转椅包络保守占用，18 cm 圆盘每隔至多 3 cm 检查运动路径。平面射线间隔 4 cm，校正投影后按扇区第 15 百分位输出净空。可见的桌下空隙不代表允许飞入。

![公司布局及六个低空机位](../../jepa/office_data/office_map_preview.jpg)

## 4. 路线 A · R7i-JEPA v3

保持 `jepa/model.py` 和 `R7iJEPA(latent_dim=128, action_dim=3)` 不变，从 `r7i_jepa_v2_real.pt` 继续训练。动作按前进米数 / 0.25、右移米数 / 0.25、偏航弧度 / 0.75 归一化。镜像时同步反转侧移、偏航和前后两组左右净空。

| 来源 | 转移数 | 监督方式 |
|---|---:|---|
| 公司仿真训练 | 15,360 | 384 回合 × 40 步，4,349 次碰撞，种子 7001 |
| 相邻真实时刻 | 1,008 | 同尺度双向 LK 光流，仿射 RANSAC 过滤，平移与膨胀估计动作方向 |
| 同图可控视窗 | 3,726 | 每图 3 个动作对，水平偏移 ±11 px，基准宽 152 px，目标宽 128–168 px |
| 公司仿真验证 | 1,280 | 32 回合 × 40 步，295 次碰撞，种子 7002，仅供选模 |

- 光流只取相隔不超过 0.25 s 的同尺度帧。回追误差小于 1.5 px，至少 9 个仿射内点，内点率至少 48%。把向左漂移解释为右偏航，缩放解释为前后运动，侧移设为零。手持转向和横移不可唯一分解，真实段的动作均为代理量。视窗动作按估计前进量修正伪深度。
- 训练共 20,094 条。域增强含曝光、对比度、色偏、方向拖影及 JPEG 质量 20–55。损失为 Smooth L1 与余弦潜变量预测、0.07 倍 VICReg、0.65 倍碰撞 BCE、1.8 倍当前及下一帧净空 Smooth L1。碰撞 BCE 仅监督仿真命中，实拍仅监督潜表示与伪净空。
- RTX 4060，CUDA BF16，种子 70103，批量 192，AdamW 学习率 0.0003 余弦降至 0.00002，EMA 0.992，14 轮。按 `(当前 MAE cm + 下一帧 MAE cm)/200 + BCE + 1 − 余弦相似度` 最小选中第 13 轮，保存到 v3 路径。详见 [每轮记录](../../jepa/office_data/world_metrics.json)。

| 指标 | v2 初始 | v3 选中 |
|---|---:|---:|
| 仿真当前 / 下一帧净空 MAE，cm | 64.63 / 62.46 | 8.17 / 14.60 |
| 仿真预测与目标潜变量余弦相似度 | 0.8902 | 0.9281 |
| 仿真动作碰撞准确率 / 召回率 | 76.56% / 26.78% | 95.70% / 90.51% |
| 手机盲测当前帧净空 MAE，cm | 58.60 | 45.07 |
| 手机盲测左 / 中 / 右 MAE，cm | 55.10 / 64.11 / 56.61 | 54.44 / 39.88 / 40.90 |

仿真验证使用相同布局的新轨迹，指标参与选模。手机盲测在权重冻结后只评当前几何头，实拍缺少精确机体动作与未来碰撞真值。手机误差仍远大于仿真误差。探索器仅调整默认权重寻址，以脚本目录为基准，按 v3 office → v2 real → v1 加载，未启动实机控制入口。

## 5. 路线 B · TinyJEPA-S3 v6

沿用 `TinyJEPAS3V5`，输入 24×18 RGB，两个步幅 2 的 3×3 卷积，通道 3→12→20，沿宽度三区池化，60→36→4，输出三个归一化净空和风险概率。使用 v5 已量化状态初始化。每轮共 37,298 条。

| 来源 | 数量与处理 |
|---|---|
| 训练段公司图 | 1,242 × 10，含原图及 9 份增强。JPEG 质量 12–47，曝光增益 0.84–1.16，通道增益 0.9–1.1，40% 概率使用 5 / 9 / 13 / 17 px 方向模糊 |
| 历史 OV2640 画中画 | 2027-01-01 的 9 段历史录像每隔一帧抽取，1,665 张减去三道题各自及前后 12 帧范围内的 39 张，剩 1,626 × 3 |
| IndoorDroneSim | 12,000 张，5,831 次物体叠加 |
| OfficeCompanySim | 8,000 张，3,974 次物体叠加 |

历史标签继承 v5 地面规则，灰地毯段使用固定距离先验，转椅录像后段采用近距上限。训练物体为收纳箱、转椅脚、纸箱、桌腿、行人、垃圾桶、挡板、盆栽、玻璃、条纹杂物、电源线和抽屉柜。所有来源在线做 50% 概率镜像并交换左右标签，附加 0.91–1.09 亮度增益。训练种子 70102，批量 384，AdamW 学习率 0.0016 余弦降至 0.0001，32 轮，最后 10 轮逐层对称 INT8 量化感知训练。损失为 Smooth L1（β=0.1）加 0.23 倍风险 BCE，训练均值从 0.43812 降至 0.21701。

**计量口径。** 两个模型读取相同输入、相同米制标签。L/C/R 绝对误差在三个输出和所有帧上等权平均，归一化值乘 200 转为 cm。风险头严格大于 0.5 算报警。原 v5 合成脚本把归一化净空当成米使用并再次除以 2。本次对比保留原始 v5 权重，生成统一评测集时先乘 2 恢复米，再与近物距离合并，最后只归一化一次。结果不能和沿用旧单位的历史分数直接拼接。

### 冻结后的实拍与四类零样本对比

| 数据集 | n | v5 MAE cm | v6 MAE cm | v5 准确率 | v6 准确率 | v5 → v6 漏报 |
|---|---:|---:|---:|---:|---:|---:|
| 公司后 20% | 104 | 106.17 | **42.20** | 0.00% | **89.42%** | 无正例 |
| 荧光绿桶 | 400 | 32.46 | 29.84 | 75.50% | 74.50% | 32 → 45 |
| 棋盘格障碍 | 400 | 29.25 | 42.21 | 75.75% | 57.75% | 48 → 147 |
| 紫红背包 | 400 | 29.68 | 33.44 | 77.75% | 70.50% | 33 → 82 |
| 交叉斜杆 | 400 | 27.53 | 44.11 | 86.25% | 57.75% | 9 → 151 |
| 四类合计 | 1,600 | **29.73** | 37.40 | **78.81%** | 65.13% | 122 → 425 |

| 集合与版本 | 真阳 | 假阳 | 真阴 | 假阴 | 风险召回率 | 负类正确率 |
|---|---:|---:|---:|---:|---:|---:|
| 公司 v5 | 0 | 104 | 0 | 0 | 无法估计 | 0.00% |
| 公司 v6 | 0 | 11 | 93 | 0 | 无法估计 | 89.42% |
| 合成留出 v5 | 1,149 | 217 | 112 | 122 | 90.40% | 34.04% |
| 合成留出 v6 | 846 | 133 | 196 | 425 | 66.56% | 59.57% |

公司伪净空最低值为 43.66 cm，104 张全为低风险伪标签。始终判低风险会获得 100% 准确率。四类合成留出由独立种子 810 的室内背景和未进入 v6 训练的四种程序化外观生成，注入距离 0.14–0.48 m，风险正例 1,271 张。始终报警也能得到 79.44% 准确率。绿色与紫红物体以色块近似，细杆以交叉线段近似。零样本仅指这四种合成外观被留出，不能证明历史实拍从未拍到同类物体。分类指标只评价单帧风险，未检验实际避障动作成功率。

### 三道历史实飞回归题

来源为 `records/videos/jepa_onboard_s3_20270101_*.mp4`。表中净空为预测米数，非测量距离。

| 题目 · 录像尾号 / 帧号 | v5 左 / 中 / 右 | v5 风险 | v6 左 / 中 / 右 | v6 风险 | v6 判定 |
|---|---|---:|---|---:|---|
| [透明塑料箱](../../jepa/office_data/tiny_raw_184516.png) · 184516 / 208 | 0.42 / 0.19 / 0.13 | 0.9979 | 0.20 / 0.10 / 0.11 | 0.9845 | 报警 |
| [空旷灰地毯](../../jepa/office_data/tiny_raw_201314.png) · 201314 / 218 | 1.03 / 1.05 / 0.91 | 0.0309 | 1.24 / 0.85 / 0.82 | 0.4269 | 未报警 |
| [银色转椅腿](../../jepa/office_data/tiny_raw_203248.png) · 203248 / 240 | 0.25 / 0.05 / 0.03 | 1.0000 | 1.72 / 1.40 / 1.19 | 0.0466 | **漏判** |

按原题预期，v5 命中 3/3，v6 命中 2/3。历史画中画可见彩色决策线。v5 已使用同源帧，v6 继承其参数，只在本次微调时移除了题帧与邻域，因此三题仅供回归检查。建议保持 v6 与主线隔离，下一轮补充带同步测距的近距椅脚、斜杆、玻璃及连续接近样本，另留独立录像再验收。本轮不根据已揭盲的结果更换权重或阈值。

### 头文件和 MSVC 复核

- 4,860 个参数含 4,788 个 INT8 权重和 72 个 FP32 偏置，另有 4 个 FP32 尺度。静态常量共 **5,092 B**，与 v5 相同。中间两层静态缓冲 7,584 B，需串行调用。激活和累加仍为 FP32。未增加参数，未做目标固件链接，代码段总 Flash、实时延迟与实际栈余量未实测。
- 输出仅位于 `jepa/checkpoints/tiny_jepa_s3_v6_office.h`。接口 `tiny_jepa::infer` 接受 CHW float32 RGB 0..1，返回三向米数及风险概率。MSVC 14.44 x64 用 `cl /nologo /utf-8 /O2 /EHsc` 编译，通过二进制管道一次对照 104 + 1,600 + 3 = 1,707 帧。临时编译目录及 .exe、.obj 已清理。
- **顺序一致的 PyTorch 参考**从检查点整数权重和尺度独立逐项乘加，指数使用相同 UCRT `expf`。6,828 / 6,828 个 FP32 位模式相同，最大绝对误差 0。**原生 PyTorch 模块**使用反量化权重和默认算子，935 / 6,828 位模式相同，最大绝对误差 1.549721×10⁻⁶，小于 10⁻⁴，风险阈值分歧 0。原生模块满足数值容差，并非每一位都相同。
- [冻结记录](../../jepa/office_data/tiny_frozen.json) · [分类和编译对照](../../jepa/office_data/tiny_metrics.json) · [逐帧结果](../../jepa/office_data/tiny_predictions.npz)

## 6. 已知地图约束下的探索与自动返航

[播放 H.264 录像](../../records/videos/jepa_office_v3_sim_demo.mp4) · [决策记录](../../jepa/office_data/demo_decisions.json) · [逐帧轨迹](../../jepa/office_data/demo_trace.npz) · [仿真指标](../../jepa/office_data/demo_metrics.json) · [独立复核](../../jepa/office_data/audit.json)

`office_demo.py` 以种子 70102 加载冻结的 v3，输入带噪 64×64 RGB。按机体半径和格子半对角线膨胀障碍，使用禁止切角的八邻域 BFS 寻找起点连通区域。每次从至多 12 个方位的未覆盖格中提出目标，以未覆盖密度、航向、距离形成几何分数。调用 `imagine_rollout` 对实际候选控制量前瞻 4 步，按 `几何分数 + 0.8 × 最小归一化前方净空 − 1.5 × 最大碰撞概率` 排序。73 次选路中，神经网络在 9 次改变了仅按几何评分时的首选目标和控制序列。

在位姿处统计 72°、2 m 内且视线未被占用格阻断的空格中心，沿视线每隔至多 2 cm 采样。可达覆盖率以起点连通安全格为分母，不要求机身逐格经过。返航按 BFS 最少边数路径跟踪，航程取逐帧位移之和。

| 轨迹复核 | 数值 |
|---|---:|
| 可达安全格可见覆盖 | 5,464 / 5,464，100% |
| 所有空格可见覆盖 | 7,400 / 7,635，96.92% |
| 探索 / 返航 / 总里程 | 87.9715 / 4.1042 / 92.0756 m |
| 返航起始状态序号 / BFS 边数 | 2,138 / 34 |
| 实际 step 次数 / 碰撞 | 2,223 / 0 |
| 返回原点位置误差 | 1.10×10⁻¹³ m，数值舍入量级 |
| 最小采样中心到障碍距离 / 连续机身余量保守下界 | 25.00 / 6.75 cm |

保存的机体系动作已从起点独立重放，位置、航向、里程及零碰撞均复现。录像左图为同位姿高清重绘，左下角显示神经网络实际输入，风险栏表示假设直行 20 cm 时的预测。**仿真器提供真实位姿、已有占据图与可见性计算**。没有验证纯视觉 SLAM、定位漂移、旋翼气动、动态行人、真实飞行控制或降落。

视频由 `imageio_ffmpeg.get_ffmpeg_exe()` 指向的 FFmpeg 7.1 编码，使用 `libx264 -preset veryfast -crf 17 -pix_fmt yuv420p -movflags +faststart`。1600×900，24 fps，2,224 个状态帧另加 72 帧停留，共 **2,296 帧，95.67 s，26,449,785 B**。全流解码通过，容器顺序为 `ftyp → moov → free → mdat`。内置浏览器连接不可用，未在 IDE 或 Chromium 中实际点击播放。

![探索录像首帧](../../jepa/office_data/demo_preview.jpg)

## 7. 离线验收与复现

本机 Python 3.13.12、PyTorch 2.12.0+cu126、OpenCV 5.1.0、transformers 4.53.3。以下命令在项目根目录运行。单测无需模型下载、公司原片、GPU 或设备连接，要求本地已有两条路线的权重、头文件及演示视频，缺失本地抽帧缓存时仅时间隔离项跳过。本次 6 项均执行，耗时 1.418 s，结果为 `OK`。

```powershell
$env:PYTHONDONTWRITEBYTECODE = '1'
python -m unittest discover -s tests -p "test_office_model.py"
```

测试覆盖仿真接口、位姿、种子复现与玻璃防穿透，v3 潜表示和多步输出，v6 INT8 权重与头文件数组、输出范围，探索器默认路径与两级回退，分段和标签，MP4 顶层原子、全流解码与帧数。未运行实飞脚本，未访问用户禁用地址，未改动固件、地面站服务或网页。

### 从原片重建

以下流程会重新生成实验产物。先准备原片、历史录像及原有 v2 与 v5 权重，保留当前冻结副本供比对。教师目录为 `jepa/office_data/indoor/`，下含官方 `config.json`、`preprocessor_config.json`、`model.safetensors`。无需重装全局 Python，若需补全本次缺失的依赖，可用 `python -B -m pip install --target jepa/office_data/vendor --no-compile --no-deps packaging==26.4 urllib3==2.8.1 certifi==2026.11.20 charset-normalizer==3.5.3 idna==3.22`。MSVC 复核需 Windows C++ 工具链，预览导出使用微软雅黑。CUDA 算子与库版本可能影响重训结果，哈希用于识别本次冻结文件。

```powershell
python -B jepa/office_frames.py
python -B jepa/office_teacher.py train
python -B jepa/office_labels.py train
python -B jepa/office_sim.py --measure
python -B jepa/office_transitions.py
python -B jepa/train_jepa_v3_office.py
python -B jepa/office_tiny_data.py all
python -B jepa/train_tiny_s3_v6_office.py train
# 两条路线都定版后再运行下面的评估
python -B jepa/office_teacher.py blind
python -B jepa/office_labels.py blind
python -B jepa/train_tiny_s3_v6_office.py evaluate
python -B jepa/office_demo.py
python -B jepa/office_audit.py
```

## 8. 文件与 SHA-256

所有相对路径从项目根目录起算。原片和 `jepa/office_data/` 已被 Git 忽略，原有 `jepa/checkpoints/` 与 `records/` 忽略规则保留，因此权重、候选头文件、缓存和录像仅保存在本机。未执行暂存、提交或推送。下表列出此次源代码、模型、视频、拼图与验证数据的文件摘要，报告自身不做递归哈希。依赖包和未参与推理的备选深度模型不属于实验输出。

| 路径 | SHA-256 |
|---|---|
| `jepa/checkpoints/r7i_jepa_v3_office.pt` | `4234be733c19db290f39c221567675e87eea0e6620ceef51b4af079e6d38e5a9` |
| `jepa/checkpoints/tiny_jepa_s3_v6_office.h` | `b792f4b02493bf4829b23e07b2f00812ea408830c87b0a4764aacd2313944050` |
| `jepa/checkpoints/tiny_jepa_s3_v6_office.pt` | `d6574088ab000ded86e243dbe9148f4bb61b49ade84e94a4e1101c1a7c0b46ec` |
| `jepa/office_data/office_depth_preview.jpg` | `a99abd56f571c935c9bd385dacb369525cce8973579d00453c8c29cdd8e26527` |
| `jepa/office_data/office_map_preview.jpg` | `2e7e7e9853a56d0e65670f490388dafa3d243d19eabb8bfb36732533521915d6` |
| `records/videos/jepa_office_v3_sim_demo.mp4` | `2c76ab7b964316d71f60919fc875d37c0187d4f4c0962f7b7708154bcf185879` |
| `D:\HONOR Share\Honor Share\VID_20270102_154044.mp4` | `24bbb48616329307b36bb23852d1719f381d1e0fa9ab854b7d31a8ce28b7b9cd` |
| `jepa/office_data/sha256.txt` | `993886d4bb99948e8b4c72232f98eb9a7f0f1f7585cc4a11534078f2a8387983` |

<details>
<summary>展开脚本、基线输入、阶段缓存和逐帧证据的完整清单</summary>

| 路径 | SHA-256 |
|---|---|
| `.gitignore` | `37ee0cca5ce04b83b603d1f7514fb813b70a56d2643ebb27c1ebd9af30840df7` |
| `jepa/checkpoints/r7i_jepa_v2_real.pt` | `3a590b4a5b44e4f6b91350e503322570624fa3d4200f1284decc6ae23f73cfa8` |
| `jepa/checkpoints/tiny_jepa_s3_v5_zeroshot.pt` | `eef7fc3230cdce7d103107560515fc1a85d4d8226baee31ac270786cece189f0` |
| `jepa/jepa_explorer.py` | `5c4ed4e1f2e52621f78608f2f70f72cac797bdb1e64d3f29c02bc7d2d915ba9c` |
| `jepa/model.py` | `19687dbca18e11e4612a541a5e5edaa15096f7abaca7890389d7687c17f4ff13` |
| `jepa/office_audit.py` | `5e25ad3f8e39831efca9a4cda92f39bde7c8841451b3b4c2d1e67cc7ea24ee73` |
| `jepa/office_data/audit.json` | `97d6af920d284c54c76983584c15ab9810a5e065da47d3d8e2a65656ae8774b9` |
| `jepa/office_data/blind.npz` | `9c288829c23db56a5245e38118cd1756730a4af1b9af3924ddc21a26027e4cc4` |
| `jepa/office_data/blind_frames.npz` | `c9809299bdc6f7f40c24f835b59a98f69f3e2501c54cc4a85efa17607d342865` |
| `jepa/office_data/blind_labels.json` | `be84420cd880b1e8c89eb394330496436ca83bbe439800c944c32c08ebef50ee` |
| `jepa/office_data/blind_teacher.npz` | `a2cd471cd76e4759bf2617b749439a9d58737a130fa2503d49aaf31752a3c242` |
| `jepa/office_data/calib.jpg` | `54d71336273f88709646dcb25d39d63c786148124b450c5be4ddd1b7e19cec0c` |
| `jepa/office_data/calibration.json` | `9a7bddce51052c6eef62216d809bffd11eb4d33dbe0d13164209994e52e11857` |
| `jepa/office_data/demo_decisions.json` | `dc690972bd5a939f4dbfa2a5a310d25b1e0991e2c1d5d69dd8b46a3cc243a4a7` |
| `jepa/office_data/demo_metrics.json` | `cde51d8f430075613ad68cdcba212f2cdc4c268ca6d937ee91722ea813a9c369` |
| `jepa/office_data/demo_preview.jpg` | `525f4e0ddd6e37e73fff3eeec4331a8029dfba93dede8b2b8627411b8ce4016b` |
| `jepa/office_data/demo_trace.npz` | `ec9810ac90c108c036f197b987970faefd1323ed52fee40545f7ae5bf3c68446` |
| `jepa/office_data/indoor/config.json` | `0b1d9fc591693d16b864249a9cfcf5264c8c00be999c1643fa1c64dc105d55f8` |
| `jepa/office_data/indoor/model.safetensors` | `e990eb82fbf11b05b7813261196a2b841bdcf5a05f64396724a8987fa90504a3` |
| `jepa/office_data/indoor/preprocessor_config.json` | `533b16a60445d7cab5086d39b45f92be45624b977972c62d5984d93e98366063` |
| `jepa/office_data/sim_plan.jpg` | `13ba9fa7b804d60c080afbf80f005b81f6a86fd487d81abc563eb15b1415bccd` |
| `jepa/office_data/sim_tiles.jpg` | `8f74a485acbead994bb7366cf33cfc0557831d3fe44f447aedf82b876a8814f6` |
| `jepa/office_data/sim_views.jpg` | `f128ce415059a133a33e4f76e9371212aa4155af1f610cfbb74adad168930a83` |
| `jepa/office_data/split.json` | `156171ebb21852df43cb9e22a9e164e0a29d0e2aeb976400d182180af9004bf5` |
| `jepa/office_data/tiny_frozen.json` | `4482573585ce9008073f2e293bdb160892a156298de02f91c05ae1b0fd84a6d2` |
| `jepa/office_data/tiny_history.npz` | `fb13d523b475e1ca27ce2af2539a7fbd8c2981a58017223d34b3672570785522` |
| `jepa/office_data/tiny_indoor.npz` | `49bbf3bfa8be68fa855ba34c999ca72625ce2c8b6c31d544ccb44f35126e810e` |
| `jepa/office_data/tiny_metrics.json` | `f2bd9e81dc08b68f5a1490a227e54a3d617b6d9ac1e7c23813558394bd36da03` |
| `jepa/office_data/tiny_office.npz` | `82224a20c2d7e927455da02ead8aa654dff637a0c188de5e759e3a263cf88133` |
| `jepa/office_data/tiny_predictions.npz` | `2d6265b63ee5c64d14a2366968758149c1b68daf08d9d74ea742bdf16efe4c36` |
| `jepa/office_data/tiny_raw_184516.png` | `971bd1a3b8a4e4fa4941f1734cda9047b95dd65b0891e97f1c7f2df3d9ccfe04` |
| `jepa/office_data/tiny_raw_201314.png` | `de1911f1b0f06dd73f8aaae50e9869cf802e6ed21cb8d230cd45330728a958b1` |
| `jepa/office_data/tiny_raw_203248.png` | `4e820d77bd9fdce619334c14f845bf922e3eba188cdba3e03e65aa8869ba729a` |
| `jepa/office_data/train.npz` | `cb75969bd5a7bfbbcc20fbc0e255739b3c94adecf4735ad5100c36d47aa3aa4b` |
| `jepa/office_data/train_frames.npz` | `dcc8971cc315e7d3019eb4708487baba888929add7e38e2a4108df1a71132264` |
| `jepa/office_data/train_labels.json` | `59d01f77710cb1dbae9562014f56d5f1e96520d4c5823074c441872962c75129` |
| `jepa/office_data/train_sheet.jpg` | `1e4dc45dbb23090d30e5f07a9a833ec16c9224532d6a8080695f95497fc59e5d` |
| `jepa/office_data/train_teacher.npz` | `f1936f28a2cf395cb312e90b7a97e0fd26e8bd93d782a13d7025052d75fad5af` |
| `jepa/office_data/world_metrics.json` | `a03120f46586ebc6d9c5704101735e7ba5ec5abed088e15b42997564930439bf` |
| `jepa/office_data/world_real.npz` | `5570833818ac2a88c4740679c67edbd00a3f846ca8914e6213bf6d89cd1772a4` |
| `jepa/office_data/world_sim.npz` | `43de2e3e8d6655bc6465fb95a8754fec2497538ff40c6e2f37295f66e87193c8` |
| `jepa/office_data/world_val.npz` | `0149c6a2272dbba5a3e35c693b4b410a4a67e530a44231f90b58324f8c38f152` |
| `jepa/office_demo.py` | `c14a59e285ba841b797c7a3ce7eb7e1988832cfd8fe42698830883c9a9801226` |
| `jepa/office_frames.py` | `f24cc72d007c312e5e9e2f9b342dd09f911c0b15ac1918fd1bf71b97de19e256` |
| `jepa/office_labels.py` | `7215182c91e60743d837d332404408e8b230192bc419883a45365256b402af9a` |
| `jepa/office_sim.py` | `3e1bfa91089766fda1adf54414abd450bdb0f21adf9f85097629b92da0a5df30` |
| `jepa/office_teacher.py` | `3d0d0108ce3f871c5faff156f82bb51b7435384182f7a3de57141a474aa8b503` |
| `jepa/office_tiny_data.py` | `5ddba4a0edec8b31e94db1a0bbbcf448137811eed6b77e5de24b2c1fb47e4e33` |
| `jepa/office_tiny_export.py` | `c1b55d82d683de3f37735398bcd2cef5f8d5ae3be68ded5d17c8787777b9e93a` |
| `jepa/office_tiny_reference.py` | `75b42360ca61e2340e35cb08d835942658a2ac80169930f583bc60e27a04bd46` |
| `jepa/office_transitions.py` | `eb6756083cd3ca0a159b6a68db9ab589068fe4cd02f17e2adfb12d7de1f24573` |
| `jepa/sim_env.py` | `69ff19e3a6602f09cce604fdf05f15caaab074e10f16c971aad57149fe897e9d` |
| `jepa/train_jepa_v3_office.py` | `a300d9ddaf073a18bca039280a53928d8d63a61931fb460a57351cf3a71fb0a4` |
| `jepa/train_tiny_s3_v5_zeroshot.py` | `70d62060949e9abfb50121896c6a24162b2ad8186fcb02fb0bc8749969fc17f8` |
| `jepa/train_tiny_s3_v6_office.py` | `59ba21b5dbc180b18f69ee44ad71e6f10f97be191117da548fe15c4e45f7b7d6` |
| `records/videos/jepa_onboard_s3_20270101_184516.mp4` | `22bf57014e3a33df11948d0f0f6d680b140b126ddcb37de9ee5c07c8b25e2c6a` |
| `records/videos/jepa_onboard_s3_20270101_201314.mp4` | `acd6801a2a2e6badc893a8eff334c6977734f4f5911b780a0a1ba770b0c454ac` |
| `records/videos/jepa_onboard_s3_20270101_201838.mp4` | `5172a5b11a4297b6f01021c6b79200d938df5ab4cee375b3bac580d98e50f98d` |
| `records/videos/jepa_onboard_s3_20270101_202343.mp4` | `0e3d4fb81bdc278da686a589d26dcd2c8c933a6a8eafbf2f26aefdd7a741094e` |
| `records/videos/jepa_onboard_s3_20270101_202636.mp4` | `a6c1f312680ff5db5ec90d3961b5a58136fa15115d969a34ca01146ddf8292e1` |
| `records/videos/jepa_onboard_s3_20270101_202923.mp4` | `e0818bf0f0035990523ccbab25173b8e9813aea6704ef03df36e0cdd754cbe78` |
| `records/videos/jepa_onboard_s3_20270101_203248.mp4` | `0a5305de35d055c5d76cda5defccf34ed8881040a09b47baf7a67fb1f0933657` |
| `records/videos/jepa_real_explore_20270101_175340.mp4` | `bcb946eb9d32d908166df3ba5c182d92f0a955d2868686a3d51937fe92c92ae3` |
| `records/videos/jepa_real_explore_20270101_181849.mp4` | `e1b1522929f5cffafe2ef6e03adccf1d3e67edfbe2963719b9268c2dd8cdd9a1` |
| `tests/test_office_model.py` | `e1ce3587eaf4a94e3ef135a9868d1f8df924473af8807fb1c19a0028986b478e` |

</details>

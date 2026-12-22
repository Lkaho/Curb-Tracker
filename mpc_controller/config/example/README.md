# 示例配置（`config/example/`）

> **注意：本目录中的数值全部是示例 / 占位值，不是调好的参数。**
> 用户自己调好的参数从未进入仓库，其数值未知。这些示例值只保证：在合成的闭环仿真
> （MPC 驱动模型积分器沿合成路沿行驶）中 QP 可解、0 次求解失败；
> **没有在真实机器人上验证过**。上车前必须按自己的车辆与场景重新整定。

本目录包含 5 个文件，只写了控制器运行时真正使用的（必填）键：

| 文件 | 内容 |
|---|---|
| `config.json` | 4 个子文件的路径与求解器参数 |
| `model.json` | 车辆与走廊参数 |
| `cost.json` | 代价权重 |
| `bounds.json` | 状态与输入的上下界 |
| `normalization.json` | QP 缩放系数 |

下表中"来源"一栏说明示例值从哪条代码证据得出；标"占位"的值没有任何代码证据，只是能让合成闭环仿真正常运行的数值。
"原代码"行号均指提交 `8863bf8`（重构前的状态，可用 `git show 8863bf8:mpc_controller/<路径>` 查看）。

## 1. 逐键说明

### 1.1 `config.json`

| 键 | 类型 | 单位 | 含义 | 示例值 | 来源 |
|---|---|---|---|---|---|
| `model_path` | string | — | model 文件路径（解析规则见第 3 节） | `"model.json"` | 新约定：与 `config.json` 同目录 |
| `cost_path` | string | — | cost 文件路径 | `"cost.json"` | 同上 |
| `bounds_path` | string | — | bounds 文件路径 | `"bounds.json"` | 同上 |
| `normalization_path` | string | — | normalization 文件路径 | `"normalization.json"` | 同上 |
| `n_sqp` | int | 次 | 每个控制周期的 SQP 迭代次数，≥ 1 | 2 | 占位 |
| `n_reset` | int | 周期 | 连续多少个周期求解失败后重新生成热启动，≥ 0 | 5 | 占位 |
| `sqp_mixing` | double | — | SQP 混合系数：`guess = sqp_mixing·新解 + (1 − sqp_mixing)·guess`；不在 (0, 1] 时告警 | 0.8 | 占位 |
| `Ts` | double | s | 模型离散步长，也是每个控制周期内部状态积分的时长，> 0 | 0.05 | 定时器周期 0.05 s（原代码 `src/mpc/mpc.cpp:31`），使模型步长等于控制周期 |

### 1.2 `model.json`

| 键 | 类型 | 单位 | 含义 | 示例值 | 来源 |
|---|---|---|---|---|---|
| `car_l` | double | m | 轴距，> 0 | 0.98 | 早期 LQR 控制器 launch 文件中的 `control/car_len`（假设是同一台车） |
| `R_in` | double | m | 走廊向右（远离路沿一侧）的宽度 | 1.5 | 占位；**必须大于 0.8**：代价中硬编码了 0.8 m 的横向偏置（P1，原代码 `src/cost/cost.cpp:226`），目标位置必须落在走廊内 |
| `R_out` | double | m | 走廊向左（越过路沿一侧）的宽度 | 0.0 | 占位；0 表示走廊左边界就是路沿线 |
| `initial_velocity` | double | m/s | 初速度、热启动速度，也是指令速度的下限 | 0.3 | 占位（对照：LQR 控制器 `const_v` 为 0.6 / 0.8） |
| `vx_zero` | double | m/s | 线性化点速度下限（`v < vx_zero` 时用 `v = vx_zero, delta = 0` 线性化） | 0.1 | 占位，小于 `initial_velocity` |

### 1.3 `cost.json`

| 键 | 类型 | 单位 | 含义 | 示例值 | 来源 |
|---|---|---|---|---|---|
| `qC` | double | 1/m² | 轮廓（横向）误差权重 | 10 | 占位 |
| `qL` | double | 1/m² | 滞后（纵向）误差权重 | 100 | 占位 |
| `qVs` | double | s/m | 前进速度奖励（线性项 −qVs） | 1 | 占位 |
| `qMu` | double | 1/rad² | 航向误差权重 | 0.1 | 占位 |
| `qR` | double | 1/rad² | 转角 `delta` 权重 | 0.1 | 占位 |
| `rv` | double | s²/m² | 速度 `v` 权重 | 0.1 | 占位 |
| `rVs` | double | s²/m² | 前进速度 `vs` 权重 | 0.1 | 占位 |
| `ra` | double | s⁴/m² | 加速度输入权重 | 0.1 | 占位 |
| `rdw` | double | s²/rad² | 转角速率输入权重 | 1 | 占位 |
| `rdVs` | double | s⁴/m² | 前进加速度输入权重 | 0.1 | 占位 |
| `qCNmult` | double | — | 终端（k = N）轮廓误差权重倍数 | 10 | 占位 |
| `sc_quad_track` | double | — | 走廊软约束的二次松弛权重 | 100 | 占位 |

### 1.4 `bounds.json`

所有键都是 double，`l` 结尾为下界，`u` 结尾为上界；每对必须满足 `下界 ≤ 上界`。
**一对边界只有在归一化后两侧都有限时才生效**，详见第 6 节。

| 键（下 / 上） | 单位 | 含义 | 示例值 | 来源 |
|---|---|---|---|---|
| `Xl` / `Xu` | m | 位置 X 边界 | −1e5 / 1e5 | = `INF`（原代码 `include/config.h:40`）：归一化系数为 1 时等于"不约束"（第 6 节） |
| `Yl` / `Yu` | m | 位置 Y 边界 | −1e5 / 1e5 | 同上 |
| `phil` / `phiu` | rad | 航向边界 | −1e5 / 1e5 | 同上 |
| `sl` / `su` | m | 弧长边界 | −1e5 / 1e5 | 同上 |
| `vl` / `vu` | m/s | 速度边界 | 0 / 1.0 | 占位（对照：早期控制器中 acc 控制器 `max_vel` 1.5、leader_follower 0.5） |
| `deltal` / `deltau` | rad | 转角边界 | −0.6 / 0.6 | 占位（对照：LQR `w_max` 0.5 rad/s、`const_v` 0.6 m/s、`car_len` 0.98 m 对应的等效转角 atan(0.5·0.98/0.6) ≈ 0.685 rad） |
| `vsl` / `vsu` | m/s | 前进速度边界 | 0 / 1.0 | 占位，与 `v` 一致 |
| `al` / `au` | m/s² | 加速度输入边界 | −1 / 1 | 占位 |
| `dDeltal` / `dDeltau` | rad/s | 转角速率输入边界 | −1 / 1 | 占位 |
| `dVsl` / `dVsu` | m/s² | 前进加速度输入边界 | −2 / 2 | 占位 |

### 1.5 `normalization.json`

| 键 | 类型 | 单位 | 含义 | 示例值 | 来源 |
|---|---|---|---|---|---|
| `X` `Y` `phi` `s` `v` `delta` `vs` | double | — | 状态缩放矩阵 `T_x` 的对角元素，≠ 0 | 全部 1 | 原代码 `include/params/params.cpp:156,172` 先 `setIdentity()`，即"不缩放" |
| `a` `dDelta` `dVs` | double | — | 输入缩放矩阵 `T_u` 的对角元素，≠ 0 | 全部 1 | 同上 |

求解器在缩放后的变量 `x_n = T_x⁻¹·x`、`u_n = T_u⁻¹·u` 上求解。

## 2. 使用方法

节点有两个参数（节点私有，没有前缀）：`config_file`（`config.json` 的路径）与 `map_frame_id`（Marker 的 frame，默认 `odom`）。
`config_file` 的默认值是包的 share 目录中的 `config/config.json`；share 目录是 `$(ros2 pkg prefix mpc_controller)/share/mpc_controller`，下文记作 `<share>`。
以下命令以工作空间 `~/ros2_ws`、把本仓库克隆为 `src/curb-tracker` 为例。

1. 推荐：把示例复制到自己的目录，按自己的车辆修改后，用绝对路径指定：

   ```bash
   mkdir -p ~/mpc_config && cp ~/ros2_ws/src/curb-tracker/mpc_controller/config/example/*.json ~/mpc_config/
   ros2 launch mpc_controller run_mpc.launch.py config_file:=$HOME/mpc_config/config.json
   ```

   或者 `ros2 run mpc_controller MPCC --ros-args -p config_file:=$HOME/mpc_config/config.json`。修改配置后重启节点即可，不需要重新构建。

2. 也可以把示例复制到包的 `config/` 目录，再重新构建。`install(DIRECTORY config)` 在**构建时**把该目录复制到 `<share>/config/`，节点默认读取 `<share>/config/config.json`：

   ```bash
   cd ~/ros2_ws
   cp src/curb-tracker/mpc_controller/config/example/*.json src/curb-tracker/mpc_controller/config/
   colcon build --packages-select mpc_controller
   ```

   此后修改 `config/` 中的文件都要重新构建（用 `--symlink-install` 构建时，修改已有文件不需要重新构建，新增文件仍需要）。
   `config/*.json` 被仓库根目录 `.gitignore` 的 `*.json` 规则忽略，因此自己的参数不会被误提交（只有 `config/example/*.json` 通过包内 `.gitignore` 的例外规则入库）。

3. 参数值为相对路径时，按包的 **share 目录**解析，例如 `config_file:=config/example/config.json` 得到 `<share>/config/example/config.json`；
   **从不**相对进程当前目录（CWD）解析。

出错时节点用一条 `RCLCPP_FATAL` 打印原因后以退出码 1 结束（第 5 节）。启动成功时节点用一条 `RCLCPP_INFO` 打印实际使用的 `config.json` 与 4 个子文件的路径。

## 3. 子文件路径解析

`config.json` 中的 `model_path`、`cost_path`、`bounds_path`、`normalization_path`：

- **绝对路径**：直接使用（只做词法规范化，例如去掉 `..`）。
- **相对路径**：依次尝试
  1. 相对于 `config.json` 所在目录；
  2. 相对于该目录的每一级父目录，由近到远，直到文件系统根目录 `/`。

  取第一个存在的普通文件。父目录按**词法**计算，不解析软链接，所以通过软链接放进 `<ws>/src` 的包同样可用
  （`<ws>/src/mpc_controller -> /某处/仓库/mpc_controller` 时，`<ws>` 仍然是 `config.json` 所在目录的父级）。
- 在第 2 步（父目录）找到时，输出一条 `legacy relative path '…' resolved to '…'` 告警，建议改成相对 `config.json` 的路径。
- 都找不到时启动失败，错误信息列出所有尝试过的路径。
- 任何一步都不使用进程当前目录。

旧代码要求从工作空间根目录 `<ws>` 运行（`config.json` 按 CWD 相对路径 `src/mpc_controller/config/config.json` 打开），
所以旧的子路径通常写成 `src/mpc_controller/config/model.json` 这样相对 `<ws>` 的形式。现在默认的 `config.json` 位于包的 share 目录
`<ws>/install/mpc_controller/share/mpc_controller/config/`，它的父目录中也有 `<ws>`，但 `<ws>` 下能否找到这些文件取决于包源码的位置：

- 包源码位于 `<ws>/src/mpc_controller`：旧写法能解析，每个子文件多一条上述告警，而且读取的是**源码目录中**的子文件，
  不是安装到 share 目录的副本；
- 包源码位于别处，例如把整个仓库克隆为 `<ws>/src/curb-tracker`（包在 `<ws>/src/curb-tracker/mpc_controller`）：
  旧写法解析不到，启动失败，错误信息列出所有尝试过的路径；
- `config.json` 放在自己的目录中时同理，通常解析不到。

因此旧配置**只有在第一种布局中才能不加修改地使用**；建议把子文件路径改成相对 `config.json` 的形式（例如 `"model.json"`）。

## 4. 与旧配置文件的兼容性

- 已有的配置文件**无需修改**：文件格式与键名完全不变（子文件路径的旧写法见第 3 节）。
- 与原代码（`stream >> json`）一样，每个文件只读取**第一个 JSON 值**（顶层对象），其后的内容被忽略，
  例如多余的 `}`、对象后面的备注文字或第二个对象。这类文件照常加载，但每个文件会多一条告警
  （见第 5 节），因为第二个对象里的值**不会**生效。对象后面只有空白时不告警。
- `config.json` 的 `track_path`（track 文件从未被打开）以及下列 15 个运行时不使用的键现在是**可选**的，存在时忽略：
  - `model.json`：`car_w`、`g`、`lateral_shift`、`max_dist_proj`、`E_long`、`E_eps`、`maxAlpha`、`s_trust_region`；
  - `cost.json`：`rw`、`qRNmult`、`sc_quad_tire`、`sc_quad_alpha`、`sc_lin_track`、`sc_lin_tire`、`sc_lin_alpha`。

  其它未知键同样被忽略。
- 整数键（`n_sqp`、`n_reset`）沿用原代码的转换：小数被截断，例如 `"n_sqp": 2.7` 得到 2；超出 `int` 范围的值报错。
- 数值必须写成 JSON 数字。字符串（如 `"0.05"`）、`null`、`true`/`false` 都会报错
  （原代码会把 `true`/`false` 静默当成 1/0，现在视为配置错误）。路径键必须是非空字符串。

## 5. 错误与告警

**错误**：节点输出一条 `RCLCPP_FATAL` 后以退出码 1 结束。信息中包含出错的文件路径与 JSON 键名。

| 错误 | 说明 |
|---|---|
| `cannot open file` | 文件不存在、不是普通文件或无法读取（`config.json` 或子文件）；文件系统查询失败时括号里附带系统给出的原因（例如 `No such file or directory`、`Permission denied`） |
| `invalid JSON: …` | JSON 语法错误（附解析器给出的位置） |
| `top-level JSON value must be an object` | 顶层不是 `{ … }` 对象 |
| `missing required key '<键>'` | 缺少必填键 |
| `key '<键>' must be a number` | 数值键的值是字符串、`null` 或布尔值 |
| `key '<键>' (…) is outside the int range` | `n_sqp` / `n_reset` 超出 `int` 范围 |
| `key '<键>' must be a string` / `must not be empty` | 路径键不是字符串或为空字符串 |
| `cannot find <键> '<路径>'; tried: …` | 子文件在所有候选位置都不存在（列出全部候选路径；某个候选不是因为"不存在"而失败时，例如目录无访问权限，在该路径后的括号里附带原因） |
| `the configuration file path is empty` | 参数 `config_file` 被设成空字符串 |
| `The share directory of mpc_controller was not found …` | ament index 中找不到 `mpc_controller`（包的 share 目录），且参数 `config_file` 未设置或为相对路径；此时请把 `config_file` 设为 `config.json` 的绝对路径 |
| `the configuration file path must be absolute` | 只在 ament index 给出的 share 目录本身不是绝对路径、且参数值为相对路径时出现 |
| `'<键>' must be finite` | 数值非有限（防御性检查） |
| `'Ts' must be > 0` | `Ts ≤ 0` |
| `'n_sqp' must be >= 1` | `n_sqp < 1` |
| `'n_reset' must be >= 0` | `n_reset < 0` |
| `'car_l' must be > 0` | `car_l ≤ 0` |
| `'<键>' must not be 0` | 某个归一化系数为 0（系数会被取倒数） |
| `'<下界键>' (…) > '<上界键>' (…)` | 某对边界下界大于上界 |
| `Ts too large` | `Ts / 0.001` 超出 `int` 范围（积分步数无法表示） |

**告警**：每条输出一次 `RCLCPP_WARN`，不影响启动，也不改变 QP。

| 告警 | 说明 |
|---|---|
| `content after the first JSON value is ignored` | 文件在第一个 JSON 对象之后还有非空白内容，这些内容被忽略（第 4 节） |
| `legacy relative path '…' resolved to '…'` | 子文件是在 `config.json` 目录的父级目录中找到的（第 3 节） |
| `'sqp_mixing' = … is outside (0, 1]` | 混合系数不在 (0, 1] 内 |
| `'Ts' = … s is not an integer multiple of 1 ms …` | 见第 7 节 |
| `bounds '<下界键>'/'<上界键>': only one side is finite after normalization …` | 见第 6 节 |

## 6. 边界的"两侧都有限"规则

一对边界只有在**归一化之后两侧同时**满足 `-1e5 < l` 且 `u < 1e5`（`INF = 1e5`）时才会加入 QP
（`src/core/osqp_interface.cpp` 的判据 `l > -INF && u < INF`，与原代码相同，P6）。
状态边界在归一化时乘以 `1/T_x` 的对应系数，输入边界乘以 `1/T_u` 的对应系数。

- **陷阱**：想表达"速度不小于 0、没有上限"而写成 `"vl": 0, "vu": 1e5`，结果是**整对被忽略**，下界 0 也一起失效。
  需要单侧约束时只能给另一侧一个有限的大值（例如 `"vu": 1e4`，归一化后仍小于 1e5）。
- **归一化会改变"是否有限"**：例如 `X` 的归一化系数为 2 时，`Xl/Xu = ±1e5` 变成 `±5e4`，这对边界**会**进入 QP。
- 示例中位置、航向、弧长的边界 `±1e5` 在系数为 1 时两侧都不满足条件，因此等于"不约束"——这是有意的。
- 加载配置时，对"归一化后恰好一侧有限"的边界对给出告警（只告警，不改变 QP）。

## 7. `Ts` 告警的含义

每个控制周期，内部状态（`v`、`vs`、`delta`）用步长 1 ms 的 RK4 积分 `(int)(Ts / 0.001)` 步，步数**截断取整**
（原代码 `src/model/integrator.cpp:60`，保持不变，P7）。因此：

- `Ts` 不是 1 ms 的整数倍时，积分只覆盖 `(int)(Ts / 0.001)` ms，少于 `Ts`。例如 `Ts = 0.0125` 只积分 12 ms。
- 浮点截断可能少算整整 1 ms，即使 `Ts` 在十进制下是 1 ms 的整数倍：例如 `0.051 / 0.001` 在浮点数中是 50.999…，
  只积分 50 ms；`0.043` 只积分 42 ms。`0.05` 恰好是 50 步，不告警。

告警的判据与积分器完全相同（`Ts / 0.001 != (int)(Ts / 0.001)`），文本给出实际积分的毫秒数。原代码在**每次**积分时向 stdout
打印一行 `Warning`，现在改为加载配置时告警一次。

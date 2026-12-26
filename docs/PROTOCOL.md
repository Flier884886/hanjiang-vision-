# 视觉模块串口协议与状态机（vision 1.3.1 源码，2026-12-20 修复版）

本文件描述 `vision/main` 当前源码行为，与 `docs/INTEGRATION_SPEC.md` 的视觉端约定一致。视觉模块只输出逻辑识别/状态帧，**不控制也不报告任何 RGB/LED 颜色**；小车主板灯带由电控根据收到的有效数字与 `READY` 自行驱动。

## 1. 物理层与帧格式

- 串口：视觉 UART3，**115200、8 数据位、无校验、1 停止位（8N1）**，3.3 V TTL，共地。
- 引脚：视觉 `P19/UART3_TX` → 电控 `RX`；视觉 `P20/UART3_RX` ← 电控 `TX`。
- 设备候选：`/dev/ttyS3` 优先，其次 `/dev/ttyS2`；两者都打不开则视觉初始化失败退出，不输出任何帧。
- 视觉 → 电控的每个结果帧固定 **4 字节**：

```text
0xAA + 类别(ASCII) + 信息(ASCII) + 0x0D
```

| 数组位置 | 含义 | 示例 `AA 31 6E 0D` |
|---|---|---|
| `[0]` | 帧头 | `0xAA` |
| `[1]` | 类别字符 | `'1'` = `0x31` |
| `[2]` | 信息字符 | `'n'` = `0x6E` |
| `[3]` | 帧尾 | `0x0D` |

结果帧直接发送，不经过 `datapacking.hpp` 的 CRC 打包；CRC/转义只用于电控 → 视觉命令。电控解析应容忍半帧、粘包及其他调试日志以外的噪声，只有完整 `AA .. .. 0D` 才生效。

## 2. 视觉端状态机

只有三个运行状态；硬件/模型启动检查不通过时直接退出，没有“假就绪”状态。

| 状态 | 进入条件 | 每帧/计时行为 | 接受的命令 |
|---|---|---|---|
| `WAIT_FIRST_DIGIT` | 上电硬件/模型检查通过；或任意状态收到 `N/n` | 每 100 ms 采样数字：有效发 digit，否则发 `UNKNOWN`；**不发 READY** | `N/n` 保持/重新开始等待；`S/s` 忽略且不 ACK |
| `DIGIT_READY` | `WAIT_FIRST_DIGIT` 下某次有效 digit 帧被 `writeFrame()` 实际成功写出 | 每 100 ms 继续发 digit 或 `UNKNOWN`；约每 200 ms 发 `READY`；不自动切模式、不发路线帧 | `S/s` → `LIGHT` 并回 ACK；`N/n` → 回 `WAIT_FIRST_DIGIT`；其他忽略 |
| `LIGHT` | `DIGIT_READY` 收到 `S/s`，或已在 `LIGHT` 再收到 `S/s` | 每处理完一帧立即发原始红/黄、绿或 `UNKNOWN`；不发 READY/数字 | 重复 `S/s` 仍幂等回 ACK；`N/n` → 回 `WAIT_FIRST_DIGIT`；其他忽略 |

### 2.1 前置启动检查

进入上述状态机之前，`main.cpp` 必须实际完成：

1. `P19 -> UART3_TX`、`P20 -> UART3_RX` 配置成功。
2. UART 设备候选之一构造成功且 `is_open()` 为真。
3. 相机打开（640×480、RGB888）、`set_fps(30.0)` 返回 `maix::err::ERR_NONE`。
4. 固定曝光设置：`exp_mode(Manual)`、`iso(100)`、`exposure(800)`，等待 500 ms 后回读模式为 Manual、ISO 为 100、曝光为 800 微秒；任一设置返回或回读不符则失败。
5. `initNumberPlate()` 返回 true，即原有 `getDetector()` 已实际加载外置模型。

前置失败只写调试日志并返回 `-1`，不发送 `READY`、数字、灯色或 ACK。启动检查成功也不等于逻辑就绪：必须等状态机实际写出第一帧有效数字。

### 2.2 数字采样与“实际输出”锁存

- `DIGIT` 两个状态都按 `now_ms >= next_digit_ms` 的单调时钟检查采样；每次采样尝试后下一到期时刻为**推理完成并准备发送时的 `ticks_ms()` + 100 ms**，延迟时顺延，不补发突发帧。READY 同理，避免耗时超过200 ms后下一轮立刻重发。
- 一次观察有效当且仅当 `found && confidence >= 0.65f && text` 严格为 `"1"`/`"2"`/`"3"`。恰为 `0.65f` 有效；`NaN`、低置信度、其他标签、`found=false`、异常无图都无效。
- 无效：写 `AA 30 30 0D`，状态不变。
- 有效：写数字帧；**只有写函数返回成功**，若此前是 `WAIT_FIRST_DIGIT` 才切到 `DIGIT_READY`，并立即发第一帧 `READY`。同一采样时刻的发送顺序是 `有效 digit` → `READY`。
- 若有效数字写失败：本采样不顺延状态，仍留在原状态；下一次 100 ms 采样重新判定/重试。有效数字已经写出后，之后牌移开、低置信度或其他数字只影响当次 digit/UNKNOWN，不撤销 `DIGIT_READY`。
- `DIGIT_READY` 下 `READY` 首次立即发送，之后成功或失败的发送尝试都把下次到期设为本次 `now_ms + 200 ms`，避免失败时忙等。无 `READY` 写入成功与否都不改变 `DIGIT_READY` 的锁存；电控以自己的接收新鲜度为准。
- 不再有“同数字连续 5 次确认”、不能自动切 T、不会自动锁路线或发送旧的 5 帧路线结果。数字标签变化直接反映为下一采样对应符号。

### 2.3 START 握手

- 仅 `DIGIT_READY` 或 `LIGHT` 接受 `S/s`；`WAIT_FIRST_DIGIT` 无条件忽略、不回 ACK。
- `DIGIT_READY -> LIGHT`：先切换状态，再立即写 `START_ACK`，之后不再发数字或 READY。该次有效观察不会切换到下一数字帧。
- 已为 `LIGHT`：每次再收到 `S/s` 都立即再回一帧 `START_ACK`，保持幂等，不重复初始化、不改变灯色节奏。
- `START_ACK` 写失败不会退回 DIGIT；电控可重发 START，再次收到时继续 ACK，或根据有效 LIGHT 帧确认已切换。

### 2.4 LIGHT 原始输出

- `LIGHT` 对每个实际处理完的相机帧调用 `processTrafficLight(bgr)`，立即输出，不加 100 ms 节流、不做视觉端多帧投票、不锁路线、不自动退出。
- 映射：`Red` 或 `Yellow` → `AA 32 65 0D`；`Green` → `AA 32 72 0D`；`Unknown`、无效枚举值、图像转换空或算法异常 → `AA 30 30 0D`。
- 若 `cam.read()` 未返回图像，则本轮没有相机帧，不输出灯色；也不会因此发送 READY/数字。电控不能把“无新灯帧”当成绿灯或清掉自己的投票。
- 重复 START 产生的 ACK 可插入在两帧灯色之间；它不占灯色帧、不代表新灯色。

### 2.5 RESET_DIGITS

- `N/n` 在 `WAIT_FIRST_DIGIT`、`DIGIT_READY`、`LIGHT` 任何状态都接受，置为 `WAIT_FIRST_DIGIT`。
- 清掉首帧有效数字锁存、READY 计时、LIGHT 阶段；下一数字采样立即到期（`next_digit = now_ms`），并**立即发一帧专用 `RESET_ACK = AA 33 4E 0D`**。该回执与之后的新 epoch digit/READY 共用同一串口 TX 顺序。
- 复位之后旧 READY 到期点不再发 READY；当前帧若仍看到有效数字，可使视觉重新输出 digit 并再次进入 `DIGIT_READY`。电控发送 N 后丢弃 digit/READY，直到收到 `RESET_ACK`（超时450 ms仅为不带该回执的旧相机兼容）；之后仍必须先收到新有效 digit 才接受 READY。
- 旧调试命令 `T/t/A/a/O/o` 及其他 payload 都忽略，不得绕过新流程。

## 3. 视觉 → 电控完整帧表

| 帧 HEX | 类别/信息 | 含义 | 发送时机 |
|---|---|---|---|
| `AA 31 6E 0D` | `'1'`/`'n'` | 有效数字 1，路线 1 道 | DIGIT 每 100 ms 采样，仅 `found && conf >= 0.65 && text=="1"` |
| `AA 31 77 0D` | `'1'`/`'w'` | 有效数字 2，路线 2 道 | 同上，`text=="2"` |
| `AA 31 68 0D` | `'1'`/`'h'` | 有效数字 3，路线 3 道 | 同上，`text=="3"` |
| `AA 30 30 0D` | `'0'`/`'0'` | 本采样无有效数字 / 灯色未知 | DIGIT 采样无效；LIGHT 每帧无法确定 |
| `AA 33 52 0D` | `'3'`/`'R'` | `STATUS_READY` | 首次有效 digit 写出后立即一次；此后仅 `DIGIT_READY` 约每 200 ms |
| `AA 33 41 0D` | `'3'`/`'A'` | `STATUS_START_ACK` | 接受 START 后立即；已在 LIGHT 时每次重复 START 再回 |
| `AA 33 4E 0D` | `'3'`/`'N'` | `STATUS_RESET_ACK` | 任意状态接受 RESET_DIGITS 后立即，先于新 epoch 的任何 digit/READY |
| `AA 32 65 0D` | `'2'`/`'e'` | 当前帧红或黄 | LIGHT 每帧；红/黄不区分，原样报告 |
| `AA 32 72 0D` | `'2'`/`'r'` | 当前帧绿 | LIGHT 每帧 |

类别 0 是视觉主动发出的有效协议结果，不是串口断线。接收端若一次读到多帧，应按 `AA ... 0D` 完整边界逐帧处理；数字/UNKNOWN 属于五个采样槽的候选，READY/ACK 不属于数字滑窗，由电控自行分类。

## 4. 电控 → 视觉命令

### 4.1 外层格式

复用 `main/include/datapacking.hpp` 的 `pack_frame/unpack_frame`：

```text
AA 55 | 转义后的 [ len=1, cmd, crc16_lo, crc16_hi ] | 0D
```

- CRC16-Modbus：反射多项式 `0xA001`，初值 `0xFFFF`，覆盖 `len + payload`；CRC 低字节先发。
- 转义：`AA -> 1B A1`、`55 -> 1B 56`、`0D -> 1B 0E`、`1B -> 1B 1B`。
- 视觉只把完整校验通过且业务 payload 长度恰为 `1` 的首字节交状态机；长度非 1 的合法命令帧会被消费但不执行。
- `datapacking.hpp` 中 `pack_frame/unpack_frame` 仅加了 `inline`，避免纯逻辑 `.cpp` 与 `main.cpp` 同时包含时重复定义；算法、CRC、转义和校验逻辑不变。

### 4.2 标准命令

| 命令 | payload | pack_frame 完整帧 HEX | 状态机行为 |
|---|---|---|---|
| `CMD_START` | `'S'` `0x53` | `AA 55 01 53 40 1D 0D` | `DIGIT_READY`/`LIGHT` → 幂等回 `START_ACK`，接受后为 `LIGHT`；`WAIT_FIRST_DIGIT` 忽略 |
| `CMD_RESET_DIGITS` | `'N'` `0x4E` | `AA 55 01 4E 80 14 0D` | 任意状态 → `WAIT_FIRST_DIGIT`，清锁存/READY/灯阶段，立即回专用 `AA 33 4E 0D` RESET_ACK;不是 START_ACK |

状态机把 `s(0x73)` 规范化为 `S`，`n(0x6E)` 规范化为 `N`，因此小写也支持。其余字节（包括旧 `T/A/O`）全部忽略。

### 4.3 接收缓冲与重同步

`vision::CommandStream` 内部是长度 `FRAME_MAX_LEN=519` 的字节缓冲，每次 UART 读到的字节逐个喂入：

- 任意分片持续保留未完成帧；若缓冲区末尾为单个 `AA` 会留到下一分片，和下一个 `55` 组成帧头。
- 只把原始 `0x0D` 当帧尾；合法转义帧内不会出现未转义的特殊字节。
- 完整候选帧由原 `unpack_frame()` 校验；假 `AA55`、坏 CRC、非法转义等失败时只丢当前候选首字节并继续查找下一 `AA55`，不会像旧实现那样可能吞掉后面的有效命令。
- 缓冲达到协议最大长度仍无帧尾时丢弃候选首字节重同步；有帧尾但长度/CRC 错误同样重同步。测试覆盖逐字节分片、粘包、前导噪声、尾部悬空 `AA/AA55`、坏 CRC 后紧跟有效帧、合法非 1 字节 payload 后跟有效帧。

## 5. 时序小结

| 项目 | 行为 |
|---|---|
| 数字/UNKNOWN 采样 | DIGIT 两个状态，每次尝试后约 100 ms 下一次；有效/无效都占一次节拍，无补发突发 |
| READY | 仅 `DIGIT_READY`；首次有效 digit 写出后立即一帧，此后约 200 ms 一帧；写失败也进入下一 200 ms 周期 |
| START_ACK | 收到可接受的 START 当轮立即发；重复 START 重发；不节流、不排队 |
| 灯色/未知 | LIGHT 下每处理完一帧立即发一次；频率取决于相机/图像处理；单次同色也照发 |
| reset 后首个数字采样 | 立即到期；当前帧有效可立即重新锁存并出 READY |
| 调度时钟 | `maix::time::ticks_ms()` 单调毫秒；纯逻辑以 `uint64_t now_ms` 注入，主机可确定性测试 |

## 6. 联调检查清单（视觉侧状态含义）

1. 断电重启：初始化未完成、尚未收到有效数字时，只有 `UNKNOWN`/digit 的数字采样流，没有 READY；START 不回 ACK。小车主板绿色成功灯由电控决定，不由视觉串口单独发颜色。
2. 对准数字 1/2/3 且置信度 ≥65%：先收到对应 digit，紧接着第一帧 READY；移开牌后 UNKNOWN 占采样，但数字锁存不撤销且 READY 继续。
3. 连续多个有效数字不自动改变状态，不出现旧的 ACK/灯色/路线连发。
4. 电控发 `S`：应从 DIGIT_READY 收到 ACK 并随后只看到灯色原始帧；重发 S 每次只多一帧 ACK。
5. 电控发 `N`：先收到专用 `RESET_ACK=AA 33 4E 0D`（不是 START_ACK）；之后不应再有旧 READY/灯色，直到重新出现有效数字才恢复 digit+READY。电控收到 RESET_ACK 后才开新 epoch，仍必须先收到新有效 digit 才接受 READY。
6. 上述均为主机状态机验证；真实串口、相机/模型耗时、全局联调需上板另测。

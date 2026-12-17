# ![Efferent](site/assets/banner.svg)

[![Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-0d746c)](LICENSE)
[![CI](https://github.com/ZacharyZcR/efferent/actions/workflows/ci.yml/badge.svg)](https://github.com/ZacharyZcR/efferent/actions/workflows/ci.yml)
&nbsp; [说明站](https://zacharyzcr.github.io/efferent/zh/) · [English](README.md) · [快速上手](#运行) · [状态](#状态)

**Efferent 是连接 AI 模型与机器人的开放运行时。机器人动作进行中，仍能用语音或文字打断任务。**

“帮我拿一个苹果。”左臂伸了出去。“不对，拿橘子，不要苹果了。”手臂保持姿态，模型重新规划，右臂拿起橘子。

[![Isaac Sim 中用文本打断抓取，从苹果改为橘子](media/demo-redirect.gif)](media/demo-redirect.mp4)

[文本打断](media/demo-redirect.mp4) · [语音回放](media/demo-voice.mp4) · [宇树 DDS](media/demo-dds.mp4) · [录像说明与日志](media/README.md)

> **仅限仿真**。同一份抓取技能已在 Isaac launcher 和宇树 DDS 两个后端跑通。仿真与真机共用接口是目标，Efferent 还没在真机上跑过。

录像与下方实测表来自不同次运行。通常按仿真时间播放，打断到新任务开始及语音播放期间按墙钟原速播放。DDS 录像是第二次尝试，第一次驱动拒绝了直线路径，没能拿起橘子：腕关节顶在限位余量上时，IK 在一个路径点前 1 mm 停住不再收敛，已修复。

## 它是什么

![AI 驱动经 Efferent 运行时连接 Isaac launcher 或宇树 DDS，执行进度回传给模型](site/assets/architecture.svg)

三个回路让机器人边动边听。**模型**调用技能，**运行时**验证计划并持续回报任务进度，**机器人驱动**把目标转成命令并负责保持姿态。

1. **打断**。收到新指令后，当前模型轮次作废，该轮请求的待执行动作不能再启动。
2. **保持**。运行时按 ID 取消正在执行的手臂或夹爪目标，驱动保持当前姿态或夹爪开度。
3. **重规划或继续**。模型收到新指令和被打断的任务信息。旧任务完全退出后，新任务才能开始；若人要求继续，`resume` 在重新校验并获批准后从被打断的步骤继续。

<details>
<summary>停止失败怎么办？谁能批准动作？</summary>

- 取消失败或超时，停止就标为**未确认**。直到目标结束或重试取消成功，所有新动作都会被阻止。某一步失败后留下的目标也一样。
- 若命令失败且机器人失联，任务中止。运行时通知模型，不再发命令，连取消也不发。只有机器人恢复应答且上个目标处理完，才允许新动作。
- 发命令前先验证整个计划。一次回复里有无效调用或多个动作，整批都不执行。任务每次等待后检查取消状态，在途目标一拿到 ID 就取消，不重发已取消的目标——除非人在停止后明确要求继续并经批准（`resume`），此时会从当前姿态重新规划剩余步骤。
- 每个动作都要在 `/dev/tty` 输入新生成的四位码。stdin、脚本和模型都不能批准。没有终端就拒绝所有动作，除非显式加 `--no-approval` 关闭批准。

见[执行器](src/runner.rs)、[会话测试](src/session_tests.rs)和[批准逻辑](src/approval.rs)。

</details>

## 实测数据

以下为单次仿真记录，均用墙钟计时，不能据此比较性能。手臂运动按仿真速度进行。**确认保持**指仿真确认目标已取消，双臂转入保持。此时手臂可能还没静止。

### 文本注入

[剧本](examples/demo.json)在左臂伸出 1.5 秒时注入文本。每种实现各跑一次，不含语音识别和说话结束检测。

| 测量区间 | Python 原型 | Rust v0.1 |
| --- | --- | --- |
| 文本到达 → 确认保持 | 130 ms | 129 ms |
| 文本到达 → 新抓取开始 | 0.88 s | 0.64 s |
| 其中的模型耗时 | 0.74 s | 0.37 s |

两次都是右臂拿起橘子，苹果没被碰过。Rust 这次夹爪读数为 holding，开口 68.8 毫米，真值高度增加了 0.118 米。

Isaac Sim 6.2 + Isaac Lab 3.0，宇树 G1-D 搭配 Dex1 夹爪，约 0.33 倍实时，经 SSH 隧道连接。DeepSeek V4.1 Flash 纯文本一轮 0.4–0.8 秒，带相机图像约 2.2 秒。

### 语音回放 (v0.2)

在第二个仿真实例上每种模式各跑一次，三个实例共用主机，约 0.26 倍实时。两句话均为 MeloTTS 合成的 WAV，按实时节奏播放，没有真人或麦克风。机器人的回答也由语音合成。语音在 WSL2 下的 Intel Core Ultra 9 285K CPU 上运行。 [demo-voice.json](examples/demo-voice.json)

| 测量区间或结果 | 收到文字（默认） | `--hold-on-onset` |
| --- | --- | --- |
| 说完 → 文本到达 | 495 ms | 498 ms |
| 开口 → 确认保持 | 2.92 s | 261 ms |
| 说完 → 确认保持 | 534 ms | 已在保持 |
| 说完 → 新抓取开始 | 1.29 s | 1.73 s |
| 其中的模型耗时 | 0.71 s | 1.19 s |
| 右夹爪抓住橘子时的开口 | 69 mm | 68.8 mm |

开口和说完均由语音检测器估计。默认模式下，纠正语句持续 2.4 秒。两次都没检查苹果位置。单测语音输入时，三段录音各跑三次。说完到出文字耗时 442–498 毫秒，其中识别耗时 32–71 毫秒，另需 0.4 秒静音。开口后 230–254 毫秒报出语音起点。

另见[评测方法](docs/eval.md)和[仿真主机上的 DDS 实测](docs/dds.md#measured)。

## 运行

需要 Rust 1.89 或更新版本。启动 `unitree_sim_isaaclab` launcher，运行 `Isaac-Supermarket-Shopping-Assistant-G1D-Dex1-Joint` 任务，让机器人站在生鲜台前。同一个实例同时只能由一个进程驱动。

运行时只连本机回环地址。仿真在远端时，替换 SSH 地址，在另一个终端保持隧道开启。

```sh
ssh -N -L 18090:127.0.0.1:8090 user@sim-host
```

在仓库根目录编译并进入交互模式。每行输入一句话，遇到批准提示先回答，再输入新指令。

```sh
cargo build --release
./target/release/efferent run --launcher http://127.0.0.1:18090
```

本机 launcher 默认端口为 8090，示例使用转发端口 18090。默认模型为 DeepSeek V4.1 Flash，运行时在启动时从 `~/.pi/agent/auth.json` 读取一次 `deepseek.key`。

重放文本打断剧本时，以下命令会**关闭逐动作批准**，请在旁观察仿真。

```sh
./target/release/efferent run --launcher http://127.0.0.1:18090 \
  --script examples/demo.json --no-approval
```

会话事件写入 `runs/<UTC 时间>.jsonl`。可查看 `person`、`hold`（`ms`）、`start`（`since_utterance_ms`）、`progress` 和 `job`。

<details>
<summary>切换到其他支持工具调用的 OpenAI 兼容 chat 模型</summary>

```sh
./target/release/efferent run --launcher http://127.0.0.1:18090 \
  --provider openai --base-url http://127.0.0.1:8000/v1 --model qwen4-35b-a3b
```

用 `--key auth:<条目>`、`--key env:<变量名>` 或 `--key none`（`openai` 默认值）指定密钥来源。可重复传 `--header` 添加请求头，用 `--extra` 传入 JSON 对象补充请求字段。密钥和请求头都不写日志。

</details>

<details>
<summary>重放离线中文语音</summary>

```sh
scripts/fetch-speech-models.sh
cargo build --release --features speech
./target/release/efferent run --launcher http://127.0.0.1:18090 \
  --script examples/demo-voice.json --no-approval --mouth
```

模型约 420 MB，下载后校验 SHA-256。此重放也会关闭批准。默认收到话语后先请求保持，再让模型理解内容。加 `--hold-on-onset` 可在检测到开口时就请求保持。麦克风、播放、回声过滤和编译说明见[语音文档](docs/speech.md)。

</details>

[用 DDS 运行同一份技能](docs/dds.md) · [用相机找物体](docs/vision.md) · [评测打断](docs/eval.md) · [参与开发](CONTRIBUTING.md)

## 状态

| 部分 | 状态 |
| --- | --- |
| 核心与会话 | Rust v0.1，单个 crate，含任务、取消、保持和进度回报。v0.1 全双工演示在仿真中跑过一次。 |
| 技能 | pick、reach、home（保持夹爪现状）、grip 均可抢占，并支持 `resume` 从断点继续。 |
| AI 驱动 | Model trait 有一个兼容 OpenAI 的 chat 驱动。DeepSeek V4.1 Flash 和自部署的 Qwen4-35B-A3B（vLLM）各跑过一次仿真剧本。会话测试用脚本化模型。尚无实时语音模型驱动。 |
| Isaac launcher | v0.1 的默认 Robot 驱动。HTTP 只连本机，工具使用白名单。 |
| 宇树 DDS（`--robot dds`，可选功能 `dds`） | 动作走宇树 DDS。相机帧来自 teleimager 的 ZMQ 流（与真机同协议，`--camera teleimager:<host>`，仿真跑过一次）或 launcher。物体位置取自仿真真值；也可用视觉模式，相机几何由标定文件和驱动自己的关节状态算出（仿真里苹果 3/3、橘子 3/3）。只接受仿真环境。[驱动报告](docs/dds.md#measured)中修复后的两次演示，同一份抓取技能都拿到了橘子。无碰撞规避。CI 每周及按需构建和测试（从源码编译 CycloneDDS 0.10.5）。见 [docs/dds.md](docs/dds.md) |
| 视觉定位（`--objects vision`） | 头部双目找到物体，腕部相机两个视角细化位置。OWLv2 作为独立的检测进程运行（`tools/detector/`）。仿真 launcher 后端：苹果 5/5、橘子 5/5，同场景用仿真真值各 5/5。仿真里的橘子是剥了皮的，需要给样例图。DDS 后端：苹果 3/3、橘子 3/3，单次抓取约慢 2.3 倍。未在真实相机画面上跑过。见 [docs/vision.md](docs/vision.md) |
| 逐动作批准 | 终端验证码，已做单元测试。仿真演示用 `--no-approval` 关闭了批准。 |
| 离线语音 | 可选 `speech` 功能。Silero VAD、Paraformer 和 MeloTTS 在 CPU 上处理中文。Linux 测试及两次仿真使用合成 WAV。未测真人麦克风或 macOS。仅按文本过滤回声，无声学回声消除。暂不支持 Windows 音频。 |
| 打断评测 | `efferent-eval` 通过 launcher 在 Isaac 中用固定中文文本测停止、取消、改目标和恢复。仅用 DeepSeek V4.1 Flash。 |
| 底盘 | 仅限仿真，无障碍检测，速度 ≤ 0.1 m/s。`drive` 先原地转向再直行（每次 ≤ 0.5 m、≤ 90°），两个后端都支持：经 launcher 时每段速度命令最长 0.5 s 机器人时间；走 DDS 时发 `rt/cmd_vel_no_limit`，按里程计闭环。停止或新的 drive 会让它刹车。手臂或夹爪在动时不能开，开动时手臂保持不动。每个后端在仿真中各测过一次。 |
| 真机 | 计划中。还没在宇树真机上运行过。 |

**Efferent 是研究软件，没有安全认证，不适用于生产线。**

## 为什么用 Rust

延迟主要来自模型和语音停顿。驱动回路需要限制抖动，避免垃圾回收停顿。所有权和穷尽匹配有助于检查驱动与批准逻辑，Rust 也能直接调用厂商的 C 和 C++ SDK。

## 路线图

1. 让同一份技能只改配置就能切到宇树真机。DDS 手臂控制目前仅限仿真。
2. 在离线中文语音的基础上，增加实时语音驱动、声学回声消除和更多语言。
3. 复现停止、取消、改目标和恢复。已有评测工具，目前只覆盖仿真中的文本注入。
4. 探索 OPC UA、PLC 和机械臂控制器等工业接口，尚未开始。

## 相关工作

Efferent 关注可抢占技能、进度回报，以及模型与机器人驱动之间的保持约定。以下工作涉及相近的问题。

- [Gemini Robotics streaming](https://ai.google.dev/gemini-api/docs/robotics-streaming) · 实时语音调用机器人函数
- [ELLSA](https://arxiv.org/abs/2510.16756) · 仿真中的全双工交互
- [Hi Robot](https://arxiv.org/abs/2502.19417) · 策略层的任务中途纠正
- [DimOS](https://github.com/dimensionalOS/dimos) · 机器人操作系统
- [OM1](https://github.com/OpenMind/OM1) · 硬件抽象层
- [dora-rs](https://github.com/dora-rs/dora) · 数据流中间件
- [RAI](https://github.com/RobotecAI/rai) · 支持语音的 ROS 2 智能体

## 许可证

[Apache-2.0](LICENSE)

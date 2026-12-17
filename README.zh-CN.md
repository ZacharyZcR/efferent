# Efferent

**介于 AI 模型和机器人之间的开放运行时：仿真和真机用同一套接口，每个动作都可以打断。**

[English](README.md)

> **状态：早期。** Rust 运行时（v0.1）已在仿真里端到端跑通，目前只有一个仿真后端，跑过两个模型（DeepSeek V4.1 Flash 和自部署的 Qwen4-35B-A3B）。还没有在真机上跑过。见[状态](#状态)。

## 它是什么

Efferent 夹在"会听、会看、会说的模型"和"会动的硬件"之间：

```
  AI 驱动                       Efferent 运行时                      机器人驱动
 ─────────────          ─────────────────────────────────        ─────────────────────
  实时语音模型    ──▶    技能 = 可抢占的后台任务            ──▶     宇树（DDS）
  视觉大模型      ◀──    执行进度持续回报给模型             ◀──    Isaac Sim / Isaac Lab
  自己的策略             安全闸门：批准、停止、保持                 更多 SDK（计划中）
```

- **两头都不绑定。** 模型和机器人 SDK 都是驱动。运行时不假定厂商、模型或仿真器。
- **仿真器只是后端，不是产品。** Isaac Sim 是第一个后端。同一份技能代码，改配置而不是改代码，就能对真机运行（目标）。
- **全双工。** 机器人动着的时候人可以打断，用语音（可选的离线中文语音输入输出）或打字都行，机器人不用等自己这一轮做完才听。
- **打断即保持。** 人一打断，当前动作被取消，机器人保持姿态——不是简单地停发命令；被取消的目标永远不会重发。
- **安全是接口的一部分。** 可抢占技能、逐动作批准、停止永远优先，都是一等概念，不是外挂。

## 实测数据

仿真里的两次运行：一次是 Python 原型，一次是 Rust 运行时 v0.1。它们证明回路能通，不是基准测试。

| | |
|---|---|
| 环境 | `unitree_sim_isaaclab` 任务 `Isaac-Supermarket-Shopping-Assistant-G1D-Dex1-Joint`（宇树 G1-D + Dex1 夹爪），Isaac Sim 6.2 + Isaac Lab 3.0，约 0.33 倍实时。运行时经 SSH 隧道连到仿真。 |
| 模型 | DeepSeek V4.1 Flash；纯文本一轮 0.4–0.8 秒，带相机图像一轮约 2.2 秒 |
| 剧本 | "帮我拿一个苹果。"左臂伸向苹果 1.5 秒时："不对，拿橘子，不要苹果了。"（[examples/demo.json](examples/demo.json)） |
| 输入 | 打断是以文本送入的。语音识别和判断说话结束的时间不在这些数字里。 |
| 打断 → 确认保持 | 原型 130 毫秒，Rust 129 毫秒：从文本到达运行时，到仿真确认手臂目标已取消、双臂转入保持。不是手臂实际静止所需的时间。 |
| 打断 → 新计划开始执行 | 原型 0.88 秒，Rust 0.64 秒：从文本到达运行时，到新的抓取任务开始。其中模型一轮分别为 0.74 秒和 0.37 秒。 |
| 结果 | 两次都是右臂抓起橘子。夹爪读数（Rust 这次：holding，开口 68.8 毫米）和物体真值高度（Rust 这次：抬高 0.118 米）都确认抓住；苹果没被碰过。 |

录像之后补上。时间是墙钟时间；手臂运动本身按仿真速度进行。

### 用嘴说代替打字（v0.2）

同一个 demo 在第二个仿真实例上又跑了两次：两句话都经离线“耳朵”送入（[examples/demo-voice.json](examples/demo-voice.json)），机器人的回话由“嘴”合成。语音是 MeloTTS 合成的，从 wav 文件按实时节奏送进耳朵：没有真人，也没有麦克风。三个仿真实例共用一台主机（约 0.26 倍实时）。语音跑在运行时所在机器的 CPU 上（Intel Core Ultra 9 285K，WSL2）。开口、说完的时刻是语音检测的估计值；“确认保持”的含义同上。

| | 识别出文字时保持（默认） | 一开口就保持（`--hold-on-onset`） |
|---|---|---|
| 说完 → 文本到达运行时 | 495 毫秒 | 498 毫秒 |
| 开口 → 确认保持 | 2.92 秒（这句话本身 2.4 秒） | 261 毫秒 |
| 说完 → 确认保持 | 534 毫秒 | 说完前已在保持 |
| 说完 → 新的抓取任务开始 | 1.29 秒（模型一轮 0.71 秒） | 1.73 秒（模型一轮 1.19 秒） |
| 结果 | 右臂拿着橘子（夹爪：holding，69 毫米） | 右臂拿着橘子（夹爪：holding，68.8 毫米） |

这两次没有检查苹果的位置。只测耳朵：三段录音各跑三次，说完到出文字 442–498 毫秒，其中识别 32–71 毫秒，其余是判定说完所需的 0.4 秒静音；开口后 230–254 毫秒报出“有人开口”。

## 工作方式

三个回路，各管一件事：

1. **慢回路：模型。** 看相机画面、听语音、调用技能、回话。模型的一轮随时可以作废。
2. **中回路：技能。** 技能是先验证过的计划，作为后台任务运行，边跑边回报进度，可被抢占。
3. **快回路：机器人驱动。** 把目标变成控制命令，并负责"保持"。

人在动作中说话时，顺序固定：

1. 作废当前模型轮次，让它没机会再发出过期动作。
2. 取消正在执行的目标，机器人保持。
3. 把人说的话和机器人刚才在做什么交给模型，让它重新规划。

Rust 运行时强制执行的规则（每条都有对着假机器人的单元测试）：

- 发出第一条命令前，先验证整个计划。模型一次回复里有一个工具调用不合法，或者动作超过一个，这次回复里什么都不执行。
- 每次等待之后，先检查是否已取消，再发下一条命令。停止时按 id 取消该任务自己的目标；还在途中的目标，id 一回来就取消。被取消的目标永远不会重发。
- 被取消的任务完全退出后，新任务才开始，避免旧任务迟到的命令抢占新目标。
- 被作废的模型轮次请求的动作，都不会开始。
- 机器人没有确认的停止（取消失败或超时）报告为"未确认"，不说成已保持；在运行时确认该目标已结束、或重新取消成功之前，任何新动作都不会开始。某一步失败后留下的目标取消不掉时，也是这样。
- 命令失败、而且机器人或仿真也不再应答时，任务中止（aborted）：之后什么都不发，连取消也不发；在它重新应答之前，动作一直被阻止。运行时会告诉模型，由模型告诉人。
- 批准只来自模型写不到的通道：控制终端（`/dev/tty`），每个动作一个新的四位码。stdin 和剧本永远不能批准；没有终端，所有动作都被拒绝。只有显式传 `--no-approval` 才关闭批准。

## 运行

需要 Rust（stable），以及运行着超市任务、机器人站在生鲜台前的 `unitree_sim_isaaclab` launcher。运行时只连本机的 launcher；远程的用端口转发：

```sh
ssh -N -L 18090:127.0.0.1:8090 <仿真主机>
cargo build --release
./target/release/efferent run --launcher http://127.0.0.1:18090                      # 每行输入一句话
./target/release/efferent run --launcher http://127.0.0.1:18090 --script examples/demo.json --no-approval
```

模型也是驱动。默认是 DeepSeek V4.1 Flash，key 在启动时从 `~/.pi/agent/auth.json`（`deepseek.key`）读一次。任何支持 tool calling 的 OpenAI 兼容 chat 接口都能这样接上：

```sh
./target/release/efferent run --launcher http://127.0.0.1:18090 \
  --provider openai --base-url http://127.0.0.1:8000/v1 --model qwen4-35b-a3b
```

`--key` 指定 key 的来源：`auth:<条目>`（`~/.pi/agent/auth.json` 里的条目）、`env:<变量名>` 或 `none`（`openai` 的默认值）。`--header 'Name: value'` 加请求头（可重复），`--extra '<JSON 对象>'` 往每个请求体里加字段（比如 vLLM 上的 `'{"chat_template_kwargs":{"enable_thinking":false}}'`）。key 和请求头都不写日志。

事件写到 `runs/<UTC 时间>.jsonl`：`person`、`hold`（`ms` 为距说话的毫秒数）、`start`（`since_utterance_ms`）、`progress`、`job`、`stale`、`model`、`tool`、`say`。

### 用嘴说

可选、离线、纯 CPU；细节见 [docs/speech.md](docs/speech.md)（英文）。先下载一次模型（约 420 MB，校验 sha256），再带 `speech` feature 构建：

```sh
scripts/fetch-speech-models.sh                  # 默认放到 ~/.cache/efferent/models
cargo build --release --features speech         # 会下载 sherpa-onnx 预编译库；代理要用 HTTP，不支持 SOCKS

# 只测麦克风和延迟，不连机器人、不调模型
./target/release/efferent listen --ear-cmd "parecord --raw --format=s16le --rate=16000 --channels=1"     # Linux
./target/release/efferent listen --ear-cmd "ffmpeg -loglevel quiet -f avfoundation -i :0 -ac 1 -ar 16000 -f s16le -"  # macOS

# 对机器人说话，并听它回答
./target/release/efferent run --launcher http://127.0.0.1:18090 \
    --ear-cmd "parecord --raw --format=s16le --rate=16000 --channels=1" --mouth-cmd paplay           # Linux
./target/release/efferent run --launcher http://127.0.0.1:18090 \
    --ear-cmd "ffmpeg -loglevel quiet -f avfoundation -i :0 -ac 1 -ar 16000 -f s16le -" --mouth-cmd afplay  # macOS

# 用录音重放 demo：wav 走的是同一只耳朵
./target/release/efferent run --launcher http://127.0.0.1:18090 --script examples/demo-voice.json --no-approval --mouth
```

任何一句话都会先让机器人保持，再去看说了什么，所以“停下”被听错也照样会停。`--hold-on-onset` 在一开口、还没识别出字时就保持。`--barge-in filter|off|on` 决定机器人自己说话时听到的声音怎么处理（默认：像它自己回声的就丢掉）。音频暂不支持 Windows。

交互模式下，人说话和批准提示共用一个终端；动作请求批准时，先回答提示再说新的话。被当作说话读走的一行永远不能批准，只会撤回这次请求。

## 状态

| 部分 | 状态 |
|---|---|
| 全双工回路（作废 → 保持 → 重规划） | Rust v0.1，仅仿真，跑过一次 |
| 带进度回报的可抢占技能（pick、reach、home、grip） | Rust v0.1，仅仿真；仿真运行里只用到了 pick |
| Isaac Sim 后端（`unitree_sim_isaaclab`） | Rust v0.1，经它的 HTTP launcher（只连本机，工具白名单） |
| Rust 运行时核心（任务、取消、保持、进度） | v0.1，单个 crate |
| 驱动接口，机器人侧 | 一个 Rust trait，一个驱动（Isaac launcher） |
| 驱动接口，AI 侧 | 一个 Rust trait（`Model`），一个 OpenAI 兼容 chat 驱动，命令行配置。演示剧本经它在仿真里分别用 DeepSeek V4.1 Flash 和自部署的 Qwen4-35B-A3B（vLLM）各跑过一次。会话流程有针对脚本化假模型的单元测试。还没有实时语音驱动 |
| 逐动作批准 | 已实现（终端验证码）；有单元测试，仿真运行里没用（`--no-approval`） |
| 底盘移动 | 只有 Python 原型有；它的停止需要单独设计 |
| 宇树真机 | 计划中 |
| 实时语音输入输出 | 可选 feature `speech`：离线中文“耳朵”（Silero VAD + Paraformer）和“嘴”（MeloTTS），纯 CPU。只在 Linux 上、用 wav 文件里的合成语音测过（单元测试和两次仿真运行）；还没有真人对着麦克风测过，也还没在 macOS 上跑过（上面的 macOS 命令未经验证）。没有声学回声消除（机器人自己的声音按文本过滤）。 |
| 打断评测集 | 计划中 |

## 为什么用 Rust

不是为了快。这个回路的延迟主要在模型和语音停顿上，不在运行时。用 Rust 是因为：

- 快回路需要有上界的抖动，不能有垃圾回收停顿，边缘板子上也一样。
- 安全闸门和驱动是出错代价最大的地方，所有权和穷尽匹配在这里有用。
- 厂商机器人 SDK 是 C/C++，Rust 可以直接调。

## 路线图

1. Rust 核心：任务模型、取消、保持、进度流、批准闸门。（Isaac 后端上 v0.1 已完成。）
2. 基于宇树 DDS 的 Isaac Sim 后端，让仿真和真机说同一种协议。
3. 同一个技能跑在宇树真机上，只改配置切换。
4. 实时语音驱动。（v0.2：离线中文耳朵和嘴；回声消除和更多语言还没做。）
5. 可复现的打断评测：停止、取消、改目标、恢复。
6. 工业接口（OPC UA、PLC、机械臂控制器）。尚未开始。

Efferent 是研究软件，没有安全认证，不适用于生产线。

## 相关工作

实时跟机器人说话、在任务中途纠正它，已经有人做过。我们在这些工作之上，区别如下：

- [Gemini Robotics streaming](https://ai.google.dev/gemini-api/docs/robotics-streaming)：实时语音模型调用机器人函数；插话时机器人怎么办留给应用自己处理。Efferent 就是把这一层做成可复用的运行时。
- [ELLSA](https://arxiv.org/abs/2510.16756)（及 ELLSA-Bench）：端到端全双工听、看、说、做，在仿真里。它是模型；Efferent 是运行时，可以承载这类模型。
- [Hi Robot](https://arxiv.org/abs/2502.19417)：在策略层级内部处理任务中途的纠正。
- [DimOS](https://github.com/dimensionalOS/dimos)：用自然语言控制机器人的 agent 操作系统（Python）。
- [OM1](https://github.com/OpenMind/OM1)：机器人的模块化 AI 硬件抽象层（Go）。
- [dora-rs](https://github.com/dora-rs/dora)：面向 AI 机器人的 Rust 数据流中间件。更可能是 Efferent 底下的传输层，而不是竞品。
- [RAI](https://github.com/RobotecAI/rai)：基于 ROS 2、不绑定厂商的 agent 框架，支持语音。

我们补的那一块很窄：技能作为可抢占任务运行并向全双工模型流式回报进度；"打断即保持"作为控制契约；从桌面 Agent 搬来的批准和停止规则；仿真和真机走同一条路径。

## 许可证

[Apache-2.0](LICENSE)

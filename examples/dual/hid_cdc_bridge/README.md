# 双路：HID device + CDC device（输入桥）

一颗芯片上同时跑两个 USB **device** 控制器：

```
 控制 PC ──USB1──► FSDev（port 0）──► TinyUSB device 栈 ──► HID：键盘 + 指针 ──► 目标主机
         ──USB2──► USBFS（port 1）──► USBFS DCD + mini CDC-ACM ──► 帧 ──► 驱动上面的 HID 侧
```

PC 往 CDC 口写 12 字节帧，固件把它们变成另一个口上的 HID 报告，于是目标机器
会看到一个键盘、一个绝对坐标指针、一个相对坐标指针，以及一个系统控制输入设备。

## 为什么需要两套栈

TinyUSB 的 device 栈是单实例的（`src/device/usbd.c` 只保存一个
`_usbd_rhport` 和一套 class driver 状态），无法同时服务两个 device 控制器。
因此本示例运行：

- **TinyUSB 的 device 栈**在 port 0（FSDev）上提供 HID，以及
- 一个 **mini CDC-ACM 栈**（`src/usbfs_cdc.c`：描述符、标准与 class 请求、
  两个批量端点、环形缓冲）在 port 1（USBFS）上，底层是 TinyUSB 自己的
  USBFS 控制器驱动的一份拷贝（`src/usbfs_dcd.c`，来自
  `src/portable/wch/dcd_ch32_usbfs.c`，符号加 `usbfs_dcd_` 前缀）。

port 1 上新写的只有枚举和 CDC class 部分：`usbfs_dcd.c` 里的控制器处理就是
上游文件，所以 port 1 一直到寄存器访问都是经过验证的代码。第一版用的是裁剪过
的 WCH `SimulateCDC` 驱动，结果在这块板上永远发不出数据：主机轮询数据 IN
端点，收到的永远是 NAK（usbmon：成千上万个 NAK，零次传输），甚至在调试器里
手动挂一个传输也不行；而 TinyUSB 的驱动在同一块板、同一个口、同一台主机上
就能发送。

USBFS 中断向量（`USBHD_IRQHandler`）由 BSP 持有，两个角色通过
`hw/bsp/ch32v20x/family.c` 导出的 weak `usbfs_isr_hook()` 共享它——其他构建
里为空，本示例中覆盖它。DCD 把事件推进一个小队列，由 `usbfs_cdc_task()`
取走，所以中断里除了寄存器处理没有别的 USB 工作；`src/usbfs_mini.h` 是两者
之间的接口。

## 线路协议

小端、定长（中文协议参考：[PROTOCOL.zh-CN.md](PROTOCOL.zh-CN.md)）：

| offset | size | 字段 |
|---|---|---|
| 0 | 2 | header：`0x8257` 键盘，`0x8357` 绝对鼠标，**`0x8557` 相对鼠标**，**`0x8657` 系统键** |
| 2 | 8 | 负载 |
| 10 | 2 | tail：`0x0900` |

线上字节上，header/tail 分别是 `57 82` / `57 83` / `57 85` / `57 86` 和
`00 09`。前两个沿用上一代 ESP32 产品的格式，那套格式里还有一个仅按钮的鼠标帧
（`0x8457`，`57 84`）：该帧已**移除**，因为每个鼠标帧本来就带按钮位图，
点击不需要单独成帧（见 **鼠标负载**）。仍发送 `0x8457` 的上位机软件照常
工作，只是点击会被丢弃——解析器把这个 header 当作噪声拒绝。

设备 → 主机的帧用 `0x8757`（状态），主机用 `0x8758` 轮询（查询）；两者都在
下文 **状态帧** 中描述。

### 键盘负载（`data[0..7]`）

| offset | type | 含义 |
|---|---|---|
| 0 | u8 | modifier（bit0 LCtrl … bit7 RGUI） |
| 1 | u8 | 保留，0 |
| 2…7 | u8[6] | HID keycode，0 = 空槽 |

### 鼠标负载（`data[0..7]`）

| offset | type | 含义 |
|---|---|---|
| 0 | u8 | 按钮：bit0 左键，bit1 右键，bit2 中键（HID 描述符声明了 5 个键，只定义了这 3 个） |
| 1 | u8 | 填充，0 |
| 2…3 | i16 | X：绝对坐标 0…4096（`0x8357`）或增量（`0x8557`） |
| 4…5 | i16 | Y：约定同 X |
| **6** | **i8** | **滚轮（垂直），每帧相对增量** |
| **7** | **i8** | **平移（水平），每帧相对增量** |

固件应用的规则：

- **位置**：`x`/`y`（0…4096）映射到 HID 报告描述符的 0…32767 绝对范围
  （`×8`，带钳位）。
- **点击**：不存在仅按钮帧，因为按钮位图随每个鼠标帧一起发送。两种点击方式，
  都是用一帧按下加一帧释放：
  - `0x8557` 且 `dx`/`dy` = 0、只有按钮变化，**不需要位置**；光标停在目标
    操作系统当前所在处。主机不跟踪绝对指针时用这种方式。
  - `0x8357` 重复上一个绝对帧的位置也能原地点击，但要求主机跟踪该位置：
    `x`/`y` 都为 0 表示角落，而不是"指针当前所在处"。
  - 按下和释放必须发给**同一个**指针：绝对设备和相对设备各自维护独立的
    按钮状态。
- **仅滚轮帧**：`x`/`y` 都为 0 但携带 wheel/pan 的 `0x8357` 帧保持上一个
  位置——否则每次滚动指针都会跳到角落。
- **Wheel/pan** 是增量。一个 HID 报告（1 ms 间隔）发出之前可能已收到多帧，
  所以它们会累加并饱和到 ±127，报告真正发出后清零。
- 旧 ESP32 固件在线上带着这两个字节却丢弃了它们（其报告描述符没有 wheel
  usage），所以滚轮在那时从未生效。

### 系统键负载（`data[0..7]`，header `0x8657`）

| offset | type | 含义 |
|---|---|---|
| 0 | u8 | `0` 释放，`1` 关机，`2` 睡眠，`3` 唤醒 |
| 1…7 | u8 | 填充，0 |

系统键是瞬时的：固件发出按下报告后，会在下一个毫秒自动发出释放报告，所以
主机只需发送 `code`，不必跟踪按键抬起。

### 相对指针（`0x8557`）

`x`/`y` 是设备单位下的增量，不是位置：目标操作系统自己移动光标。增量跨帧
累加，并按每个毫秒拆成一个报告（每轴每报告最大 ±127），所以主机发送速度
快过 1 kHz 端点也不会丢位移。

增量为零、只有按钮位图变化就是一次普通点击：该帧仍然产生一个报告，按钮
按下（及其释放）不带任何坐标就到达目标。

相对指针位于**第二个 HID 接口**上。Linux 的 hid-input 会忽略同一设备上已经
映射过的 HID usage，而绝对集合已经占用了 `Wheel(0x38)`；两者放在同一个接口
上会悄悄丢掉相对滚动。拆成两个接口也让系统控制键拥有自己的输入设备。

帧由字节流解析器重新同步：扫描合法 header 并校验 tail，不匹配就丢掉一个
字节重试，所以丢失或垃圾字节最多损失一帧。

### 状态帧（`0x8757`，设备 → 主机）

反方向只承载状态。发生状态变化（键盘 LED 状态、主机电源状态、DTR/RTS）时
发送 12 字节 `0x8757` 帧，主机用 `0x8758` 询问时也会发送，并原样回显其
`token` 字节。打开或关闭端口也算一次变化（DTR 边沿），端口第一次出现同样
算，所以新的读取方总能立刻收到一帧。

**没有心跳**：没有事情发生就不发送，安静的链路是正常的，`uptime` 是最后
一个事件的时间戳而不是存活计数。想要当前状态的主机发送查询（实测往返
约 0.1 ms）。在板上实测：打开端口恰好产生一帧，空闲 7 s 不产生任何帧，
每个 DTR/RTS 边沿和每次查询各产生一帧，RTS 为低时发出的五次查询全部得到
应答。

| offset | size | 字段 |
|---|---|---|
| 0 | 2 | header `0x8757`（`57 87`） |
| 2 | 1 | state：0 未挂载，1 活动，2 挂起 |
| 3 | 1 | 已配置的 HID 接口数（0 或 2） |
| 4 | 2 | 构造该帧时刻的 uptime 秒数（约 18 h 回绕） |
| 6 | 1 | flags：bit0 = DTR，bit1 = RTS，由主机设置 |
| 7 | 1 | 键盘 LED：bit0 num，bit1 caps，bit2 scroll，bit3 compose，bit4 kana |
| 8 | 1 | token，从查询回显 |
| 9 | 1 | 保留 |
| 10 | 2 | tail `0x0900`（`00 09`） |

`flags` 的 bit1 是新加的：它报告主机自己的 RTS 线，固件只记录、从不用它
做门控（DTR/RTS 保持低电平的主机照样能收到一切）。只读 bit0 的旧上位机
软件不受影响。CTS **不**上报：`SET_CONTROL_LINE_STATE` 没有让设备读取它的
位，`SERIAL_STATE` 通知里也没有，而 Linux 的 `cdc_acm` 把 `TIOCM_CTS`
硬编码为常开——上报 CTS 位就是虚构。

`leds` 是主机自己的键盘 LED 输出报告（键盘集合声明的 5 位报告）：
`tud_hid_set_report_cb()` 保存它，`tud_hid_get_report_cb()` 用保存的值应答
主机的 `GET_REPORT`，位图变化会变成一个状态事件。第一个报告在挂载后立刻
到达（num lock 亮），每次切换打印一行日志：

```
[8011] hid: leds num=1 caps=1 scroll=0
[9758] hid: leds num=1 caps=0 scroll=0
```

### 状态查询（`0x8758`，主机 → 设备）

| offset | type | 含义 |
|---|---|---|
| 0 | 2 | header `0x8758`（`58 87`） |
| 2 | 1 | token，在 `0x8757` 应答中回显 |
| 3…9 | u8 | 填充，0 |
| 10 | 2 | tail `0x0900`（`00 09`） |

因为没有事情发生就不发送，想要当前状态的主机需要主动查询：
`tools/cdc_tui.py`（`t` 键）会计时往返，`tools/bridge_check.py` 用这种方式
探测 Num Lock 状态，并重试切换，因为主机有时会把两次快速按下合并成一个
报告。

## 构建

```bash
cd examples/dual/hid_cdc_bridge
make BOARD=nanoch32v203 all
# or: cmake -B build -DBOARD=nanoch32v203 -G Ninja . && cmake --build build
```

```bash
make BOARD=nanoch32v203 flash      # wlink
# or, with the WCH fork of OpenOCD (stock OpenOCD has no wlinke adapter):
make BOARD=nanoch32v203 flash-openocd-wch OPENOCD=/path/to/wch-openocd
```

纯 OpenOCD 复位使用同一份配置：
`openocd -f hw/bsp/ch32v20x/wch-riscv.cfg -c "init; reset; exit"`。

本示例只支持 CH32V20x（`only.txt`：`mcu:CH32V20X`），因为它需要该系列的两个
device IP（FSDev 和 USBFS）；`nanoch32v203` 是开发和实测所用的板子。

### 必需的 BSP 改动（`hw/bsp/ch32v20x/family.c`）

本示例需要示例目录之外的一处小改动。启动向量表把 USBFS 中断命名为
`USBFS_IRQHandler`（`ch32v20x.h` 把 `USBHD_IRQHandler` 别名到它），而 BSP
持有该向量，所以 `family.c` 导出一个 weak 钩子，由本示例的 mini CDC DCD
覆盖：

```c
// hw/bsp/ch32v20x/family.c
void usbfs_isr_hook(void);

__attribute__((weak)) void usbfs_isr_hook(void) {
}

__attribute__((interrupt)) __attribute__((used)) void USBHD_IRQHandler(void) {
  usbfs_isr_hook();

  // one SystemView span for both roles' self-wrapped handlers (tu_sysview_isr_enter)
  TU_SYSVIEW_ISR_ENTER();
  ...
```

对其他所有板卡和示例，这个钩子为空，所以可以无条件留在 BSP 里。**没有它，
本示例根本无法枚举**：`PORT=0` 构建（`CFG_TUD_WCH_USBIP_USBFS=0`）中向量体
是空的，于是 `usbfs_cdc_init()` 打开了 USBFS 中断却没人清 `INT_FG`；挂起的
中断饿死主循环，连 HID 口（FSDev）都得不到处理。把示例目录拷到一个
`family.c` 缺少该钩子的树上，就能精确复现这一现象——`USBFS_IRQHandler`
只剩一条 `mret`。

> **修改配置后要干净构建**：make 路径不跟踪头文件依赖，用 `CFG_TUD_HID=1`
> 编出的陈旧对象会让第二个 HID 接口注册时 `hidd_open` 断言。修改
> `src/tusb_config.h` 后请删除构建目录。

## 使用

1. 把 **USB1** 插入控制 PC（也是运行脚本的那台）。
2. 把 **USB2** 插入目标机器。
3. 在控制 PC 上，CDC 口显示为 `/dev/ttyACM*`
   （VID:PID `cafe:4001`，"TinyUSB CDC Bridge"，序列号 `203C10002`）；*同一
   台 PC* 的 HID 侧是 `cafe:4004`（"TinyUSB HID Bridge"，序列号
   `203C10001`）——不同的 product 字符串和序列号，让 `lsusb` / 设备管理器
   能区分二者（这只用于测试——生产环境中 HID 线接目标机）。
4. 发送帧，例如用 `tools/bridge_check.py`：

```bash
./tools/bridge_check.py /dev/ttyACM2
```

两个指针都叫 "<product> Mouse"，所以测试按能力区分它们：带 `ABS` 轴的是
绝对指针。系统键检查会抓取（`EVIOCGRAB`）输入设备，所以测试运行不会把
主机电源关掉。

### 交互式 TUI

```bash
./tools/cdc_tui.py            # auto-detects the cafe:4001 CDC port
./tools/cdc_tui.py --selftest # no UI: inject a few frames, then query the state
```

`--selftest` 会在每个注入帧之后跟一个 `0x8758` 状态查询，因为状态帧是事件
驱动的，单纯的"什么都没来"不能证明 IN 通道仍然可用。

两种模式，用单键切换（命令行上不输入任何字符）：

| 模式 | 按键行为 | 如何进入 |
|---|---|---|
| `COMMAND` | 按键是热键：方向键移动相对指针，`[` / `]` 相对指针左/右键（按下，50 ms 后释放——终端无法报告按键释放），`m` 绝对坐标居中，`w`/`s` 滚轮，`r` 分八步回到左上角，`c` Caps Lock，`p`/`l`/`k` 关机 / 睡眠 / 唤醒，`t` 状态查询，`i` 最后一个状态帧的原始 hex，`:hex` / `:abs` / `:rel` 原始命令，`q` 退出 | 启动默认，`Ctrl-]` |
| `TYPING` | 按键转发给 HID 口上的机器：字母、大写（自动加 shift）、数字、标点、Enter / Tab / Space / Backspace、方向键。这里热键关闭，所以 `m`、`w`、`q` 会被输入而不是当命令 | `Ctrl-]`；用 `Ctrl-]` 或 `Esc` 离开 |

当前模式显示在标题栏，右侧的按键列表始终描述当前模式。每个返回的状态帧都会
在日志区解码（状态、接口数、uptime、DTR/RTS、LED）。切换键用 `Ctrl-]`
（`0x1d`，单字节）而不是功能键，因为 VS Code 这类 IDE 会在终端看到 `F1`
之前截走它；在会转发 `F1` 的终端里 `F1` 依然可用。`Esc` 只退出 `TYPING`；
在 `COMMAND` 中它（和 `q` 一样）直接退出。

> **供电注意**：两个 Type-C 口直连芯片。两根线接到**不同**机器时，5 V VBUS
> 会相遇。HID 侧请使用不带 VBUS 的线或加隔离器。两个口接同一台 PC 是安全的。

## 目录布局

| 文件 | 作用 |
|---|---|
| `src/main.c` | 桥接策略：CDC → HID、报告节奏、LED、状态帧、USART1 日志 |
| `src/bridge_protocol.c` | 12 字节帧解析 / 重新同步 |
| `src/usb_descriptors.c` | HID：键盘 + 绝对鼠标（interface 0），相对鼠标 + 系统控制（interface 1） |
| `src/usbfs_cdc.c` | 第二个控制器上的 mini CDC-ACM：描述符、请求、环形缓冲、串行化 TX 泵 |
| `src/usbfs_dcd.c` | TinyUSB 的 WCH USBFS 控制器驱动，拷贝并重命名为 `usbfs_dcd_*` |
| `src/usbfs_mini.h` | DCD 拷贝与 mini 栈之间的接口（事件进、端点调用出） |
| `tools/bridge_check.py` | 主机侧验收测试（键盘、两种指针、点击、滚轮、系统键、LED 回读、重同步；Linux，需要 `input` 组；`--no-evdev` 只发帧） |
| `tools/cdc_tui.py` | 交互式 TUI（COMMAND / TYPING 模式）与 `--selftest` |
| `PROTOCOL.zh-CN.md` | CDC 链路的中文协议参考 |

一切都在 `main()` 的一个循环里，按以下顺序运行：

```c
tud_task();       // HID stack on port 0
usbfs_cdc_task(); // port 1: enumeration events, then the serialized TX pump
cdc_rx_task();    // CDC bytes -> frames -> HID state
hid_tx_task();    // at most one pending report per pass, remote wakeup if suspended
status_task();    // HID-side state -> one status frame, only when it changed
log_task();       // USART1 diagnostics
led_blinking_task();
```

## 主机挂起与拔出

CH32V203 的 FSDev 控制器没有 VBUS 检测，它的 DCD 也说明了这一点
（`src/portable/st/stm32_fsdev/dcd_stm32_fsdev.c`：挂起和拔出都会触发 suspend
断言，所以只能报告挂起）。用一台进入睡眠的主机实测的后果：

```
_usbd_dev.suspended = 1, cfg_num = 1, remote_wakeup_en = 1
blink_interval_ms   = 2500          # tud_suspend_cb(), not tud_umount_cb()
```

- 主机睡眠只会给出 `tud_suspend_cb()`；`tud_mounted()` 保持 true，
  `tud_umount_cb()` 永远不会被调用。
- 拔线或主机断电给出同样的挂起事件，而不是卸载，所以应用同样无法区分。
- 因为主机启用了远程唤醒，睡眠期间注入的任何帧都会触发
  `tud_remote_wakeup()`，把总线拉出挂起。

要获得真正的卸载事件，需要把 HID 角色改由 USBFS 控制器
（`USBFS_SR_VBUS_VLD`）驱动而不是 FSDev，或者在应用里加 SOF 超时检查。

## 主机侧串口设置

CDC 链路承载的是二进制帧，所以主机工具必须把端口从**规范模式**（canonical
mode）切到 raw 模式。规范模式下 `read()` 只在行分隔符处返回，而二进制帧几乎
不可能包含分隔符，于是 tty 看起来像卡死：`cat /dev/ttyACM1` 输出一阵后归于
安静，而 `minicom` 却能工作，因为它自己设置了 raw 模式。只关闭流控没有用，
关键是 `-icanon`。

```python
tty.setraw(fd)                                   # no ICANON / ICRNL / OPOST
attrs = termios.tcgetattr(fd)
attrs[2] &= ~termios.CRTSCTS
attrs[0] &= ~(termios.IXON | termios.IXOFF)
termios.tcsetattr(fd, termios.TCSANOW, attrs)
```

**这个问题曾被误判为固件 bug 很久**：故障现象和"设备几秒后停止发送"一模一样，
在找到 termios 设置之前，为此重写了好几次发送泵。后来对分支做 bisect 表明，
每个固件版本在 raw 模式读取下都正常工作。

`tools/cdc_tui.py` 和 `tools/bridge_check.py` 已经这样做了。

### 设备侧说明：状态帧是短包

CDC 数据 IN 端点的最大包长为 64 字节，而状态帧只有 12 字节，所以只有当主机
再发一个 IN token 时，控制器才会把传输报告为完成。因此发送泵串行化在这个
完成事件上（绝不在传输仍存活时重新挂载），并用 1 s 安全阀回收主机已停止
读取的帧，端点不会永远处于 pending。以 raw 模式读取的主机几毫秒内就能完成
一帧，永远不会触发该安全阀。

## 限制

- 键盘是 6 键无冲（`TUD_HID_REPORT_DESC_KEYBOARD`），没有 NKRO。
- 两种指针同时暴露（绝对 report ID 2，相对 report ID 3）；由主机选择。
  没有可协商的模式切换。
- 只映射了三个系统控制键（关机 / 睡眠 / 唤醒）；多媒体键会是另一个
  report ID。
- CDC 栈是 mini 栈：手写描述符和请求处理，通知端点只打开和应答、从不排队
  数据，suspend/resume 只记录、不采取动作。
- Port 1 双向都用 EP2（OUT 在 +0，IN 在 +64）：EP3 的 IN 路径在这颗芯片上
  不可靠，而 DCD 本来就支持双向 EP2。
- 帧到达即应用；鼠标移动会合并成一个 pending 报告，突发不会跑赢 1 ms 的
  中断端点。
- 一次点击是两帧（按下、释放），用任意一种鼠标帧即可，不需要仅按钮帧；
  相对指针那种完全不需要位置。

## USART1 诊断

USART1 @115200 是主机挂起后唯一还活着的日志通道，所以它承载控制链路安静
期间 USB 栈看到的东西：

```
[123456] hid: mounted
[123456] cdc: host opened port (DTR)
[125000] hid: bus suspend
[125004] hid: pending report -> remote wakeup
[125030] hid: bus resume
[125030] hid: system key wake up
[128456] stats: frames=42 reports=40 bad=0 hid=mounted cdc=open caps=0
[128456] cdc-tx: arms=3 done=3 stuck=0 timeout=0 isr_other=0
```

状态变化（`hid:`/`cdc:`）每次只记录一次：挂载/卸载、总线挂起/恢复、CDC 口
打开/关闭、每个系统键按下，以及挂起期间第一个 pending 报告——最后那行就是
远程唤醒的触发。`stats` 每 5 s 打印一次，包含 `caps=`（Caps Lock LED 状态）。
`bad` 统计解析器重同步次数，`cdc-tx` 行是 IN 发送泵的健康状况：`done` 应该
跟上 `arms`，`timeout` 统计安全阀复位次数（主机停止读取），`stuck` 统计挂载
失败。

用睡眠主机实测：主机睡眠 1.3 s 后出现 `hid: bus suspend`，之后没有卸载；
一个唤醒帧产生 pending-report 行，4 ms 后出现 `hid: bus resume`，随后是系统
键本身。

## 实测（nanoch32v203，xpack GCC15.2，两个口接同一台 Linux 主机）

| 检查项 | 结果 |
|---|---|
| 构建（make / cmake） | 21368 B flash（224 K 的 9.3%），7184 B RAM（20 K 的 35.1%） |
| 枚举 | `cafe:4004` **TinyUSB HID Bridge** 与 `cafe:4001` **TinyUSB CDC Bridge**；HID 侧产生 4 个输入设备：Keyboard、Mouse（ABS 0…32767）、Mouse（REL）、System Control |
| 键盘帧 | 在 `/dev/input/eventX` 上看到 `KEY_A` 按下/抬起 |
| 绝对位置 | `2048/4096` → `16384/32767`，`1024/4096` → `8192/32767` |
| 点击，绝对（两个 `0x8357` 帧重复位置） | `BTN_LEFT` 按下，指针不移动 |
| 点击，相对（两个 `0x8557` 帧，零增量） | 相对设备上 `BTN_LEFT` 按下/抬起，无位置状态 |
| 滚轮 / 平移 | `REL_WHEEL` +1 / −1，`REL_HWHEEL` +1，指针不移动（仅滚轮） |
| 一帧内同时滚轮 + 位置 | `REL_WHEEL` 2 **且** `ABS_X/Y` 更新 |
| 相对指针（`0x8557`） | 相对输入设备上的 `REL_X`/`REL_Y` 增量与 `REL_WHEEL` |
| 相对指针，目视 | 在目标 PC 上以 100x100 单位正方形（每边 10 步、每步 10 单位、间隔 100 ms）画两遍并回到起点，无漂移、无跳变 |
| 系统键（`0x8657`，关机） | System Control 设备上 `KEY_POWER` 按下**且**自动释放 |
| 跨机器运行 | HID 口接第二台 PC，CDC 接第一台：一帧 `0x8657 code=1` 让目标睡眠/关机 |
| 跨机器睡眠 + 唤醒 | `code=2` 让目标挂起，`code=3` 将其唤醒——在真实硬件上确认了远程唤醒 + `KEY_WAKEUP` 路径 |
| 挂起时序 | 主机睡眠 1.3 s 后记录 `hid: bus suspend`，之后无卸载；唤醒帧产生 pending-report 行，4 ms 后 `hid: bus resume` |
| 状态通道 | 打开端口恰好一帧，空闲 7 s 无帧，每个 DTR/RTS 边沿和每次查询各一帧，token 被回显，RTS 为低时 5/5 次查询均得到应答 |
| 键盘 LED | 挂载后立刻收到第一个 LED 输出报告（num lock 亮）；Caps Lock 切换先记录 `hid: leds num=1 caps=1 scroll=0`，随后 `caps=0`，并推送一个状态帧 |
| 同上，在当前 `origin/master` 上 | 在上游 master 上重建（只有 family.c 的 `usbfs_isr_hook()`/SystemView 冲突），make + cmake 通过，检查套件（当时 23 项）以及跨机器睡眠 + 唤醒复验通过 |
| 帧跨多次写入 | 正确重组 |
| 一次写入 3 帧 | 全部应用，最后一帧生效 |
| 500 帧突发（6012 B，阻塞写） | 无丢失，最终位置精确 |
| 合法帧前有垃圾 | 一帧之内重新同步 |

尺寸数字来自把状态帧改为事件驱动的那次构建；之后的提交只动了主机工具，
所以它们仍然描述当前固件。行为相关的行是各功能落地时测的，在两个口的台架上
（除非另有说明，两个口接同一台 Linux 主机）。修改固件后用
`tools/code_size.py` 重测尺寸，并重跑 `tools/bridge_check.py`。点击相关的行
需要用两帧形式重跑，因为当时测的仅按钮帧已经移除。

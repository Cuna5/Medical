# TJC8048X270_011R 实时波形界面配置

固件使用 `page0`，启动时先以 9600 波特率发送切换指令，再把屏幕和
STM32 UART4 同步切换到 115200。`Program.s` 中仍须保留
`baud=9600`，不要直接改成 115200。

## page0 控件

| 类型 | 控件名 | 必须属性 | 固件用途 |
|---|---|---|---|
| 曲线波形 | `s0` | **ID=1，通道数至少为1** | 通道0显示自动选中的有效 PPG 轴 |
| 数字 | `n0` | 整数 | 自动选中有效压力轴的脉压，单位 Pa |
| 虚拟浮点 | `x0` | 小数位数=1 | 自动选中有效 PPG 轴的 SpO₂ 估算值，固件传入百分比×10 |
| 文本 | `t_art` | `txt_maxl>=8` | 显示 `STABLE` 或 `MOTION` |
| 按钮 | `b_cun_fwd` / `b_cun_rev` | 按下和弹起事件 | 寸轴前进/后退点动 |
| 按钮 | `b_guan_fwd` / `b_guan_rev` | 按下和弹起事件 | 关轴前进/后退点动 |
| 按钮 | `b_chi_fwd` / `b_chi_rev` | 按下和弹起事件 | 尺轴前进/后退点动 |
| 定时器 | `tm_jog` | `tim=100`, `en=0` | 按住时每 100 ms 重发点动续租帧 |

页面自身的 ID 为 0。创建 `page0` 后，应先创建 `s0`，让 `s0` 成为
ID 1；如果 ID 不正确，用编辑器的控件置顶/置底顺序功能调整。曲线
`add` 指令使用控件 ID，其他数字和文本使用控件名。
六个按钮使用自定义串口帧，不依赖控件 ID，所以布局调整不会
改变电机映射。

固件分别寻找有效的 PPG 轴和压力轴，因此一个血氧传感器和一个压力
传感器即使临时接在不同轴也能显示。若多个轴同时有效，按寸、关、尺
的顺序选择第一路。其他轴未插传感器不会阻止系统进入正常采集状态。

## 推荐布局

- `s0`：`x=20, y=50, w=500, h=260`，通道0建议使用绿色或青色。
- 下方显示一组“脉压 Pa”和“SpO₂ %”。
- `t_art` 放在右上角，静态中文标签写“运动伪影”。
- 血氧标签建议写成“SpO₂ 估算”，完成整机标定后再去掉“估算”。
- 六个按钮放在右侧 3 行×2 列：两列 `x=550/675`，三行
  `y=60/140/220`，每个 `w=110, h=64`。按钮文字依次为
  “寸前进/寸后退、关前进/关后退、尺前进/尺后退”。

## 六按钮串口协议

按钮事件通过 `printh` 发送固定 10 字节：

```text
55 AA 01 <axis> <action> <crc_lo> <crc_hi> FF FF FF
```

- `axis`：`00=寸`，`01=关`，`02=尺`。
- `action`：`00=停止`，`01=前进`，`02=后退`。
- `crc_lo/crc_hi`：前 5 字节的 CRC-16/CCITT-FALSE，低字节在前。
- 逻辑“前进”传入 `dm542_start(..., true, ...)`；若实机方向相反，
  应校正对应轴的 `direction_inverted`，不要交换按钮协议。

每个按钮的事件页中不要勾选“发送键值/发送控件 ID”，否则会
额外发送 `0x65` 触摸帧。每条语句在 TJC 编辑器中单独占一行。

| 按钮 | 按下时 `printh` | 弹起时 `printh` |
|---|---|---|
| `b_cun_fwd` | `printh 55 aa 01 00 01 a5 82 ff ff ff` | `printh 55 aa 01 00 00 84 92 ff ff ff` |
| `b_cun_rev` | `printh 55 aa 01 00 02 c6 b2 ff ff ff` | `printh 55 aa 01 00 00 84 92 ff ff ff` |
| `b_guan_fwd` | `printh 55 aa 01 01 01 94 b1 ff ff ff` | `printh 55 aa 01 01 00 b5 a1 ff ff ff` |
| `b_guan_rev` | `printh 55 aa 01 01 02 f7 81 ff ff ff` | `printh 55 aa 01 01 00 b5 a1 ff ff ff` |
| `b_chi_fwd` | `printh 55 aa 01 02 01 c7 e4 ff ff ff` | `printh 55 aa 01 02 00 e6 f4 ff ff ff` |
| `b_chi_rev` | `printh 55 aa 01 02 02 a4 d4 ff ff ff` | `printh 55 aa 01 02 00 e6 f4 ff ff ff` |

## 按住续租与失效停机

`Program.s` 中保留或新增 `int sys0=0`。六个按钮按下时分别把
`sys0` 设为 1~6，然后执行 `tm_jog.en=1` 并立即发送上表的前进/后退帧。
弹起时先执行：

```text
tm_jog.en=0
sys0=0
```

再发送上表的停止帧。`tm_jog` 的定时事件为：

```text
if(sys0==1)
{
printh 55 aa 01 00 01 a5 82 ff ff ff
}else if(sys0==2)
{
printh 55 aa 01 00 02 c6 b2 ff ff ff
}else if(sys0==3)
{
printh 55 aa 01 01 01 94 b1 ff ff ff
}else if(sys0==4)
{
printh 55 aa 01 01 02 f7 81 ff ff ff
}else if(sys0==5)
{
printh 55 aa 01 02 01 c7 e4 ff ff ff
}else if(sys0==6)
{
printh 55 aa 01 02 02 a4 d4 ff ff ff
}
```

固件对每轴使用 300 ms 租约；按住期间连续 300 ms 未收到同轴前进/
后退帧，或 UART4 发生错误/接收溢出时，立即把请求改为停止。
此时同轴的后续前进/后退心跳会被忽略，必须先收到弹起停止帧解除锁止，
再次按下才能重新启动，避免通信恢复后旧心跳让电机自动复运行。
单次连续按住最长 10 s；到时同样锁停，必须松手后重新按下。
每轴首次点动前还会预先使能 ENA 并等待默认 200 ms，之后
设置 DIR 并满足配置的方向建立时间，所以首次按下有约 200 ms
的预期延迟。
页面后初始化事件和离开事件都应关闭 `tm_jog`、清零 `sys0`，
并分别发送三轴停止帧：

```text
tm_jog.en=0
sys0=0
printh 55 aa 01 00 00 84 92 ff ff ff
printh 55 aa 01 01 00 b5 a1 ff ff ff
printh 55 aa 01 02 00 e6 f4 ff ff ff
```

正式模式（`APP_MOTOR_COMMISSIONING_MODE=0`）下，MCU 上电时三轴默认
处于“必须先收到 STOP”的锁止状态，并在 UART4 接收已启动后重新加载
`page0`。因此后初始化的三条 STOP 必须保留，可防止上电时已经被按住
的按钮直接启动电机。当前电机调试模式为 `1`，上电不等待这三条 STOP，
收到第一条有效按钮帧即可点动；页面 STOP 事件仍应保留用于正常松手停机。

## Program.s

```text
int sys0=0
baud=9600
dim=100
recmod=0
bkcmd=0
page 0
```

固件上电约 1 秒后执行以下过程：

1. 以 9600 发送 `baud=115200`；
2. STM32 UART4 切换为 115200；
3. 切换到 `page0` 并清空 `s0` 通道0；
4. 自动选择有效数据轴，以 50 Hz 写入一路波形，以 5 Hz 更新
   `n0`、`x0` 和 `t_art`。
5. 中断接收按钮帧；批内每轴只保留最后一帧，经
   `SystemManagerTask` 授权后，再由 `MotionTask` 独占执行电机
   启停和换向。

无效数据时，脉压或 SpO₂ 数字写入 0；PPG 无效或检测到运动伪影时，
对应曲线回到中线 128。`t_art` 在运动时显示红色 `MOTION`，稳定时
显示绿色 `STABLE`。`MOTION` 显示状态在最后一次检出伪影后锁存
1 秒，避免 5 Hz 文字刷新错过短暂运动事件。

> `ui.HMI` 是 TJC 官方编辑器的专有二进制工程，不能用文本或十六进制
> 方式安全地添加控件。当前工程需在 Windows 版 USART HMI 中按本文添加
> 波形/指标/按钮/定时器，编译 TFT 后重新烧录屏幕。

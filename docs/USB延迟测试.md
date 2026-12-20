# USB 往返延迟测试

云台板或单板使用 USB 虚拟串口时可用。下位机提交测试帧，MiniPC 收到有效测试帧后立即写回一个原始字节 `0x01`，下位机在 USB 接收回调里记录时间。两次计时共用板上的 DWT，单位为微秒，无需同步两台设备的时钟。

## 操作

1. 用 `mingw32-make -j24` 构建。烧录同一版固件后，在 Ozone 中加载 `build/Basic_Framework_MC02.elf` 并让程序持续运行。J-Link 用于调试，板上的 USB 数据口接到运行回显程序的上位机。
2. 在工程根目录运行 `py tools/usb_echo.py`。脚本自动查找唯一的 STM32 虚拟串口（VID 0483，PID 5740），也可指定端口，如 `py tools/usb_echo.py COM7`。Linux 可用 `python3 tools/usb_echo.py /dev/ttyACM0`。缺少 pyserial 时用对应解释器执行 `-m pip install pyserial`。
3. 脚本与视觉串口桥只能选一个读取同一端口。独立测试时先关闭占用该端口的程序。需要带视觉负载测量时，在现有桥里只对有效的 `0x1E` 请求立即写回 `0x01`，由同一串口写入端在两帧之间发送，避免插入正常 V1 帧内部。
4. 重新打开工程根目录的 `h723ozone.jdebug`，在 Ozone 的 Terminal 中启用 Capture RTT。工程已配置把终端输出保存到根目录的 `jlink_rtt.log`。测试结束后可复制该文件留档。
5. 在 Watch 展开 `g_usb_test`。启动前设置 `target`，默认 6000 包。程序运行时把 `enable` 写为 `1` 开始。达到包数后自动清零开关，写 `0` 可提前停止。下轮开始才清空统计。测量时避免用断点暂停。

## J-Link RTT 日志

RTT 0 通道默认放行 USB 测试（`USBRTT`）和视觉对时（`VSYNC`）。需要查看电机、板间通信、遥控器标定等日志时，在 Ozone 将 `g_rtt.other_logs` 写为 `1`，写 `0` 关闭这些额外日志。只想看 USB 测试时，将 `g_vision_sync.log_level` 写为 `0`。重启后恢复默认值。

每轮先打印 `START`、操作提示 `HINT` 和列名，每个已提交的请求占一行。用 `rg "USBRTT," jlink_rtt.log` 筛选。下面是模拟测试的节选。

```text
USBRTT,START,target=6000,period_ms=10,timeout_ms=100
USBRTT,HINT,100 Hz / MiniPC RX 0x1E -> TX raw 0x01 immediately / enable=0 stops test.
USBRTT,index,seq,send_ms,status,rtt_us
USBRTT,1,1,100,OK,250
USBRTT,2,2,110,OK,251
USBRTT,DONE,sent=6000,ok=6000,timeout=0,span_ms=59990,min_us=250,max_us=750,avg_us=499,jitter_us=500,log_drops=0
```

- `index` 是本轮包号，`seq` 是跨轮递增的请求序号，`send_ms` 为发送时的板端毫秒计数。
- 仅 `OK` 行的 `rtt_us` 有效。`TIMEOUT` 表示超时，`CANCEL` 表示手动停止时取消了在途包，两者的 0 是占位值。
- `DONE` 表示完成，`STOP` 表示手动停止，`EMPTY` 表示目标包数为 0。若 `ok=0`，所有延迟和抖动字段都没有有效读数。
- `span_ms` 为首包到末包的发送间隔。至少发送两包时，实际平均发送频率为 `(sent - 1) × 1000 / span_ms` Hz。100 Hz 下 6000 包约需一分钟，排查偶发长延迟可设为 60000 包，约十分钟。
- `log_drops` 统计固件日志队列满时丢弃的行数。RTT 非阻塞，丢日志不影响统计。判断文件是否完整，可核对起止行和连续的 `index`。

## 读数

| 字段 | 含义 |
| --- | --- |
| `configured` | 最近一次尝试发送时 USB 是否配置完成。为 1 不代表上位机已经开启回显 |
| `stats.sent` / `stats.samples` | 成功提交的请求数 / 有效回包数 |
| `stats.last_us` / `stats.avg_us` | 最近一次 / 本轮平均往返时间 |
| `stats.min_us` / `stats.max_us` | 本轮有效样本的最小值 / 最大值 |
| `stats.jitter_us` | 峰峰抖动，等于最大值减最小值。比较两轮时尽量采用相同的样本数量 |
| `stats.timeouts` | 达到 100 ms 仍未收到有效回包的次数。超时样本不参与平均值和极值 |
| `stats.busy` / `stats.tx_errors` | 发送端点忙的轮询次数 / 提交失败次数 |

当 `samples` 为 0 时，延迟字段没有有效读数。若 `sent` 和 `timeouts` 在增长，检查回显程序和端口。若开关写入后状态一直为空闲，可检查 `g_app_tasks.usb_test.handle` 是否为空，以及 Ozone 加载的 ELF 是否与板上固件一致。

## 测量范围

测试使用 V1 帧，消息 ID 为 `0x1E`，载荷为 4 字节小端递增序号，整帧 10 字节。上位机校验 CRC-16/Modbus 后立即写回一个原始字节 `0x01`，Python 形式为 `usb.write(b"\x01")`。无帧头、CRC、换行或附加序号。测试应答不刷新视觉在线状态。

请求目标频率为 100 Hz，最小发送间隔 10 ms，同时只允许一个在途请求。启动后先等待 100 ms。应答超过或达到 100 ms 计为超时，之后再留 100 ms 丢弃迟到应答。裸字节没有序号，迟到或重复应答若落到下一包等待期内，仍可能被误认。端点忙、调度延迟、慢应答或超时都会降低实际频率。

往返时间包含 USB 双向传输、主机调度、脚本回显和板端解帧。发送前因端点忙产生的等待单独计数。上下行耗时可能不同，直接将往返时间除以二只能得到粗略估计。测试与遥测共用发送端点，测试期间可能影响遥测发送。

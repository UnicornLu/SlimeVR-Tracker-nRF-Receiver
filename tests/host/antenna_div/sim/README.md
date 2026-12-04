# 天线分集主机侧仿真器

用主机 gcc 直接驱动**真实固件源码**，不编译固件、不改 `src/`：

| 程序 | 被测源码 | 作用 |
|---|---|---|
| `policy_sim.c` | `src/connection/antenna_div_policy.c`（原样参与编译） | 10 个 tracker、每 100 Hz 的 ESB TDMA 流量模型 + 定点 EMA/pick/边界用例 |
| `hw_sim.c` | `src/connection/antenna_div.c`（`#include` 进同一编译单元，可访问 static 状态） | WINDOW/ALT 计时、32 位回绕、reset/set_mode、print_status、GPIO 写失败 |
| `hw_fault_sim.c` | 同上 | 两种 GPIO 初始化失败路径（设备未就绪 / configure 失败） |

Zephyr 依赖由 `stub/` 提供：`k_uptime_get_32()`、`gpio_is_ready_dt()`/`gpio_pin_configure_dt()`/`gpio_pin_set_dt()`、`printk()`、`LOG_*`、`SYS_INIT`（展开成构造函数，在 `main()` 前执行）、`DT_NODELABEL` 等宏。所有假硬件状态集中在 `struct antdiv_stub_state`，测试可直接读写（例如把 `now_ms` 拨过 49.7 天回绕点）。

## 运行

```sh
# 仓库根目录
NO_SANITIZE=1 python tests/host/antenna_div/sim/run.py
```

MinGW 没有 ASan 运行库，所以本机用 `NO_SANITIZE=1`。不设该变量时会先尝试
`-fsanitize=address,undefined`，链接失败自动回退到无 sanitizer。

编译参数：`gcc -std=c11 -Wall -Wextra -Werror -I src/connection -I sim -I sim/stub`，
硬件仿真另加 `-DCONFIG_ANT_DIV=1 -DCONFIG_ANT_DIV_WINDOW_MS=2000 -DCONFIG_ANT_DIV_ALT_PACKETS=32`。

每个程序以 `SUMMARY checks=N failures=M findings=K` 结尾，退出码非 0 表示有断言失败。findings 是保留的观察项，当前全部修复后为 0。

## 覆盖的场景

**policy_sim.c**

- `pick(mode, rotation)` 全表（含 rotation 0 恒为 ANT1 的重启确定性）
- EMA 步长按最近整数取整（`+8 -> +1`、`-8 -> -1`，负数向零取整）
- 恒定输入下的收敛点（1/8 EMA 的 3 q3 = 0.375 dB 死区：从下方 -60.375、从上方 -59.625 dBm）
- uint16 饱和（70000 次采样 / 70000 次丢包）、饱和后 EMA 仍更新、reset 清零
- 非法 id（16、255）、非法 ant（2）、NULL stats/tracker、未知 mode 名称
- `note_loss` 只加 loss，不动 seen/active_ant/samples；`note_loss_ambiguous` 单独计数；`last_ant` 读取 active_ant
- 120 s WINDOW 车队：样本归属、按天线的样本数、EMA 误差、gap 归属
- 120 s ALT 车队：块长、跨块 gap 全部进歧义桶（mismatched=0）
- 中途 reset（60 s 跑 59 s 后 reset）

**hw_sim.c / hw_fault_sim.c**

- `SYS_INIT` 初始化：ready/configure/set 各调用一次、初始 ANT1、window_start=0
- WINDOW 边界（1999 ms 不翻 / 2000 ms 翻）、`service()` 与 `note_packet()` 同毫秒互不双翻
- `print_status()` 先调 `service()` 会推进窗口
- `k_uptime_get_32()` 在 `0xFFFFF800` 附近回绕：5 s / 5001 包只翻 2 次
- 10 s 静默后收到 1 包只翻 1 次，窗口从收包时刻重新计时
- ALT：32 个已收包一块、忽略时间、gap 包算一块、`service()` 在 ALT 下无动作
- LOCK/ALT/OFF/非法 mode；OFF 停止采集；非法 mode 快照不变
- reset/set_mode 后 rotation、packet_count、window_start、current_ant 一致；连续两次 reset
- 非法 tracker id 不写统计但仍推进窗口
- `gpio_pin_set_dt()` 返回错误时锁存模块（current_ant 保持真实电平、reason 记录、不再采样）
- 单天线可见时的状态表输出（n/a、无 delta）、|delta|<1 dB 的符号
- 20 s 10 tracker×100 Hz 流量（WINDOW / ALT），逐包校验样本落到"当时真正驱动的那个引脚"
- GPIO 不可用（两种失败路径）：20 s 2 万包，0 样本 / 0 翻转 / 0 次写引脚

## 已知限制

- 单线程：ESB 回调与 console 线程之间"检查-再动作"的真实竞态无法在主机复现，只能靠代码审读（窗口到期时两者都可能旋转）。
- gap 归属是保守策略：天线在 gap 期间旋转过就把丢包放进 amb，不猜测端口；代价是 ALT 模式下大量 gap 不可归属。
- stub 的 GPIO 是纯软件模型，不覆盖 MPSL/FEM 的时序约束。
- 不对固件做编译验证（本机无 Zephyr 工具链），只保证被测两个 .c 在主机上语义一致。

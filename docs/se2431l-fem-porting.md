# SE2431L FEM + 双天线分集：移植与交接文档

本文写给接手移植的人（或另一个 LLM），说明 `se2431l-antdiv-port` 分支为了把 Skyworks SE2431L 射频前端（FEM）接到 nRF52833 并做双天线 RSSI 测量，改了哪些文件、为什么这么改，以及移植到别的分支或板子时按什么顺序做。文中源码都是分支上的实际内容，可直接复制。目标硬件是 DRX 板：CTX=P0.30、CPS=P0.29、CSD=P0.02、ANT_SEL=P0.28。

## 0. 一句话结论

- SE2431L 没有分集寄存器，也没有分集模式位。开启分集就是把 **ANT_SEL(pin16)** 接到 GPIO：低电平选 ANT1，高电平选 ANT2，与 PA/LNA 模式脚无关；切换时间 400 ns 典型，两天线隔离 -20 dB 典型。
- nRF 侧把 SE2431L 当普通 FEM：CTX 和 CPS 两根控制脚交给 Nordic MPSL 的 simple-GPIO 实现，CSD 由软件常高。
- MPSL 的 FEM 抽象只有 PA 与 LNA 两个控制脚，没有天线选择，所以 ANT_SEL 必须由应用层驱动。本分支的 antenna_div 模块负责这件事，本轮只观测不自动决策。

## 1. SE2431L 真值表与接线

控制逻辑（CSD=0 时芯片睡眠，收发都不通）：

| 模式 | CPS pin21 | CSD pin20 | CTX pin24 | 状态 |
| --- | --- | --- | --- | --- |
| 0 | 0 | 0 | 0 | 全关 / 睡眠 0.05 uA |
| 1 | 0 | 1 | 0 | Rx 旁路（<=300 uA） |
| 2 | 1 | 1 | 0 | Rx LNA（12.5 dB，NF 2 dB） |
| 3 | X | 1 | 1 | Tx PA（23 dB 小信号，24 dBm 饱和） |

天线选择：ANT_SEL=0 选 ANT1(pin15)，ANT_SEL=1 选 ANT2(pin13)；CPS/CSD/CTX 取任意值都不影响天线选择。

DRX 板接线（原理图已确认）：

| SE2431L | 网络 | nRF52833 |
| --- | --- | --- |
| CTX pin24 | TXEN（串 1k） | P0.30 |
| CPS pin21 | RXEN（串 1k） | P0.29 |
| CSD pin20 | CSD（串 1k） | P0.02 |
| ANT_SEL pin16 | ANT-SET | P0.28 |
| T/R pin6 | - | nRF ANT（经匹配网络） |
| ANT1 pin15 / ANT2 pin13 | - | RF1 / RF2 两路天线 |
| VCC1 pin22 / VCC2 pin19 | VDD_NRF 3.3V | - |
| B1/B2 pin2/1 | 经 1.2k / 2.2k 到 BOUT pin23 | - |

同板其它引脚：状态灯 P0.04（低有效）、SW0 按键 P0.11、RST P0.18/nRESET。

## 2. nRF 侧：MPSL FEM 怎么接管 SE2431L

- 设备树给 radio 挂 FEM 节点，compatible 必须是 NCS 3.4 的 **radio-fem-two-ctrl-pins**。旧 Zephyr 的 generic-fem-two-ctrl-pins 在 NCS 3.4 里没有 binding，写了不生效。
- 选中依赖是自动的：subsys/mpsl/fem/Kconfig 里 `MPSL_FEM_ANY_SUPPORT default $(dt_nodelabel_enabled,nrf_radio_fem)` 让 CONFIG_MPSL_FEM 自动开；`MPSL_FEM_GENERIC_TWO_CTRL_PINS_SUPPORT` 由 compatible 推导（无 prompt），再让 MPSL_FEM_SIMPLE_GPIO 可用。所以板级只需要 CONFIG_MPSL_FEM_SIMPLE_GPIO=y。
- simple-GPIO 只读 ctx-gpios、crx-gpios、ctx-settle-time-us、crx-settle-time-us、tx-gain-db、rx-gain-db。只有两根脚，所以 CSD 要另外处理（见第 3 节）。
- **CONFIG_RADIO_TX_POWER 是 FEM 输出端的目标功率（dBm），不是 nRF 寄存器编码。** sdk-nrf v3.4 的 subsys/esb/esb.c 调 `mpsl_fem_tx_power_split()`，按 DT 的 tx-gain-db 拆成 nRF radio 电平加 PA 控制值，再写 `nrf_radio_txpower_set()`。RADIO_TX_POWER=24 配 tx-gain-db=23 约等于 nRF 端口 +1 dBm 加 PA 23 dB 得到 24 dBm 目标（3.3 V 供电时 PA 实际饱和在 22–23 dBm）。

## 3. 三个必须知道的约束

1. CSD 必须常高。MPSL 不驱动 CSD；CSD 拉低时 SE2431L 停在模式 0，收发全不通，现象像配对失败。做法：给 gpio0 加 gpio-hog（output-high），CONFIG_GPIO_HOGS 会自动跟随 DT 打开。
2. CONFIG_MPSL_FEM_ONLY 的语义。sdk-nrf 的 subsys/esb/Kconfig 里 ESB 会 select MPSL，并在非 timeslot 配置下 select MPSL_FEM_ONLY；此时 MPSL 只链接不初始化（不接管 RADIO IRQ），这正是 ESB 配 FEM 的形态。不要手动去初始化 MPSL。
3. PA 打开后 RSSI 整体偏移。LNA 12.5 dB 让 RSSISAMPLE 抬高并更早饱和；跨天线差值仍可用，绝对 dBm 要重新标定。

## 4. 文件清单

```
Kconfig                                         追加 ANT_DIV 选项块
dts/bindings/net/wireless/slimevr,antenna-diversity.yaml
src/connection/antenna_div.c / .h               天线状态机、GPIO、控制台输出
src/connection/antenna_div_policy.c / .h        纯整数策略，可被 host 测试
src/console.c                                   antdiv 命令
src/connection/esb.c                            收包喂统计 + TX 功率编译期断言
boards/nini_slimevr/nini_slimevr_drx/*          新板 6 个文件
docs/overlays/se2431l-fem.overlay / .conf       其它板复用模板
.github/workflows/workflow.yml                  构建矩阵加一行
```

## 5. 完整源码

### 5.1 binding yaml

```yaml
# Copyright (c) 2026 SlimeVR Contributors
# SPDX-License-Identifier: MIT

description: |
  SlimeVR receiver antenna diversity control.

  Drives the SE2431L ANT_SEL pin, which selects between the two antenna
  ports: low selects ANT1, high selects ANT2. Antenna selection is
  independent of the PA/LNA mode pins, so the FEM itself stays on the
  MPSL FEM path.

compatible: "slimevr,antenna-diversity"

include: base.yaml

properties:
  ant-sel-gpios:
    type: phandle-array
    required: true
    description: |
      GPIO wired to the SE2431L ANT_SEL pin (pin 16). Low enables ANT1,
      high enables ANT2.
```

### 5.2 antenna_div_policy.h

```c
/*
 * Antenna diversity measurement policy.
 *
 * Pure integer logic with no Zephyr dependencies so it can be exercised by
 * host tests. Tracks per-tracker, per-antenna RSSI statistics for the
 * SE2431L ANT_SEL measurement build.
 *
 * SPDX-License-Identifier: MIT
 */
#ifndef ANTENNA_DIV_POLICY_H_
#define ANTENNA_DIV_POLICY_H_

#include <stdbool.h>
#include <stdint.h>

#define ANTENNA_DIV_TRACKERS 16
#define ANTENNA_DIV_ANT_COUNT 2
#define ANTENNA_DIV_EMA_SHIFT 3

enum antenna_div_mode {
	ANTENNA_DIV_MODE_OFF = 0,
	ANTENNA_DIV_MODE_LOCK_ANT1,
	ANTENNA_DIV_MODE_LOCK_ANT2,
	ANTENNA_DIV_MODE_WINDOW,
	ANTENNA_DIV_MODE_ALT,
};

struct antenna_div_tracker {
	/* Exponential moving average in dBm * 8, alpha = 1/8. */
	int16_t ema_q3[ANTENNA_DIV_ANT_COUNT];
	int8_t last_rssi[ANTENNA_DIV_ANT_COUNT];
	uint16_t samples[ANTENNA_DIV_ANT_COUNT];
	uint16_t losses[ANTENNA_DIV_ANT_COUNT];
	/* Gaps that straddled an antenna switch: no port can own them. */
	uint16_t losses_amb;
	uint8_t active_ant;
	bool seen;
};

struct antenna_div_stats {
	struct antenna_div_tracker tracker[ANTENNA_DIV_TRACKERS];
};

void antenna_div_policy_reset(struct antenna_div_stats *stats);

/* Antenna selected by the given rotation counter: 0 = ANT1, 1 = ANT2. */
uint8_t antenna_div_policy_pick(enum antenna_div_mode mode, uint32_t rotation);

void antenna_div_policy_note_rx(struct antenna_div_stats *stats, uint8_t tracker_id,
				uint8_t ant, int8_t rssi);
void antenna_div_policy_note_loss(struct antenna_div_stats *stats, uint8_t tracker_id,
				  uint8_t ant);
void antenna_div_policy_note_loss_ambiguous(struct antenna_div_stats *stats, uint8_t tracker_id);

/* Antenna of the tracker's last successful reception, 0 before the first one. */
uint8_t antenna_div_policy_last_ant(const struct antenna_div_stats *stats, uint8_t tracker_id);

/* dBm * 8 EMA for one antenna, 0 when the antenna has no sample yet. */
int16_t antenna_div_policy_ema_q3(const struct antenna_div_tracker *tracker, uint8_t ant);

const char *antenna_div_mode_name(enum antenna_div_mode mode);

#endif /* ANTENNA_DIV_POLICY_H_ */
```

### 5.3 antenna_div_policy.c

```c
/*
 * Antenna diversity measurement policy.
 *
 * SPDX-License-Identifier: MIT
 */
#include "antenna_div_policy.h"

#include <string.h>

static int16_t ema_step(int16_t current_q3, int16_t sample_q3)
{
	int16_t delta = (int16_t)(sample_q3 - current_q3);
	int16_t step;

	if (delta >= 0) {
		step = (int16_t)((delta + (1 << (ANTENNA_DIV_EMA_SHIFT - 1))) >>
				 ANTENNA_DIV_EMA_SHIFT);
	} else {
		/* Division rounds toward zero: -8..-4 -> -1, -3..0 -> 0. */
		step = (int16_t)((delta - (1 << (ANTENNA_DIV_EMA_SHIFT - 1))) /
				 (1 << ANTENNA_DIV_EMA_SHIFT));
	}

	return (int16_t)(current_q3 + step);
}

static void saturate_inc(uint32_t *value)
{
	if (*value != UINT32_MAX) {
		(*value)++;
	}
}

void antenna_div_policy_reset(struct antenna_div_stats *stats)
{
	if (stats == NULL) {
		return;
	}

	memset(stats, 0, sizeof(*stats));
}

uint8_t antenna_div_policy_pick(enum antenna_div_mode mode, uint32_t rotation)
{
	switch (mode) {
	case ANTENNA_DIV_MODE_LOCK_ANT2:
		return 1U;
	case ANTENNA_DIV_MODE_WINDOW:
	case ANTENNA_DIV_MODE_ALT:
		return (uint8_t)(rotation & 1U);
	case ANTENNA_DIV_MODE_OFF:
	case ANTENNA_DIV_MODE_LOCK_ANT1:
	default:
		return 0U;
	}
}

void antenna_div_policy_note_rx(struct antenna_div_stats *stats, uint8_t tracker_id,
				uint8_t ant, int8_t rssi)
{
	struct antenna_div_tracker *tracker;
	int16_t sample_q3;

	if (stats == NULL || tracker_id >= ANTENNA_DIV_TRACKERS || ant >= ANTENNA_DIV_ANT_COUNT) {
		return;
	}

	tracker = &stats->tracker[tracker_id];
	sample_q3 = (int16_t)((int16_t)rssi * 8);

	if (tracker->samples[ant] == 0U) {
		tracker->ema_q3[ant] = sample_q3;
	} else {
		tracker->ema_q3[ant] = ema_step(tracker->ema_q3[ant], sample_q3);
	}

	saturate_inc(&tracker->samples[ant]);
	tracker->last_rssi[ant] = rssi;
	tracker->active_ant = ant;
	tracker->seen = true;
}

void antenna_div_policy_note_loss(struct antenna_div_stats *stats, uint8_t tracker_id,
				  uint8_t ant)
{
	if (stats == NULL || tracker_id >= ANTENNA_DIV_TRACKERS || ant >= ANTENNA_DIV_ANT_COUNT) {
		return;
	}

	saturate_inc(&stats->tracker[tracker_id].losses[ant]);
}

void antenna_div_policy_note_loss_ambiguous(struct antenna_div_stats *stats, uint8_t tracker_id)
{
	if (stats == NULL || tracker_id >= ANTENNA_DIV_TRACKERS) {
		return;
	}

	saturate_inc(&stats->tracker[tracker_id].losses_amb);
}

uint8_t antenna_div_policy_last_ant(const struct antenna_div_stats *stats, uint8_t tracker_id)
{
	if (stats == NULL || tracker_id >= ANTENNA_DIV_TRACKERS) {
		return 0U;
	}

	return stats->tracker[tracker_id].active_ant;
}

int16_t antenna_div_policy_ema_q3(const struct antenna_div_tracker *tracker, uint8_t ant)
{
	if (tracker == NULL || ant >= ANTENNA_DIV_ANT_COUNT) {
		return 0;
	}

	return tracker->ema_q3[ant];
}

const char *antenna_div_mode_name(enum antenna_div_mode mode)
{
	switch (mode) {
	case ANTENNA_DIV_MODE_OFF:
		return "off";
	case ANTENNA_DIV_MODE_LOCK_ANT1:
		return "ant1";
	case ANTENNA_DIV_MODE_LOCK_ANT2:
		return "ant2";
	case ANTENNA_DIV_MODE_WINDOW:
		return "window";
	case ANTENNA_DIV_MODE_ALT:
		return "alt";
	default:
		return "unknown";
	}
}
```

### 5.4 antenna_div.h

```c
/*
 * SE2431L antenna diversity (ANT_SEL) measurement control.
 *
 * SPDX-License-Identifier: MIT
 */
#ifndef ANTENNA_DIV_H_
#define ANTENNA_DIV_H_

#include <stdbool.h>
#include <stdint.h>

#include "antenna_div_policy.h"

#if defined(CONFIG_ANT_DIV)

bool antenna_div_available(void);
const char *antenna_div_unavailable_reason(void);
void antenna_div_set_mode(enum antenna_div_mode mode);
enum antenna_div_mode antenna_div_get_mode(void);
uint8_t antenna_div_current_antenna(void);

/* Called after an accepted ESB frame; gap marks a sequence gap before it. */
void antenna_div_note_packet(uint8_t tracker_id, int8_t rssi, bool gap);

void antenna_div_service(void);
void antenna_div_reset_stats(void);
void antenna_div_print_status(void);

#else

static inline bool antenna_div_available(void)
{
	return false;
}

static inline const char *antenna_div_unavailable_reason(void)
{
	return "CONFIG_ANT_DIV is disabled";
}

static inline void antenna_div_set_mode(enum antenna_div_mode mode)
{
	(void)mode;
}

static inline enum antenna_div_mode antenna_div_get_mode(void)
{
	return ANTENNA_DIV_MODE_OFF;
}

static inline uint8_t antenna_div_current_antenna(void)
{
	return 0U;
}

static inline void antenna_div_note_packet(uint8_t tracker_id, int8_t rssi, bool gap)
{
	(void)tracker_id;
	(void)rssi;
	(void)gap;
}

static inline void antenna_div_service(void)
{
}

static inline void antenna_div_reset_stats(void)
{
}

static inline void antenna_div_print_status(void)
{
}

#endif /* CONFIG_ANT_DIV */

#endif /* ANTENNA_DIV_H_ */
```

### 5.5 antenna_div.c

> 注意：本节内嵌的是引入 SE2431L 时的最小测量版（只有 WINDOW/ALT 轮转）。当前实现
> 已是自适应选择（ANT_DIV_MODE_AUTO：A/B 两轮测量 + 滞回 + 权重多数 + 连续确认，
> 切换发生在 esb 维护线程里经 radio 闸门停/启 RX 的空闲段）。移植请以仓库中的
> `src/connection/antenna_div.c` 为准。

```c
/*
 * SE2431L antenna diversity (ANT_SEL) measurement control.
 *
 * ANT_SEL is a plain GPIO on the SE2431L: low selects ANT1, high selects ANT2.
 * The FEM keeps PA/LNA control on its own pins, so MPSL never needs to know
 * about the antenna switch. This snapshot only measures; the tree version
 * adds the adaptive decision loop.
 *
 * SPDX-License-Identifier: MIT
 */
#include "antenna_div.h"

#if defined(CONFIG_ANT_DIV)

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>

#include <string.h>

LOG_MODULE_REGISTER(antenna_div, LOG_LEVEL_INF);

#define ANTDIV_NODE DT_NODELABEL(antdiv)

#if DT_NODE_EXISTS(ANTDIV_NODE) && DT_NODE_HAS_PROP(ANTDIV_NODE, ant_sel_gpios)
#define ANTDIV_HAS_GPIO 1
static const struct gpio_dt_spec ant_sel_gpio = GPIO_DT_SPEC_GET(ANTDIV_NODE, ant_sel_gpios);
#else
#define ANTDIV_HAS_GPIO 0
#endif

static struct antenna_div_stats ant_stats;

static enum antenna_div_mode ant_mode =
#if defined(CONFIG_ANT_DIV_MODE_ALT)
	ANTENNA_DIV_MODE_ALT;
#else
	ANTENNA_DIV_MODE_WINDOW;
#endif

static uint32_t rotation;
static uint32_t window_start_ms;
static uint32_t packet_count;
static uint8_t current_ant;
/* Rotation counter at each tracker's last successful packet (gap attribution). */
static uint32_t last_rot[ANTENNA_DIV_TRACKERS];
static bool gpio_ready;
static const char *unavailable_reason = "not initialized";

static void apply_antenna(uint8_t ant)
{
	uint8_t target = (ant != 0U) ? 1U : 0U;

#if ANTDIV_HAS_GPIO
	if (gpio_ready) {
		int err = gpio_pin_set_dt(&ant_sel_gpio, target);

		if (err != 0) {
			/*
			 * The switch did not move: keep current_ant on the level the
			 * hardware still drives so samples are never mislabelled, and
			 * latch the fault for the console.
			 */
			gpio_ready = false;
			unavailable_reason = "ant-sel GPIO write failed";
			return;
		}
	}
#endif

	current_ant = target;
}

static void rotate_antenna(void)
{
	rotation++;
	apply_antenna(antenna_div_policy_pick(ant_mode, rotation));
}

static int antenna_div_init(void)
{
#if ANTDIV_HAS_GPIO
	if (!gpio_is_ready_dt(&ant_sel_gpio)) {
		unavailable_reason = "ant-sel GPIO device not ready";
		LOG_WRN("Antenna diversity disabled: %s", unavailable_reason);
		return 0;
	}

	int err = gpio_pin_configure_dt(&ant_sel_gpio, GPIO_OUTPUT_INACTIVE);

	if (err != 0) {
		unavailable_reason = "ant-sel GPIO configure failed";
		LOG_WRN("Antenna diversity disabled: %s (%d)", unavailable_reason, err);
		return 0;
	}

	gpio_ready = true;
	unavailable_reason = NULL;
	window_start_ms = k_uptime_get_32();
	apply_antenna(antenna_div_policy_pick(ant_mode, rotation));
	LOG_INF("Antenna diversity measurement ready (mode %s)", antenna_div_mode_name(ant_mode));
#else
	unavailable_reason = "no antdiv devicetree node";
	LOG_WRN("Antenna diversity disabled: %s", unavailable_reason);
#endif
	return 0;
}

SYS_INIT(antenna_div_init, POST_KERNEL, 90);

bool antenna_div_available(void)
{
	return gpio_ready;
}

const char *antenna_div_unavailable_reason(void)
{
	return unavailable_reason != NULL ? unavailable_reason : "ready";
}

uint8_t antenna_div_current_antenna(void)
{
	return current_ant;
}

enum antenna_div_mode antenna_div_get_mode(void)
{
	return ant_mode;
}

void antenna_div_reset_stats(void)
{
	antenna_div_policy_reset(&ant_stats);
	memset(last_rot, 0, sizeof(last_rot));
	rotation = 0U;
	packet_count = 0U;
	window_start_ms = k_uptime_get_32();
	apply_antenna(antenna_div_policy_pick(ant_mode, rotation));
}

void antenna_div_set_mode(enum antenna_div_mode mode)
{
	switch (mode) {
	case ANTENNA_DIV_MODE_OFF:
	case ANTENNA_DIV_MODE_LOCK_ANT1:
	case ANTENNA_DIV_MODE_LOCK_ANT2:
	case ANTENNA_DIV_MODE_WINDOW:
	case ANTENNA_DIV_MODE_ALT:
		break;
	default:
		return;
	}

	ant_mode = mode;
	memset(last_rot, 0, sizeof(last_rot));
	rotation = 0U;
	packet_count = 0U;
	window_start_ms = k_uptime_get_32();
	apply_antenna(antenna_div_policy_pick(ant_mode, rotation));
}

void antenna_div_note_packet(uint8_t tracker_id, int8_t rssi, bool gap)
{
	/*
	 * Without a working ANT_SEL GPIO there is no second antenna to compare
	 * against: recording samples would split them across two labels while the
	 * hardware never switches, so stay quiet instead. OFF parks the switch on
	 * ANT1 and stops collecting as well.
	 */
	if (!gpio_ready || ant_mode == ANTENNA_DIV_MODE_OFF) {
		return;
	}

	uint8_t lost_ant = antenna_div_policy_last_ant(&ant_stats, tracker_id);
	uint32_t rot_at_last = 0U;
	bool seen_before = false;
	bool valid_id = tracker_id < ANTENNA_DIV_TRACKERS;

	if (valid_id) {
		rot_at_last = last_rot[tracker_id];
		seen_before = ant_stats.tracker[tracker_id].seen;
	}

	antenna_div_policy_note_rx(&ant_stats, tracker_id, current_ant, rssi);
	if (valid_id) {
		last_rot[tracker_id] = rotation;
	}

	if (gap) {
		/*
		 * The missing frames arrived between the last successful packet and
		 * this one. If the antenna rotated in that interval the loss cannot
		 * be credited to either port, so keep it in the ambiguous bucket.
		 */
		if (!seen_before || rot_at_last != rotation) {
			antenna_div_policy_note_loss_ambiguous(&ant_stats, tracker_id);
		} else {
			antenna_div_policy_note_loss(&ant_stats, tracker_id, lost_ant);
		}
	}

	switch (ant_mode) {
	case ANTENNA_DIV_MODE_WINDOW: {
		uint32_t now = k_uptime_get_32();

		if ((now - window_start_ms) >= (uint32_t)CONFIG_ANT_DIV_WINDOW_MS) {
			window_start_ms = now;
			rotate_antenna();
		}
		break;
	}
	case ANTENNA_DIV_MODE_ALT:
		packet_count++;
		if (packet_count >= (uint32_t)CONFIG_ANT_DIV_ALT_PACKETS) {
			packet_count = 0U;
			rotate_antenna();
		}
		break;
	default:
		break;
	}
}

void antenna_div_service(void)
{
	if (!gpio_ready) {
		return;
	}

	if (ant_mode == ANTENNA_DIV_MODE_WINDOW) {
		uint32_t now = k_uptime_get_32();

		if ((now - window_start_ms) >= (uint32_t)CONFIG_ANT_DIV_WINDOW_MS) {
			window_start_ms = now;
			rotate_antenna();
		}
	}
}

static void print_rssi_q3(int16_t ema_q3)
{
	int32_t deci = ((int32_t)ema_q3 * 10) / 8;
	int32_t whole = deci / 10;
	int32_t frac = deci % 10;

	if (frac < 0) {
		frac = -frac;
	}

	printk("%4d.%d", (int)whole, (int)frac);
}

static void print_rssi_or_na(const struct antenna_div_tracker *t, uint8_t ant)
{
	if (t->samples[ant] == 0U) {
		printk("   n/a");
		return;
	}

	print_rssi_q3(antenna_div_policy_ema_q3(t, ant));
}

static void print_delta(const struct antenna_div_tracker *t)
{
	if (t->samples[0] == 0U || t->samples[1] == 0U) {
		printk("   n/a\n");
		return;
	}

	int32_t delta_q3 = (int32_t)antenna_div_policy_ema_q3(t, 0U) -
			   (int32_t)antenna_div_policy_ema_q3(t, 1U);
	int32_t mag = (delta_q3 < 0) ? -delta_q3 : delta_q3;

	printk("   %s%d.%d\n", (delta_q3 < 0) ? "-" : "+", (int)(mag / 8),
	       (int)((mag % 8) * 10 / 8));
}

void antenna_div_print_status(void)
{
	antenna_div_service();

	printk("Antenna diversity: %s, mode=%s, current=ANT%u\n",
	       gpio_ready ? "enabled" : "DISABLED", antenna_div_mode_name(ant_mode),
	       (unsigned int)(current_ant + 1U));

	if (!gpio_ready) {
		printk("  reason: %s\n", antenna_div_unavailable_reason());
		return;
	}

	printk("  trk   ANT1 dBm  n1  loss1    ANT2 dBm  n2  loss2  amb   d(ANT1-ANT2)\n");

	unsigned int shown = 0U;

	for (uint8_t i = 0U; i < ANTENNA_DIV_TRACKERS; i++) {
		const struct antenna_div_tracker *t = &ant_stats.tracker[i];

		if (!t->seen) {
			continue;
		}

		printk("  %3u   ", (unsigned int)i);
		print_rssi_or_na(t, 0U);
		printk("  %4u  %5u    ", (unsigned int)t->samples[0],
		       (unsigned int)t->losses[0]);
		print_rssi_or_na(t, 1U);
		printk("  %4u  %5u  %3u", (unsigned int)t->samples[1],
		       (unsigned int)t->losses[1], (unsigned int)t->losses_amb);
		print_delta(t);
		shown++;
	}

	if (shown == 0U) {
		printk("  no samples yet\n");
	}
}

#else

typedef int antenna_div_disabled_unit;

#endif /* CONFIG_ANT_DIV */
```

### 5.6 根 Kconfig 的 ANT_DIV 块（追加到文件末尾）

```kconfig
# SE2431L FEM antenna diversity (measurement + adaptive selection).
# See docs/se2431l-fem-porting.md.
config ANT_DIV
    bool "SE2431L antenna diversity measurement"
    depends on MPSL_FEM
    default n
    help
        Measure per-antenna RSSI on a board with an SE2431L FEM whose
        ANT_SEL pin is wired to a GPIO. ANT_SEL low selects ANT1 and
        high selects ANT2; antenna selection is independent of the
        PA/LNA mode pins. AUTO mode measures both ports in turn and
        switches only when the gain difference is persistent; WINDOW and
        ALT remain manual measurement modes.

choice ANT_DIV_MEASURE_MODE
    prompt "Antenna measurement rotation"
    depends on ANT_DIV
    default ANT_DIV_MODE_AUTO

config ANT_DIV_MODE_AUTO
    bool "Adaptive (measure both ports, then switch)"
    help
        Champion antenna plus periodic or loss-triggered A/B rounds.
        Keeps the current antenna unless a challenger wins the
        configured number of rounds by the hysteresis margin.

config ANT_DIV_MODE_WINDOW
    bool "Time windows (manual measurement)"
    help
        Measurement aid: hold one antenna for ANT_DIV_WINDOW_MS, then switch.

config ANT_DIV_MODE_ALT
    bool "Packet blocks"
    help
        Switch antenna after ANT_DIV_ALT_PACKETS accepted frames.
endchoice

config ANT_DIV_WINDOW_MS
    int "Antenna window length (ms)"
    depends on ANT_DIV
    default 2000
    range 100 60000
    help
        Time each antenna is held in manual window mode.

config ANT_DIV_ALT_PACKETS
    int "Packets per antenna block in packet-block mode"
    depends on ANT_DIV
    default 32
    range 1 4096
    help
        Frames received on one antenna before packet-block mode switches.

config ANT_DIV_PA_GAIN_DB
    int "SE2431L PA gain (dB)"
    depends on ANT_DIV
    default 23
    range 0 30
    help
        Nominal small-signal gain of the SE2431L PA path. Keep it equal
        to the devicetree tx-gain-db of the FEM node. MPSL does the
        actual TX power split; this value feeds the compile-time check
        in src/connection/esb.c.

config ANT_DIV_MAX_NRF_TX_POWER_DBM
    int "Maximum nRF radio port TX power (dBm)"
    depends on ANT_DIV
    default 8
    range -40 8
    help
        Upper bound for the power the nRF radio port itself delivers
        while the SE2431L PA is enabled. CONFIG_RADIO_TX_POWER is the
        target at the FEM output, so MPSL runs the radio at
        CONFIG_RADIO_TX_POWER - ANT_DIV_PA_GAIN_DB.

config ANT_DIV_MAX_FEM_OUTPUT_DBM
    int "Maximum SE2431L output power (dBm)"
    depends on ANT_DIV
    default 24
    range -40 30
    help
        Ceiling for the FEM output target. The SE2431L PA is rated
        24 dBm at 3.6 V and about 22.5 dBm at 3.3 V, so 24 dBm is the
        sane maximum; asking for more only saturates the PA. Boards
        without a FEM keep the 30 dBm default of CONFIG_RADIO_TX_POWER;
        a FEM board lowers it in its own defconfig (the DRX board sets
        24) or the build stops here instead of overdriving the PA.
        24 dBm needs a licence; the EU 20 dBm EIRP limit applies to
        unlicensed use.
config ANT_DIV_AUTO_DWELL_MS
    int "Dwell time per antenna in an adaptive round (ms)"
    depends on ANT_DIV
    default 600
    range 200 5000
    help
        Time each antenna is measured before the round is judged.

config ANT_DIV_AUTO_PERIOD_MS
    int "Adaptive re-measurement period (ms)"
    depends on ANT_DIV
    default 30000
    range 2000 600000
    help
        Periodic refresh of the champion antenna. Also re-measured
        earlier when the aggregate loss rate crosses the trigger.

config ANT_DIV_AUTO_SILENCE_MS
    int "Radio-silence watchdog for an adaptive round (ms)"
    depends on ANT_DIV
    default 5000
    range 0 60000
    help
        Triggers a measurement after this long without a received frame.
        A champion that went deaf produces no loss evidence, so silence
        is the only signal that gets the link back. 0 disables it.

config ANT_DIV_AUTO_COOLDOWN_MS
    int "Minimum time between adaptive switches (ms)"
    depends on ANT_DIV
    default 15000
    range 0 600000

config ANT_DIV_AUTO_LOSS_TRIGGER_PMT
    int "Loss-rate trigger for an early round (per mille)"
    depends on ANT_DIV
    default 100
    range 0 1000
    help
        0 disables the loss trigger and leaves only the periodic round.

config ANT_DIV_AUTO_MIN_SAMPLES
    int "Minimum frames per antenna in a round"
    depends on ANT_DIV
    default 16
    range 1 4096

config ANT_DIV_AUTO_HYSTERESIS_DB
    int "Decision hysteresis (dB)"
    depends on ANT_DIV
    default 3
    range 1 15

config ANT_DIV_AUTO_CONFIRM_ROUNDS
    int "Rounds a challenger must win before switching"
    depends on ANT_DIV
    default 2
    range 1 10

config ANT_DIV_AUTO_MAJORITY_PCT
    int "Weighted majority needed to switch (percent)"
    depends on ANT_DIV
    default 60
    range 50 100
```

### 5.7 esb.c 的编译期断言（插在 `#include "system/clock_control.h"` 之后）

```c
/* CONFIG_RADIO_TX_POWER is the target power at the FEM output; MPSL splits it
 * into an nRF radio level plus PA control using the devicetree tx-gain-db.
 * Keep both the radio port and the FEM output inside their limits.
 */
#if defined(CONFIG_ANT_DIV) && (CONFIG_ANT_DIV_PA_GAIN_DB > 0)
BUILD_ASSERT((CONFIG_RADIO_TX_POWER - CONFIG_ANT_DIV_PA_GAIN_DB) <=
             CONFIG_ANT_DIV_MAX_NRF_TX_POWER_DBM,
             "CONFIG_RADIO_TX_POWER minus the SE2431L PA gain exceeds the radio port limit");
BUILD_ASSERT(CONFIG_RADIO_TX_POWER <= CONFIG_ANT_DIV_MAX_FEM_OUTPUT_DBM,
             "CONFIG_RADIO_TX_POWER exceeds the SE2431L output power limit");
#endif
```

同文件还需要两处调用，位置在拿到 seq_result 之后、处理重复包之前（esb_execute_composite 与 esb_receive_normal 各一处）：

```c
if (!relayed && (seq_result == 0 || seq_result == 1)) {
	/* A relayed repair carries the helper RSSI, not this receiver antenna path. */
	antenna_div_note_packet(tracker_id, (int8_t)payload->rssi, seq_result == 1);
}
```

注意 !relayed：中继修复帧带的是转发设备的 RSSI，不能算进本机天线统计。若目标分支没有 relayed 变量，直接写 `if (seq_result == 0 || seq_result == 1)`。tracker_id 用帧所属 tracker 编号；没有 TDMA/tracker 概念的固件固定传 0。

本分支的 tracker 端口（`se2431l-antdiv-port`）实际就是这么接的。tracker 是发送端，唯一能拿到的无线样本是接收器回的 PONG 下行 RSSI，所以在 `case ESB_EVENT_RX_RECEIVED` 里、PONG CRC 校验通过之后固定以 slot 0 喂统计，并把 `ping_failures > 0` 当作 gap：

```c
/* The tracker is the transmitter: its only radio sample is the
 * receiver PONG, so feed that downlink RSSI into the shared
 * diversity statistics under the fixed local tracker slot. */
antenna_div_note_packet(0U, (int8_t)rx_payload.rssi, ping_failures > 0);
```

还要在 `static void esb_thread(void)` 的 `while (1) {` 开头加一行 `antenna_div_service();`，否则没有收包时 WINDOW 模式不会按时轮换天线。

### 5.8 console.c 的改动

在 `#include "connection/esb.h"` 后加 `#include "connection/antenna_div.h"`；命令表加 `{"antdiv", console_cmd_antdiv},`；帮助里加一行说明；然后插入这个函数：

```c

```

### 5.9 板级 boards/nini_slimevr/nini_slimevr_drx/

#### nini_slimevr_drx.dts

```dts
// Copyright (c) 2024 Nordic Semiconductor ASA
// SPDX-License-Identifier: Apache-2.0

// 板级设备树：nini_slimevr_drx ——【追踪器 tracker + SE2431L FEM / 双天线】（nRF52833 QDAA）
// 由 nini_slimevr_uf2 板派生：把 SPI3/IMUCLK 占用的 P0.28/29/30/0.02 让给 SE2431L 的
// CTX/CPS/ANT_SEL/CSD，状态灯改到 P0.04，按键改到 P0.11。硬件无 IMU/磁力计。
// 由我们注入的 nini 板级文件（上游 jitingcn 仓不含）。
// 与旧板 nini_slimevr_mag_uf2 的硬件差异：
//   ① 三颗 LED 改为【共阴】接法（高电平点亮），新增红灯：
//      红 P0.09 / 绿 P0.10 / 蓝 P0.20（上板实测订正史：初版红绿写反→换 LED 红蓝对调→再换 LED 红绿对调→又换 LED 红绿再对调），全部 GPIO_ACTIVE_HIGH、PWM_POLARITY_NORMAL，
//      不再用 GPIO_OPEN_DRAIN 与 nordic,invert；
//   ② P0.18 接 nRF 的 nRESET（UICR gpio-as-nreset），不再是普通 GPIO/按键；
//   ③ 板载 32.768kHz 晶振（LFXO 走应用 Kconfig CLOCK_USE_LFXO，默认开，无需 dts 配置）；
//   ④ 磁力计为 QMC5883P（I2C 0x2C，驱动另行注入），dts 侧仍为通用 i2c-device 占位。
// 其余引脚（SW0/INT/CHG/STDBY/PWR/SPI3/I2C0/IMUCLK）与旧板一致。

/dts-v1/;
#include <nordic/nrf52833_qdaa.dtsi>
#include <zephyr/dt-bindings/gpio/gpio.h>
#include <zephyr/dt-bindings/gpio/nordic-nrf-gpio.h>
#include <zephyr/dt-bindings/pinctrl/nrf-pinctrl.h>


&pinctrl {
	spi3_default: spi3_default {
		group1 {
			psels = <NRF_PSEL(SPIM_MISO, 0, 28)>,
					<NRF_PSEL(SPIM_MOSI, 0, 29)>,
					<NRF_PSEL(SPIM_SCK, 0, 30)>;
		};
	};

	spi3_sleep: spi3_sleep {
		group1 {
			psels = <NRF_PSEL(SPIM_MISO, 0, 28)>,
					<NRF_PSEL(SPIM_MOSI, 0, 29)>,
					<NRF_PSEL(SPIM_SCK, 0, 30)>;
			low-power-enable;
		};
	};

	i2c0_default: i2c0_default {
		group1 {
			psels = <NRF_PSEL(TWIM_SDA, 0, 17)>,
					<NRF_PSEL(TWIM_SCL, 0, 15)>;
			bias-disable;
		};
	};

	i2c0_sleep: i2c0_sleep {
		group1 {
			psels = <NRF_PSEL(TWIM_SDA, 0, 17)>,
					<NRF_PSEL(TWIM_SCL, 0, 15)>;
			bias-disable;
			low-power-enable;
		};
	};

	/* IMUCLK：P0.03 输出 32768Hz（pwmclock 节点，PWM0 ch1）。默认关闭，
	 * 由固件 pwmclock 门控按需开启（详见计划书 §7.4）。
	 * P0.02 在本板上是 SE2431L 的 CSD，由 gpio-hog 常高。 */
	pwm0_default: pwm0_default {
		group1 {
			psels = <NRF_PSEL(PWM_OUT0, 0, 4)>,
					<NRF_PSEL(PWM_OUT1, 0, 3)>;
			nordic,drive-mode = <NRF_DRIVE_D0S1>;
		};
	};

	pwm0_sleep: pwm0_sleep {
		group1 {
			psels = <NRF_PIN_DISCONNECTED>;
			low-power-enable;
		};
	};

	/* 三色 LED（共阴，高电平点亮）：红 P0.09(ch0) / 蓝 P0.20(ch1) / 绿 P0.10(ch2)。
	 * 共阴接法：输出高电平点亮 → 不用 nordic,invert；点亮电平用高驱动 S0H1。 */
	pwm1_default: pwm1_default {
		group1 {
			psels = <NRF_PSEL(PWM_OUT0, 0, 9)>,
					<NRF_PSEL(PWM_OUT1, 0, 20)>,
					<NRF_PSEL(PWM_OUT2, 0, 10)>;
			nordic,drive-mode = <NRF_DRIVE_S0H1>;
		};
	};

	pwm1_sleep: pwm1_sleep {
		group1 {
			psels = <NRF_PSEL(PWM_OUT0, 0, 9)>,
					<NRF_PSEL(PWM_OUT1, 0, 20)>,
					<NRF_PSEL(PWM_OUT2, 0, 10)>;
			low-power-enable;
		};
	};
};


/ {
	model = "NiNi SlimeVR DRX Tracker (SE2431L FEM, dual antenna)";
	compatible = "nini_slimevr_drx";

	chosen {
		zephyr,sram = &sram0;
		zephyr,flash = &flash0;
		zephyr,console = &cdc_acm_uart0;
		zephyr,shell-uart = &cdc_acm_uart0;
	};

	nrf_radio_fem: se2431l_fem {
		/* SE2431L on this board: CTX = P0.30 (TXEN), CPS = P0.29 (RXEN),
		 * CSD = P0.02 (gpio-hog, kept high), ANT_SEL = P0.28.
		 */
		compatible = "radio-fem-two-ctrl-pins";
		ctx-gpios = <&gpio0 30 GPIO_ACTIVE_HIGH>;
		ctx-settle-time-us = <23>;
		crx-gpios = <&gpio0 29 GPIO_ACTIVE_HIGH>;
		crx-settle-time-us = <10>;
		tx-gain-db = <23>;
		rx-gain-db = <12>;
	};

	antdiv: antenna-diversity {
		/* ANT_SEL low = ANT1, high = ANT2; switched by the adaptive policy. */
		compatible = "slimevr,antenna-diversity";
		ant-sel-gpios = <&gpio0 28 GPIO_ACTIVE_HIGH>;
	};

	pwmleds {
		compatible = "pwm-leds";
		/* 色序对齐 led.c 三色约定：pwm-led0=红 / pwm-led1=绿 / pwm-led2=蓝。
		 * 共阴高电平点亮 → PWM_POLARITY_NORMAL（旧板为 INVERTED）。 */
		pwm_led0: pwm_led_0 {
			/* Real status LED of the DRX board: single LED on P0.04, active low. */
			pwms = <&pwm0 0 PWM_MSEC(1) PWM_POLARITY_INVERTED>;
		};
		pwm_led1: pwm_led_1 {
			pwms = <&pwm1 2 PWM_MSEC(1) PWM_POLARITY_NORMAL>; /* 绿灯=P0.10（实测订正：再换 LED 红绿对调）*/
		};
		pwm_led2: pwm_led_2 {
			pwms = <&pwm1 1 PWM_MSEC(1) PWM_POLARITY_NORMAL>; /* 蓝灯=P0.20（实测订正）*/
		};
	};

	leds {
		compatible = "gpio-leds";
		/* 色序：led0=红 P0.09 / led1=绿 P0.10 / led2=蓝 P0.20（led.h 三色约定）。
		 * 共阴接法：GPIO_ACTIVE_HIGH、不用 GPIO_OPEN_DRAIN（旧板共阳为
		 * ACTIVE_LOW|OPEN_DRAIN）。 */
		led0: led_0 {
			gpios = <&gpio0 9 GPIO_ACTIVE_HIGH>; /* 红（实测订正：再换 LED 红绿对调）*/
		};
		led1: led_1 {
			gpios = <&gpio0 10 GPIO_ACTIVE_HIGH>; /* 绿（实测订正：再换 LED 红绿对调）*/
		};
		led2: led_2 {
			gpios = <&gpio0 20 GPIO_ACTIVE_HIGH>; /* 蓝（实测订正）*/
		};
	};

	buttons {
		compatible = "gpio-keys";
		button0: button_0 {
			gpios = <&gpio0 11 (GPIO_PULL_UP | GPIO_ACTIVE_LOW)>;
			label = "Push button switch 0";
		};
	};

	aliases {
		sw0 = &button0;
		led0 = &led0;
		led1 = &led1;
		led2 = &led2;
		pwm-led0 = &pwm_led0;
		pwm-led1 = &pwm_led1;
		pwm-led2 = &pwm_led2;
		watchdog0 = &wdt;
	};

	pwmclock: pwmclock {
		compatible = "pwm-clock";
		#clock-cells = <1>;
		pwms = <&pwm0 1 PWM_HZ(32768) PWM_POLARITY_NORMAL>;
	};

	battery-divider {
		compatible = "voltage-divider";
		status = "okay";
		io-channels = <&adc 12>; /* Measure VDDHDIV5 */
		output-ohms = <1>;
		full-ohms = <5>;
	};

	zephyr,user {
		/* No IMU, magnetometer, charge or power-switch pins on this board. */
	};
};

&reg1 {
	regulator-initial-mode = <NRF5X_REG_MODE_DCDC>;
};

&radio {
	fem = <&nrf_radio_fem>;
};

&adc {
	status = "okay";
};

&gpiote {
	status = "okay";
};

&gpio0 {
    status = "okay";

	/* SE2431L CSD (pin 20) is wired to P0.02. It must stay high: with CSD
	 * low the FEM stays in mode 0 and neither the PA nor the LNA is enabled.
	 */
	csd_hog: csd-hog {
		gpio-hog;
		gpios = <2 GPIO_ACTIVE_HIGH>;
		output-high;
		line-name = "SE2431L CSD";
	};
};

&gpio1 {
    status = "okay";
};

zephyr_udc0: &usbd {
	compatible = "nordic,nrf-usbd";
	status = "okay";
	cdc_acm_uart0: cdc_acm_uart0 {
		compatible = "zephyr,cdc-acm-uart";
	};
};

&nfct {
	status = "disabled";
};

&uicr {
	nfct-pins-as-gpios;
	/* P0.18 接 nRESET（板上硬件复位键/测试点），让出 GPIO 功能。
	 * DFU 双击进 bootloader 用 SW0（P0.04），见固件侧配置。 */
	gpio-as-nreset;
};

&wdt {
	status = "okay";
};

&pwm0 {
	status = "okay";
	pinctrl-0 = <&pwm0_default>;
	pinctrl-1 = <&pwm0_sleep>;
	pinctrl-names = "default", "sleep";
};

&pwm1 {
	status = "okay";
	pinctrl-0 = <&pwm1_default>;
	pinctrl-1 = <&pwm1_sleep>;
	pinctrl-names = "default", "sleep";
};

&spi3 {
	/* P0.28/29/30 are the SE2431L CTX/CPS/ANT_SEL pins on this board.
	 * No IMU is fitted, so the SPI bus stays disabled.
	 */
	status = "disabled";
	compatible = "nordic,nrf-spim";
	pinctrl-0 = <&spi3_default>;
	pinctrl-1 = <&spi3_sleep>;
	pinctrl-names = "default", "sleep";
	max-frequency = <DT_FREQ_M(24)>;
	cs-gpios = <&gpio0 31 GPIO_ACTIVE_LOW>;

	imu_spi: imu_spi@0 {
		status = "disabled";
		compatible = "vnd,spi-device";
		spi-max-frequency = <DT_FREQ_M(24)>;
		label = "imu-spi";
		reg = <0>;
	};
};

&i2c0 {
	compatible = "nordic,nrf-twim";
	status = "disabled";
	zephyr,concat-buf-size = <1023>;
	zephyr,flash-buf-max-size = <1023>;
	clock-frequency = <I2C_BITRATE_FAST>;
	pinctrl-0 = <&i2c0_default>;
	pinctrl-1 = <&i2c0_sleep>;
	pinctrl-names = "default", "sleep";

	mag: mag@0 {
		status = "disabled";
		compatible = "i2c-device";
		label = "mag";
		reg = <0>;
	};
};
```

#### nini_slimevr_drx_defconfig

```conf
# Copyright (c) 2026
# SPDX-License-Identifier: Apache-2.0

CONFIG_ARM_MPU=y
CONFIG_HW_STACK_PROTECTION=y
CONFIG_GPIO=y
CONFIG_GPIO_HOGS=y

CONFIG_SLIMEVR_USB_DEVICE_MANUFACTURER="SlimeVR"
CONFIG_SLIMEVR_USB_DEVICE_PRODUCT="NiNi SlimeVR DRX Tracker (SE2431L)"

CONFIG_BATTERY_USE_REG_BUCK_MAPPING=y
CONFIG_SENSOR_ROTATION_0=y

# No IMU/magnetometer is fitted on the DRX board: keep sensor drivers minimal.
CONFIG_SENSOR_IMU_DRIVERS_MINIMAL=y
CONFIG_SENSOR_MAG_DRIVERS_MINIMAL=y

# SE2431L FEM: MPSL drives CTX/CPS; ANT_SEL is a plain GPIO handled in software.
# CONFIG_ESB already selects MPSL and, without ESB_MPSL_TIMESLOT, MPSL_FEM_ONLY.
CONFIG_MPSL_FEM=y
CONFIG_MPSL_FEM_SIMPLE_GPIO=y

# Adaptive dual antenna selection on ANT_SEL (P0.28); set_ant_A/B still lock manually.
CONFIG_ANT_DIV=y
CONFIG_ANT_DIV_MODE_AUTO=y
CONFIG_ANT_DIV_WINDOW_MS=2000

# generate for adafruit uf2 bootloader flashing
CONFIG_BUILD_OUTPUT_UF2=y
CONFIG_BUILD_OUTPUT_UF2_FAMILY_ID="0x621e937a"
```

#### Kconfig.nini_slimevr_drx

```kconfig
# Copyright (c) 2026
# SPDX-License-Identifier: Apache-2.0

config BOARD_NINI_SLIMEVR_DRX
	bool "NiNi SlimeVR DRX tracker with SE2431L FEM"
	select SOC_NRF52833_QDAA
	select BOARD_HAS_DTS
	help
	  Enable support for the NiNi SlimeVR DRX tracker: nRF52833 with an
	  SE2431L FEM (CTX P0.30, CPS P0.29, CSD P0.02) and a dual-antenna
	  ANT_SEL switch on P0.28. No IMU or magnetometer is fitted.
```

#### board.yml

```yaml
# Copyright (c) 2026
# SPDX-License-Identifier: Apache-2.0

board:
  name: nini_slimevr_drx
  full_name: NiNi SlimeVR DRX Tracker (SE2431L FEM)
  vendor: nini_slimevr
  socs:
    - name: nrf52833
```

#### board.cmake

```cmake
# Copyright (c) 2026
# SPDX-License-Identifier: Apache-2.0

board_runner_args(jlink "--device=nRF52833_xxAA" "--speed=4000")
board_runner_args(pyocd "--target=nrf52833" "--frequency=4000000")

include(${ZEPHYR_BASE}/boards/common/nrfjprog.board.cmake)
include(${ZEPHYR_BASE}/boards/common/jlink.board.cmake)
include(${ZEPHYR_BASE}/boards/common/pyocd.board.cmake)
```

#### nini_slimevr_drx.yaml

```yaml
# Copyright (c) 2026
# SPDX-License-Identifier: Apache-2.0

identifier: nini_slimevr_drx
name: nini_slimevr_drx
vendor: NiNi_Unicorn
type: mcu
arch: arm
ram: 128
flash: 512
toolchain:
  - zephyr
  - gnuarmemb
  - xtools
supported:
  - adc
  - usb_device
  - ble
  - pwm
  - spi
  - watchdog
  - counter
  - netif:openthread
  - gpio
```

### 5.10 docs/overlays/se2431l-fem.overlay 与 .conf（其它板复用模板）

```dts
/*
 * SE2431L FEM + antenna diversity overlay template (tracker repo).
 *
 * Use this on a tracker board that has the SE2431L wired to the nRF as
 * on the NiNi SlimeVR DRX board:
 *   CTX   (pin 24) <- P0.30 (TXEN)      PA enable
 *   CPS   (pin 21) <- P0.29 (RXEN)      LNA enable
 *   CSD   (pin 20) <- P0.02, kept high  mode control (low = all off)
 *   ANT_SEL (pin16) <- P0.28            0 = ANT1, 1 = ANT2
 *   T/R   (pin 6)  -> nRF ANT through the matching network
 *
 * Replace the pins with the actual wiring. Do not reuse them for SPI/I2C.
 */

#include <zephyr/dt-bindings/gpio/gpio.h>

/ {
	nrf_radio_fem: se2431l_fem {
		/* NCS 3.4 name; MPSL_FEM_GENERIC_TWO_CTRL_PINS_SUPPORT is keyed on it. */
		compatible = "radio-fem-two-ctrl-pins";
		ctx-gpios = <&gpio0 30 GPIO_ACTIVE_HIGH>; /* CTX: 1 = TX */
		ctx-settle-time-us = <23>;
		crx-gpios = <&gpio0 29 GPIO_ACTIVE_HIGH>; /* CPS: 1 = RX LNA */
		crx-settle-time-us = <10>;
		tx-gain-db = <23>;
		rx-gain-db = <12>;
	};

	antdiv: antenna-diversity {
		compatible = "slimevr,antenna-diversity";
		ant-sel-gpios = <&gpio0 28 GPIO_ACTIVE_HIGH>; /* 0 = ANT1, 1 = ANT2 */
	};
};

&radio {
	fem = <&nrf_radio_fem>;
};

&gpio0 {
	/* CSD must stay high, otherwise the SE2431L sits in mode 0. */
	csd_hog: csd-hog {
		gpio-hog;
		gpios = <2 GPIO_ACTIVE_HIGH>;
		output-high;
		line-name = "SE2431L CSD";
	};
};
```

```conf
# SE2431L FEM + antenna diversity measurement configuration (tracker repo).
# Pair with docs/overlays/se2431l-fem.overlay.

# CONFIG_ESB already selects MPSL; without ESB_MPSL_TIMESLOT it also selects
# MPSL_FEM_ONLY, so MPSL does not take over the radio.
CONFIG_MPSL_FEM=y
CONFIG_MPSL_FEM_SIMPLE_GPIO=y

# Adaptive ANT_SEL selection plus the antdiv console command.
CONFIG_ANT_DIV=y
CONFIG_ANT_DIV_MODE_AUTO=y
CONFIG_ANT_DIV_WINDOW_MS=2000

# CONFIG_RADIO_TX_POWER is the target power at the FEM output. MPSL splits
# it into a radio level plus PA control via the devicetree tx-gain-db.
# 24 dBm is the SE2431L PA limit; the radio port then runs at about +1 dBm
# (inside the nRF52 +8 dBm maximum). 3.3 V supply saturates near 22-23 dBm.
# Calibrate on hardware.
CONFIG_RADIO_TX_POWER=24
CONFIG_ANT_DIV_PA_GAIN_DB=23
CONFIG_ANT_DIV_MAX_NRF_TX_POWER_DBM=8
CONFIG_ANT_DIV_MAX_FEM_OUTPUT_DBM=24
```

## 6. 移植 checklist

1. 复制 4 个 antenna_div 源文件和 1 个 binding yaml。确认应用 CMakeLists 用 GLOB 收 src/*.c（本仓库是 `file(GLOB_RECURSE app_sources ...)`，无需改 CMake）。
2. 追加第 5.6 节的 Kconfig 块。ANT_DIV 依赖 MPSL_FEM，没开 FEM 的板子看不到这些选项。
3. 板级 DTS：加 FEM 节点、antdiv 节点、`&radio { fem = ... }`、CSD gpio-hog；把占用 P0.28/29/30/P0.02 的外设（SPI/I2C/PWM pinctrl）删掉或改脚。
4. defconfig：CONFIG_MPSL_FEM=y、CONFIG_MPSL_FEM_SIMPLE_GPIO=y、CONFIG_ANT_DIV=y。不要写 MPSL_FEM_GENERIC_TWO_CTRL_PINS_SUPPORT（无 prompt，写了也被忽略）。

5. 标定 TX 功率。CONFIG_RADIO_TX_POWER 是 FEM 输出目标；24 dBm 目标约需 nRF +1 dBm，配 tx-gain-db=23 自洽。第 5.7 节两条 BUILD_ASSERT 会挡住超限配置。
6. 接 console 命令（第 5.8 节）与 esb 喂数据（第 5.7 节）。没有 TDMA 的固件可以简化 tracker 维度。
7. CI：矩阵加新板一行，或给已有板用 `-DEXTRA_DTC_OVERLAY_FILE=docs/overlays/se2431l-fem.overlay` 与 `-DEXTRA_CONF_FILE=docs/overlays/se2431l-fem.conf` 做叠加构建。

## 7. 验证与标定

### 7.1 编译期
- 目标板 `west build -b nini_slimevr_drx/nrf52833`，或给已有板加 overlay 与 conf 叠加。
- 检查生成的 .config 里有 CONFIG_MPSL_FEM_SIMPLE_GPIO=y 与 CONFIG_ANT_DIV=y，说明 DT 与 Kconfig 都生效。

### 7.2 运行期
- `antdiv status` 打印模式、当前天线、每个 tracker 两根天线的 RSSI、采样数、丢包数、差值。
- 子命令：ant1、ant2、window、alt、off、reset。
- `set_ant_A` / `set_ant_B` 直接锁到某一根天线，`set_ant_auto` 恢复自动轮换；每次 GPIO 电平真正变化都会打印 `ant_now_A` 或 `ant_now_B`。
- `info` 在原有信息末尾追加 `ant_mode: set_ant_A|set_ant_B|set_ant_auto|set_ant_off`。
- 本文第 5.8 节内嵌的 console/antenna_div 片段是基础版；`ant_now_*` 打印与 `antenna_div_mode_command_name()` 以分支源码 `src/connection/antenna_div.c`、`src/console.c` 为准。
- 若打印 Antenna diversity unavailable，说明 DT 没节点、GPIO 没拿到或写 GPIO 失败（失败会锁存到重启）。

### 7.3 测量方法
1. `antdiv reset`，`antdiv window`（默认每 2 s 轮换），让 tracker 正常工作 2 到 5 分钟。
2. 记录每台 tracker 的最后一列 d(ANT1-ANT2)。
3. 换位置（遮挡、朝向、靠近桌面或身体）重复 3 到 5 次，看差值是否稳定。

判定标准：
- 80% 以上 tracker 有稳定 5 dB 以上的天线偏好，值得做按 slot 的自适应切换（下一阶段）。
- 3 到 5 dB 稳定偏好，做一次装好就锁优的全局选择即可。
- 小于 3 dB 或偏好随机，这版硬件分集收益不值得做，保持单天线。

### 7.4 标定
- LNA 打开后 RSSI 抬高约 12 dB 且更早饱和，绝对 dBm 不可直接信，用两天线差值判断。
- EIRP：频谱仪或功率计在已知距离测，确认不超过法规上限（EU 非执照 20 dBm EIRP；24 dBm 目标需持照或室内实测）。
- 灵敏度：关掉 LNA（CPS 拉低走旁路）对比，确认 PA/LNA 真的在工作。

## 8. 坑（按踩到概率排序）

1. CSD 忘了拉高：完全收不到，像配对失败。先量 P0.02 电平。
2. compatible 写成旧名 generic-fem-two-ctrl-pins：NCS 3.4 无此 binding，SIMPLE_GPIO 不会打开，可能编译过但 FEM 完全不工作。
3. 把 CONFIG_RADIO_TX_POWER 当成 nRF 寄存器值：它会被 MPSL 再减 23 dB 变成端口功率，这是设计意图；但 tx-gain-db 写错输出会离谱。
4. GPIO 冲突：P0.28/29/30 在很多 tracker 板是 SPI3，P0.02 常被当 pwmclock。移植前先查板级 pinctrl。
5. LED_TRI_COLOR 路径无条件引用 pwm-led0/1/2 三个节点（src/system/led.c），板上一颗灯也要给三路占位；单灯可以让 pwm-led0 指向真实引脚。
6. 没排除中继帧会污染统计：见第 5.7 节的 !relayed。
7. 切换时机：只在收包处理完成后写 GPIO，不在包中途切；ALT 模式按每 N 个包整块翻转，不逐包翻转（避免与 TDMA 轮转奇偶混叠）。

## 9. 已知限制与未解问题

- 单射频加单 ANT_SEL：同一时刻只能选一根天线，所有 tracker 共享同一个选择。全局统一选择只对共模遮挡有效；逐 tracker 分集需要按 TDMA slot 预测切换，本分支没做。
- 本轮只做测量与手动模式，不做自动决策。
- 跨天线切换期间的丢包无法归属，单独计入 amb 列。
- DRX 验证板没有 IMU 和磁力计：tracker 固件会报传感器错误，用它验证的是 ESB/FEM 射频链路，不是完整 tracker 功能。
- 本机没有 Zephyr SDK，本分支的 DTS/Kconfig 只经过静态推理和 CI 构建验证，未上实板。

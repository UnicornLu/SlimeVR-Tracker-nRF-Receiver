# SE2431L FEM and antenna diversity on the SlimeVR receiver

Status: research + first measurement build. Hardware pins are placeholders
until a receiver board is chosen.

## 1. What the SE2431L offers

The SE2431L is a 2.4 GHz front-end module with a power amplifier, an LNA with
programmable bypass, and an integrated antenna switch for two antennas
(ANT1/ANT2). It has **no "diversity mode" register or mode bit**. Antenna
diversity is exposed as one digital input:

| Signal | Pin | Function |
| --- | --- | --- |
| CTX | 24 | PA enable (1 = transmit) |
| CPS | 21 | LNA enable (1 = receive with LNA) |
| CSD | 20 | Chip shutdown / bypass select, active low |
| ANT_SEL | 16 | Antenna select: 0 = ANT1, 1 = ANT2 |
| T/R | 6 | 50 ohm radio port |
| ANT1 / ANT2 | 15 / 13 | Antenna ports |

ANT_SEL is independent of the PA/LNA control logic: it selects the antenna in
every mode (mode 0 through mode 3), so diversity can be exercised at any time
without touching CTX/CPS. Characteristics from the datasheet:

- ANT1 to ANT2 isolation: -20 dB typical.
- ANT1/ANT2 switching time: 400 ns typical, so a switch between packets is
  cheap; a switch inside a packet corrupts it.
- Sleep current when all controls are low: 0.05 uA typical.
- Rx LNA: 12.5 dB gain, 2 dB noise figure, -8 dBm input P1dB.
- Rx bypass: about -2 dB gain, +10 dBm input P1dB.
- Tx: 23 dB small-signal gain, up to 24 dBm at 3.6 V, 22.5 dBm at 3.3 V,
  21 dBm at 3.0 V, 20.5 dBm at 2.7 V. Rise/fall <= 800 ns.

## 2. Mode and antenna truth table

| Mode | CPS | CSD | CTX | Path |
| --- | --- | --- | --- | --- |
| 0 | 0 | 0 | 0 | All off, sleep |
| 1 | 0 | 1 | 0 | Rx bypass |
| 2 | 1 | 1 | 0 | Rx LNA |
| 3 | X | 1 | 1 | Tx PA |

ANT_SEL applies in every row: 0 enables ANT1, 1 enables ANT2. CSD must be high
for any usable path, so on this receiver CSD is tied to VDD. Do not drive CSD
from a GPIO in the first build: a wrong strap silently disables both paths.

## 3. Wiring into the nRF radio (FEM integration)

The receiver already drives FEMs through Nordic MPSL, not through application
code. The SE2431L fits the MPSL "simple GPIO" FEM profile: two control pins
(PA enable, LNA enable), no SPI, no power-down pin.

Devicetree (see docs/overlays/se2431l-fem.overlay):

    nrf_radio_fem: se2431l_fem {
        compatible = "radio-fem-two-ctrl-pins";
        ctx-gpios = <&gpio1 0 GPIO_ACTIVE_HIGH>;  /* CTX  */
        crx-gpios = <&gpio1 1 GPIO_ACTIVE_HIGH>;  /* CPS  */
        ctx-settle-time-us = <23>;
        crx-settle-time-us = <10>;
        tx-gain-db = <23>;
        rx-gain-db = <12>;
    };

    &radio { fem = <&nrf_radio_fem>; };

Kconfig (see docs/overlays/se2431l-fem.conf):

    CONFIG_MPSL_FEM=y
    CONFIG_MPSL_FEM_SIMPLE_GPIO=y

MPSL_FEM_GENERIC_TWO_CTRL_PINS_SUPPORT must not appear in a configuration
file. It has no prompt, Kconfig derives it from the nrf_radio_fem node's
radio-fem-two-ctrl-pins compatible, and assigning it makes Kconfig abort with
"is assigned in a configuration file, but is not directly user-configurable".

The template also sets CONFIG_MPSL=y. Every FEM board in this repository does
the same; CONFIG_MPSL_FEM_ONLY (link MPSL without initializing it) is the
alternative if MPSL initialization ever conflicts with ESB on a board, but it is
untested here.

MPSL then drives CTX/CPS for all ESB transmit, receive, ACK and retransmit
paths; no application code is needed for PA/LNA switching. MPSL knows only two
control pins, so it cannot drive ANT_SEL. Antenna selection stays application
level (GPIO), which is exactly what the measurement module does.

Two details matter:

1. **Settle times.** MPSL's timing knobs are the PA and LNA "time gaps". The
   existing raw-RSSI helper src/connection/rssi_scan_fem.c asserts
   crx_settle_time_us < 140 us, so the template's 10 us is safe. The AN-1268
   reference design shows the ADF7242 waiting about 23.5 us from PA enable and
   about 192 us from Rx enable; SE2431L itself settles within about 1 us
   (switch on/off < 1 us, PA rise/fall <= 800 ns). The DRX board uses 10 us so
   the LNA is settled even with MPSL FEM timer jitter; the nRF-side gap can
   stay small if the matching network is clean.
2. **PA gain and TX power.** CONFIG_RADIO_TX_POWER is the target power at the
   FEM output, not the radio level: the NCS ESB driver passes it to
   mpsl_fem_tx_power_split(), which subtracts the devicetree tx-gain-db and sets
   both RADIO.TXPOWER and the FEM PA control. A 24 dBm target with a 23 dB PA
   puts the radio port near +1 dBm; the SE2431L PA itself is rated 24 dBm at
   3.6 V but only about 22.5 dBm at 3.3 V, so the real output saturates a bit
   below the target. The build-time checks in src/connection/esb.c compare
   CONFIG_RADIO_TX_POWER - CONFIG_ANT_DIV_PA_GAIN_DB against
   CONFIG_ANT_DIV_MAX_NRF_TX_POWER_DBM (default 8 dBm) and
   CONFIG_RADIO_TX_POWER against CONFIG_ANT_DIV_MAX_FEM_OUTPUT_DBM (default
   24 dBm), so a target the radio or the PA cannot reach fails the build
   instead of silently clamping or overdriving the PA.
   Calibrate on real hardware: PA compression, supply voltage and antenna VSWR
   all shift the usable level.

## 4. Diversity measurement firmware

Because MPSL has no antenna control, the receiver adds a small application
module:

- dts/bindings/net/wireless/slimevr,antenna-diversity.yaml: ant-sel-gpios.
- src/connection/antenna_div_policy.h/.c: pure integer statistics, host-tested.
- src/connection/antenna_div.h/.c: GPIO control, rotation, console output.
- src/connection/esb.c: every accepted ESB frame (normal and composite paths)
  is reported with its RSSI and whether a sequence gap preceded it.
- src/console.c: the antdiv command.

Enabled with CONFIG_ANT_DIV. Without it the API compiles to empty inline
stubs, so non-diversity boards pay nothing.

Modes:

| Mode | Behaviour |
| --- | --- |
| adaptive (default) | Champion antenna plus A/B measurement rounds; switches only on a persistent majority |
| ant1 / ant2 | Lock one antenna, keep sampling |
| window | Manual measurement: hold one antenna for CONFIG_ANT_DIV_WINDOW_MS (2000 ms), then switch |
| alt | Switch after CONFIG_ANT_DIV_ALT_PACKETS (32) accepted frames |
| off | Park on ANT1 and stop sampling |

If the antdiv devicetree node is missing or the ANT_SEL GPIO cannot be
configured, the module reports the reason on the console and records nothing,
instead of splitting samples between two antennas that never switch.

In the manual modes the antenna changes only after a received frame has been
processed, so it never changes in the middle of a packet. The adaptive mode does
not rotate in the receive path at all: it runs from the ESB maintenance thread
(every 100 ms) and reuses the existing radio-operation gate.

1. CHAMPION: stay on the current antenna. A round starts every
   CONFIG_ANT_DIV_AUTO_PERIOD_MS (30 s), when the aggregate loss rate over the
   last 2 s reaches CONFIG_ANT_DIV_AUTO_LOSS_TRIGGER_PMT (100 per mille = 10%),
   or after CONFIG_ANT_DIV_AUTO_SILENCE_MS (5000 ms) without a single received
   frame, provided CONFIG_ANT_DIV_AUTO_COOLDOWN_MS (15 s) has passed since the
   last switch. The silence watchdog exists because a champion that went deaf
   produces no packets, hence no loss evidence, so nothing else would ever
   trigger the measurement that gets the link back (`0` disables it). The
   watchdog is armed by received traffic and disarmed by a round that heard
   nothing at all, so an idle receiver does not keep measuring. Selecting the mode at runtime (`antdiv auto`, `set_ant_auto`) starts a
   round on the next 100 ms tick instead of waiting for the period; only the
   boot-time default waits AUTO_FIRST_ROUND_DELAY_MS (5 s).
2. ROUND_A: measure the champion for CONFIG_ANT_DIV_AUTO_DWELL_MS (600 ms).
3. ROUND_B: switch to the other port and measure it for the same dwell.
4. Verdict (`antenna_div_policy_decide`): both ports of a tracker need
   CONFIG_ANT_DIV_AUTO_MIN_SAMPLES (16) frames; the tracker votes only when one
   port leads by CONFIG_ANT_DIV_AUTO_HYSTERESIS_DB (3 dB) and the other port's
   gap-loss rate is not better. Votes are weighted by the pair's sample count,
   need CONFIG_ANT_DIV_AUTO_MAJORITY_PCT (60%) of the weight, and the median
   delta must carry the same sign. A tracker whose other port collected fewer
   frames than the minimum (a disconnected, blocked or deeply shadowed antenna)
   votes for the port that kept receiving instead: that one-sided evidence is
   stronger than a dB delta built on a handful of samples and outranks the dB
   vote. The challenger must also win
   CONFIG_ANT_DIV_AUTO_CONFIRM_ROUNDS (2) consecutive rounds; otherwise the
   round ends back on the champion. A round that heard nothing at all is not
   evidence either way: it keeps the pending confirmation and is retried 1 s
   later instead of resetting the count (or leaving the receiver parked on a
   dead port for another period). A round that produced a candidate is retried
   1 s later (AUTO_CONFIRM_GAP_MS) rather than one period later, so a clear
   winner moves ANT_SEL within a few seconds of entering the mode.
5. Switch: acquire the radio gate (a busy gate defers the round and retries every
   100 ms, the `esb_thread` tick), `esb_stop_rx()`, bump the rotation so
   straddling sequence gaps fall into the `amb` column, write ANT_SEL,
   `esb_start_rx()`, release the gate. If RX cannot be restarted the module
   latches `ant-sel switch: radio restart failed`, reports itself unavailable and
   retries `esb_start_rx()` on every tick until the receiver is back.

Rounds are skipped while pairing, OTA, raw data collection or any other radio
operation owns the radio (`esb_channel_is_busy()` / `esb_pairing_is_active()` /
`esb_radio_operation_blocked()`).
`esb_rx_discontinuity()` is deliberately not called: a sub-millisecond switch is
not a deliberate RX blackout.

Statistics: per tracker (up to 16) and per antenna, an RSSI EMA (alpha = 1/8,
stored as dBm * 8), sample count, sequence-gap count and last RSSI. A sequence
gap is charged to the antenna of the tracker's last good packet, but only when
the antenna did not rotate in between; a gap that straddles a rotation goes to
a separate `amb` column because no port can own it. The console prints ANT1 and
ANT2 side by side plus the delta:

    antdiv status
    Antenna diversity: enabled, mode=window, current=ANT1
      trk   ANT1 dBm  n1  loss1    ANT2 dBm  n2  loss2  amb   d(ANT1-ANT2)
        3    -58.3   120      2     -61.0   118      1    0    +2.7

An antenna with no samples prints `n/a` instead of 0.0 dBm, and the delta is
only printed when both sides have samples. The integer q3 EMA has a 3 q3
(0.375 dB) deadband, well below the 2 dB shadowing of a real link.

The console also accepts `set_ant_A`, `set_ant_B` and `set_ant_auto` (`antdiv
auto` does the same). Any real GPIO change prints `ant_now_A` / `ant_now_B` plus
the average RSSI measured on the port being left, for example
`ant_now_B rssi_A=-43` (`rssi_A=na` until that port has samples), and `info`
appends `ant_mode: set_ant_A|set_ant_B|set_ant_auto|set_ant_off`.

All RSSI values are in dBm, so `-43` is stronger than `-70`. The ESB payload
carries the RADIO `RSSISAMPLE` attenuation as a positive magnitude, so
`antenna_div_note_packet()` negates it once on entry; everything above that
point (console, statistics, policy) works in dBm.

`antdiv status` in adaptive mode adds one line with the phase, champion, last
winner, valid trackers, support percentage, median delta, round/switch/deferral
counters and the current aggregate loss rate, e.g.

    auto: phase=champion champion=ANT2 winner=ANT2 valid=3 support=100% median=-6dB rounds=4 switches=1 deferrals=0 loss=0.8%

If a GPIO write ever fails (`gpio_pin_set_dt()` error), the module stops
sampling and reports `ant-sel GPIO write failed` instead of labelling samples
with an antenna the hardware never selected; the GPIO fault latches until
reboot. A failed RX restart is different: the module stays unavailable until a
retry of `esb_start_rx()` succeeds, then it resumes on its own.

## 5. Why a single radio cannot get full diversity gain

The receiver has one radio and one ANT_SEL. Only one antenna is active at a
time, and all trackers share it. This gives:

- **Common-mode gain:** if an enclosure, a desk or a body blocks one antenna
  for the whole receiver, the better antenna is worth several dB for every
  tracker. That is a real benefit.
- **No per-tracker gain:** if tracker A is better on ANT1 and tracker B on
  ANT2, only one of them can be served at a time. Per-tracker selection would
  need the switch to follow the TDMA slot schedule, and an unknown next packet
  in continuous Rx makes per-tracker switching unsafe. A per-packet global
  flip is worse than useless: with an even number of trackers in a round, each
  tracker keeps landing on the same antenna (aliasing), which is why the
  packet-block mode switches after a whole block instead.
- Nordic's per-packet antenna-diversity scheme (IEEE 802.15.4 preamble RSSI)
  does not apply: ESB receives continuously, the preamble is not exposed, and
  the same packet cannot be re-received on the other antenna.

Decision rule after collecting data (per tracker, both antennas with at least
~100 samples):

- At least 80% of trackers show a stable >= 5 dB preference and the preference
  agrees across trackers: worth implementing a slow global adaptive policy.
- A stable 3-5 dB common-mode preference only: use a one-time antenna choice
  (or a manual console lock); runtime switching adds little.
- Below 3 dB or no consistency: do not implement adaptive diversity.

## 6. Measurement procedure

1. Flash a build with the overlay and CONFIG_ANT_DIV=y.
2. Confirm the console reports "Antenna diversity: enabled"; check the FEM is
   actually active (range increases, current draw rises).
3. Run antdiv status with trackers at their normal distance and leave adaptive
   mode on for several minutes while the trackers move; watch winner, support,
   median and the switch counter.
4. Repeat with antdiv ant1 and antdiv ant2 for a static A/B baseline, and with
   antdiv window / antdiv alt when you want a plain rotation to compare against.
5. Compare per-tracker deltas and loss counts; also compare link quality and
   throughput, not just RSSI, because the LNA shifts the RSSI offset (see
   below).

## 7. Known calibration and integration gaps

- **RSSI offset:** the 12.5 dB LNA raises reported RSSI by roughly its gain,
  and the RSSISAMPLE value saturates earlier. Relative comparisons across
  antennas remain valid; absolute dBm and any threshold tuned without the FEM
  must be re-checked. CONFIG_TDMA_DIAGNOSTICS and rssi_scan results need the
  same treatment.
- **raw RSSI scan:** src/connection/rssi_scan_fem.c programs MPSL LNA events
  directly. With the SE2431L it also needs CTX low and CPS high; the MPSL
  simple-GPIO implementation already does that through the FEM API. The module
  keeps working, but the FEM gain is not compensated in its output.
- **scan versus diversity:** during a raw RSSI scan ESB reception stops, so no
  frames reach the diversity module and ANT_SEL stays where the last rotation
  left it; rssi_scan_fem.c also disables the FEM for the scan. Scan numbers are
  therefore one antenna without LNA gain and are not comparable with the
  per-antenna values from antdiv status. Lock the antenna with antdiv ant1
  before a scan that must match a measurement run, and add rx-gain-db back when
  comparing scan RSSI with receive-path RSSI.
- **TX power:** must be calibrated per board (supply, matching, antenna). The
  build-time assert only prevents obviously unsafe settings.
- **Sleep:** CSD tied to VDD keeps the FEM out of its 0.05 uA sleep state.
  Acceptable for a USB-powered receiver; driving CSD from a GPIO is a later
  optimization.
- **VDD2 / decoupling:** VCC1/VCC2 need the datasheet decoupling; do not power
  the PA from a noisy rail.
- **ANT_SEL timing:** ANT_SEL is only changed after a frame; do not move the
  switch into the middle of the MPSL timing windows.

## 8. What is still needed from hardware / vendor material

Local drivers-docs already contains the SE2431L datasheet, AN-1268, the AT2401C
datasheet and the nRF21540 OPS. Still useful:

- SE2431L-EK1 evaluation board schematic and layout (matching network values,
  ANT1/ANT2 placement) - the datasheet gives pins, not the reference BOM.
- The chosen receiver board's RF schematic and stackup, plus antenna VSWR or
  return loss for both antennas.
- The intended enclosure/antenna placement, since diversity only pays for
  common-mode blockage.
- Target EIRP and the regulatory limit for the product market (FCC/CE), to fix
  CONFIG_RADIO_TX_POWER.
- Confirmation of the exact nRF52 variant and its FEM pin budget (PPI/GPIOTE
  channels are shared with ESB and rssi_scan).
- If FCS is required: the SE2431L has no antenna-diversity feedback pin, so the
  only diversity metric available is RSSI plus sequence-gap statistics.

## 9. Verification

- Host tests: python tests/host/antenna_div/run.py (statistics, EMA, mode
  selection, saturation, invalid input).
- Simulator: NO_SANITIZE=1 python tests/host/antenna_div/sim/run.py (the real
  antenna_div.c/.h on stub Zephyr APIs: WINDOW/ALT timing, 32-bit wrap, GPIO
  faults, gap attribution, 20 s 10-tracker fleet).
- Build with docs/overlays/se2431l-fem.conf and .overlay on a FEM-capable
  board; without CONFIG_ANT_DIV the firmware must build unchanged.
- On hardware: antdiv status must show both antennas and the printed current
  antenna must follow the configured mode.

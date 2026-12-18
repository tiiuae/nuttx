# i.MX RT NETC CPU optimization plan

Reduce CPU time per delivered packet and scheduling jitter without sacrificing
packet integrity, throughput, or link recovery. The eight findings below are
from static review, not measured speedups. Implement and measure each change
separately so an ineffective optimization can be dropped.

Driver paths below are relative to `arch/arm/src/imxrt/`. The shared NETDEV
worker is in `drivers/net/netdev_upperhalf.c`.

## Implementation status

Frame-sized cache maintenance, deferred TX reclaim, and the bounded RX
worker with ring batching are implemented. Interrupt coalescing and IPv4
IGMP multicast filtering are opt-in and default off pending on-target
measurement. Link polling reuses the control-register read for PHYs that
also report speed and duplex there.

The IOB size is unchanged: select a larger pool element only after measuring
CPU benefit and RAM headroom in the PX4 build. Zero-copy, a shorter MDIO
timeout and broader changes to PHY polling are also deferred until profiling
and hardware validation justify them. No on-target CPU or latency results
are recorded here.

## Establish a baseline

The reviewed PX4 configuration uses a Cortex-M7 with write-back D-cache,
ENETC1 with four switch ports, 16 RX descriptors, 16 TX descriptors (seven
usable packet slots), one LPWORK thread, and a 1,000 ms link poll. The shared
pool has 160 IOBs of 196 bytes each. Record the actual board, clock, build
options, negotiated speeds and traffic mix for each run.

- Measure idle, isolated packets, bursts and sustained RX, TX and bidirectional
  traffic. Use small frames, near-MTU frames and the normal PX4 workload.
  Include unrelated multicast and external-port-only traffic.
- At matched offered packet rates, record CPU utilization, cycles per delivered
  packet, IRQs and worker runs per second, throughput, drops, IOB allocation
  failures, and p99/max LPWORK delay and network-lock hold time. Use aggregate
  counters or cycle timestamps, not per-packet logging.
- Repeat the baseline to establish run-to-run variation. Keep a change only
  when its intended metric improves beyond that variation without new data
  errors, stalls, unexpected drops or missed PX4 deadlines. Compare latency
  and throughput as well as CPU so dropped or delayed work cannot look faster.

## Phase 1: Reduce per-packet work

### 1. Limit payload cache maintenance

In `imxrt_netc.c`, change `imxrt_netc_transmit()` and `imxrt_netc_receive()`
to clean TX and invalidate completed RX payloads over the validated frame
length rounded up to `NETC_DCACHE_LINESIZE`. Buffers are aligned and isolated;
keep the range within `NETC_BUFFER_SIZE`. Allocate the RX packet before the
pre-copy invalidate so allocation failures skip that work.

Keep descriptor maintenance, DMA barriers and the full pre-DMA invalidate in
`imxrt_netc_rxarm()`. Only revisit rearming after proving no dirty payload
lines can survive a handoff on every supported memory mapping.

**Check:** A 64-byte payload range should touch two 32-byte lines instead of
48 per changed operation. Alternate short and long frames across ring wraps,
including lengths just below and above cache-line boundaries. Compare payload
bytes with D-cache enabled.

### 2. Reclaim TX completions in batches

In `imxrt_netc_reclaim()`, preserve the DMA error check but skip the consumer
read and barrier when no TX slots are outstanding. Move routine reclamation
out of every `imxrt_netc_transmit()` call and into deferred completion handling
before reducing TX interrupts. Retain a full-ring retry and timeout recovery.

The upper half currently calls `reclaim` only when TX quota is exhausted.
Arrange for a TX completion to trigger a reclaim pass even with quota left.
Keep the ISR limited to acknowledging and signaling work. Preserve paired
descriptor ownership, per-packet quota and statistics. Account for
`netdev_lower_txdone()` also scheduling work; avoid redundant worker passes
without losing pending TX notifications.

**Check:** A single TX followed by silence must free its IOB without another
send or the link poll. Exercise full rings, wraparound, simultaneous RX/TX,
DMA errors and reset. Verify each packet is released exactly once.

## Phase 2: Bound worker time and interrupt load

### 3. Enforce an RX budget per worker pass

The local budget in `imxrt_netc_receive()` resets after each successful
packet. `netdev_upper_rxpoll_work()` keeps calling it under `net_lock()`.
Limit work across the whole pass, including discarded descriptors. Start
with a budget below the RX ring size and tune against LPWORK delay and drops.

On exhaustion, publish consumed slots, let TX run, release the network lock
and explicitly reschedule pending RX without depending on another interrupt.
Keep the limit NETC-specific or opt-in if the shared worker needs a change;
preserve other drivers' behavior.

**Check:** Sustain RX while sending replies and scheduling unrelated LPWORK.
Verify bounded worker passes, TX progress and delivery of a burst ending
exactly at or just beyond the budget, even with no subsequent traffic.

### 4. Coalesce interrupts with a latency bound

In `imxrt_netc_start()`, `imxrt_netc_interrupt()` and the TX descriptor setup,
replace the RX threshold of one and per-frame TX interrupt requests with
measured batching where supported. First verify threshold encodings, timer
units, interrupt acknowledgement and rearm semantics against the RT118x
reference manual and errata. Add verified register fields in
`hardware/imxrt_netc.h` as needed.

Tune RX and TX separately. Pair higher thresholds with a bounded timeout or
another guaranteed wakeup for sparse traffic. Keep thresholds below usable
ring capacity and preserve the current behavior if no safe fallback exists.

**Check:** Compare IRQs per packet and tail latency for isolated packets,
short bursts and saturation. Verify the last packet or completion is never
stranded and concurrent interrupt acknowledgement does not lose work.

### 5. Batch RX ring register accesses

If register traffic remains significant, snapshot the producer index once
per batch in `imxrt_netc_receive()` and process only completed descriptors.
Refresh the snapshot before declaring the ring empty. Batch consumer updates
only if the hardware permits it; keep DMA error detection and order rearmed
descriptors before publishing the consumer index.

Flush pending updates before a normal yield, empty-ring return or end of a
drop-only batch. Do not publish descriptors after a fault or reset. Avoid
withholding enough slots to starve the smallest supported ring.

**Check:** Count register accesses per packet. Exercise 8- and 16-entry rings,
wraparound, malformed frames, IOB exhaustion and arrivals during batch exit.

## Phase 3: Tune for the workload

### 6. Reduce IOB fragmentation and packet copying

Benchmark these `CONFIG_IOB_BUFSIZE` values in the target board configuration,
keeping `CONFIG_IOB_NBUFFERS=160` initially:

| IOB payload size | IOBs per 1,518-byte RX frame | Pool payload increase |
| --- | ---: | ---: |
| 196 bytes | 8 | Baseline |
| 256 bytes | 6 | 9,600 bytes |
| 512 bytes | 3 | 50,560 bytes |

Pool increases exclude metadata and padding; the IOB layout can change at
256 bytes. Check the linker map and remaining RAM. Do not lower the pool
below the TX descriptor constraints in `Kconfig` or change the global default.

Larger IOBs reduce chain operations, not the staging copy itself. Consider
zero-copy separately only if copying still dominates. It requires DMA-visible,
cache-isolated buffers, explicit lifetime management and a fallback for
chained or unsuitable packets.

**Check:** Compare cycles, allocation failures, peak pool use and RAM headroom
for small and large packets under concurrent socket traffic.

### 7. Filter unwanted multicast before CPU delivery

Measure how much unrelated multicast reaches ENETC1. If significant, replace
unconditional `NETC_ENETC_MCPROMISC` in `imxrt_netc_start()` with supported
station-interface filtering. Implement distinct add/remove behavior for
`imxrt_netc_multicast()` and restore memberships after reset. Preserve required
groups, including IPv6 discovery when callbacks are absent. Fall back to
all-multicast reception when required memberships cannot be represented.

Keep external bridge forwarding in `imxrt_netc_switch.c` unchanged. Do not
assume that disabling IGMP alone means the application needs no multicast.

**Check:** Compare CPU-delivered frame and IRQ counts for unrelated traffic.
Verify joins, leaves, broadcast, discovery, reset and external forwarding.

### 8. Reduce PHY polling stalls

Measure time spent in `imxrt_netc_linkwork()`, `imxrt_netc_switch_link()` and
`imxrt_netc_port_link()` with stable, disconnected and unresponsive PHYs.
If significant, reduce repeated mode reads on stable links while retaining
the two latched-status reads and rechecking negotiation after link changes,
PHY configuration changes or errors. Bound long busy-waits without adding
sleeps under `net_lock()` or breaking MDIO serialization.

Keep ENETC1 external link monitoring active when the CPU interface is down.
Preserve the five-second TX watchdog and independent controller recovery.

**Check:** Measure worst-case lock time and verify cable changes, speed
renegotiation, failed MDIO transactions, same-speed reconnects and TX timeout
recovery while other ports forward traffic.

## Final acceptance

Build the target configuration and representative ENETC0-only, ENETC1-only
and dual-controller configurations. Run the baseline again on hardware with
the selected changes combined. Verify cache-enabled ring wraparound, repeated
interface down/up, independent reset and uninterrupted external switching.
Record before/after metrics, RAM cost and selected settings. Update
`Documentation/platforms/arm/imxrt/index.rst` for changed driver behavior or
configuration. Builds alone do not establish DMA or timing correctness.

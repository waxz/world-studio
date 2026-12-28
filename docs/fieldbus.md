# The fieldbus: TCP protocol, image packing, PLC code

How a PLC (or a robot cell, an HMI, a test tool) exchanges I/O with the simulated line: the frames on the wire, how
an I/O image is packed, and how to use the structured text the studio generates for one channel. The code:
`robotnode/src/robotnode/fieldbus/tcp.py` (frames, layouts, configs; standard library only), `gateway.py` (the TCP
gateway), `inner.py` (the line's side of it), `plc_mock.py`, `st_export.py`, `tia_export.py`, `report.py`. Modules below are named as
`robotnode.fieldbus.<module>`.

Which nodes must run, which file configures what, and the edit-run cycle: [project-workflow.md](project-workflow.md).

```
 robotnode line ──> inner.py ──fastmq──> gateway.py ──TCP :5001──> PLC        (channel "plc")
 (MuJoCo)       <── (the line's   <────────  (a node of    <─TCP :5002── panel      (channel "unloader")
                     controller)              the studio)
```

The inner controller exchanges the whole line's image with the gateway. The gateway serves one TCP port per
**channel** of `fieldbus.yaml`; each channel has its own input image (simulation → client: sensors, counts,
feedback) and output image (client → simulation: run, speeds, pushes). A client sees only the signals its channel
lists, under the names the channel gives them.

## 1. Frames

Two links carry images. The **TCP link** (this section: gateway ↔ PLC) is the one a client sees. The **inner link**
(gateway ↔ the line's inner controller, on fastmq shared memory, topics `<ns>_<line>_fieldbus_inputs` and
`..._fieldbus_outputs`) is the gateway's own business, described under "The gateway" below.

Every message, both ways, is one frame:

| bytes | field | value |
|---|---|---|
| 0..3 | magic | `12 34 56 78` |
| 4 | node | the client's node id (`node:` of the channel); the gateway sends 0 |
| 5 | frame type | see below |
| 6..9 | payload length *n* | u32, in the channel's byte order (`endian:`, LE by default) |
| 10..9+*n* | payload | |
| 10+*n*..13+*n* | magic again | `12 34 56 78`: the frame ended where its length said |

So a frame is the payload plus 14 bytes. A receiver scans for the magic, reads the header, waits for the whole frame,
and accepts it only when the trailing magic is there; otherwise it drops one byte and scans again. Garbage or a torn
frame costs only itself; the frames behind it are found. Payloads are at most 64 KiB (`tcp.MAX_PAYLOAD`); a SIMATIC
AX TcpClient takes 4096 bytes, so the ST export refuses a larger image.

| type | name | client → gateway | gateway → client |
|---|---|---|---|
| 1 | `IO` | the output image (exactly the channel's output size) | the input image, every simulation scan |
| 7 | `LAYOUT_CHECK` | u32 inputs fingerprint, u32 inputs size, u32 outputs fingerprint, u32 outputs size | the channel's four values and a verdict byte: 1 both match, 0 they do not, 2 no layout yet (the simulation is not running) |
| 9 | `TEXT` | (not read by the gateway) | UTF-8: why an image was refused (a wrong size, no simulation yet) |
| 12 | `LAYOUT_JSON` | empty: asks for the channel's layouts | their description (JSON): for a client without a config |
| 13 | `HOLD` | empty: asks for the outputs that keep the line as it is | an output image (empty when not known yet) |

Examples, channel `unloader` (node 2, little-endian):

```
HOLD request          12 34 56 78 | 02 | 0D | 00 00 00 00 |                              | 12 34 56 78
LAYOUT_CHECK request  12 34 56 78 | 02 | 07 | 10 00 00 00 | 42 42 4D 6F  0D 00 00 00      | 12 34 56 78
                                                            04 DD 01 48  01 00 00 00
                                           (inputs 6F4D4242, 13 B; outputs 4801DD04, 1 B)
IO from the gateway   12 34 56 78 | 00 | 01 | 0D 00 00 00 | 01 07 00 00 00 00 2F 68 59 00 00 00 00 | 12 34 56 78
IO from the client    12 34 56 78 | 02 | 01 | 01 00 00 00 | 01                           | 12 34 56 78
```

### A session

1. **Connect** to the channel's port (`host:port` of the config). The gateway takes up to 32 clients per port; one more closes the client that has sent nothing for longest.
2. **LAYOUT_CHECK**: send the four values your code was generated with (`FieldbusContract`). Write no outputs until
   the answer's verdict is 1. Verdict 0: your PLC code and the gateway's config differ, regenerate it. Verdict 2: the
   simulation has not started; ask again (plc_mock asks once a second).
3. **HOLD**: ask for your first output image. It is the line as it is now (each conveyor running or not, at its
   speed), so connecting changes nothing. Then change only what your program decides.
4. **Cycle**: on each input `IO` frame, read the inputs, run your logic, send your whole output image as an `IO` frame.
   Send it every cycle, even when nothing changed: it is your current command image. The simulator applies it at its
   next scan.

Cyclic I/O keeps only the newest: the gateway's writer for a slow client drops an image not yet sent when a newer one
comes, so a client that falls behind gets the latest state, never a queue. A client should do the same (use the
newest input frame of a burst).

**Watchdog** (the channel's `watchdog:` in seconds, 0.5 by default, 0 off): once your client has written the
channel's outputs, they go to the **safe state** when it disconnects, or when no output image came for `watchdog`
seconds of both the wall clock and the simulation's time (a paused simulation never trips it). The safe state, as a
real device's substitute values: conveyors, sorters and sources stopped (`run`, `on` 0), pushers home (`push` 0), no
pulses (`refill`, `empty` 0), a robot on `hold`; set speeds, an elevator's level, a sorter's wheel angles and a robot's
grip stay, so nothing moves somewhere new. The gateway says so in a `TEXT` frame and its log. Your next output image
arms it again; after a reconnect HOLD gives the stopped line, so your program starts it again on purpose. If the
gateway itself ends, the simulator does the same for every device a PLC commanded. Send every cycle (4, below).

**Who may write**: the gateway takes an output image only from a connection whose LAYOUT_CHECK matched (verdict 1),
with the channel's `node:` in its frames, and from one client a channel: the first to write, until it disconnects or the watchdog trips on its silence.
An image with a value that is no finite number, or too large for the line's type, is refused whole (it changes nothing, and does not hold the watchdog off).
Any other is refused with a `TEXT` frame saying why (a second PLC, a stale program, a reader that writes by mistake).

**Reconnect**: after a reconnect do 2 and 3 again. **The simulation restarted** (`clock/t_ns` went back, when the
channel has it): drop your memory and ask HOLD again. **Outputs no channel writes** stay where the line has them (the
gateway holds them); an output belongs to one channel at most.

**Round trip**: a channel with `clock/t_ns` in its inputs and `clock/ack_ns` (and `clock/scan`) in its outputs: copy
them back, and the simulator logs how long a command took (studio's plc_mock does it; 4 ms of simulated time at 1x on
`conveyor_line`).

## The gateway

`robotnode.fieldbus.gateway` serves one TCP port per channel and joins them to the simulation.

```
python -m robotnode.fieldbus.gateway PROJECT [--config fieldbus.yaml] [--line line] [--stats] [--perf-log gateway_perf.csv]
python -m robotnode.fieldbus.gateway PROJECT --write-config all.yaml      # one channel of the whole line, to cut down
```

`worldstudio/run.sh project ...` starts it (the node `gateway`, with `--stats` and `--perf-log logs/gateway_perf.csv`)
when the project's `line:` has `fieldbus:`; a node `plc <channel>` (plc_mock) is started for each channel with a
program. Without `--config` it serves the whole line on one channel, `--host` and `--port` (127.0.0.1:5001); a relative
`--config` is beside the project file. Ports that cannot be opened end it with exit code 2 and the channel list in
its message. SIGTERM (the studio's stop button) closes the ports as Ctrl-C does.

**Config** (`fieldbus.yaml`; `tcp.channels()` reads it, a client reads the same file): `host`, `endian` (`LE`/`BE`),
and `watchdog` (the default for every channel), and `channels:`, each with a required `port` and optional `host`, `endian`, `node` (default 1), `watchdog`, `inputs:` and `outputs:` (devices and their fields,
`"REAL steer[6] = sorter_1/steer"`: a field, its array length, and the simulation's signal it is taken from or given
to). Two channels may not both write the same simulation output; a channel of the whole line is the only channel.

**Reading the numbers** (the Fieldbus tab's Gateway card, the `[stats]` line, `logs/gateway_perf.csv`):

| number | meaning |
|---|---|
| to the client (`in_hz`) | input images sent a second: the simulation's scan rate (250 with a 4 ms scan). A client that is slower than this does not queue them: it reads the newest, and the frames it missed are counted as *dropped* |
| from the client (`out_hz`) | output images the writer sent a second: **the client's own cycle** (1000 / out_hz ms between writes) |
| round trip p50 / p95 / max (`rtt_ms`) | the wait of **every** input image for the output that answers it or a newer one (`clock/ack_ns` ≥ its `clock/t_ns`): what an event in the simulation waits for. The PLC reads only the newest image each scan, so the images it skips wait for the next read |
| newest only (`rtt_ack_ms`) | only the image each output names (the newest the client had): always the freshest, so lower than the round trip; the difference is the skipped images' extra wait |
| newest output | age of the newest output image; over 200 ms with a writer connected means it stalled (the watchdog is 0.5 s) |
| gateway busy (`busy_pct`) | the share of the time the gateway spends handling frames and images, the rest it waits: its own load |
| problems | dropped (slow client), refused (no layout check, or a second writer), rejected (wrong size), watchdog trips, safe states on a disconnect |
| Inputs / Outputs (`io`) | the channel's two images: bytes, fields, fingerprint, and the newest values the clients read and wrote |

**A debug device from the PLC.** Tick the `debug` device (outputs) of a channel in the Fieldbus tab: fixed fields
`cycle_us`, `cycle_max_us`, `exchange_us`, `cycles`, `state`, `fault`, `dbg0..dbg3` (DWORD) and `real0`, `real1`
(REAL). It is the PLC's own: the gateway gives it no counterpart in the simulation (no note, no checker error) and
reports what the PLC wrote in the channel's `io.outputs`; the card shows it as "what the PLC reports" and charts
`debug/cycle_us` (the PLC's real cycle time). Regenerate the PLC code, then in the program:

```
Out.debug.cycle_us := TO_UDINT(gw.ScanPeriod.Last / 1000);      // ns -> us
Out.debug.cycle_max_us := TO_UDINT(gw.ScanPeriod.Max / 1000);
Out.debug.exchange_us := TO_UDINT(gw.LoopLatency.Last / 1000);
```

**Ping-pong: the loop timed on the PLC's own clock.** The debug device has an output `ping` and `ping_rtt_us` and an
input `pong`. The program counts `Out.debug.ping` up each scan and remembers when it sent each index; the gateway
puts the newest `ping` it has seen from the channel's writer into every input image as `debug/pong`; when the PLC
reads a `pong` it sends `now - sent_at[pong]` as `Out.debug.ping_rtt_us`. That is the loop PLC → gateway → PLC with
no clock to synchronise (the echo rides the next simulation image, so it includes up to one image interval, 4 ms at
250/s). `tests/plant-demo/src/plant_demo_main.st` is the example. The card shows it as "ping-pong" and uses it in the
round trip's bar.

The program reads only the newest image, so an echo can jump by several indexes; it matches every index since the last
echo from its history of send times (`ping_rtt_us` the newest, `ping_rtt_max_us` the oldest, `ping_skipped`, and
`ping_seq` so the gateway takes one sample per measurement; the card shows min / p50 / p95 / max of the window).

**Frames arriving in pairs (Nagle).** A PLC's TCP stack may hold a small segment until the previous one is acknowledged;
the acknowledgement travels with the next data the other way, which is the next input image, every few ms. The PLC's
frames then leave in pairs: the card's "arrival burst" and "frames per read" are high (about 50% and 90%), while the PLC's
own scan period is even. `--ack-frames` (project file: `gateway: {autostart: true, args: [--ack-frames]}`) answers every
accepted output image with a 1-byte `ACK` frame (type 14) at once: the acknowledgement rides on it and nothing is held.
The program counts the frame as an unknown type and ignores it. It costs one small frame per PLC image and only helps
while the turnaround (gateway plus network, about 1 ms) is shorter than the PLC's scan. Off by default.

**Finding where the ping-pong time goes** (measuring aids, to be removed from a real program):
- `send_us` / `send_max_us`: the time the PLC's TCP send job takes for an output frame, started → reported done
  (`FieldbusClient.SendLatencyUs()`; it is seen at scans, so it is a whole number of calls). If it is most of the
  ping-pong's fixed part, the CPU's (or PLCSIM's) send is the limit.
- The gateway's **immediate echo** (`--echo-ping`, or `ROBOTNODE_ECHO_PING=1`): each ping is answered at once in an
  extra input image (the newest one with `debug/pong` set), not with the next simulation image, so the ping-pong has
  no image wait (0 to 4 ms) in it. The program sees one more image per ping (the card's "immediate echo" tile says
  it is on). Compare the ping-pong with it on and off: the difference is the image wait, the rest is the path.

**What the round trip measures depends on who writes `clock/ack_ns`.** The gateway times an input image from its sending to
the output that names it. If the communication task writes the acknowledgement, the round trip is only the link (the
fast communication task's scans); if the control program writes it (the image it acted on), the round trip is the whole
reaction: link plus the wait for the control scan. The demo chooses with `AckFromControl` (`tests/plant-demo/src/config.st`,
FALSE by default: the communication task writes it and the card shows the TCP loop alone; TRUE: the control program); the
ping-pong is the link on its own either way.

**Your own debug fields.** The suggested fields are only a start: the `debug` device takes any names and types. In the
Fieldbus tab, open `debug` and use "your own fields" (type, name, a count for an array, add); or write it in the config:

```yaml
outputs:
  debug: {type: Debug, fields: [BIT busy, LREAL load_avg, "WORD temps[3]", DWORD my_counter]}
```

Regenerate the PLC code (the fields become members of `Out.debug`) and the gateway shows each value by its name in the
card and in `io.outputs` (`debug/temps[1]`, ...). Only the fields called `cycle_us`, `cycle_max_us` and `exchange_us`
are shown in ms and charted. A new or changed field changes the layout fingerprint, so restart the gateway and rebuild
the PLC together.

**Who sets the pace.** The gateway answers an output image as soon as it arrives: with a client at 200 cycles a second
the round trip was p50 2.7 ms, p95 5.4 ms, the gateway about 3% busy. So a round trip that is about one **client
cycle** (a PLC writing 48 times a second, 21 ms apart, a round trip of 24 ms) is the client's pace, not the
gateway's. For a PLC the cycle is its task interval times the scans one exchange needs: the OUC blocks are
edge-triggered (a request and its done are separate scans), so one exchange takes about two scans: a 10 ms task
gives about 20 ms, 48 images a second. A shorter task interval (or fewer scans per exchange) speeds it up; the card's
verdict line says when this is the case. It points at the gateway only when `busy_pct` is high.

### Latency: what limits the round trip, what we tried, where it ends

Measured on SIMATIC AX's PLCSIM on a Windows PC, the gateway in WSL behind a Windows port forward (the PLC at
192.168.10.20 to 192.168.10.11:5101, forwarded to the gateway). A real CPU will differ (see the end).

**Result.** Two numbers, chosen by who writes `clock/ack_ns` (the demo's `AckFromControl`):
- **The TCP loop alone** (the communication task writes it): from about 32 ms to **2.96 / 4.5 / 6.93 ms** (p50 / p95 /
  max) with a 1 ms communication task, the PLC's ping-pong from about 30 ms to 4.0 ms (least 2.01 ms).
- **The whole reaction** (the control program writes it): the TCP loop plus the wait for the control scan (half the
  control interval on average) plus its run time: 4.0 to 4.7 ms with a 2 ms control task and a short program, about 13.6
  ms with a 4 ms task whose scan overran (below).

**Conclusion: the TCP loop is within about 0.5 to 0.9 ms of its limit on PLCSIM.** The medians fit a line,
round trip = about 0.5 ms + 1.5 x the communication task's interval (10 ms: 14.9, 5 ms: 8.3, 2 ms: 3.6, 1 ms: 2.9; the
line gives 16, 8.3, 3.6, 2.0). The intercept is the network, the gateway and the CPU's hand-over; the slope is a scan to
read the image plus about half a scan before the send leaves; the ping-pong's least value is exactly two scans. At 1 ms
the line is 0.9 ms below the measurement: the communication program's own run time (0.7 ms of the 1 ms scan) counts in
full there, because the output leaves only at the end of the scan. That run time is the one part that can still be
cut (by about 0.3 ms), and it would also free CPU for the control. A shorter task is not available on PLCSIM: the
communication scan already takes 35 to 65% of the CPU. Below about 1.5 to 2 ms is not reachable with TCP in a cyclic
task here; the tail (p95 4.5, max 6.9 ms) is PLCSIM and Windows jitter. A real CPU will differ.

| setup | round trip p50 / p95 / max | ping-pong |
|---|---|---|
| one 10 ms task, receive job started once per scan | 31.9 ms | 30.7 ms |
| the same, the receive job started again in the scan that took data | about 15 / 19 / 19 ms | 20 ms (2 scans) |
| one 5 ms task | 8.3 / 10.6 / 13.6 ms | 10 ms |
| one 2 ms task, everything in it | 3.6 / 5.4 / 6.6 ms | 4 ms |
| two tasks (control 5 ms, communication 2 ms), whichever state PLCSIM settled into | 7 to 8 / 9.6 to 12 ms | 4 or 6 ms |
| the same with `--ack-frames`, control 5 or 2 ms | 7.3 to 7.8 / 9 to 10 ms | 4 or 6 ms |
| communication task 1 ms, control 2 ms, `--ack-frames` (control acknowledges) | 4.0 to 4.7 / 4.9 to 5.9 / 5.6 to 20 ms | 3 to 4 ms (min 1.95) |
| communication task 1 ms above the control (10 ms), `--ack-frames`, `AckFromControl` FALSE | **2.96 / 4.5 / 6.93 ms** | 4.0 ms (min 2.01) |

**What sets the number.** The round trip is about the ping-pong (the link) plus the wait for the control scan:
1. **The scan.** The CPU hands TCP data to the program at scan boundaries, in both directions. A ping that leaves at the
   end of scan *k* is read at *k+2* at the earliest, so the ping-pong is at least **two communication scans**
   (1.95 ms at 1 ms, 3.9 at 2 ms, 20 at 10 ms) and sometimes three.
2. **The control task.** An event waits half the control interval on average, plus the program's run time. If the
   communication task writes `clock/ack_ns` the round trip shows only the link; the demo writes it from the control
   program, so the card shows the real reaction.
3. **The simulation's image stream.** The line publishes an image every 4 ms (250/s). The PLC reads the newest each
   scan; the age of the data it sees is 0 to 4 ms whatever the PLC does.
4. **The PLC's TCP stack (Nagle).** A small segment is held until the previous one is acknowledged, and Windows
   acknowledges with the next data the other way (the next input image, every few ms). The PLC's frames then reach the
   gateway in pairs ("arrival burst" about 50%, "frames per read" about 90% joined) though its scans are even.
5. **Jitter of the PC.** PLCSIM runs on Windows: now and then a scan, a send job or a whole second is late (a 10 to
   20 ms max in a window of thousands of scans). That is the tail.

**What we tried, and what came of it**

| change | effect | kept |
|---|---|---|
| the receive job started again in the scan that took data (`FastReceive`) | ping-pong 30 to 20 ms at a 10 ms task: the PLC's own loop 20 to 10 ms | yes |
| the send flushed at the end of the scan (`Flush` after `QueueSend`), not at the start of the next | one scan less on the way out | yes |
| a shorter task: 10, 5, 2, 1 ms | the ping-pong follows: 2 scans each (20, 10, 4, 2 to 3 ms) | 1 ms for communication |
| two tasks: all gateway traffic in a fast task, the control slower | the link no longer depends on the control interval | yes, if the control program is short (below) |
| the control program writes `clock/ack_ns` | the card measures the real reaction (it did not make it faster) | yes |
| the simulation's pacing (`cell.py` slept every 4 steps, the scan is every 2 at a 2 ms step) | input images evenly 4 ms apart, not 1 and 7 ms in pairs: p95 down about 3 ms | yes |
| `--ack-frames` (a 1-byte `ACK` frame per accepted output image) | frees Nagle: arrival burst 50% to 0 to 1%; the round trip about 0.7 ms lower (one run each, not separable from the 4/6 ms state) | an option, off by default |
| immediate echo (`--echo-ping`) | the same cure for the pairs, but one image more per ping and more load; no gain | a measuring aid only |
| `PollReceiveTwice` (a second receive call at the end of the scan) | showed that the CPU hands data over as it arrives; no gain | off |
| other task priorities | worse in the one run tried (the values were not recorded) | equal priority |
| the localhost relay, the gateway's reader, the port forward | tested with an even 2 ms stream: none of them bunches frames | not a cause |

**What is still not understood.** The ping-pong settles into 2 scans or 3 scans from one PLCSIM start to the next with
the same code (4 or 6 ms at a 2 ms task; 2 or 3 ms at 1 ms). The receive-wait and late-hit tiles do not tell the two
states apart. At 1 ms it costs 1 ms, at 2 ms it costs 2 ms. Restart PLCSIM until it lands in the fast state, or
compare designs over several starts, not one screenshot.

**Limits (what this setup cannot do)**
- **The TCP loop** is limited to about 2.0 to 2.5 ms with the communication program trimmed, 2.5 to 2.9 ms as it is
  (see the conclusion above); we measure 2.96 ms. What is left to gain: the communication scan's run time (0.7 ms, about
  0.3 ms of it), a send only when something changed (about 4 times less gateway and PLC load, no change in latency), a
  500/s image stream (about 1 ms less between an event and its image, which the card does not count). Not worth it: gateway
  or port-forward tuning.
- **The whole reaction** adds the control's cycle and scan: about half the control interval plus its wall-clock scan
  time plus the TCP loop (a 2 ms control task with a 0.4 ms program: 4.0 to 4.7 ms). It cannot be shorter than the
  control's own cycle, whatever the link does.
- The **tail** (10 to 20 ms in a window) comes from Windows timing and cannot be tuned away on PLCSIM.
- **Equal priority, no preemption.** The communication scan waits for a control scan that runs. The link is only as
  steady as the control program is short: its *execution* time (not its interval) is added to the communication
  task's jitter. Measured with the demo's test knob `ControlLoad_us` (`tests/plant-demo/src/config.st`: the control
  program busy-waits that many microseconds a scan; Comm 1 ms, Main 10 ms, equal priority): a 6 ms load made the round
  trip 31 / 46 / 58 ms (p50 / p95 / max; 4.7 / 5.9 / 20 without), the ping-pong median 9 ms (one control period), the
  PLC's output rate 177/s instead of about 970/s, because about 70% of the time is the control's and the
  communication task runs in 3 ms windows between 7 ms holes. A 20 ms load at a 2 ms interval: 176 ms, the
  communication scan period 21 ms. What counts is the share of *time* the control takes, not the share of scans.
  If the real program is long: slice it (the library's `JobScheduler`), or put the communication task at the higher
  priority (in SIMATIC AX a higher `Priority` value is the higher priority, range 1 to 20). The demo does the latter
  (its `config.st`: Comm 2, Main 1): the programs hand each other snapshots guarded by a sequence counter, one clock
  instance per task; see `docs/fieldbus-latency.md` in the AX repo. Result on PLCSIM (6 ms load, Main 10 ms): the link is
  fully protected (output 951 to 986/s, scan period 1.01 ms, ping-pong 4.0 ms), but the round trip stays at 33 / 45 /
  53 ms: the communication task needs 0.33 to 0.65 ms of every 1 ms scan on PLCSIM, so the control's 6 ms of CPU take
  about 18 ms of wall time and overrun the 10 ms task (the card's control cycle reads 20.67 ms). The limit is then the
  CPU's budget: the communication share plus the control's share must stay under 100%, and the control's reaction is
  its cycle and its wall-clock scan time, whatever the link does. A 2 ms communication task halves the communication
  share. Measured (control load / `Main` interval, Comm above control): 6 ms / 10 ms: control cycle 20.7 ms, round
  trip 33 / 45 / 53 ms; 2 ms / 4 ms: control cycle 7.1 ms, round trip 13.6 / 19 / 23 to 25 ms; in both the link
  stayed at ping-pong 4.0 ms and about 1000 outputs a second (at equal priority and 6 ms / 10 ms: 9.0 ms and 177/s).
  On PLCSIM with a 1 ms communication task the CPU left for the control is roughly 35 to 45%.
- The gateway (Python) is about **15% busy** at 1000 images a second plus the ACK frames; a 1 ms client needs it.

**For a real program**
- Keep: the two tasks (communication short, control as long as it needs, equal priority while the control runs under
  about a millisecond), `FastReceive`, the flush at the end of the scan, `--ack-frames` if the frames come in pairs
  (check "arrival burst" and "frames per read" first).
- Take out: the echo, `PollReceiveTwice`, and the measuring fields (`rx_wait_scans`, `rx_late_hits`, `send_us`, the
  ping-pong history) once the real CPU has been measured; they cost scan time.
- Measure again on the real CPU: its communication handling is not PLCSIM's (the 2/3-scan state, the pairs and the
  tail may all differ).

**The Round trip card's tiles** (every one has a tooltip):

| tile | meaning |
|---|---|
| p50 / p95 / max, newest only, in PLC scans | the round trip of every image / of the image each output names / the p50 in scans of the PLC's loop |
| ping-pong, ping-pong min | the PLC's loop PLC to gateway to PLC on its own clock: median and the least of the window (2 scans is the floor) |
| TCP send job | the PLC's TCP send job, started to done (a whole number of scans) |
| receive wait, late receive hits | scans from the receive job being satisfied to its next data (1: read at the next scan); data found by a second receive call at the end of a scan (`PollReceiveTwice`, off in the demo, so 0) |
| PLC scan period | the communication program's own scan period over the window's images (min, p50, p95, max in the tooltip): an even stream near the task interval means the PLC is not catching up |
| arrival spacing, arrival burst | the spacing of the PLC's output images at the gateway; the share that follow the previous one by less than a quarter of the median |
| frames per read | the share of the gateway's reads from the PLC that brought two or more frames (Nagle, or a queue at the receiver) |
| ack frames, immediate echo | whether `--ack-frames` / `--echo-ping` are on (and how many frames were sent) |
| PLC's own loop | `debug/exchange_us`: the output sent to the next input image back (not the scan period) |

**The inner link** (messages over fastmq between `inner.py` and the gateway, each one byte of kind then the body):

| direction | kind | body |
|---|---|---|
| inner → gateway | `b"L"` | JSON `{"inputs": layout, "outputs": layout}`: the whole line's two layouts, sent at start, when they change and once a second |
| inner → gateway | `b"I"` | the line's input image (raw, packed as section 2), every scan |
| gateway → inner | (none) | the output image (raw, the simulation's layout), the newest one each scan; a command acts when it changes |

A layout's JSON description (also the `LAYOUT_JSON` answer on the TCP link; `Layout.describe()` and
`Layout.from_description()`):

```
{"endian": "LE", "size": 13, "fingerprint": 1867334210,
 "devices": [{"id": "CHUTE", "kind": "Chute", "fields": [["BIT", "full", null], ["DWORD", "parcels", null]]}, ...]}
```

A field is `[type, name, count]` (`count` null for a single value). For `LAYOUT_JSON` the answer is a channel:
`{"name", "inputs": <layout>, "outputs": <layout>}`.

**What it does with a frame**: an input image from the simulation is cut into each channel's input image (its fields,
under its names) and sent to every client of the channel as an `IO` frame, node 0; a client that is behind gets the
newest only. An `IO` frame from a client is checked (size, `LAYOUT_CHECK` matched, the channel's node, the one writer),
its fields are written into the simulation's output image, and the whole image goes to the simulator, applied at the
next scan. A refused image is answered with a `TEXT` frame and counted. The channel's watchdog and the safe state are in
"A session" above.

**Limits**: 32 clients a port (`MAX_CLIENTS`; one more closes the client silent longest), payload at most 64 KiB
(`MAX_PAYLOAD`), 64 queued request answers a client (`MAX_PENDING`; past it a new answer to a client that asks and never reads is dropped and counted).

**Performance** (`Gateway.report()`, every second): the simulation's image rate (`sim_hz`) and, per channel: `clients`,
`writer` (the connection that may write), `armed` (a client has written: the watchdog is on), `in_hz` (input images sent
a second), `out_hz` (output images taken), `rtt_ms` (`p50`, `p95`, `max`, `n`: an input image sent to the output image
that carries its `clock/t_ns` back as `clock/ack_ns`: the client's cycle and the network, both ways), `out_age_ms` (the
newest output image's age), `dropped` (frames a slow client did not get, a newer replaced them), `refused` and
`rejected` (output images not taken), `watchdog` (trips: the writer fell silent), `left` (safe states on a disconnect),
and `peers` (a row a connection: `address`, `sent`, `received`, `dropped`, `checked`, `writer`). `--stats` prints it
as the line `[stats] {json}` (the studio reads it: the TCP indicator and the Fieldbus tab); `--perf-log` appends a CSV
row a channel a second (`time, uptime_s, sim_t_s, sim_hz, channel, port, clients, writer, in_hz, out_hz, rtt_p50_ms,
rtt_p95_ms, rtt_max_ms, rtt_n, out_age_ms, dropped, refused, rejected, watchdog, left`); a line for people goes to
the log every 10 s.

## 2. Images: packing and unpacking

A channel's image is packed as a whole, in this order:

1. every single `BIT` of every device, eight to a byte, bit 0 first, padded with zero bits to a whole byte;
2. each `BIT` array (a laser banner's beams) from a byte of its own, padded to whole bytes: 16 beams are 2 bytes,
   and `beam[0]` is bit 0 of its first byte;
3. then the values grouped by type: `BYTE`, `WORD`, `INT`, `DWORD`, `DINT`, `REAL`, `LWORD`, `LREAL`, unaligned, in
   the channel's byte order;
4. the `clock` device last (its bits, then its values).

| type | bytes | Python | ST (AX) | address |
|---|---|---|---|---|
| BIT | 1 bit | bool | BOOL | `%IX0.3` / `%QX0.3` |
| BYTE | 1 | unsigned | BYTE | `%IB4` |
| WORD | 2 | unsigned | UINT | `%IW4` |
| INT | 2 | signed | INT | `%IW4` |
| DWORD | 4 | unsigned | UDINT | `%ID4` |
| DINT | 4 | signed | DINT | `%ID4` |
| REAL | 4 | IEEE 754 | REAL | `%ID4` |
| LWORD | 8 | unsigned | ULINT | `%IL4` |
| LREAL | 8 | IEEE 754 | LREAL | `%IL4` |

An array (`"REAL steer[6]"`, a laser banner's `beam[24]`) is its elements in a row: a BIT array in bytes of its own
(rule 2), a value array among its type. A laser banner has 16, 24 or 32 beams: 2, 3 or 4 whole bytes.

Channel `unloader` (`fieldbus.yaml`):

```
inputs: CHUTE: {from: chute_out, type: Chute, fields: [BIT full, "DWORD parcels = count"]}, clock: {type: Clock, fields: [LWORD t_ns]}

offset  type    path               full = TRUE, parcels = 7, t_ns = 1.5 s:
   0.0  BOOL    CHUTE/full         01
     1  DWORD   CHUTE/parcels      07 00 00 00
     5  LWORD   clock/t_ns         00 2F 68 59 00 00 00 00
13 bytes
```

**The fingerprint** is a CRC-32 (zlib's) of every field's `byte.bit:TYPE:path` (bit -1 for a value), joined by `;`:
`0.0:BIT:CHUTE/full;1.-1:DWORD:CHUTE/parcels;5.-1:LWORD:clock/t_ns` → `6F4D4242`. Any change to a name, type, order or
offset changes it, so LAYOUT_CHECK catches a client built for another config. A device's `type:` (PhotoEye, Conveyor,
Source, Robot, Clock ...; the Fieldbus tab writes the simulation's kind of each device) is not in it: it only names the
device's data type in a PLC's code.

In Python (`tcp.py`, all a client needs):

```python
from robotnode.fieldbus import tcp
chan = tcp.channel("fieldbus.yaml", "unloader")
raw = chan.inputs.pack({"CHUTE": {"full": True, "parcels": 7}, "clock": {"t_ns": 1_500_000_000}})
chan.inputs.unpack(raw)            # {"CHUTE": {"full": True, "parcels": 7}, "clock": {"t_ns": 1500000000}}
chan.inputs.read(raw, "CHUTE/parcels")
print(chan.inputs.table())         # the offset table above
```

The tables, addresses and bit map of every channel: the I/O map (`python -m robotnode.fieldbus.report
examples/fieldbus_line`, or "Open I/O map" in the web UI's Fieldbus tab), drawn as an assignment list (a row per
byte, bits 7..0, then B, W, DWORD, LWORD).

## 3. The generated PLC code

### SIMATIC AX

A PLC is a client of one channel, so the code is per channel: the Fieldbus tab's "PLC code" (Preview, Download, Save
to project) or

```
python -m robotnode.fieldbus.st_export examples/fieldbus_line --channel unloader -o unloader.st \
    --vectors unloader_test.st
```

It is in `NAMESPACE Fieldbus.<channel>` (`--namespace` for another) and needs `System.Serialization` and
`System.BitAccess`:

| | what | use |
|---|---|---|
| `TYPE <Type>In`, `<Type>Out` | a STRUCT per device type and direction (`PhotoEyeIn`, `ConveyorOut`: the config's `type:`; without one the device's name, `Eye2In`), each member's byte and bit as a comment; devices of one type with the same fields share it, their bytes and bits then on their lines in the image; a type with several sets of fields names each by what differs, its extra fields (`PhotoEyeCountIn` beside `PhotoEyeIn`) and its array sizes (`LaserBanner16In`, `LaserBanner24In`; `WheelSorter6Out`), numbered only when that is not enough | members of the images |
| `TYPE Inputs`, `Outputs` | the images: a member per device | `inputs.CHUTE.parcels`, `outputs.CHUTE.empty` |
| `DeserializeFromBytes(startOffset, source, value : Inputs)` | the inputs from an IO frame's payload | every input frame |
| `SerializeToBytes(startOffset, value : Outputs, dest)` | the outputs into an IO frame's payload | every cycle |
| `DeserializeFromBytes(startOffset, source, value : Outputs)` | the outputs from a HOLD answer | once per connection |
| `CLASS FieldbusContract` | `PORT`, `NODE`, `INPUTS_SIZE`, `INPUTS_FINGERPRINT`, `OUTPUTS_SIZE`, `OUTPUTS_FINGERPRINT`, `FRAME_IO`, `FRAME_LAYOUT_CHECK`, `FRAME_TEXT`, `FRAME_LAYOUT_JSON`, `FRAME_HOLD` | the connection, the layout check, the frame types |

Each function checks the buffer is long enough (too short: nothing is done, it returns `startOffset`) and returns the
offset after the image. `startOffset` lets them read and write a frame in place: the payload starts at byte 10.
A direction with no signals has no STRUCT and no function (its size is 0 in the contract). A name that is an
IEC 61131-3 keyword or type (in any case) gets an `x`: a source's `on` is the member `onx`, a robot's `program` and
`task` are `programx` and `taskx`; the comment keeps the signal's own name (`// on: byte 0, bit 3`). Regenerate after every
change of the channel (`--check` in CI exits 1 when the file is stale); the test vectors (`--vectors`, AxUnit) check
the serializers against the gateway's own packer.

### Siemens TIA Portal (S7-1500)

The same channel as external sources for TIA Portal: *PLC code* in the Fieldbus tab ("Siemens TIA Portal", one file each) or

```
python -m robotnode.fieldbus.tia_export examples/two_arm_cell/cell_fieldbus.yaml --channel plc -o plc_tia --tests
```

`--prefix` changes what every name starts with (default `Fieldbus_<channel>`), `--check` exits 1 when a file is out of date.

| file | what |
|---|---|
| `plc.udt` | a data type per device type and direction, `..._Inputs` and `..._Outputs` (a member per device, each field's byte and bit as a comment), and `..._Buffer`, the bytes of a frame |
| `plc.scl` | `..._ReadInputs`, `..._WriteOutputs`, `..._ReadOutputs`: the images from and to a frame's bytes; `..._GetDWord` and the like: the channel's byte order; the function block `..._Client`: the whole exchange |
| `plc_test.scl` | the function block `..._Test`: the gateway's own bytes must read as sample values, sample outputs must write exactly its bytes. Call it once on PLCSIM or a CPU: `ok`, `failed`, `firstFailed` |

1. *External source files > Add new external file*, then *Generate blocks from source*: `plc.udt` first, then `plc.scl`. The
   generator only writes the files; importing, compiling and downloading them is yours to do.
2. A global DB `MyData` with `inputs : "Fieldbus_plc_Inputs"` and `outputs : "Fieldbus_plc_Outputs"`, and in OB1:

```
"Fieldbus_plc_Client_DB"(enable := TRUE, ip1 := 192, ip2 := 168, ip3 := 0, ip4 := 10,
                         inputs := "MyData".inputs, outputs := "MyData".outputs);
IF "Fieldbus_plc_Client_DB".ready THEN
   "MyData".outputs.infeed.run := NOT "MyData".inputs.eye_1.blocked;
END_IF;
```

The client connects (again every 2 s after an error), sends LAYOUT_CHECK, asks HOLD and only then sets `ready`: the outputs hold
what the line does at that moment, so connecting changes nothing. After that it sends the outputs on each new input image and at
least every `sendInterval` (50 ms), at most one frame every second PLC cycle. `layoutMismatch` means the PLC and the gateway were
made from different versions of the config. `inputsValid` goes off when no image came for `inputTimeout`. `clock/t_ns` is copied
back to `clock/ack_ns` and `clock/scan` to `clock/scan` where the channel has them. When the simulation starts over, `ready`
goes off until the outputs are taken over again. The gateway must listen on an address the PLC reaches: `host: 0.0.0.0` in the config.

The images are not read with `Serialize`/`Deserialize`: those align values to even bytes and are big-endian, the channel's image
is packed and little-endian by default. The 64-bit types (`LWORD`, `LREAL`, so also the clock) need an S7-1500.

Checked: the files with plc-coding's offline SCL checker, and run in its software PLC (softplc) against this gateway, with a
restart of the gateway and of the simulation, another layout, and a byte stream in pieces with rubbish and long texts in it.
**Not yet compiled in TIA Portal nor run on PLCSIM or a CPU**: run `..._Test` there first. softplc converts `DWORD_TO_REAL` (and
the reverse, and the LREAL pair) as a number; an S7 copies the bit pattern, which the code relies on, so the software PLC was
given that behaviour for the check.

### A cyclic program (SIMATIC AX)

The TCP connection is your platform's (an AX `TcpClient` of the OUC library, as in plc_simulator's AX project). The
framing is 14 bytes; plc_simulator's `MagicFrameCodec` frames the same way. Without one, a frame is written like
this (a sketch; check it against your AX version):

```
USING System.Serialization;
USING Fieldbus.unloader;

// One frame into buf: header, the payload already at byte 10 (SerializeToBytes(UDINT#10, ...)), trailer.
FUNCTION FrameAround : UDINT                           // the frame's length
    VAR_INPUT
        frameType : BYTE;
        node : BYTE;
        payloadLength : UDINT;
    END_VAR
    VAR_IN_OUT
        buf : ARRAY[*] OF BYTE;
    END_VAR
    VAR_TEMP
        o : DINT;
        n : UDINT;
    END_VAR
    o := LOWER_BOUND(buf, 1);
    buf[o] := BYTE#16#12; buf[o + 1] := BYTE#16#34; buf[o + 2] := BYTE#16#56; buf[o + 3] := BYTE#16#78;
    buf[o + 4] := node;
    buf[o + 5] := frameType;
    n := Serialize(UDINT#6, payloadLength, buf, Endianness#Little);
    o := o + DINT#10 + TO_DINT(payloadLength);
    buf[o] := BYTE#16#12; buf[o + 1] := BYTE#16#34; buf[o + 2] := BYTE#16#56; buf[o + 3] := BYTE#16#78;
    FrameAround := UDINT#14 + payloadLength;
END_FUNCTION
```

The program, each cycle (`rx` is a received frame: its type, its payload and the payload's length, from your frame
parser; `tx` a send buffer of at least the output size + 14 bytes):

```
    VAR
        contract : FieldbusContract;
        inputs : Inputs;
        outputs : Outputs;
        checked, held : BOOL;                        // the layout matches; the first outputs came
        check : ARRAY[0..15] OF BYTE;
        tx : ARRAY[0..1023] OF BYTE;
        v : UDINT;
        n : UDINT;
    END_VAR

    IF NOT tcp.IsConnected THEN
        checked := FALSE; held := FALSE;             // a new connection: check and HOLD again
    ELSIF NOT checked THEN                           // 1. the layout check (again until the verdict is 1)
        v := contract.INPUTS_FINGERPRINT;  n := Serialize(UDINT#0,  v, check, Endianness#Little);
        v := contract.INPUTS_SIZE;         n := Serialize(UDINT#4,  v, check, Endianness#Little);
        v := contract.OUTPUTS_FINGERPRINT; n := Serialize(UDINT#8,  v, check, Endianness#Little);
        v := contract.OUTPUTS_SIZE;        n := Serialize(UDINT#12, v, check, Endianness#Little);
        // send check (16 bytes) as a LAYOUT_CHECK frame (contract.FRAME_LAYOUT_CHECK, contract.NODE)
    END_IF;

    IF rx.ready THEN
        IF rx.type = contract.FRAME_LAYOUT_CHECK AND rx.length = 17 THEN
            checked := rx.payload[16] = BYTE#1;      // 0: regenerate the code; 2: the simulation is not running
            // checked and not held: send an empty HOLD frame (contract.FRAME_HOLD)
        ELSIF rx.type = contract.FRAME_HOLD AND TO_UDINT(rx.length) = contract.OUTPUTS_SIZE THEN
            DeserializeFromBytes(startOffset := UDINT#0, source := rx.payload, value := outputs);
            held := TRUE;                            // 2. the line as it is: change only what you decide
        ELSIF rx.type = contract.FRAME_IO AND TO_UDINT(rx.length) = contract.INPUTS_SIZE THEN
            DeserializeFromBytes(startOffset := UDINT#0, source := rx.payload, value := inputs);
            IF checked AND held THEN                 // 3. the logic, then the whole output image
                outputs.CHUTE.empty := inputs.CHUTE.full;
                n := SerializeToBytes(startOffset := UDINT#10, value := outputs, dest := tx);
                n := FrameAround(frameType := contract.FRAME_IO, node := contract.NODE,
                                 payloadLength := contract.OUTPUTS_SIZE, buf := tx);
                tcp.QueueSend(data := tx, dataLength := n);
            END_IF;
        END_IF;
    END_IF;
```

Byte order: the example's `Endianness#Little` is the config's `endian: LE`; the generated functions use the channel's
own. Try a program before the PLC is there: `robotnode.fieldbus.plc_mock` runs a Python `step(plc)` on the same channel with the
same session (check, HOLD, cycle), and the studio's Fieldbus tab wires it in.

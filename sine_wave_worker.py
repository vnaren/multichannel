import datetime
import math
import os
import time

# Verified ICD sub-addresses (BC->RT on SA 4, RT->BC on SA 5)
TX_SUB_ADDR = 4
RX_SUB_ADDR = 5


def tohex(voltage: float) -> int:
    """Convert voltage [-10V, +10V] to 16-bit command word (BC -> RT)."""
    v = max(-10.0, min(10.0, float(voltage)))
    if v > 0:
        decimal_value = (v / 10.0) * 8191
    else:
        decimal_value = (v / 10.0) * 8191 + 16383
    return int(round(decimal_value))


def tovolts(hexval: int) -> float:
    """Convert 16-bit feedback word to voltage (RT -> BC)."""
    return (hexval / 819.2) - 10.0


def _save_log(records: list, num_channels: int, log_dir: str) -> str:
    """Write tab-separated Timestamp and per-channel Command/Feedback values."""
    if not records:
        return ""

    os.makedirs(log_dir, exist_ok=True)
    timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    filepath = os.path.join(log_dir, f"sine_wave_{num_channels}ch_{timestamp}.txt")

    headers = ["Timestamp"]
    for ch in range(1, num_channels + 1):
        headers.extend([f"Ch{ch}_Cmd_V", f"Ch{ch}_Fb_V", f"Ch{ch}_Cmd_Hex", f"Ch{ch}_Fb_Hex"])

    with open(filepath, "w", encoding="utf-8") as f:
        f.write("\t".join(headers) + "\n")
        for t_val, cmd_vs, fb_vs, cmd_hexes, fb_hexes in records:
            cols = [f"{t_val:.6f}"]
            for i in range(num_channels):
                cols.append(f"{cmd_vs[i]:.6f}")
                cols.append(f"{fb_vs[i]:.6f}")
                cols.append(f"0x{cmd_hexes[i]:04X}")
                cols.append(f"0x{fb_hexes[i]:04X}")
            f.write("\t".join(cols) + "\n")

    return filepath


def _compute_channel_voltage(ch_cfg: dict, t: float) -> float:
    """Return command voltage for a channel at time t (0.0V if disabled or past duration)."""
    if not ch_cfg["enabled"] or t > ch_cfg["duration_sec"]:
        return 0.0
    raw = (
        ch_cfg["amp"] * math.sin(2.0 * math.pi * ch_cfg["freq"] * t + ch_cfg["phase_rad"])
        + ch_cfg["offset"]
    )
    return max(-10.0, min(10.0, raw))


def _run_single_stream(config: dict, data_queue, stop_event):
    use_hardware = config["use_hardware"]
    cardnum = config["cardnum"]
    rt_addr = config["rt_addr"]
    tx_sub_addr = config.get("tx_sub_addr", TX_SUB_ADDR)
    rx_sub_addr = config.get("rx_sub_addr", RX_SUB_ADDR)

    num_channels = config["num_channels"]
    ch_configs = config["channels"]  # List of dicts, length == num_channels
    dt_sec = config["dt_sec"]
    log_dir = config.get("log_dir", "logs")

    enabled_durations = [c["duration_sec"] for c in ch_configs if c["enabled"]]
    if not enabled_durations:
        data_queue.put(("DONE", ""))
        return
    max_duration = max(enabled_durations)

    controller = None
    records = []
    batch = []
    last_flush = time.perf_counter()
    zero_word = tohex(0.0)  # 0V = 0x3FFF

    try:
        if use_hardware:
            from mil1553_controller import Mil1553Controller

            controller = Mil1553Controller()
            controller.connect(cardnum, rt_addr, tx_sub_addr)

        start_time = time.perf_counter()
        next_tick = start_time

        while not stop_event.is_set():
            t = time.perf_counter() - start_time
            if t > max_duration:
                break

            # 1. Compute command voltage & 16-bit word for each configured channel
            cmd_vs = [_compute_channel_voltage(c, t) for c in ch_configs]
            cmd_words = [tohex(v) for v in cmd_vs]

            # 2. Talk to 1553 hardware (Single: [Ch1, 0V], Dual/Quad: [Ch1, Ch2])
            if use_hardware:
                word1 = cmd_words[0]
                word2 = cmd_words[1] if num_channels >= 2 else zero_word
                controller.send_bc_to_rt(rt_addr, tx_sub_addr, [word1, word2])

                _, rx_words = controller.receive_rt_to_bc(rt_addr, rx_sub_addr, 15)

                fb_words = []
                fb_vs = []
                for i in range(num_channels):
                    # Dual & Quad share the same 15-word feedback packet
                    w = rx_words[i] if i < len(rx_words) else 0
                    fb_words.append(w)
                    fb_vs.append(tovolts(w))
            else:
                # Clean noise-free simulation fallback when disconnected
                delayed_t = max(0.0, t - 0.04)
                fb_vs = []
                fb_words = []
                for c in ch_configs:
                    sim_v = _compute_channel_voltage(c, delayed_t) * 0.96
                    fb_vs.append(sim_v)
                    fb_words.append(int(round((sim_v + 10.0) * 819.2)))

            records.append((t, cmd_vs, fb_vs, cmd_words, fb_words))
            batch.append((t, cmd_vs, fb_vs))

            # 3. Flush batches to GUI ~30 times/sec to avoid IPC overhead
            now = time.perf_counter()
            if (now - last_flush) >= 0.033:
                data_queue.put(("DATA", batch))
                batch = []
                last_flush = now

            # 4. Self-resyncing wait (high-res sleep + short final spin)
            next_tick += dt_sec
            if next_tick < now:
                next_tick = now + dt_sec

            while not stop_event.is_set():
                rem = next_tick - time.perf_counter()
                if rem <= 0:
                    break
                if rem > 0.002:
                    time.sleep(rem - 0.002)

        if batch:
            data_queue.put(("DATA", batch))

    except Exception as e:
        data_queue.put(("ERROR", str(e)))
    finally:
        if controller is not None:
            try:
                controller.disconnect()
            except Exception:
                pass

        log_path = _save_log(records, num_channels, log_dir)
        data_queue.put(("DONE", log_path))


def persistent_worker_loop(cmd_queue, data_queue, stop_event):
    """
    Long-lived background OS process spawned once when SineWaveWindow opens.
    Eliminates Windows multiprocessing spawn delay on Start Streaming.
    """
    data_queue.put(("READY", None))
    while True:
        cmd, payload = cmd_queue.get()
        if cmd == "EXIT":
            break
        elif cmd == "START":
            stop_event.clear()
            _run_single_stream(payload, data_queue, stop_event)

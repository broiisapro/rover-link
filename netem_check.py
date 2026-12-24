"""What does this kernel's netem do with small queues and repeated changes?"""
import json, re, socket, subprocess, sys, time

def tc(*a): return subprocess.run(["tc", *a], check=True, capture_output=True, text=True).stdout
def stats():
    q = json.loads(tc("-s", "-j", "qdisc", "show", "dev", "lo"))[0]
    return q["packets"], q["drops"]
def send(pps, size, seconds, every=None, change=None):
    """One-way UDP at a fixed pace; returns the share netem dropped."""
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); rx.bind(("127.0.0.1", 0))
    rx.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 22); rx.setblocking(False)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); got = 0; seen = []
    start = time.monotonic(); n = int(pps * seconds); changed = start
    def drain():
        while True:
            try: seen.append(int(rx.recv(2048)[:8]))
            except BlockingIOError: return
    for i in range(n):
        while time.monotonic() < start + i / pps:
            if every and time.monotonic() - changed >= every: tc(*change); changed += every
            time.sleep(0.0005)
        tx.sendto(b"%08d" % i + b"x" * (size - 36), rx.getsockname()); drain()
    end = time.monotonic() + 2
    while time.monotonic() < end: drain(); time.sleep(0.01)
    lost = sorted(set(range(n)) - set(seen)); bursts = sum(1 for k, x in enumerate(lost) if k == 0 or lost[k-1] != x - 1)
    return 100 * len(lost) / n, len(lost) / max(bursts, 1)

print("== queue limit: one-way, no loss set")
for rate, delay, pps, size in ((800,100,60,150),(800,100,90,150),(800,100,120,150),(800,100,150,150),(800,100,60,1200),(800,100,80,1200),(1000,100,150,150),(2000,100,150,1200),(2000,100,190,1200),(1000,300,60,150)):
    limit = max(10, round(rate * 1000 * 0.1 / 8 / 1500)); row = []
    for lim in (limit, 1000):
        tc("qdisc", "replace", "dev", "lo", "root", "netem", "delay", f"{delay}ms", "rate", f"{rate}kbit", "limit", str(lim))
        row.append("limit %d: %.1f %% lost" % (lim, send(pps, size, 10)[0])); tc("qdisc", "del", "dev", "lo", "root")
    print(f"{rate} kbit, {delay} ms, {pps}/s of {size} B = {100*pps*size*8/(rate*1000):.0f} % of the rate | " + " | ".join(row), flush=True)

print("== bursty loss, p 1 % r 10 % 1-h 70 % 1-k 0.1 %")
ge = ["netem", "loss", "gemodel", "1%", "10%", "70%", "0.1%", "limit", "1000"]
for pps in (50, 100, 200):
    for every in (None, 0.1):
        tc("qdisc", "add", "dev", "lo", "root", *ge)
        loss, burst = send(pps, 150, 60, every, ["qdisc", "change", "dev", "lo", "root", *ge])
        tc("qdisc", "del", "dev", "lo", "root")
        print(f"{pps}/s, {'left alone' if every is None else 'sent again every 100 ms'}: {loss:.2f} % lost, mean burst {burst:.2f}", flush=True)

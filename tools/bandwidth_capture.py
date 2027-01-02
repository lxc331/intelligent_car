# -*- coding: utf-8 -*-
"""小车网络带宽抓包与流量分布分析（Windows / pktmon）。

用法：
    python tools/bandwidth_capture.py capture --seconds 20
    python tools/bandwidth_capture.py analyze .work/bandwidth_xxx/traffic.pcapng
    python tools/bandwidth_capture.py selftest

capture 需要管理员权限（pktmon 限制），analyze / selftest 不需要。
统计口径：pcapng 中的原始帧长度（含 IP/TCP/UDP 头，不含以太网前导码），
按五元组去重（pktmon 可能在同一帧经过多个组件时重复记录）。
"""

from __future__ import annotations

import argparse
import ctypes
import ipaddress
import json
import socket
import struct
import subprocess
import sys
import tempfile
import time
from collections import defaultdict
from datetime import datetime
from pathlib import Path

DEFAULT_NETWORK = "192.168.167.0/24"
SERVICE_PORTS = {8080: "HTTP 视频 / web_video_server",
                 9090: "rosbridge WebSocket",
                 22: "SSH / SFTP",
                 8765: "UDP 灯态广播",
                 11311: "ROS master（如存在）"}


def is_admin() -> bool:
    try:
        return bool(ctypes.windll.shell32.IsUserAnAdmin())
    except Exception:
        return False


def in_network(ip: str, net: ipaddress.IPv4Network) -> bool:
    try:
        return ipaddress.ip_address(ip) in net
    except ValueError:
        return False


def service_of(ports: set[int], proto: int) -> str:
    for port in sorted(ports):
        if port in SERVICE_PORTS:
            return SERVICE_PORTS[port]
    if proto == 6:
        return "TCP 其它"
    if proto == 17:
        return "UDP 其它"
    return "其它协议"


def parse_ipv4(packet: bytes):
    """返回 (src, dst, proto, sport, dport, seq, payload_len) 或 None。"""
    if len(packet) < 20 or (packet[0] >> 4) != 4:
        return None
    ihl = (packet[0] & 0x0F) * 4
    if ihl < 20 or len(packet) < ihl:
        return None
    total = struct.unpack_from("!H", packet, 2)[0]
    proto = packet[9]
    src = socket.inet_ntoa(packet[12:16])
    dst = socket.inet_ntoa(packet[16:20])
    sport = dport = seq = None
    payload = max(0, total - ihl)
    if proto == 6 and len(packet) >= ihl + 20:
        sport, dport, seq = struct.unpack_from("!HHI", packet, ihl)
        doff = (packet[ihl + 12] >> 4) * 4
        payload = max(0, total - ihl - doff)
    elif proto == 17 and len(packet) >= ihl + 8:
        sport, dport = struct.unpack_from("!HH", packet, ihl)
        payload = max(0, struct.unpack_from("!H", packet, ihl + 4)[0] - 8)
    return src, dst, proto, sport, dport, seq, payload, total


class PcapNG:
    """只读 pcapng 解析器，支持 SHB / IDB / EPB。"""

    def __init__(self, path: Path):
        self.path = Path(path)
        self.endian = "<"
        self.links: dict[int, int] = {}

    def __iter__(self):
        with self.path.open("rb") as fh:
            while True:
                head = fh.read(8)
                if len(head) < 8:
                    return
                btype, blen = struct.unpack("<II", head)
                if blen < 12 or blen > 256 * 1024 * 1024:
                    return
                body = fh.read(blen - 8)
                if len(body) < blen - 8:
                    return
                if btype == 0x0A0D0D0A:
                    magic = body[:4]
                    if magic == b"\x4d\x3c\x2b\x1a":
                        self.endian = "<"
                    elif magic == b"\x1a\x2b\x3c\x4d":
                        self.endian = ">"
                    else:
                        self.endian = "<"
                    self.links = {}
                elif btype == 1 and len(body) >= 8:
                    linktype = struct.unpack_from(self.endian + "H", body, 0)[0]
                    # 接口 ID 按出现顺序递增
                    self.links[len(self.links)] = linktype
                elif btype == 6 and len(body) >= 20:
                    iface, hi, lo, cap_len, orig_len = struct.unpack_from(
                        self.endian + "IIIII", body, 0)
                    raw = body[20:20 + cap_len]
                    ts = ((hi << 32) | lo) / 1_000_000.0
                    yield ts, self.links.get(iface, 1), raw[:orig_len] if orig_len else raw


def strip_link(data: bytes, linktype: int) -> bytes | None:
    if linktype == 1:  # Ethernet
        if len(data) < 14:
            return None
        etype = struct.unpack_from("!H", data, 12)[0]
        off = 14
        while etype in (0x8100, 0x88A8) and len(data) >= off + 4:
            etype = struct.unpack_from("!H", data, off + 2)[0]
            off += 4
        return data[off:] if etype == 0x0800 else None
    if linktype == 101:  # raw IP
        return data
    if linktype == 0:  # NULL / loopback
        return data[4:] if len(data) >= 4 else None
    return None


def analyze(path: Path, net: ipaddress.IPv4Network):
    per_flow: dict[tuple, dict] = defaultdict(
        lambda: dict(bytes=0, packets=0, ports=set(), proto=0, first=0.0, last=0.0,
                     directions=defaultdict(int)))
    seen: set[tuple] = set()
    duplicates = 0
    unparsed = 0
    first_ts = last_ts = None

    for ts, linktype, raw in PcapNG(path):
        first_ts = ts if first_ts is None else min(first_ts, ts)
        last_ts = ts if last_ts is None else max(last_ts, ts)
        ip_pkt = strip_link(raw, linktype)
        if ip_pkt is None:
            unparsed += 1
            continue
        parsed = parse_ipv4(ip_pkt)
        if parsed is None:
            unparsed += 1
            continue
        src, dst, proto, sport, dport, seq, payload, total_len = parsed
        if not (in_network(src, net) or in_network(dst, net)):
            continue
        key = (src, sport, dst, dport, proto, seq, total_len, round(ts, 6))
        if key in seen:
            duplicates += 1
            continue
        seen.add(key)
        a = (src, sport or 0)
        b = (dst, dport or 0)
        canonical = (proto, a, b) if a <= b else (proto, b, a)
        rec = per_flow[canonical]
        rec["bytes"] += total_len
        rec["packets"] += 1
        rec["ports"] |= {p for p in (sport, dport) if p}
        rec["proto"] = proto
        rec["directions"][f"{src}:{sport} → {dst}:{dport}"] += total_len
        rec["first"] = ts if not rec["first"] else min(rec["first"], ts)
        rec["last"] = ts if not rec["last"] else max(rec["last"], ts)

    duration = max(0.001, (last_ts or 0) - (first_ts or 0))
    rows = []
    for (proto, a, b), rec in per_flow.items():
        mb = rec["bytes"] * 8 / duration / 1_000_000
        rows.append(dict(proto=proto, a=f"{a[0]}:{a[1]}", b=f"{b[0]}:{b[1]}",
                         service=service_of(rec["ports"], proto),
                         bytes=rec["bytes"], packets=rec["packets"], mbps=mb,
                         directions=dict(rec["directions"])))
    rows.sort(key=lambda r: r["bytes"], reverse=True)
    total_bytes = sum(r["bytes"] for r in rows)
    services: dict[str, dict] = defaultdict(lambda: dict(bytes=0, packets=0))
    for r in rows:
        s = services[r["service"]]
        s["bytes"] += r["bytes"]
        s["packets"] += r["packets"]
    summary = dict(file=str(path), duration_s=round(duration, 2),
                   total_bytes=total_bytes, total_mbps=round(total_bytes * 8 / duration / 1_000_000, 3),
                   duplicates=duplicates, unparsed=unparsed,
                   services={k: dict(v, share=round(v["bytes"] / total_bytes * 100, 2)
                                     if total_bytes else 0) for k, v in services.items()},
                   flows=rows)
    return summary


def render(summary: dict, top: int) -> str:
    lines = ["抓包文件: %s" % summary["file"],
             "时长: %.2f s   总流量: %.2f MB   %.2f Mbps" % (
                 summary["duration_s"], summary["total_bytes"] / 1_000_000,
                 summary["total_mbps"]),
             "去重丢弃: %d 帧   未解析: %d 帧" % (summary["duplicates"], summary["unparsed"]),
             "", "按服务分布:"]
    for name, v in sorted(summary["services"].items(), key=lambda kv: kv[1]["bytes"], reverse=True):
        lines.append("  %-28s %10.2f MB  %7.2f Mbps  %5.2f%%" % (
            name, v["bytes"] / 1_000_000,
            v["bytes"] * 8 / max(0.001, summary["duration_s"]) / 1_000_000, v["share"]))
    lines += ["", "Top %d 连接:" % top]
    for r in summary["flows"][:top]:
        lines.append("  %-24s → %-24s %-24s %8.2f MB %7.2f Mbps %5.1f%%" % (
            r["a"], r["b"], r["service"], r["bytes"] / 1_000_000, r["mbps"],
            r["bytes"] / summary["total_bytes"] * 100 if summary["total_bytes"] else 0))
        for direction, b in sorted(r["directions"].items(), key=lambda kv: kv[1], reverse=True)[:2]:
            lines.append("      %s  %.2f MB" % (direction, b / 1_000_000))
    return "\n".join(lines)


def run_capture(args) -> int:
    if not is_admin():
        print("需要管理员权限：右键开始菜单 → 终端(管理员)，再运行本命令。", file=sys.stderr)
        return 2
    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    etl = out / "traffic.etl"
    pcap = out / "traffic.pcapng"
    cmd = ["pktmon", "filter", "remove"]
    subprocess.run(cmd, capture_output=True, text=True)
    subprocess.run(["pktmon", "filter", "add", "cars", "-i", args.network], check=True)
    try:
        subprocess.run(["pktmon", "start", "--capture", "--pkt-size", "0",
                        "--comp", "nics", "-f", str(etl), "-s", "128", "-m", "circular"],
                       check=True)
        print("抓包中，%d 秒…" % args.seconds)
        for left in range(args.seconds, 0, -1):
            if left % 5 == 0 or left <= 3:
                print("  %d s" % left)
            time.sleep(1)
    finally:
        subprocess.run(["pktmon", "stop"], capture_output=True, text=True)
        subprocess.run(["pktmon", "filter", "remove"], capture_output=True, text=True)
    subprocess.run(["pktmon", "etl2pcap", str(etl), "-o", str(pcap)], check=True)
    summary = analyze(pcap, ipaddress.ip_network(args.network, strict=False))
    print(render(summary, args.top))
    if args.json:
        Path(args.json).write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
        print("JSON 已写入", args.json)
    return 0


def build_selftest(path: Path):
    """生成小 pcapng：8080/9090/22/8765 各若干包，含 1 个重复包。"""
    def block(btype: int, body: bytes) -> bytes:
        total = 12 + len(body)
        return struct.pack("<II", btype, total) + body + struct.pack("<I", total)

    shb = block(0x0A0D0D0A, b"\x4d\x3c\x2b\x1a" + struct.pack("<HHq", 1, 0, -1))
    idb = block(1, struct.pack("<HHI", 1, 0, 65535))
    out = bytearray(shb + idb)

    def frame(src, dst, proto, sport, dport, size, ts):
        if proto == 6:
            transport = struct.pack("!HHIIBBHHH", sport, dport, 1, 0, 5 << 4, 0x18, 8192, 0, 0)
        else:
            transport = struct.pack("!HHHH", sport, dport, 8 + size, 0)
        total_len = 20 + len(transport) + size
        ip = struct.pack("!BBHHHBBH4s4s", 0x45, 0, total_len, 1, 0, 64, proto, 0,
                         socket.inet_aton(src), socket.inet_aton(dst))
        eth = bytes.fromhex("aabbccddeeff") + bytes.fromhex("112233445566") + b"\x08\x00"
        raw = eth + ip + transport + b"x" * size
        return block(6, struct.pack("<IIIII", 0, 0, int(ts), len(raw), len(raw)) + raw)

    packets = []
    for i in range(100):
        packets.append(frame("192.168.167.1", "192.168.167.118", 6, 52000, 8080, 1400, 1_000_000 + i))
    for i in range(50):
        packets.append(frame("192.168.167.1", "192.168.167.118", 6, 52001, 9090, 280, 2_000_000 + i))
    for i in range(20):
        packets.append(frame("192.168.167.1", "192.168.167.136", 6, 52002, 22, 120, 3_000_000 + i))
    for i in range(10):
        packets.append(frame("192.168.167.118", "192.168.167.255", 17, 8765, 8765, 200, 4_000_000 + i))
    packets.append(packets[0])
    out.extend(b"".join(packets))
    path.write_bytes(bytes(out))


def main() -> int:
    p = argparse.ArgumentParser(description="小车带宽抓包与分布分析")
    sub = p.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("capture", help="用 pktmon 抓包（需管理员）")
    c.add_argument("--seconds", type=int, default=20)
    c.add_argument("--network", default=DEFAULT_NETWORK)
    c.add_argument("--out", default=None)
    c.add_argument("--top", type=int, default=10)
    c.add_argument("--json", default=None)
    a = sub.add_parser("analyze", help="分析已有 pcapng")
    a.add_argument("pcapng")
    a.add_argument("--network", default=DEFAULT_NETWORK)
    a.add_argument("--top", type=int, default=10)
    a.add_argument("--json", default=None)
    sub.add_parser("selftest", help="生成合成流量并验证分析器")
    args = p.parse_args()
    if args.cmd == "capture":
        if args.out is None:
            args.out = str(Path(".work") / ("bandwidth_" + datetime.now().strftime("%Y%m%d_%H%M%S")))
        return run_capture(args)
    if args.cmd == "selftest":
        with tempfile.TemporaryDirectory() as td:
            f = Path(td) / "test.pcapng"
            build_selftest(f)
            summary = analyze(f, ipaddress.ip_network(DEFAULT_NETWORK, strict=False))
            print(render(summary, 10))
            services = summary["services"]
            assert "HTTP 视频 / web_video_server" in services
            assert services["HTTP 视频 / web_video_server"]["bytes"] > services["rosbridge WebSocket"]["bytes"]
            assert summary["duplicates"] == 1, summary["duplicates"]
            print("\n自测通过（解析、去重、分类均正常）")
            return 0
    summary = analyze(Path(args.pcapng), ipaddress.ip_network(args.network, strict=False))
    print(render(summary, args.top))
    if args.json:
        Path(args.json).write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
        print("JSON 已写入", args.json)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""階段二實驗 02：原生 CAN 封包擷取與 O6 協定解析工具。

功能：
    直接透過 `python-can` 開啟 PCAN 介面（不經過官方高階 SDK），
    發送唯讀查詢封包（不會讓手指移動），紀錄所有 TX / RX 原始 CAN 封包：
      - Arbitration ID (Hex)
      - DLC (資料長度)
      - Raw Data Bytes (Hex)
      - 往返延遲 RTT (ms)
      - 對應的 O6 Opcode 語意對照（從官方 codec 讀取）
    擷取結果會存成 CSV 放進 `experiments/data/`，方便後續逆向工程研究。

執行方式（在專案根目錄）：
    python experiments/02_can_sniffer.py
    python experiments/02_can_sniffer.py --channel PCAN_USBBUS1 --can-id 0x27
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import can

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))
sys.path.insert(0, str(ROOT_DIR / "src"))

from linkerbot_hand.protocols.o6.codec import COMMAND_OPCODES, TELEMETRY_OPCODES
from linker_o6.utils import CSVExperimentLogger, make_experiment_csv_path


def build_opcode_lookup() -> dict[int, str]:
    """建立 O6 opcode 數值 -> 語意名稱對照表。"""
    lookup: dict[int, str] = {}
    for semantic, code in COMMAND_OPCODES.items():
        lookup[int(code)] = f"CMD:{semantic.value}"
    for semantic, code in TELEMETRY_OPCODES.items():
        key = int(code)
        if key in lookup:
            lookup[key] = f"{lookup[key]} / READ:{semantic.value}"
        else:
            lookup[key] = f"READ:{semantic.value}"
    return lookup


def probe_opcodes(
    bus: can.BusABC,
    can_id: int,
    opcodes: list[int],
    opcode_names: dict[int, str],
    logger: CSVExperimentLogger,
    timeout_sec: float = 0.25,
) -> list[dict[str, object]]:
    """逐一發送唯讀 opcode 查詢封包並量測 CAN 往返延遲（RTT）。"""
    captured: list[dict[str, object]] = []
    t_start = time.perf_counter()

    for opcode in opcodes:
        tx_msg = can.Message(
            arbitration_id=can_id,
            data=[opcode],
            is_extended_id=False,
        )
        t_tx = time.perf_counter()
        bus.send(tx_msg)
        tx_hex = " ".join(f"{b:02X}" for b in tx_msg.data)
        name = opcode_names.get(opcode, f"UNKNOWN(0x{opcode:02X})")

        tx_row = {
            "t_ms": f"{(t_tx - t_start) * 1000.0:.3f}",
            "direction": "TX",
            "can_id": f"0x{can_id:03X}",
            "dlc": len(tx_msg.data),
            "opcode": f"0x{opcode:02X}",
            "meaning": name,
            "data_hex": tx_hex,
            "rtt_ms": "",
        }
        logger.write_row(tx_row)
        captured.append(tx_row)

        deadline = t_tx + timeout_sec
        while time.perf_counter() < deadline:
            rx_msg = bus.recv(timeout=max(0.01, deadline - time.perf_counter()))
            if rx_msg is None:
                break
            t_rx = time.perf_counter()
            rtt_ms = (t_rx - t_tx) * 1000.0
            rx_hex = " ".join(f"{b:02X}" for b in rx_msg.data)
            rx_opcode = rx_msg.data[0] if len(rx_msg.data) > 0 else -1
            rx_name = opcode_names.get(rx_opcode, f"UNKNOWN(0x{rx_opcode:02X})") if rx_opcode >= 0 else ""

            rx_row = {
                "t_ms": f"{(t_rx - t_start) * 1000.0:.3f}",
                "direction": "RX",
                "can_id": f"0x{rx_msg.arbitration_id:03X}",
                "dlc": rx_msg.dlc,
                "opcode": f"0x{rx_opcode:02X}" if rx_opcode >= 0 else "",
                "meaning": rx_name,
                "data_hex": rx_hex,
                "rtt_ms": f"{rtt_ms:.3f}",
            }
            logger.write_row(rx_row)
            captured.append(rx_row)

            # 收到對應此 opcode 的回傳就結束本次等待
            if rx_opcode == opcode:
                break

    return captured


def main() -> None:
    parser = argparse.ArgumentParser(description="Linker Hand O6 原生 CAN 封包擷取與解析")
    parser.add_argument("--channel", default="PCAN_USBBUS1", help="PCAN 通道名稱（預設 PCAN_USBBUS1）")
    parser.add_argument("--bitrate", type=int, default=1_000_000, help="CAN 波特率（預設 1000000）")
    parser.add_argument(
        "--can-id",
        type=lambda x: int(x, 0),
        default=None,
        help="指定 O6 CAN ID（右手通常 0x27，左手通常 0x28；省略則自動偵測）",
    )
    args = parser.parse_args()

    opcode_names = build_opcode_lookup()
    # 整理出所有 O6 唯讀遙測 opcode
    read_opcodes = sorted({int(code) for code in TELEMETRY_OPCODES.values()})

    print("=== O6 官方 Opcode 對照表 ===")
    for code, label in sorted(opcode_names.items()):
        print(f"  0x{code:02X} : {label}")

    csv_path = make_experiment_csv_path("can_capture")
    fieldnames = ["t_ms", "direction", "can_id", "dlc", "opcode", "meaning", "data_hex", "rtt_ms"]

    candidate_ids = [args.can_id] if args.can_id is not None else [0x27, 0x28]
    print(f"\n開啟 PCAN 介面 {args.channel} ({args.bitrate} bps)...")

    with (
        can.Bus(interface="pcan", channel=args.channel, bitrate=args.bitrate) as bus,
        CSVExperimentLogger(csv_path, fieldnames) as logger,
    ):
        all_rows: list[dict[str, object]] = []
        for cid in candidate_ids:
            print(f"\n探測 CAN ID 0x{cid:03X}...")
            rows = probe_opcodes(bus, cid, read_opcodes, opcode_names, logger)
            rx_count = sum(1 for r in rows if r["direction"] == "RX")
            all_rows.extend(rows)
            if rx_count > 0:
                print(f"  -> 0x{cid:03X} 有回應（收到 {rx_count} 筆 RX 封包）！")
                break
            else:
                print(f"  -> 0x{cid:03X} 無回應")

    print("\n=== 擷取到的 CAN 封包紀錄 ===")
    print(f"{'時間(ms)':>9} {'方向':<4} {'CAN ID':<7} {'DLC':>3} {'RTT(ms)':>8}  {'資料 (Hex)':<26} {'語意'}")
    print("-" * 92)
    for r in all_rows:
        print(
            f"{str(r['t_ms']):>9} {str(r['direction']):<4} {str(r['can_id']):<7} "
            f"{str(r['dlc']):>3} {str(r['rtt_ms']):>8}  {str(r['data_hex']):<26} {r['meaning']}"
        )

    print(f"\n原始 CAN 封包已存檔：{csv_path}")


if __name__ == "__main__":
    main()

from __future__ import annotations

from typing import Any

try:
    import serial
    import serial.tools.list_ports
    PYSERIAL_AVAILABLE = True
except ImportError:
    serial = None
    PYSERIAL_AVAILABLE = False


_ROVER_UART_MARKERS = ("1A86:7523", "1A86:55D4", "10C4:EA60", "0403:6001", "CH340", "CP210", "FT232", "USB-SERIAL")
_S3_REMOTE_CDC_MARKERS = ("303A:1001", "303A:0002")
_EXCLUDED_USB_MARKERS = ("303A:4003", "PTT-001")


def _score_port(device: str, desc: str, hwid: str) -> int:
    text = f"{device} {desc} {hwid}".upper()
    if any(m in text for m in _EXCLUDED_USB_MARKERS):
        return -20
    score = 0
    for marker in _ROVER_UART_MARKERS:
        if marker in text:
            score += 20
    if any(m in text for m in _S3_REMOTE_CDC_MARKERS):
        score += 12
    if "USB" in text:
        score += 5
    return score


def list_rover_serial_ports() -> list[dict[str, Any]]:
    if not PYSERIAL_AVAILABLE:
        return []
    out: list[dict[str, Any]] = []
    for p in serial.tools.list_ports.comports():
        dev = str(p.device)
        desc = str(p.description or "")
        hwid = str(p.hwid or "")
        score = _score_port(dev, desc, hwid)
        out.append({
            "device": dev,
            "description": desc,
            "hwid": hwid,
            "score": score,
            "preferred": score >= 12,
        })
    out.sort(key=lambda item: (-item["score"], item["device"]))
    return out


def find_preferred_rover_serial_port() -> str | None:
    ports = list_rover_serial_ports()
    for p in ports:
        if p["score"] >= 12:
            return str(p["device"])
    return None


def open_rover_serial(port: str, baudrate: int = 115200) -> Any:
    if not PYSERIAL_AVAILABLE:
        raise RuntimeError("pyserial is required for USB Serial runtime")
    ser = serial.Serial()
    ser.port = str(port)
    ser.baudrate = int(baudrate)
    ser.timeout = 0
    ser.write_timeout = 0.05
    ser.dsrdtr = False
    ser.rtscts = False
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser

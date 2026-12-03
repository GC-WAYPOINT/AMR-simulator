#!/usr/bin/env python3
"""MQTT 원시 메시지 기록 (AIS-01, 설계서 3.1 표 3.5 · 그림 6.57 · FL-06).

브로커의 fms/v1/# 를 모두 구독해 받은 시각과 함께 JSON Lines(gzip 스트리밍)로 남긴다. 원시 메시지를 그대로 두어야
특징 정의를 바꿔도 다시 가공할 수 있다. 한 줄 = {"ts_recv": epoch 초, "topic": ..., "payload": JSON 객체 | 문자열 | null}
(payload 가 JSON 이 아니면 문자열, 빈 payload(retained 삭제·종료 알림)는 null. "retain": true 는 구독 직후 받은 retained 메시지).

    .venv/bin/python experiments/mqtt_logger.py --out logs/RUN_ID [--host 127.0.0.1] [--port 1883] [--duration 초]
    .venv/bin/python experiments/mqtt_logger.py --out logs/RUN_ID --exclude physics   # 20 Hz 디버그 토픽 빼기

실행 단위 폴더(--out)에 mqtt.jsonl.gz 를 쓴다. SIGINT/SIGTERM 이나 --duration 이 지나면 파일을 닫고 받은 건수를 출력한다.
러너에 넣을 때는 MqttLogger 클래스를 쓴다 (start / stop / counts).
"""
from __future__ import annotations

import argparse
import gzip
import json
import signal
import sys
import threading
import time
from collections import Counter
from pathlib import Path

import paho.mqtt.client as mqtt

TOPIC = "fms/v1/#"
FILE_NAME = "mqtt.jsonl.gz"


def topic_kind(topic: str) -> str:
    """fms/v1/AMR-001/state -> state (토픽 마지막 단계)"""
    return topic.rsplit("/", 1)[-1]


def decode_payload(raw: bytes):
    if not raw:
        return None
    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError:
        return raw.hex()
    try:
        return json.loads(text)
    except ValueError:
        return text


class MqttLogger:
    """fms/v1/# 를 받아 out_dir/mqtt.jsonl.gz 에 한 줄씩 쓴다. 수신은 paho 스레드, 쓰기는 락으로 묶는다."""

    def __init__(self, out_dir: str | Path, host: str = "127.0.0.1", port: int = 1883,
                 topics: tuple[str, ...] = (TOPIC,), exclude: tuple[str, ...] = (), flush_s: float = 5.0):
        self.out_dir = Path(out_dir)
        self.path = self.out_dir / FILE_NAME
        self.host, self.port = host, port
        self.topics = topics
        self.exclude = set(exclude)   # 토픽 마지막 단계 이름 (예: physics)
        self.flush_s = flush_s
        self.counts: Counter[str] = Counter()
        self.skipped = 0
        self.first_ts: float | None = None
        self.last_ts: float | None = None
        self._lock = threading.Lock()
        self._file = None
        self._last_flush = 0.0
        self._connected = threading.Event()
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"mqtt_logger-{int(time.time() * 1000)}")
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message

    def _on_connect(self, client, userdata, flags, reason_code, properties):
        for t in self.topics:
            client.subscribe(t, qos=1)
        self._connected.set()

    def _on_message(self, client, userdata, msg):
        ts = time.time()
        if self.exclude and topic_kind(msg.topic) in self.exclude:
            self.skipped += 1
            return
        rec = {"ts_recv": round(ts, 3), "topic": msg.topic, "payload": decode_payload(msg.payload)}
        if msg.retain:
            rec["retain"] = True
        line = json.dumps(rec, ensure_ascii=False, separators=(",", ":")) + "\n"
        with self._lock:
            if self._file is None:
                return
            self._file.write(line)
            self.counts[topic_kind(msg.topic)] += 1
            self.first_ts = self.first_ts or ts
            self.last_ts = ts
            if ts - self._last_flush >= self.flush_s:  # 비정상 종료에도 그때까지 내용은 남게
                self._file.flush()
                self._last_flush = ts

    def start(self, timeout: float = 10.0) -> "MqttLogger":
        self.out_dir.mkdir(parents=True, exist_ok=True)
        with self._lock:
            self._file = gzip.open(self.path, "at", encoding="utf-8")
            self._last_flush = time.time()
        self.client.connect(self.host, self.port)
        self.client.loop_start()
        if not self._connected.wait(timeout):
            self.stop()
            raise ConnectionError(f"MQTT 브로커 {self.host}:{self.port} 에 접속하지 못했다")
        return self

    def stop(self) -> dict:
        try:
            self.client.loop_stop()
            self.client.disconnect()
        except Exception:  # noqa: BLE001  (이미 끊긴 경우)
            pass
        with self._lock:
            if self._file is not None:
                self._file.close()
                self._file = None
        return self.summary()

    def summary(self) -> dict:
        return {"file": self.path.name, "messages": sum(self.counts.values()), "by_kind": dict(self.counts),
                "excluded": sorted(self.exclude), "skipped": self.skipped,
                "first_ts": self.first_ts, "last_ts": self.last_ts}


def read_records(path: str | Path):
    """mqtt.jsonl.gz 를 한 줄씩 읽는다 (ETL·시험용)"""
    with gzip.open(path, "rt", encoding="utf-8") as f:
        for line in f:
            if line.strip():
                yield json.loads(line)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="fms/v1/# 원시 메시지를 받은 시각과 함께 mqtt.jsonl.gz 로 기록")
    ap.add_argument("--out", required=True, help="실행 단위 폴더 (logs/{run_id})")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--duration", type=float, default=0, help="이 시간(초) 뒤 끝낸다 (0 = 신호를 받을 때까지)")
    ap.add_argument("--exclude", nargs="*", default=[], help="뺄 토픽 마지막 단계 (예: physics)")
    a = ap.parse_args(argv)

    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    log = MqttLogger(a.out, a.host, a.port, exclude=tuple(a.exclude)).start()
    print(f"기록 중: {log.path} ({a.host}:{a.port} {TOPIC})", flush=True)
    stop.wait(a.duration if a.duration > 0 else None)
    s = log.stop()
    print(f"끝: {s['messages']}건 {s['by_kind']}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())

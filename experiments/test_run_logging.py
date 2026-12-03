#!/usr/bin/env python3
"""mqtt_logger(AIS-01)·run_meta(AIS-02) 시험. 자체 mosquitto 를 빈 포트에 띄운다 (1883 은 건드리지 않는다).

    .venv/bin/python experiments/test_run_logging.py      # 리포 루트에서. 실패가 있으면 종료 코드 1
"""
from __future__ import annotations

import json
import shutil
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import paho.mqtt.client as mqtt

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mqtt_logger import MqttLogger, read_records  # noqa: E402
from run_meta import REPO, RunMeta  # noqa: E402

results = []


def check(name, ok, detail=""):
    results.append(ok)
    print(("PASS " if ok else "FAIL ") + name + (f"  [{detail}]" if detail else ""), flush=True)


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def start_broker(tmp: Path, port: int):
    conf = tmp / "mosquitto.conf"
    conf.write_text(f"listener {port} 127.0.0.1\nallow_anonymous true\npersistence false\n")
    exe = shutil.which("mosquitto") or "/opt/homebrew/sbin/mosquitto"
    p = subprocess.Popen([exe, "-c", str(conf)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    for _ in range(50):
        with socket.socket() as s:
            if s.connect_ex(("127.0.0.1", port)) == 0:
                return p
        time.sleep(0.1)
    p.kill()
    raise RuntimeError("mosquitto 기동 실패")


def test_logger(tmp: Path, port: int):
    pub = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    pub.connect("127.0.0.1", port)
    pub.loop_start()
    # 구독 전에 걸어 둔 retained (Connection 처럼) 도 남아야 한다
    pub.publish("fms/v1/AMR-001/connection", json.dumps({"connection_state": "ONLINE"}), qos=1, retain=True).wait_for_publish()
    out = tmp / "run1"
    log = MqttLogger(out, "127.0.0.1", port, exclude=("physics",)).start()
    time.sleep(0.3)
    pub.publish("fms/v1/AMR-001/state", json.dumps({"robot_id": "AMR-001", "battery": {"charge": 80}}), qos=1).wait_for_publish()
    pub.publish("fms/v1/AMR-001/physics", json.dumps({"x": 1}), qos=1).wait_for_publish()        # 제외 대상
    pub.publish("fms/v1/AMR-002/instant", "not json", qos=1).wait_for_publish()
    pub.publish("fms/v1/AMR-002/factsheet", b"", qos=1).wait_for_publish()                       # 빈 payload
    pub.publish("sim/v1/world/obstacles/a", json.dumps({"x": 1}), qos=1).wait_for_publish()       # fms/v1/# 밖
    time.sleep(0.5)
    s = log.stop()
    pub.loop_stop()
    pub.disconnect()
    recs = list(read_records(out / "mqtt.jsonl.gz"))
    topics = [r["topic"] for r in recs]
    check("logger: file written", (out / "mqtt.jsonl.gz").exists())
    check("logger: retained message recorded with retain flag",
          any(r["topic"].endswith("/connection") and r.get("retain") for r in recs), str(topics))
    st = next((r for r in recs if r["topic"] == "fms/v1/AMR-001/state"), None)
    check("logger: JSON payload kept as object", st is not None and st["payload"]["battery"]["charge"] == 80)
    check("logger: ts_recv is epoch seconds", st is not None and abs(st["ts_recv"] - time.time()) < 30)
    check("logger: non-JSON payload kept as text",
          any(r["topic"].endswith("/instant") and r["payload"] == "not json" for r in recs))
    check("logger: empty payload is null", any(r["topic"].endswith("/factsheet") and r["payload"] is None for r in recs))
    check("logger: excluded kind skipped", not any(t.endswith("/physics") for t in topics) and s["skipped"] == 1)
    check("logger: other prefixes not subscribed", not any(t.startswith("sim/") for t in topics))
    check("logger: summary counts", s["messages"] == len(recs) == 4, f"{s}")


def test_run_meta(tmp: Path):
    out = tmp / "run2"
    m = RunMeta(out, scenario="test/hall", seed=7, robots=3, condition="cond3", extra={"runner": "test"}).start()
    time.sleep(2.5)
    meta = m.finish("DONE", stop_reason="시간 종료")
    on_disk = json.loads((out / "meta.json").read_text())
    check("meta: written", on_disk == meta)
    for key in ("run_id", "scenario", "seed", "robots", "condition", "commits", "cpu_max", "started_at", "finished_at"):
        check(f"meta: has {key} (표 3.5)", key in meta)
    head = subprocess.run(["git", "-C", str(REPO), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    sim = meta["commits"].get("AMR-simulator", {})
    check("meta: simulator commit hash", sim.get("commit") == head, f"{sim}")
    check("meta: cpu sampled", meta["cpu_samples"] >= 2 and 0 <= meta["cpu_max"] <= 100, f"{meta['cpu_samples']} {meta['cpu_max']}")
    check("meta: status DONE or INVALID by cpu", meta["status"] in ("DONE", "INVALID"))
    check("meta: extra fields kept", meta["runner"] == "test" and meta["stop_reason"] == "시간 종료")
    # CPU 판정: 5 초 이동 평균이 90 을 넘으면 INVALID, 순간 튐 하나로는 아니다
    m2 = RunMeta(tmp / "run3", scenario="s", seed=1, robots=1)
    m2.samples = [20, 20, 100, 20, 20, 20]
    check("meta: single spike is not INVALID", m2.build()["status"] == "DONE", f"{m2.cpu_stats()}")
    m2.samples = [95] * 6
    check("meta: sustained >90% is INVALID", m2.build()["status"] == "INVALID")


def main() -> int:
    tmp = Path(tempfile.mkdtemp(prefix="runlog_test_"))
    port = free_port()
    broker = start_broker(tmp, port)
    try:
        test_logger(tmp, port)
        test_run_meta(tmp)
    finally:
        broker.terminate()
        broker.wait(5)
        shutil.rmtree(tmp, ignore_errors=True)
    print(f"\n{sum(results)}/{len(results)} PASS")
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())

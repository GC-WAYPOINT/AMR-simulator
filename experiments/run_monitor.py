"""실험 실행 모니터 보고 (FR-A-19, FMS API-134·136). runner.py --monitor URL 일 때만 쓴다.

러너는 실행을 격리 FMS 에서 돌리지만, 진행 상황은 관리자가 보는 FMS(--monitor)에 등록·보고한다.
- 시작: POST /experiments/runs {scenario(이름), seed, host, commits, run_id, log_prefix}
- 실행 중: PATCH /experiments/runs/{run_id} {progress, cpu, live} — 응답 status 가 STOP_REQUESTED 면 중지 요청(API-137)
- 끝: PATCH {status: DONE|FAILED, metrics} — DONE 인데 CPU 최대가 90% 를 넘으면 FMS 가 INVALID 로 기록한다

모니터 FMS 에 연결하지 못해도 실험은 계속한다 (보고만 끈다). 시나리오가 그 FMS 에 저장돼 있어야 등록된다
(SC-A12 에서 저장하거나 --scenario 에 저장된 이름을 준다).
"""
from __future__ import annotations

import json
import socket

from provision import Fms, ProvisionError


class RunMonitor:
    def __init__(self, fms: Fms, run_id: str):
        self.fms, self.run_id = fms, run_id
        self.finished = False
        self.failures = 0

    @classmethod
    def start(cls, url: str | None, key: str | None, *, scenario: str, seed: int, run_id: str, commits: dict,
              log_prefix: str) -> "RunMonitor | None":
        if not url:
            return None
        fms = Fms(url, timeout=5.0, key=key)
        try:
            fms.post("/experiments/runs", {"scenario": scenario, "seed": int(seed), "host": socket.gethostname(),
                                           "commits": commits, "run_id": run_id, "log_prefix": log_prefix})
        except (ProvisionError, OSError) as exc:
            print(f"  경고: 실행 모니터 등록 실패 — 보고 없이 계속한다: {exc}")
            return None
        print(f"  실행 모니터 등록: {url.rstrip('/')}/react/#/admin/experiments/runs ({run_id})")
        return cls(fms, run_id)

    def _patch(self, body: dict) -> dict | None:
        try:
            out = self.fms._send("PATCH", f"/experiments/runs/{self.run_id}", json.dumps(body).encode(),
                                 "application/json")
            self.failures = 0
            return out
        except (ProvisionError, OSError) as exc:
            self.failures += 1
            if self.failures in (1, 10):
                print(f"  경고: 실행 모니터 보고 실패 ({self.failures}회): {exc}")
            return None

    def report(self, *, progress: float, cpu: float | None, live: dict) -> bool:
        """True 면 관리자가 중지를 요청했다."""
        out = self._patch({"progress": round(max(0.0, min(1.0, progress)), 4),
                           "cpu": None if cpu is None else round(cpu, 1),
                           "live": {k: v for k, v in live.items() if isinstance(v, (int, float))}})
        return bool(out) and out.get("status") == "STOP_REQUESTED"

    def finish(self, status: str, metrics: dict | None = None) -> None:
        if self.finished:
            return
        self.finished = True
        numeric = {k: float(v) for k, v in (metrics or {}).items()
                   if isinstance(v, (int, float)) and not isinstance(v, bool) and v == v}
        out = self._patch({"status": status, "metrics": numeric})
        if out:
            print(f"  실행 모니터: {out.get('status')}")

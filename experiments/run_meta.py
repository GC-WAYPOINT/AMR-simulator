"""실행 메타 기록 (AIS-02, 설계서 표 3.5 meta.json · DR-07 · DR-10 · NFR-11).

실행 하나마다 시나리오·seed·대수·전략(조건)·리포 커밋 해시·CPU 최대 사용률을 meta.json 으로 남긴다.
ETL(build_dataset)은 이 파일로 무효 실행(CPU 90% 초과)을 거르고 seed 단위로 분할한다.

    meta = RunMeta(out_dir, scenario="learn_vendor/cleanroom", seed=1, robots=10, condition="door2", extra={...})
    meta.start()            # CPU 표본 수집 시작 (1 초 간격, 백그라운드 스레드)
    ...실행...
    meta.finish(status="DONE")   # meta.json 쓰기. 반환값은 같은 dict

CPU 사용률은 시스템 전체 값이다 (psutil, 없으면 Linux /proc/stat, 둘 다 없으면 load average ÷ 코어 수 근사).
순간 튐으로 무효가 되지 않게 cpu_max 는 1 초 표본의 5 초 이동 평균 최댓값이다 (원 표본 최댓값은 cpu_max_raw).
"""
from __future__ import annotations

import json
import os
import platform
import socket
import subprocess
import threading
import time
from collections import deque
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
FMS_DIR = Path(os.environ.get("AMR_FMS_DIR", REPO.parent / "AMR-fms"))
CPU_INVALID_PCT = 90.0   # DR-10: 이 값을 넘은 실행은 INVALID
CPU_WINDOW_S = 5


def git_commit(repo: Path) -> dict | None:
    """리포의 HEAD 커밋·브랜치·태그 위치·미커밋 변경 여부. git 리포가 아니면 None"""
    def git(*args):
        r = subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True, timeout=10)
        return r.stdout.strip() if r.returncode == 0 else None

    head = git("rev-parse", "HEAD")
    if not head:
        return None
    status = git("status", "--porcelain", "--untracked-files=no")
    return {"commit": head, "branch": git("rev-parse", "--abbrev-ref", "HEAD"),
            "describe": git("describe", "--tags", "--always", "--dirty"), "dirty": bool(status)}


def repo_commits() -> dict:
    out = {}
    for name, path in (("AMR-simulator", REPO), ("AMR-fms", FMS_DIR)):
        c = git_commit(path)
        if c:
            out[name] = c
    return out


class _CpuSampler:
    """시스템 전체 CPU 사용률(%) 표본기. sample() 은 직전 호출 이후 구간의 사용률"""

    def __init__(self):
        self.source = "loadavg"
        self._psutil = None
        self._prev = None
        try:
            import psutil  # noqa: PLC0415
            self._psutil = psutil
            psutil.cpu_percent(None)
            self.source = "psutil"
        except ImportError:
            if Path("/proc/stat").exists():
                self.source = "proc_stat"
                self._prev = self._read_proc()

    @staticmethod
    def _read_proc():
        with open("/proc/stat") as f:
            vals = [int(v) for v in f.readline().split()[1:]]
        idle = vals[3] + (vals[4] if len(vals) > 4 else 0)
        return idle, sum(vals)

    def sample(self) -> float:
        if self._psutil:
            return float(self._psutil.cpu_percent(None))
        if self.source == "proc_stat":
            idle, total = self._read_proc()
            pi, pt = self._prev
            self._prev = (idle, total)
            dt = total - pt
            return 100.0 * (1 - (idle - pi) / dt) if dt > 0 else 0.0
        return min(100.0, 100.0 * os.getloadavg()[0] / (os.cpu_count() or 1))


class RunMeta:
    def __init__(self, out_dir: str | Path, *, scenario: str, seed: int, robots: int, condition: str = "",
                 run_id: str | None = None, extra: dict | None = None, interval_s: float = 1.0):
        self.out_dir = Path(out_dir)
        self.run_id = run_id or self.out_dir.name
        self.scenario, self.seed, self.robots, self.condition = scenario, seed, robots, condition
        self.extra = dict(extra or {})
        self.interval_s = interval_s
        self.samples: list[float] = []
        self.started_at: float | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._sampler = _CpuSampler()
        self.commits = repo_commits()   # 시작할 때 고정 (실행 중 커밋이 바뀌어도 시작 시점 코드로 돈 것)

    def start(self) -> "RunMeta":
        self.started_at = time.time()
        self._thread = threading.Thread(target=self._loop, name="run_meta_cpu", daemon=True)
        self._thread.start()
        return self

    def _loop(self):
        while not self._stop.wait(self.interval_s):
            self.samples.append(round(self._sampler.sample(), 1))

    def cpu_stats(self) -> dict:
        s = list(self.samples)
        win, rolling = deque(maxlen=max(1, int(round(CPU_WINDOW_S / self.interval_s)))), []
        for v in s:
            win.append(v)
            rolling.append(sum(win) / len(win))
        cpu_max = round(max(rolling), 1) if rolling else None
        return {"cpu_max": cpu_max, "cpu_max_raw": max(s) if s else None,
                "cpu_mean": round(sum(s) / len(s), 1) if s else None, "cpu_samples": len(s),
                "cpu_window_s": CPU_WINDOW_S, "cpu_source": self._sampler.source, "cpu_count": os.cpu_count()}

    def build(self, status: str = "DONE") -> dict:
        cpu = self.cpu_stats()
        invalid = cpu["cpu_max"] is not None and cpu["cpu_max"] > CPU_INVALID_PCT
        return {"run_id": self.run_id, "scenario": self.scenario, "seed": self.seed, "robots": self.robots,
                "condition": self.condition,
                "commits": self.commits,
                **cpu,
                "status": "INVALID" if invalid and status == "DONE" else status,
                "invalid_reason": f"cpu_max {cpu['cpu_max']} > {CPU_INVALID_PCT}" if invalid else None,
                "started_at": self.started_at, "finished_at": time.time(),
                "host": socket.gethostname(), "platform": f"{platform.system()} {platform.machine()}",
                **self.extra}

    def finish(self, status: str = "DONE", **more) -> dict:
        self._stop.set()
        if self._thread:
            self._thread.join(self.interval_s * 2 + 1)
        self.extra.update(more)
        meta = self.build(status)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        (self.out_dir / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2))
        return meta

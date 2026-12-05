#!/usr/bin/env python3
"""실행 폴더를 Cloud Storage 에 올린다 (FR-S-17 학습 로그 수집 · AIS-03, 설계서 그림 6.57 · L-03).

    .venv/bin/python experiments/upload_run.py runs/cond4-r10-s901-20261205-201500 [--bucket waypoint-data] [--dry-run]

실행 폴더 하나 = gs://{bucket}/raw/{run_id}/ 하나 (run_id = meta.json 의 run_id, 없으면 폴더 이름). 원시 기록은 가공하지 않고
그대로 올린다 (mqtt.jsonl.gz 는 이미 압축). `gcloud storage rsync` 를 쓰므로 같은 폴더를 다시 올리면 바뀐 파일만 간다.
버킷은 --bucket 또는 환경변수 WAYPOINT_BUCKET (기본 waypoint-data). gcloud 인증(사용자 또는 VM 서비스 계정)이 필요하다.
러너는 `runner.py run --upload` 로 실행이 끝나면 부른다.

--dry-run: 올리지 않고 대상 URI 와 파일 목록만 보인다 (gcloud 없이도 된다).
--dest:    gs:// 대신 로컬 폴더로 복사한다 (버킷 없이 시험할 때). {dest}/raw/{run_id}/ 구조는 같다.
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

EXCLUDE = r"logs/.*\.db$"            # 원본 events.db 는 events.jsonl 과 같은 내용이라 올리지 않는다


def run_id_of(run_dir: Path) -> str:
    try:
        return json.loads((run_dir / "meta.json").read_text(encoding="utf-8")).get("run_id") or run_dir.name
    except (OSError, ValueError):
        return run_dir.name


def target_uri(run_dir: Path, bucket: str) -> str:
    return f"gs://{bucket}/raw/{run_id_of(run_dir)}/"


def upload_run(run_dir: str | Path, *, bucket: str | None = None, dest: str | Path | None = None,
               dry_run: bool = False) -> str:
    """올린 위치(URI 또는 로컬 경로)를 돌려준다. 실패하면 RuntimeError."""
    run_dir = Path(run_dir)
    if not (run_dir / "meta.json").is_file():
        raise RuntimeError(f"실행 폴더가 아니다 (meta.json 없음): {run_dir}")
    if dest is not None:
        target = Path(dest) / "raw" / run_id_of(run_dir)
        if not dry_run:
            shutil.copytree(run_dir, target, dirs_exist_ok=True, ignore=shutil.ignore_patterns("*.db"))
        return str(target)
    bucket = bucket or os.environ.get("WAYPOINT_BUCKET", "waypoint-data")
    uri = target_uri(run_dir, bucket)
    if dry_run:
        return uri
    gcloud = shutil.which("gcloud")
    if gcloud is None:
        raise RuntimeError("gcloud 가 없다 (Google Cloud SDK 설치·인증 필요)")
    r = subprocess.run([gcloud, "storage", "rsync", "--recursive", f"--exclude={EXCLUDE}", str(run_dir), uri],
                       capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"업로드 실패 ({uri}): {(r.stderr or r.stdout).strip()[-500:]}")
    return uri


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="실행 폴더 → gs://{bucket}/raw/{run_id}/")
    ap.add_argument("run_dir", nargs="+")
    ap.add_argument("--bucket", default=os.environ.get("WAYPOINT_BUCKET", "waypoint-data"))
    ap.add_argument("--dest", help="gs:// 대신 이 로컬 폴더로 복사")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args(argv)
    code = 0
    for d in a.run_dir:
        try:
            where = upload_run(d, bucket=a.bucket, dest=a.dest, dry_run=a.dry_run)
            files = sorted(str(p.relative_to(d)) for p in Path(d).rglob("*") if p.is_file() and p.suffix != ".db")
            print(("(dry-run) " if a.dry_run else "") + f"{d} → {where} ({len(files)}개 파일)")
        except RuntimeError as exc:
            print(exc, file=sys.stderr)
            code = 1
    return code


if __name__ == "__main__":
    sys.exit(main())

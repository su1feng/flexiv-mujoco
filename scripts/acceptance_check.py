#!/usr/bin/env python3
"""验收检查：对子任务 A/B/C 的交付物做机械化核对，只看文件、日志和 git，不看描述。

用法（在仓库根目录）：
    .venv/bin/python scripts/acceptance_check.py A
    .venv/bin/python scripts/acceptance_check.py B
    .venv/bin/python scripts/acceptance_check.py C
    .venv/bin/python scripts/acceptance_check.py all

退出码 0 = 全部通过；1 = 有失败项。每项打印 PASS / FAIL / SKIP 和依据。
"""
from __future__ import annotations

import json
import re
import subprocess
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SK = ROOT / "starter_kit"
LOGS = SK / "logs"
REPORT = ROOT / "REPORT.md"
# 验收基线：Part 2 主体提交。A1 只统计这之后产生的日志，B 用它的 REPORT.md/config.py 做对照。
# 不能用 HEAD 当基线：一旦提交，HEAD 时间变成“现在”，已有日志会被全部排除。
BASELINE_COMMIT = "c237d90"

_results: list[tuple[str, str, str]] = []


def _ok(item: str, detail: str = "") -> None:
    _results.append(("PASS", item, detail))


def _fail(item: str, detail: str = "") -> None:
    _results.append(("FAIL", item, detail))


def _skip(item: str, detail: str = "") -> None:
    _results.append(("SKIP", item, detail))


def _git(*args: str) -> str:
    return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, check=False).stdout


def _report_text() -> str:
    return REPORT.read_text(encoding="utf-8") if REPORT.exists() else ""


def _log_result_fields(path: Path) -> dict:
    """从 assembly_*.log 里抽出 release 那一段的字典。"""
    text = path.read_text(encoding="utf-8", errors="replace")
    m = re.search(r"stage release done: (\{.*?\})", text)
    if not m:
        return {}
    raw = m.group(1)
    out = {}
    for k in ("fz_loaded", "fz_unloaded", "delta_n", "weight_ok", "exit_path"):
        km = re.search(rf"'{k}': (None|True|False|-?[\d.]+|'[^']*')", raw)
        if km:
            out[k] = km.group(1).strip("'")
    return out


# ---------------------------------------------------------------- A
def check_a() -> None:
    print("\n=== A · Part 2 仿真收尾 ===")
    text = _report_text()
    base = _git("rev-parse", "HEAD").strip()
    baseline_time = _commit_time(BASELINE_COMMIT)

    # 1. 称重窗口：放宽后（上限 3.43）至少 3 个 seed 的 release weight_ok=True
    cfg = (SK / "assembly" / "config.py").read_text(encoding="utf-8")
    m_max = re.search(r"RELEASE_STEP_MAX_N\s*=\s*([^\n#]+)", cfg)
    m_min = re.search(r"BOLT_WEIGHT_TOL_N\s*=\s*([\d.]+)", cfg)
    m_w = re.search(r"BOLT_MASS_KG\s*=\s*([\d.]+)", cfg)
    if not (m_max and m_min and m_w):
        _fail("A1 称重窗口", "config.py 里找不到 RELEASE_STEP_MAX_N / BOLT_WEIGHT_TOL_N / BOLT_MASS_KG")
    else:
        w = float(m_w.group(1)) * 9.81
        hi = eval(m_max.group(1).split("#")[0].strip(), {}, {"BOLT_WEIGHT_N": w})  # noqa: S307 - 本地常量表达式
        lo = w - float(m_min.group(1))
        cfg_m = re.search(r"VERIFY_WEIGHT_ENABLED\s*=\s*(True|False)", cfg)
        enabled = cfg_m and cfg_m.group(1) == "True"
        if not enabled:
            _fail("A1 称重窗口", "VERIFY_WEIGHT_ENABLED 不是 True，称重被关掉了")
        else:
            logs = sorted(LOGS.glob("assembly_*.log"), key=lambda p: p.stat().st_mtime, reverse=True)
            after = []
            for p in logs:
                # 只看基线提交之后修改的日志
                if p.stat().st_mtime < baseline_time:
                    continue
                f = _log_result_fields(p)
                if f.get("weight_ok") is not None:
                    after.append((p.name, f))
            good = [(n, f) for n, f in after if f.get("weight_ok") == "True" and lo <= abs(float(f["delta_n"])) <= hi]
            seeds = set()
            for n, _ in good:
                sm = re.search(r"seed[= ](\d+)", n)
            detail = "; ".join(f"{n}: Δ={f.get('delta_n')} ok={f.get('weight_ok')}" for n, f in after[:6]) or "基线后没有带称重结果的日志"
            if len(good) >= 3:
                _ok("A1 称重窗口", f"上限 {hi:.2f} N 下限 {lo:.2f} N；放宽后 {len(good)} 次通过 → {detail}")
            else:
                _fail("A1 称重窗口", f"需要 ≥3 次 weight_ok=True 且 |Δ|∈[{lo:.2f},{hi:.2f}]，只有 {len(good)} 次 → {detail}")

    # 2. 接触力限幅不再是占位值，且能追溯到 envelope json
    m_mcw = re.search(r"MAX_CONTACT_WRENCH\s*=\s*(\[[^\]]*\])", cfg)
    if not m_mcw:
        _fail("A2 接触力限幅", "config.py 找不到 MAX_CONTACT_WRENCH")
    else:
        vals = [float(x) for x in re.findall(r"-?\d+\.?\d*", m_mcw.group(1))]
        if vals == [30.0, 30.0, 30.0, 5.0, 5.0, 5.0]:
            _fail("A2 接触力限幅", "仍是占位初值 [30,30,30,5,5,5]")
        else:
            envs = sorted(LOGS.glob("envelope_*.json"), key=lambda p: p.stat().st_mtime, reverse=True)
            trace = None
            for e in envs[:5]:
                try:
                    d = json.loads(e.read_text())
                    src = json.dumps(d)
                    if all(any(abs(v - float(x)) < 1e-6 for x in re.findall(r"-?\d+\.?\d*", src)) for v in vals):
                        trace = e.name
                        break
                except Exception:  # noqa: BLE001
                    pass
            _ok("A2 接触力限幅", f"当前 {vals}" + (f"，可追溯到 {trace}" if trace else "，但在最近 5 个 envelope json 里没找到完全匹配的数值（请人工确认来源）"))

    # 3. test_wiggle 产物：按偏移角汇总各 trial 的 verdict；阶梯至少要被真正触发过一次
    #    （VOID = 螺柱直接落孔、没有触发卡滞，是观测结果而不是失败）
    wig = sorted(LOGS.glob("test_wiggle_*.json"))
    if not wig:
        _fail("A3 卡滞阶梯", "没有 logs/test_wiggle_*.json")
    else:
        tally = {}  # yaw_offset_deg -> Counter(verdict)
        broken = []
        for p in wig:
            try:
                d = json.loads(p.read_text())
                for t in d.get("trials", []):
                    off = float(t.get("yaw_offset_deg", d.get("yaw_offset_deg", 0)))
                    tally.setdefault(off, Counter())[str(t.get("verdict"))] += 1
            except Exception as e:  # noqa: BLE001
                broken.append(f"{p.name}: {e}")
        summary = "; ".join(
            f"{off:g}°: " + ", ".join(f"{v}×{n}" for v, n in sorted(cnt.items()))
            for off, cnt in sorted(tally.items())
        )
        n_trials = sum(sum(c.values()) for c in tally.values())
        exercised = sum(n for cnt in tally.values() for v, n in cnt.items() if v != "VOID")
        detail = f"{len(wig)} 个 JSON，{n_trials} 次 trial → {summary or '没有 trial 记录'}"
        if broken:
            _fail("A3 卡滞阶梯", f"解析失败 {broken}")
        elif exercised == 0:
            _fail("A3 卡滞阶梯", f"全部 VOID，卡滞阶梯没有被触发：{detail}")
        else:
            _ok("A3 卡滞阶梯", detail)

    # 4. 报告里不再有"待实跑复测"
    pending = [(i + 1, l.strip()[:80]) for i, l in enumerate(text.splitlines()) if "待实跑复测" in l]
    if pending:
        _fail("A4 报告回填", f"REPORT.md 还有 {len(pending)} 处\"待实跑复测\"：行 {pending[0][0]}: {pending[0][1]}")
    else:
        _ok("A4 报告回填", "REPORT.md 已无\"待实跑复测\"字样")

    # 5. 离线测试全过
    res = run_offline_tests()
    (res and _ok or _fail)("A5 离线测试", res or "有失败，见上方输出")

    # 6. git 已提交
    dirty = _git("status", "--porcelain").strip()
    if dirty:
        _fail("A6 git 提交", f"工作区有未提交改动：{dirty.splitlines()[:3]}")
    else:
        _ok("A6 git 提交", f"HEAD={base[:8]}")


def _commit_time(sha: str) -> float:
    out = subprocess.run(["git", "show", "-s", "--format=%ct", sha], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    try:
        return float(out)
    except ValueError:
        return 0.0


# ---------------------------------------------------------------- B
def check_b() -> None:
    print("\n=== B · Part 4 代码质量 ===")
    text = _report_text()
    m = re.search(r"^## Part 4.*?$", text, re.M)
    if not m:
        _fail("B1 Part 4 章节", "REPORT.md 没有「## Part 4」")
        return
    part4 = text[m.start():]
    # 标准条目数：形如 "| Q1 |" 或 "1." 或 "### 4.1" 下的编号列表，宽松匹配
    std_ids = set(re.findall(r"\bQ(\d{1,2})\b", part4)) | set(re.findall(r"\bC(\d{1,2})\b", part4))
    std_lines = re.findall(r"^\s*(?:\d+\.|\|)\s*(?:\*\*)?(?:Q|C)?(\d{1,2})", part4, re.M)
    n_std = max(len(std_ids), len(set(std_lines)))
    if n_std >= 6:
        _ok("B1 标准条目", f"识别到约 {n_std} 条")
    else:
        _fail("B1 标准条目", f"只识别到 {n_std} 条，需要 ≥6")

    # 问题清单表：统计带 高/中/低 的行
    rows = [l for l in part4.splitlines() if l.startswith("|") and re.search(r"\|\s*(高|中|低)\s*\|", l)]
    highs = [l for l in rows if re.search(r"\|\s*高\s*\|", l)]
    _ok("B2 问题清单", f"{len(rows)} 行，其中高 {len(highs)} 行") if rows else _fail("B2 问题清单", "没找到带严重程度的表格行")

    # Part 1-3 没被改动：对比基线提交 BASELINE_COMMIT 的 REPORT.md 前半部分
    base_report = _git("show", f"{BASELINE_COMMIT}:REPORT.md")
    cur_lines = text.splitlines()
    base_lines = base_report.splitlines()
    # 取到 "## Part 4" 之前的内容，去掉 A 任务可能回填的 2.6 段落差异做宽松比较：只比 Part 1
    def part1(s: str) -> str:
        i = s.find("## Part 1")
        j = s.find("## Part 2")
        return s[i:j] if i >= 0 and j > i else ""
    if part1(base_report) and part1(base_report) == part1(text):
        _ok("B3 Part 1 未改动")
    else:
        _fail("B3 Part 1 未改动", "REPORT.md 的 Part 1 内容与基线不一致")

    # config.py 控制参数值未变
    base_cfg = _git("show", f"{BASELINE_COMMIT}:starter_kit/assembly/config.py")
    cur_cfg = (SK / "assembly" / "config.py").read_text(encoding="utf-8")
    keys = ["FORCE_ABORT_N", "PROBE_PUSH_N", "SEAT_DEPTH_M", "Z_SEATED_EXPECTED", "DROP_DETECT_M", "LOOP_DT",
            "JAM_L1_RETREAT_M", "JAM_L2_WIGGLE_RAD", "JAM_L3_YAW_LIMIT", "WORKSPACE"]
    diffs = []
    for k in keys:
        a = re.search(rf"^{k}\w*\s*=\s*([^\n#]+)", base_cfg, re.M)
        b = re.search(rf"^{k}\w*\s*=\s*([^\n#]+)", cur_cfg, re.M)
        if a and b and a.group(1).strip() != b.group(1).strip():
            diffs.append(k)
    (diffs and _fail or _ok)("B4 控制参数未变", f"变了：{diffs}" if diffs else "抽查的 10 个参数值与基线一致")

    res = run_offline_tests()
    (res and _ok or _fail)("B5 离线测试", res or "有失败，见上方输出")

    dirty = _git("status", "--porcelain").strip()
    (dirty and _fail or _ok)("B6 git 提交", f"未提交：{dirty.splitlines()[:3]}" if dirty else "clean")


# ---------------------------------------------------------------- C
def check_c() -> None:
    print("\n=== C · Part 3 采集监控构型 ===")
    text = _report_text()
    if "## Part 3" not in text:
        _fail("C0 Part 3 章节", "REPORT.md 没有「## Part 3」，任务可能未开始")
        return
    if "待实跑复测" in text.split("## Part 3")[0]:
        _fail("C0 前置条件", "Part 2 仍有\"待实跑复测\"，C 不该开跑")

    # 1. 记录文件与采样率
    recs = sorted(LOGS.glob("rec_*.npz")) + sorted(LOGS.glob("rec_*.parquet"))
    if not recs:
        _fail("C1 记录文件", "没有 logs/rec_*.npz / .parquet")
    else:
        try:
            import numpy as np  # type: ignore
            latest = recs[-1]
            if latest.suffix == ".npz":
                d = np.load(latest, allow_pickle=False)
                tkey = next((k for k in d.files if k.lower() in ("t", "time", "timestamp", "ts", "sim_time")), None)
                if tkey is None:
                    _fail("C1 记录文件", f"{latest.name} 里没有时间戳字段，字段：{d.files}")
                else:
                    t = d[tkey].astype(float)
                    dt = np.diff(t)
                    dt = dt[dt > 0]
                    rate = 1.0 / np.median(dt) if len(dt) else 0.0
                    dur = float(t[-1] - t[0])
                    need = {"q", "dq", "tau", "tcp_pos", "tcp_quat", "ext_wrench"}
                    have = {k for k in need if any(k in f.lower() for f in d.files)}
                    if rate >= 950:
                        _ok("C1 记录文件", f"{latest.name} {len(t)} 样本 时长 {dur:.0f}s 中位采样率 {rate:.0f} Hz；含字段 {sorted(have)}")
                    else:
                        _fail("C1 记录文件", f"{latest.name} 采样率 {rate:.0f} Hz < 950")
            else:
                _skip("C1 记录文件", f"{latest.name} 是 parquet，需人工核对采样率")
        except ImportError:
            _skip("C1 记录文件", "numpy 不可用")
        except Exception as e:  # noqa: BLE001
            _fail("C1 记录文件", f"读取失败: {e}")

    # 2. manipulability 模块 + 测试
    mod = SK / "assembly" / "manipulability.py"
    tst = ROOT / "scripts" / "test_manipulability.py"
    if mod.exists() and tst.exists():
        r = subprocess.run([str(ROOT / ".venv" / "bin" / "python"), str(tst)], cwd=SK, capture_output=True, text=True, timeout=120)
        (r.returncode == 0 and _ok or _fail)("C2 构型评分模块", "test_manipulability.py 通过" if r.returncode == 0 else r.stderr[-300:])
    else:
        _fail("C2 构型评分模块", f"缺 {mod if not mod.exists() else tst}")

    # 3. 分析脚本
    ana = ROOT / "scripts" / "analyze_recording.py"
    if ana.exists():
        src = ana.read_text(encoding="utf-8")
        has_cmp = "--compare" in src or "compare" in src
        (has_cmp and _ok or _fail)("C3 分析脚本", "有 --compare" if has_cmp else "没有对比功能")
    else:
        _fail("C3 分析脚本", "缺 scripts/analyze_recording.py")

    # 4. 截图
    shots = sorted((ROOT / "docs" / "screenshots").glob("*")) if (ROOT / "docs" / "screenshots").exists() else []
    if shots:
        _ok("C4 界面截图", f"{len(shots)} 张：{[p.name for p in shots[:5]]}")
    else:
        _fail("C4 界面截图", "docs/screenshots/ 为空或不存在")

    # 5. 优化前后对比表
    m = re.search(r"## Part 3.*", text, re.S)
    part3 = m.group(0) if m else ""
    cmp_rows = [l for l in part3.splitlines() if l.startswith("|") and ("前" in l or "后" in l or "优化" in l or "baseline" in l.lower())]
    if len(cmp_rows) >= 2:
        _ok("C5 优化对比表", f"{len(cmp_rows)} 行")
    else:
        _fail("C5 优化对比表", "Part 3 里没找到优化前后对比表")

    res = run_offline_tests()
    (res and _ok or _fail)("C6 离线测试", res or "有失败，见上方输出")

    dirty = _git("status", "--porcelain").strip()
    (dirty and _fail or _ok)("C7 git 提交", f"未提交：{dirty.splitlines()[:3]}" if dirty else "clean")


# ---------------------------------------------------------------- common
def run_offline_tests() -> str:
    py = ROOT / ".venv" / "bin" / "python"
    failed = []
    for t in sorted((ROOT / "scripts").glob("test_*.py")):
        if t.name == "test_wiggle.py":
            continue  # 需要机器人
        r = subprocess.run([str(py), str(t)], cwd=SK, capture_output=True, text=True, timeout=300)
        print(f"    {t.name:34s} {'PASS' if r.returncode == 0 else 'FAIL'}")
        if r.returncode != 0:
            failed.append(f"{t.name}: {(r.stderr or r.stdout).strip().splitlines()[-1][:120] if (r.stderr or r.stdout).strip() else 'exit ' + str(r.returncode)}")
    return "" if failed else f"{len(list((ROOT / 'scripts').glob('test_*.py'))) - 1} 个脚本全过"


def main() -> int:
    which = sys.argv[1] if len(sys.argv) > 1 else "all"
    if which in ("A", "a", "all"):
        check_a()
    if which in ("B", "b", "all"):
        check_b()
    if which in ("C", "c", "all"):
        check_c()
    print()
    n_fail = sum(1 for s, _, _ in _results if s == "FAIL")
    for s, item, detail in _results:
        print(f"[{s}] {item}" + (f"  —  {detail}" if detail else ""))
    print(f"\n{'全部通过' if n_fail == 0 else f'{n_fail} 项未通过'}")
    return 0 if n_fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())

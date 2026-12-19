# -*- coding: utf-8 -*-
"""형상관리 레지스트리 점검 + 대시보드 데이터 생성.

    python cm/build.py           # 점검하고 cm/out/*.json 을 다시 만든다
    python cm/build.py --check   # 점검만. 문제(error)가 있으면 종료 코드 1

입력은 cm/registry.yaml 하나다. 각 구성 항목(CI)의 파일은 레지스트리에 적힌 커밋(ref)에서
`git show` 로 읽는다. 그래서 아직 머지되지 않은 PR 브랜치의 결과도 커밋 단위로 추적된다.
먼저 `git fetch origin` 으로 원격 브랜치를 받아 두어야 한다.

점검 항목
  - 경로 없음      : ref 에 그 파일이 없다 (error)
  - 미등록 변경    : 브랜치 끝의 파일이 ref 와 다르다 → 새 CR 로 ref 를 올려야 한다 (error)
  - 참조 오류      : CR·베이스라인·가정이 없는 CI 를 가리킨다 (error)
  - 브랜치 없음    : 원격 브랜치가 지워졌다 (머지 후 정리라면 ref 를 머지 커밋으로 옮긴다) (warn)
"""
import csv
import datetime as dt
import hashlib
import io
import json
import os
import re
import subprocess
import sys

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REG = os.path.join(ROOT, "cm", "registry.yaml")
OUT = os.path.join(ROOT, "cm", "out")
REPO_URL = "https://github.com/doroper98/drone_engine"

# 삭마 해석 부위 이름: plastic_jet/ablation_1d.py cases_from_v0() 의 name 과 같다.
ABL_CASE = {
    "tj_comb": "A 터보제트 연소기 라이너",
    "tj_nozzle": "A 터보제트 배기 노즐",
    "emj_comb": "B 모터제트 연소기",
    "pulsejet": "C 펄스제트 관 벽",
}

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")


# ------------------------------------------------------------------ git
def git(*args, check=True):
    r = subprocess.run(["git", *args], cwd=ROOT, capture_output=True)
    if check and r.returncode != 0:
        raise RuntimeError(r.stderr.decode("utf-8", "replace").strip())
    return r


def remote_ref(branch):
    for cand in (f"origin/{branch}", branch):
        if git("rev-parse", "--verify", "-q", cand, check=False).returncode == 0:
            return cand
    return None


def object_id(ref, path):
    """ref 의 path 객체 id. ref == 'self' 면 작업 트리 파일의 blob id."""
    if ref == "self":
        full = os.path.join(ROOT, path)
        if not os.path.exists(full):
            return None
        if os.path.isdir(full):
            return "tree"
        return git("hash-object", full).stdout.decode().strip()
    r = git("rev-parse", "-q", "--verify", f"{ref}:{path}", check=False)
    return r.stdout.decode().strip() if r.returncode == 0 else None


def read_bytes(ref, path):
    if ref == "self":
        with open(os.path.join(ROOT, path), "rb") as f:
            return f.read()
    return git("show", f"{ref}:{path}").stdout


def read_text(ref, path):
    return read_bytes(ref, path).decode("utf-8-sig")


def size_and_rows(ref, path):
    """파일 크기 [B] 와 CSV 행 수. 디렉터리면 안의 파일을 합한다."""
    if ref == "self":
        full = os.path.join(ROOT, path)
        if os.path.isdir(full):
            return sum(os.path.getsize(os.path.join(d, f)) for d, _, fs in os.walk(full) for f in fs), 0
        size = os.path.getsize(full)
    else:
        kind = git("cat-file", "-t", f"{ref}:{path}").stdout.decode().strip()
        if kind == "tree":
            ls = git("ls-tree", "-r", "-l", ref, "--", path).stdout.decode().splitlines()
            return sum(int(l.split()[3]) for l in ls if l.split()[3].isdigit()), 0
        size = int(git("cat-file", "-s", f"{ref}:{path}").stdout.decode().strip())
    rows = 0
    if path.endswith(".csv"):
        rows = max(0, len(read_text(ref, path).strip().splitlines()) - 1)
    return size, rows


# ------------------------------------------------------------------ 파싱
def num(v):
    if v is None:
        return None
    s = str(v).strip()
    if s in ("", "True", "False"):
        return s == "True" if s else None
    try:
        f = float(s)
        return round(f, 6)
    except ValueError:
        return s


def csv_rows(text):
    return [{k: num(v) for k, v in r.items()} for r in csv.DictReader(io.StringIO(text))]


def md_table(text, heading):
    """'## heading' 아래 첫 마크다운 표를 [[셀, ...], ...] 로. 머리행 포함, 구분행 제외."""
    m = re.search(r"^##+\s*" + re.escape(heading) + r".*?$", text, re.M)
    if not m:
        raise KeyError(heading)
    rows = []
    for line in text[m.end():].splitlines():
        s = line.strip()
        if not s:
            if rows:
                break
            continue
        if not s.startswith("|"):
            if rows:
                break
            continue
        cells = [c.strip().replace("**", "") for c in s.strip("|").split("|")]
        if all(re.fullmatch(r":?-+:?", c) for c in cells):
            continue
        rows.append(cells)
    return rows


# ------------------------------------------------------------------ 점검
def check(reg):
    issues = []
    cis = {c["id"]: c for c in reg["configuration_items"]}
    crs = {c["id"]: c for c in reg["change_requests"]}

    def add(level, ci, msg):
        issues.append(dict(level=level, ci=ci, message=msg))

    head_cache = {}
    for c in reg["configuration_items"]:
        ref = str(c["ref"])
        br = c.get("branch")
        if br not in head_cache:
            head_cache[br] = remote_ref(br) if br else None
        head = head_cache[br]
        for p in c["paths"]:
            oid = object_id(ref, p)
            if oid is None:
                add("error", c["id"], f"경로 없음: {p} @ {ref}")
                continue
            if ref == "self":
                continue
            if head is None:
                add("warn", c["id"], f"브랜치 없음: {br} (머지됐다면 ref 를 머지 커밋으로 옮긴다)")
                break
            if object_id(head, p) != oid:
                add("error", c["id"], f"미등록 변경: {p} 가 {br} 끝에서 {ref} 와 다름")
        if c.get("cr") and c["cr"] not in crs:
            add("error", c["id"], f"참조 오류: CR {c['cr']} 없음")
        pend = c.get("pending")
        if pend and object_id(str(pend["ref"]), c["paths"][0]) is None:
            add("error", c["id"], f"경로 없음: 대기 버전 {pend['version']} @ {pend['ref']}")
    for cr in reg["change_requests"]:
        for a in cr.get("affects", []):
            if a not in cis:
                add("error", cr["id"], f"참조 오류: 영향 CI {a} 없음")
        for h in cr.get("commits", []):
            if git("cat-file", "-e", f"{h}^{{commit}}", check=False).returncode != 0:
                add("error", cr["id"], f"커밋 없음: {h}")
    for bl in reg["baselines"]:
        for a in bl.get("includes", []):
            if a not in cis:
                add("error", bl["id"], f"참조 오류: 포함 CI {a} 없음")
        for a in bl.get("includes_cr", []):
            if a not in crs:
                add("error", bl["id"], f"참조 오류: 포함 CR {a} 없음")
    for a in reg["assumptions"]:
        if a.get("by") and a["by"] not in cis:
            add("error", a["id"], f"참조 오류: 근거 CI {a['by']} 없음")
    return issues


# ------------------------------------------------------------------ 데이터셋
def ci_rows(reg, issues):
    bad = {}
    for i in issues:
        bad.setdefault(i["ci"], []).append(i)
    rows = []
    for c in reg["configuration_items"]:
        ref = str(c["ref"])
        size = nrows = 0
        for p in c["paths"]:
            if object_id(ref, p) is not None:
                s, r = size_and_rows(ref, p)
                size += s
                nrows += r
        errs = [i for i in bad.get(c["id"], []) if i["level"] == "error"]
        warns = [i for i in bad.get(c["id"], []) if i["level"] == "warn"]
        pend = c.get("pending") or {}
        rows.append(dict(
            id=c["id"], name=c["name"], system=c["system"], category=c["category"],
            version=c["version"], status=c["status"], verification=c["verification"],
            cr=c.get("cr") or pend.get("cr") or "", ref=ref if ref != "self" else "이 PR",
            branch=c.get("branch") or "", paths=" · ".join(c["paths"]), files=len(c["paths"]),
            size_kb=round(size / 1024, 1), csv_rows=nrows,
            pending=f"{pend['version']} ({pend['cr']})" if pend else "",
            check="미등록 변경" if any("미등록" in i["message"] for i in errs)
            else ("오류" if errs else ("주의" if warns else "정상")),
            note=c.get("note") or ""))
    return rows


def change_rows(reg):
    out = []
    for cr in reg["change_requests"]:
        out.append(dict(id=cr["id"], title=cr["title"], system=cr["system"],
                        pr=f"#{cr['pr']}" if cr.get("pr") else "이 PR",
                        pr_url=f"{REPO_URL}/pull/{cr['pr']}" if cr.get("pr") else "",
                        branch=cr["branch"], commits=len(cr.get("commits", [])),
                        affects=len(cr.get("affects", [])), affects_list=" ".join(cr.get("affects", [])),
                        opened=str(cr["opened"]), status=cr["status"], effect=cr["effect"]))
    return out


def baseline_rows(reg):
    out = []
    for b in reg["baselines"]:
        out.append(dict(id=b["id"], name=b["name"], ref=b.get("ref") or "", date=str(b.get("date") or ""),
                        status=b["status"], includes=len(b.get("includes", [])),
                        includes_cr=" ".join(b.get("includes_cr", [])), note=b.get("note") or ""))
    return out


def design_compare(reg):
    """설계 버전 비교표: revalidation.md 와 powertrain.md 의 표에서 그대로 옮긴다."""
    ci = {c["id"]: c for c in reg["configuration_items"]}
    reval = read_text(str(ci["DR-ANA-005"]["ref"]), "design/revalidation.md")
    power = read_text(str(ci["DR-DES-005"]["ref"]), "design/powertrain.md")
    rows = []
    for head, grp in (("바꾼 입력", "입력"), ("정적 트림과 제어 권한", "트림")):
        t = md_table(reval, head)
        for r in t[1:]:
            rows.append(dict(group=grp, param=r[0], v0=r[1], v1_6p=r[2], v1_8p=r[3], src="design/revalidation.md"))
    t = md_table(power, "팩 후보 비교")
    hdr = t[0]
    by = {r[0]: dict(zip(hdr, r)) for r in t[1:]}
    for key in ("호버 [kW]", "순항 [kW]", "착륙 직전 T/W (신품 / 노화)", "항속 [분 / km]", "호버 셀 전류 [A]"):
        rows.append(dict(group="전원", param=key, v0="",
                         v1_6p=by["24S6P"][key], v1_8p=by["24S8P"][key], src="design/powertrain.md"))
    return rows


def geometry_rows(reg, mtow):
    """배치 기준값 (DR-GEO-001). geometry.py 를 그 커밋에서 읽어 실행하고, 날개는 현재 MTOW 로 맞춘다."""
    ci = {c["id"]: c for c in reg["configuration_items"]}
    ns = {"__name__": "geometry_ref"}
    exec(compile(read_text(str(ci["DR-GEO-001"]["ref"]), "design/geometry.py"), "geometry.py", "exec"), ns)
    ns["set_wing"](mtow * 9.81 / ns["WS_REF"])  # revalidation.md: 날개하중 유지
    keys = [
        ("FAN_D", "팬 지름", "m"), ("DUCT_ID", "덕트 내경", "m"), ("DUCT_OD", "덕트 외경 (립 포함)", "m"),
        ("DUCT_Z_TOP", "덕트 상면 z", "m"), ("DUCT_Z_EXIT", "덕트 출구 z", "m"), ("DUCT_H", "덕트 높이", "m"),
        ("X_CG_TARGET", "CG 목표 x", "m"), ("X_NOSE", "기수 x", "m"), ("X_TAIL_NOZZLE", "후미 노즐 x", "m"),
        ("BODY_W", "동체 최대 폭", "m"), ("BODY_H", "동체 높이", "m"), ("BAY_Y", "화물칸 y", "m"),
        ("BAY_Z", "화물칸 z", "m"), ("Z_BATT", "배터리 z", "m"), ("S_WING", "날개 면적", "m2"),
        ("B_WING", "날개 스팬", "m"), ("C_WING", "평균 시위", "m"), ("Z_WING", "날개 면 z", "m"),
        ("Y_WING_ROOT", "날개 노출 시작 y", "m"), ("X_TAIL_AC", "꼬리날개 공력중심 x", "m"),
        ("Z_GROUND", "지면 z (착지)", "m"), ("GEAR_Y", "스키드 반폭", "m"),
    ]
    rows = [dict(key=k, label=lab, value=round(float(ns[k]), 4), unit=u) for k, lab, u in keys]
    rows.append(dict(key="X_WING_AC", label="날개 1/4 시위점 x", value=round(ns["wing_x_ac"](), 4), unit="m"))
    return rows


def kpis(mass_items, envelope, compare):
    """머리 지표. 숫자는 모두 원자료 행에서 뽑는다. 전력·항속은 4단계 설계점(트림) 값이다."""
    pw = {r["param"]: r["v1_8p"] for r in compare if r["group"] == "전원"}
    mtow = round(sum(r["m_kg"] for r in mass_items), 2)
    ok = [r["W"] for r in envelope if r["variant"].startswith("v1-8P") and r["case"] == "측풍 · 풍향 정렬"
          and r["verdict"] == "양호"]
    km = float(pw["항속 [분 / km]"].split("/")[1])
    return [
        dict(key="mtow", label="최대이륙중량", value=mtow, unit="kg", src="DR-GEO-002"),
        dict(key="hover", label="호버 전기 전력", value=float(pw["호버 [kW]"]), unit="kW", src="DR-DES-005"),
        dict(key="cruise", label="순항 전기 전력 (28 m/s)", value=float(pw["순항 [kW]"]), unit="kW", src="DR-DES-005"),
        dict(key="range", label="항속 (호버 120 s 후)", value=km, unit="km", src="DR-DES-005"),
        dict(key="xwind", label="호버 측풍 운용 한계", value=max(ok) if ok else 0, unit="m/s", src="DR-DAT-003"),
    ]


def build(reg, issues):
    ci = {c["id"]: c for c in reg["configuration_items"]}
    r2 = str(ci["DR-DAT-003"]["ref"])
    r1 = str(ci["EN-DAT-001"]["ref"])
    missions = csv_rows(read_text(r2, "results/design_v1/missions.csv"))
    envelope = csv_rows(read_text(r2, "results/design_v1/envelope.csv"))
    mass_items = csv_rows(read_text(str(ci["DR-GEO-002"]["ref"]), "design/out/mass_items.csv"))
    for i, r in enumerate(mass_items):
        r["n"] = i + 1
    req = {r["case"]: r for r in csv_rows(read_text(r1, "plastic_jet/results_ablation/thickness_required.csv"))}
    v0t = {r["case"]: r for r in csv_rows(read_text(r1, "plastic_jet/results_ablation/v0_thickness.csv"))}
    thick = []
    for k, lab in ABL_CASE.items():
        thick.append(dict(case=k, label=lab, L_v0_mm=round(req[k]["L_v0_mm"], 1), L_req_mm=round(req[k]["L_req_mm"], 1),
                          ratio=round(req[k]["L_req_mm"] / req[k]["L_v0_mm"], 2),
                          front_mm=round(req[k]["front_mm"], 1), Tback_v0_C=round(v0t[k]["Tback_120s_C"], 0)))
    sens = []
    for r in csv_rows(read_text(r1, "plastic_jet/results_ablation/sensitivity.csv")):
        sens.append(dict(variant=r["variant"], case=r["case"], label=ABL_CASE[r["case"]],
                         front_mm=round(r["front_120s_mm"], 2), Ts_max_K=round(r["Ts_max_K"], 0)))
    front = []
    for r in csv_rows(read_text(r1, "plastic_jet/results_ablation/char_front.csv")):
        front.append(dict(case=r["case"], label=ABL_CASE[r["case"]], t_s=r["t_s"],
                          solver_mm=round(r["front_mm"], 2), v0_mm=round(r["v0_mm"], 2)))
    compare = design_compare(reg)
    data = dict(
        ci=ci_rows(reg, issues),
        changes=change_rows(reg),
        baselines=baseline_rows(reg),
        tasks=[dict(id=t["id"], system=t["system"], title=t["title"], status=t["status"],
                    cr=t.get("cr") or "", result=t.get("result") or "") for t in reg["tasks"]],
        assumptions=[dict(id=a["id"], system=a["system"], item=a["item"], assumed=a["assumed"],
                          result=a["result"], verdict=a["verdict"], by=a.get("by") or "") for a in reg["assumptions"]],
        design_compare=compare,
        missions=missions,
        envelope=envelope,
        mass_items=mass_items,
        abl_thickness=thick,
        abl_sensitivity=sens,
        abl_front=front,
        kpi=kpis(mass_items, envelope, compare),
        geometry=geometry_rows(reg, sum(r["m_kg"] for r in mass_items)),
        issues=issues or [dict(level="ok", ci="", message="문제 없음")],
    )
    os.makedirs(OUT, exist_ok=True)
    for name, rows in data.items():
        with open(os.path.join(OUT, f"{name}.json"), "w", encoding="utf-8") as f:
            json.dump(rows, f, ensure_ascii=False, indent=1)
    with open(REG, "rb") as f:
        reg_sha = hashlib.sha256(f.read()).hexdigest()[:12]
    manifest = dict(generated_at=dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds"),
                    head=git("rev-parse", "--short", "HEAD").stdout.decode().strip(),
                    registry_sha256=reg_sha, rules=reg["project"]["rules"],
                    datasets=" · ".join(f"{k} {len(v)}" for k, v in data.items()),
                    errors=sum(i["level"] == "error" for i in issues),
                    warnings=sum(i["level"] == "warn" for i in issues))
    with open(os.path.join(OUT, "manifest.json"), "w", encoding="utf-8") as f:
        json.dump([manifest], f, ensure_ascii=False, indent=1)  # 한 행짜리 표: 대시보드가 행으로 읽는다
    return manifest


def main():
    with open(REG, encoding="utf-8") as f:
        reg = yaml.safe_load(f)
    issues = check(reg)
    for i in issues:
        print(f"[{i['level']}] {i['ci']}: {i['message']}")
    errors = sum(i["level"] == "error" for i in issues)
    print(f"CI {len(reg['configuration_items'])}개, CR {len(reg['change_requests'])}건, 오류 {errors}, "
          f"주의 {sum(i['level'] == 'warn' for i in issues)}")
    if "--check" in sys.argv:
        sys.exit(1 if errors else 0)
    m = build(reg, issues)
    print("생성:", m["datasets"])
    sys.exit(1 if errors else 0)


if __name__ == "__main__":
    main()

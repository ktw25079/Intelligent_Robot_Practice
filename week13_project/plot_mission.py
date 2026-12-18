"""Rebuild the two mission figures from the recorded phases and navigation settings."""
import json
import re

import numpy as np
import yaml
from PIL import Image
from matplotlib.patches import Patch

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager
import matplotlib.pyplot as plt

# Prefer a local Korean font. No system font files are bundled.
fonts = {f.name for f in font_manager.fontManager.ttflist}
plt.rcParams.update({"font.family": next((name for name in
    ("Pretendard", "Malgun Gothic", "Apple SD Gothic Neo", "Noto Sans CJK KR", "NanumGothic")
    if name in fonts), "sans-serif"), "axes.unicode_minus": False, "font.size": 12})
ROOT = Path(__file__).resolve().parent


def theme(dark):
    if dark:
        return "#111B29", "#F0F6FF", "#B5C8DF", "#304257", "#62B1FF", "#FFAB66", "#4CD8BC"
    return "#F7FAFE", "#102C46", "#425D76", "#D9E3EF", "#096BC6", "#BB500C", "#008273"


def save(fig, name, dark):
    suffix = "-dark" if dark else ""
    fig.savefig(ROOT / "screenshots" / f"{name}{suffix}.png", dpi=170)
    plt.close(fig)


def runs():
    data = json.loads((ROOT / "results/mission_timing.json").read_text(encoding="utf-8"))
    for run in data["runs"]:
        log = (ROOT / "results" / run["log"]).read_text(encoding="utf-8")
        phases = {phase: float(t) for t, phase in
                  re.findall(r"\[([\d.]+)\] .*?phase=(\w+)", log)}
        match = re.search(r"\[([\d.]+)\] .*?Place \+ 2 s: ROS=([\d.]+)s", log)
        end, total = map(float, match.groups())
        if total != run["place_plus_2s_from_navigation_start_s"] or "DONE" not in phases:
            raise ValueError(run["log"])
        # The clock starts before NAV_A and includes start localization if enabled.
        times = [end-total, phases["OBSERVE_A"], phases["NAV_C"],
                 phases["OBSERVE_C"], phases["RELEASED"], end]
        if min(np.diff(times)) < 0 or abs(times[-1]-times[-2]-2) > .1:
            raise ValueError(run["log"])
        yield run["run"][5:].replace("-","."), total, np.diff(times)


def timing(dark):
    rows = list(runs())
    bg, ink, sub, grid, blue, orange, teal = theme(dark)
    colors = ["#9DAFCC", blue, teal, orange, ink]
    fig = plt.figure(figsize=(12, 5.4), facecolor=bg)
    fig.text(.037, .898, "TurtleBot3 실물 운반 시간", color=ink, fontsize=19, weight="bold")
    fig.text(.965, .90, "완주 기록 6건    /    단위  s", color=sub, ha="right")
    ax = fig.add_axes([.16,.116,.805,.615], facecolor=bg)
    ax.set_axisbelow(True)
    ax.grid(axis="x", color=grid)
    ax.spines[:].set_visible(False)
    ax.tick_params(length=0, pad=8, colors=sub)
    ax.set_xlim(0,175)
    ax.set_xticks(range(0,161,20))
    ax.set_ylim(len(rows)-.45,-.55)
    ax.set_yticks(range(len(rows)), [r[0] for r in rows])
    ax.axvline(170, color=sub, ls="--", lw=1.5)
    ax.axhline(2.5, color=grid, lw=1)
    ax.text(170,-.69,"제한 170 s", ha="right", color=sub, fontsize=12)
    for j, (_,total,parts) in enumerate(rows):
        left = 0
        for stage, (color, value) in enumerate(zip(colors, parts)):
            ax.barh(j, value, .56, left=left, color=color)
            if stage == 2:  # NAV_C to OBSERVE_C, including any recovery
                ax.text(left + value / 2, j, f"{value:.1f}", ha="center", va="center",
                        fontsize=11, weight="bold", color=bg)
            left += value
        ax.text(left+2,j,f"{total:.2f}",va="center",weight="bold",color=ink,fontsize=13)
    labels = ["A 이동","A 파지","C 이동","C 놓기","개방 후 대기"]
    fig.legend([Patch(color=c) for c in colors], labels, ncol=5, frameon=False,
               loc="center left", bbox_to_anchor=(.027,.80), labelcolor=sub,
               columnspacing=1.3, handlelength=1.1, handletextpad=.5)
    save(fig,"mission-time",dark)


def route(dark):
    bg, ink, sub, grid, blue, orange, teal = theme(dark)
    folder = ROOT / "ire_final_project/maps/field_125840"
    meta = yaml.safe_load((folder / "map.yaml").read_text(encoding="utf-8"))
    cfg = yaml.safe_load((ROOT / "docs/project-prep/field_team_125840_candidate.yaml").read_text(encoding="utf-8"))
    field = np.asarray(Image.open(folder / meta["image"]))
    x,y,angle = meta["origin"]
    if angle != 0:
        raise ValueError("Expected an axis-aligned map")
    h,w = np.array(field.shape) * meta["resolution"]
    pixel = np.where(field < 100, 2, np.where(field > 220, 1, 0))
    fig = plt.figure(figsize=(11.8,4.6),facecolor=bg)
    ax = fig.add_axes([.015,.05,.526,.90])
    ax.imshow(pixel, extent=[x,x+w,y,y+h], interpolation="nearest",
              cmap=matplotlib.colors.ListedColormap([bg,grid,sub]), vmin=0, vmax=2)
    ax.axis("off")
    start = cfg["start_xy"]
    a,c = (cfg["rooms"][room][:2] for room in "AC")
    via = cfg["nav_via"]["A-C"]
    for path, color in [([start,a],blue), ([a,*via,c],teal)]:
        ax.plot(*zip(*path),color=color,lw=3,ls="--")
        for p,q in zip(path,path[1:]):
            mid = np.add(p,q)*.5
            ax.annotate("",xy=mid+.08*np.subtract(q,p),xytext=mid-.08*np.subtract(q,p),
                        arrowprops=dict(arrowstyle="-|>",color=color, mutation_scale=18,lw=2))
    ax.scatter(*zip(*via),s=65,color=teal,edgecolor=bg,zorder=3)
    for label, pos, color in [("S",start,blue), ("A",a,blue), ("C",c,teal)]:
        ax.text(*pos,label,color=bg,weight="bold",fontsize=14,ha="center",va="center",
                bbox=dict(boxstyle="circle,pad=.34",fc=color,ec=bg,lw=1.5))
    ax.set_xlim(-.68,3.43)
    ax.set_ylim(-2.24,1.05)
    ax.plot([-.45,.05],[-2.04]*2,color=ink,lw=2)
    ax.text(-.2,-1.96,"0.5 m",color=ink,ha="center",fontsize=10)
    fig.text(.562,.818,"운반 경로와 제어 순서",fontsize=18,weight="bold",color=ink)
    for i,(name,title,detail) in enumerate([
        ("S","명령 해석과 출발","LLM으로 두 명령을 해석하고 위치 보정"),
        ("A","물체 파지","ArUco와 LiDAR로 정렬한 뒤 MoveIt으로 파지"),
        ("C","이송과 놓기","경유점 두 곳을 거쳐 이동 후 그리퍼 개방")]):
        yy = .637 - .213*i
        fig.text(.565,yy,name,color=teal if i==2 else blue,weight="bold",fontsize=16)
        fig.text(.61,yy,title,color=ink,weight="bold",fontsize=14)
        fig.text(.61,yy-.078,detail,color=sub,fontsize=11.5)
    fig.text(.565,.054,"점선은 지도 위의 설정 지점을 이은 안내선입니다.",color=sub,fontsize=10.5)
    save(fig,"mission-route",dark)


if __name__ == "__main__":
    for mode in (False, True):
        timing(mode)
        route(mode)

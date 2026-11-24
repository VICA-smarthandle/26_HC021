"""11-24 도크 아래 접점 구조물을 단 뒤 나오기 — 그림 14(회전 끝 뒤 초음파 85 vs 95 cm · 도크가 딸려 온 회차)."""
import math, datetime, numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
for f in ('NanumSquare', 'Noto Sans CJK KR'):
    if any(f in x.name for x in font_manager.fontManager.ttflist):
        plt.rcParams['font.family'] = f; break
plt.rcParams['axes.unicode_minus'] = False
INK, MUTED, GRID, ACC, ACC2, WARN, GOLD = '#1f2a2e', '#5f6f73', '#d9e1e2', '#1d7a5f', '#2f6db0', '#c2563d', '#b98a12'
D = '/home/ji_w/vica_data/docking_plan/field_2026-11-24'
def style(ax):
    for s in ('top', 'right'): ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'): ax.spines[s].set_color(MUTED)
    ax.tick_params(colors=MUTED, labelsize=8.5); ax.grid(True, color=GRID, lw=0.6); ax.set_axisbelow(True)
def hm(s): return datetime.datetime.fromtimestamp(s).strftime('%H:%M')

def turn_windows(st):
    """나오기마다 (TURN 시작, 일 끝, 결과)"""
    out, t_turn, in_job = [], None, False
    for s, state, job, phase, hold, res, reason in st:
        if job == 'undock': in_job = True
        if in_job and phase == 'TURN' and t_turn is None: t_turn = s
        if in_job and job != 'undock':
            if t_turn: out.append((t_turn, s, res))
            t_turn, in_job = None, False
    return out

def rear_vs_angle(rows, t0, t1):
    wo = np.array(rows['/wheel/odom'], dtype=float); rr = np.array(rows['/ultrasonic/dock_rear_right'], dtype=float)
    y0 = wo[np.searchsorted(wo[:, 0], t0)][3]
    a, d = [], []
    for s, r in rr[(rr[:, 0] >= t0) & (rr[:, 0] <= t1)]:
        w = wo[min(np.searchsorted(wo[:, 0], s), len(wo) - 1)]
        ang = math.degrees(math.atan2(math.sin(w[3] - y0), math.cos(w[3] - y0)))
        if ang < -5: ang += 360
        a.append(ang); d.append(min(r, 0.80))
    return np.array(a), np.array(d)

r85 = np.load(f'{D}/redock_rows.npy', allow_pickle=True).item()
r95 = np.load(f'{D}/undock95_rows.npy', allow_pickle=True).item()
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.2, 3.9), gridspec_kw={'width_ratios': [1.05, 1]})
# (가) 회전 중 뒤 오른쪽 초음파
for tag, rows, col in (('85 cm', r85, WARN), ('95 cm', r95, ACC)):
    first = True
    for t0, t1, res in turn_windows(rows['/vica/dock/state']):
        a, d = rear_vs_angle(rows, t0, t1)
        if len(a) < 5 or a.max() < 100: continue      # 회전을 거의 안 한 회차(이어서 하기·도크 바로 앞) 제외
        ax1.plot(a, d, '-', color=col, lw=1.4, alpha=.9, label=(f'후진 {tag}' if first else None)); first = False
        ax1.plot(a[-1], d[-1], 'o', color=col, ms=4)
ax1.axhline(0.25, color=INK, lw=1, ls='--'); ax1.text(2, 0.225, '회전 멈춤 0.25 m', fontsize=8, color=INK, va='top')
ax1.axhline(0.30, color=MUTED, lw=.8, ls=':'); ax1.text(2, 0.315, '다시 출발 0.30 m', fontsize=8, color=MUTED)
ax1.set_xlim(0, 185); ax1.set_ylim(0.1, 0.85); ax1.set_xlabel('회전각 (°)', fontsize=9, color=MUTED); ax1.set_ylabel('뒤 오른쪽 초음파 (m)', fontsize=9, color=MUTED)
ax1.set_title('가. 나오기 회전 중 뒤 오른쪽 초음파(0.80 = 빈 곳)', fontsize=10.5, color=INK, loc='left'); ax1.legend(fontsize=8.5, frameon=False, loc=(0.02, 0.42)); style(ax1)
# (나) 도크가 딸려 온 회차(19:54)
sc = np.array(r85['/scan'], dtype=float); wo = np.array(r85['/wheel/odom'], dtype=float)
st = r85['/vica/dock/state']
tb = next(s for s, state, job, ph, *_ in st if ph == 'BACK' and s > 1795517649)
te = next(s for s, state, job, ph, *_ in st if ph == 'SETTLE_BACK' and s > tb)
m = (sc[:, 0] >= tb - .2) & (sc[:, 0] <= te + 1.2); v = sc[m]
w0 = wo[np.searchsorted(wo[:, 0], tb)]
wm = wo[(wo[:, 0] >= tb - .2) & (wo[:, 0] <= te + 1.2)]
ax2.plot(wm[:, 0] - tb, np.hypot(wm[:, 1] - w0[1], wm[:, 2] - w0[2]) * 100, color=ACC2, lw=1.6, label='바퀴로 잰 후진 거리')
v0 = np.nanmedian(v[v[:, 0] < tb + .3][:, 1])
ok = ~np.isnan(v[:, 1]) & (v[:, 1] < 120)
ax2.plot(v[ok, 0] - tb, v[ok, 1] - v0, '.', color=GOLD, ms=3.5, label='라이다로 잰 V자 거리 변화')
sp = v[~np.isnan(v[:, 1]) & (v[:, 1] >= 120)]
for s, d, y, th in sp:
    ax2.annotate(f'검출 한 장 {d:.0f} cm\n(좌우 {y:+.0f} cm · {th:+.0f}°)\n→ 후진 끝으로 판정', xy=(s - tb, 60), xytext=(s - tb - 2.6, 48), fontsize=8, color=WARN,
                 arrowprops=dict(arrowstyle='->', color=WARN, lw=1))
    ax2.plot([s - tb], [60], 'x', color=WARN, ms=8, mew=2)
ax2.text(0.6, 22, '바퀴는 도는데 V자 거리가 그대로\n= 도크가 딸려 옴', fontsize=8, color=MUTED)
ax2.set_xlabel('후진 시작부터 (s)', fontsize=9, color=MUTED); ax2.set_ylabel('cm', fontsize=9, color=MUTED); ax2.set_ylim(-2, 70)
ax2.set_title(f'나. 도크가 딸려 온 나오기({hm(tb)}, 후진 85 cm 설정)', fontsize=10.5, color=INK, loc='left'); ax2.legend(fontsize=8.5, frameon=False, loc='upper left'); style(ax2)
fig.tight_layout()
out = '/home/ji_w/vica_data/docking_plan/report/fig14_undock_1124.png'
fig.savefig(out, dpi=300); print(out)

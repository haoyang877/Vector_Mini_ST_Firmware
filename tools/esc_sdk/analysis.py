"""5D 通用电机驱动平台齿槽验收、片上示波器频谱与 Bode/Notch 自动辨识算法库。"""

from __future__ import annotations

import cmath
import json
import math
import time
from pathlib import Path
from typing import Any, Callable

from .client import Platform5dClient
from .protocol import SCOPE_CAPACITY


def dft_single_tone_amplitude(times_s: list[float], values: list[float], freq_hz: float) -> float:
    """使用非均匀时间戳去均值 DFT 精确估计目标频率单边幅值（零栅栏泄漏误差）。"""
    n = len(values)
    if n < 8 or freq_hz <= 0.0:
        return 0.0
    mean_v = sum(values) / n
    two_pi_f = 2.0 * math.pi * freq_hz
    re_sum = 0.0
    im_sum = 0.0
    for t, v in zip(times_s, values, strict=True):
        dv = v - mean_v
        ang = two_pi_f * t
        re_sum += dv * math.cos(ang)
        im_sum -= dv * math.sin(ang)
    return (2.0 / n) * math.hypot(re_sum, im_sum)


def compute_rms_ac(values: list[float]) -> float:
    """计算去均值交流有效值 (RMS)。"""
    n = len(values)
    if n < 2:
        return 0.0
    mean_v = sum(values) / n
    return math.sqrt(sum((v - mean_v) ** 2 for v in values) / n)


def evaluate_cogging_run(
    off_samples: tuple[list[float], list[float]],
    on_samples: tuple[list[float], list[float]],
    *,
    gear_ratio: float,
    cogging_order: int = 24,
    min_tone_db: float = 12.0,
    min_rms_reduction_pct: float = 30.0,
) -> dict[str, Any]:
    """根据 OFF/ON 两组恒速采样序列量化评估齿槽补偿效果并判定 PASS/FAIL。"""
    t_off, v_off = off_samples
    t_on, v_on = on_samples
    if len(v_off) < 16 or len(v_on) < 16:
        raise ValueError("采样点数不足，至少需要 16 个有效稳态速度样本")

    mean_off = sum(v_off) / len(v_off)
    mean_on = sum(v_on) / len(v_on)
    rms_off = compute_rms_ac(v_off)
    rms_on = compute_rms_ac(v_on)

    # 齿槽主频 f_cog = cogging_order * gear_ratio * |omega_out| / (2*pi)
    target_freq_hz = cogging_order * gear_ratio * abs(mean_off) / (2.0 * math.pi)
    amp_off = dft_single_tone_amplitude(t_off, v_off, target_freq_hz)
    amp_on = dft_single_tone_amplitude(t_on, v_on, target_freq_hz)

    tone_reduction_pct = (1.0 - amp_on / amp_off) * 100.0 if amp_off > 1e-9 else 0.0
    tone_suppression_db = 20.0 * math.log10(amp_off / max(amp_on, 1e-9)) if amp_off > 1e-9 else 0.0
    rms_reduction_pct = (1.0 - rms_on / rms_off) * 100.0 if rms_off > 1e-9 else 0.0

    passed = tone_suppression_db >= min_tone_db and rms_reduction_pct >= min_rms_reduction_pct
    return {
        "cogging_order": cogging_order,
        "gear_ratio": round(gear_ratio, 4),
        "target_freq_hz": round(target_freq_hz, 3),
        "off": {
            "samples": len(v_off),
            "vel_mean_rad_s": round(mean_off, 5),
            "vel_rms_rad_s": round(rms_off, 5),
            "tone_amp_rad_s": round(amp_off, 6),
        },
        "on": {
            "samples": len(v_on),
            "vel_mean_rad_s": round(mean_on, 5),
            "vel_rms_rad_s": round(rms_on, 5),
            "tone_amp_rad_s": round(amp_on, 6),
        },
        "tone_reduction_pct": round(tone_reduction_pct, 2),
        "tone_suppression_db": round(tone_suppression_db, 2),
        "rms_reduction_pct": round(rms_reduction_pct, 2),
        "thresholds": {
            "min_tone_db": min_tone_db,
            "min_rms_reduction_pct": min_rms_reduction_pct,
        },
        "passed": passed,
    }


def sample_constant_speed(
    client: Platform5dClient,
    speed_rad_s: float,
    *,
    settle_s: float = 0.8,
    measure_s: float = 2.0,
    sample_interval_s: float = 0.005,
    clock: Callable[[], float] = time.monotonic,
) -> tuple[list[float], list[float]]:
    """闭环恒速采样一段稳态输出速度；异常时确保立即关波。"""
    times_s: list[float] = []
    vels: list[float] = []
    t0 = clock()
    try:
        while True:
            elapsed = clock() - t0
            if elapsed >= settle_s + measure_s:
                break
            snap = client.send_control(2, speed_rad_s)
            if snap.fault_bits != 0 or snap.state == 8:
                raise RuntimeError(f"恒速采样期间触发故障: 0x{snap.fault_bits:08X}")
            sample_t = clock() - t0
            if sample_t >= settle_s and snap.joint_vel_rad_s is not None:
                times_s.append(sample_t - settle_s)
                vels.append(snap.joint_vel_rad_s)
            if sample_interval_s > 0.0:
                time.sleep(sample_interval_s)
    finally:
        try:
            client.stop()
        except Exception:
            pass
    return times_s, vels


def run_cogging_verification(
    client: Platform5dClient,
    *,
    speed_rad_s: float = 0.25,
    settle_s: float = 0.8,
    measure_s: float = 2.0,
    sample_interval_s: float = 0.005,
    cogging_order: int = 24,
    min_tone_db: float = 12.0,
    min_rms_reduction_pct: float = 30.0,
    clock: Callable[[], float] = time.monotonic,
) -> dict[str, Any]:
    """执行 OFF vs ON 齿槽补偿实机对比验收，并在结束或异常后恢复原补偿增益与关波。"""
    _, orig_gain = client.read_param("cogging_comp_gain")
    _, gear_ratio = client.read_param("load_trans_ratio")
    try:
        client.write_param("cogging_comp_gain", 0.0)
        off_data = sample_constant_speed(
            client,
            speed_rad_s,
            settle_s=settle_s,
            measure_s=measure_s,
            sample_interval_s=sample_interval_s,
            clock=clock,
        )
        if sample_interval_s > 0.0:
            time.sleep(0.15)
        client.write_param("cogging_comp_gain", 1.0)
        on_data = sample_constant_speed(
            client,
            speed_rad_s,
            settle_s=settle_s,
            measure_s=measure_s,
            sample_interval_s=sample_interval_s,
            clock=clock,
        )
    finally:
        try:
            client.stop()
        except Exception:
            pass
        try:
            client.write_param("cogging_comp_gain", orig_gain)
        except Exception:
            pass

    return evaluate_cogging_run(
        off_data,
        on_data,
        gear_ratio=float(gear_ratio),
        cogging_order=cogging_order,
        min_tone_db=min_tone_db,
        min_rms_reduction_pct=min_rms_reduction_pct,
    )


# ─────────────────────────── 片上示波器频谱与独立 HTML 导出 ───────────────────────────


def compute_scope_spectrum(
    samples: list[dict[str, Any]],
    sample_rate_hz: int,
    *,
    field: str = "iq_meas_a",
) -> dict[str, Any]:
    """对片上示波器等间隔采样序列做 Hann 加窗单边 DFT 频谱分析。"""
    n = len(samples)
    if n < 8 or sample_rate_hz <= 0:
        return {"field": field, "bins": [], "peak_freq_hz": 0.0, "peak_amp": 0.0}
    vals = [float(s.get(field, 0.0)) for s in samples]
    mean_v = sum(vals) / n
    win = [0.5 * (1.0 - math.cos(2.0 * math.pi * i / (n - 1))) for i in range(n)]
    win_sum = sum(win) or 1.0
    windowed = [(v - mean_v) * w for v, w in zip(vals, win, strict=True)]

    half = n // 2
    df = float(sample_rate_hz) / n
    bins: list[dict[str, float]] = []
    peak_freq = 0.0
    peak_amp = 0.0
    for k in range(1, half + 1):
        re_s = 0.0
        im_s = 0.0
        step = 2.0 * math.pi * k / n
        for idx, x in enumerate(windowed):
            ang = step * idx
            re_s += x * math.cos(ang)
            im_s -= x * math.sin(ang)
        amp = (2.0 / win_sum) * math.hypot(re_s, im_s)
        freq = k * df
        bins.append({"freq_hz": round(freq, 2), "amp": round(amp, 5)})
        if amp > peak_amp:
            peak_amp = amp
            peak_freq = freq
    return {
        "field": field,
        "df_hz": round(df, 2),
        "peak_freq_hz": round(peak_freq, 2),
        "peak_amp": round(peak_amp, 5),
        "bins": bins,
    }


def render_scope_html(
    scope_data: dict[str, Any],
    out_html: Path,
    *,
    title: str = "5D On-Chip High-Speed Scope",
) -> None:
    """将 Type 130 片上录波导出为纯离线自包含交互式 HTML 波形与频谱浏览器。"""
    samples = scope_data.get("samples", [])
    rate_hz = int(scope_data.get("sample_rate_hz", 20000))
    spectrum = scope_data.get("spectrum") or compute_scope_spectrum(samples, rate_hz)
    payload_json = json.dumps(
        {
            "title": title,
            "sample_rate_hz": rate_hz,
            "status": scope_data.get("status", {}),
            "samples": samples,
            "spectrum": spectrum,
        },
        ensure_ascii=False,
    )
    html_doc = f"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>{title}</title>
<style>
body{{margin:0;background:#0f172a;color:#e2e8f0;font-family:system-ui,-apple-system,sans-serif;padding:20px}}
.wrap{{max-width:1180px;margin:0 auto}}
.card{{background:#1e293b;border:1px solid #334155;border-radius:12px;padding:16px;margin-bottom:16px}}
h1{{margin:0 0 8px;font-size:20px}} h2{{margin:0 0 10px;font-size:15px;color:#93c5fd}}
.meta{{display:flex;gap:16px;flex-wrap:wrap;font-size:13px;color:#cbd5e1}}
.badge{{background:#0f172a;border:1px solid #475569;border-radius:8px;padding:4px 10px}}
svg{{width:100%;height:260px;background:#0b1220;border-radius:8px;display:block}}
.leg{{display:flex;gap:14px;font-size:12px;margin-bottom:8px;flex-wrap:wrap}}
.dot{{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:4px}}
</style></head><body><div class="wrap">
<div class="card"><h1>{title}</h1><div class="meta" id="meta"></div></div>
<div class="card"><h2>dq 电流与齿槽前馈 (A)</h2><div class="leg" id="leg1"></div><svg id="svg1" viewBox="0 0 1000 260"></svg></div>
<div class="card"><h2>输出转速 (rad/s) / 力矩与 DOB 扰动 (N·m)</h2><div class="leg" id="leg2"></div><svg id="svg2" viewBox="0 0 1000 260"></svg></div>
<div class="card"><h2>iq_meas 单边幅值频谱 (Hann DFT)</h2><svg id="svg3" viewBox="0 0 1000 240"></svg></div>
</div><script>
const D = {payload_json};
const S = D.samples || [];
const st = D.status || {{}};
document.getElementById("meta").innerHTML = [
  `采样率: ${{D.sample_rate_hz}} Hz`,
  `点数: ${{S.length}} / ${{st.capacity || 384}}`,
  `降采样: decim=${{st.decim || 1}}`,
  `窗口时长: ${{S.length ? S[S.length-1].t_ms.toFixed(2) : 0}} ms`,
  `频谱峰值: ${{D.spectrum.peak_freq_hz || 0}} Hz (${{D.spectrum.peak_amp || 0}} A)`
].map(x => `<span class="badge">${{x}}</span>`).join("");
function plotSeries(svgId, legId, series, xKey, xUnit) {{
  const svg = document.getElementById(svgId);
  if (!S.length) return;
  const W=1000, H=260, P={{l:58,r:18,t:14,b:30}};
  let xmin=S[0][xKey], xmax=S[S.length-1][xKey]; if (xmax<=xmin) xmax=xmin+1;
  let ymin=1e9, ymax=-1e9;
  for (const s of series) for (const r of S) {{ const v=r[s.k]; if (v<ymin) ymin=v; if (v>ymax) ymax=v; }}
  if (Math.abs(ymax-ymin)<1e-4) {{ ymin-=0.5; ymax+=0.5; }}
  const pad=(ymax-ymin)*0.1; ymin-=pad; ymax+=pad;
  const tx=x=>P.l+(x-xmin)/(xmax-xmin)*(W-P.l-P.r);
  const ty=y=>H-P.b-(y-ymin)/(ymax-ymin)*(H-P.t-P.b);
  let out = "";
  for (let i=0;i<=4;i++) {{
    const yv = ymin+(ymax-ymin)*i/4, yp = ty(yv);
    out += `<line x1="${{P.l}}" y1="${{yp}}" x2="${{W-P.r}}" y2="${{yp}}" stroke="#1e293b"/>`;
    out += `<text x="6" y="${{yp+4}}" fill="#94a3b8" font-size="11">${{yv.toFixed(2)}}</text>`;
  }}
  if (ymin<0 && ymax>0) out += `<line x1="${{P.l}}" y1="${{ty(0)}}" x2="${{W-P.r}}" y2="${{ty(0)}}" stroke="#475569" stroke-dasharray="4 4"/>`;
  for (const s of series) {{
    const pts = S.map(r=>`${{tx(r[xKey]).toFixed(1)}},${{ty(r[s.k]).toFixed(1)}}`).join(" ");
    out += `<polyline fill="none" stroke="${{s.c}}" stroke-width="2" points="${{pts}}"/>`;
  }}
  out += `<text x="${{W-70}}" y="${{H-8}}" fill="#94a3b8" font-size="11">${{xUnit}}</text>`;
  svg.innerHTML = out;
  if (legId) document.getElementById(legId).innerHTML = series.map(s=>`<span><i class="dot" style="background:${{s.c}}"></i>${{s.n}}</span>`).join("");
}}
plotSeries("svg1","leg1",[
  {{k:"iq_ref_a",n:"iq_ref (A)",c:"#38bdf8"}},
  {{k:"iq_meas_a",n:"iq_meas (A)",c:"#34d399"}},
  {{k:"id_meas_a",n:"id_meas (A)",c:"#f472b6"}},
  {{k:"iq_cog_a",n:"iq_cog (A)",c:"#fbbf24"}}
],"t_ms","ms");
plotSeries("svg2","leg2",[
  {{k:"vel_rad_s",n:"vel (rad/s)",c:"#60a5fa"}},
  {{k:"trq_nm",n:"trq_est (N·m)",c:"#a78bfa"}},
  {{k:"dist_nm",n:"dob_dist (N·m)",c:"#fb7185"}}
],"t_ms","ms");
(function plotSpec(){{
  const bins = (D.spectrum && D.spectrum.bins) || [];
  const svg = document.getElementById("svg3");
  if (!bins.length) return;
  const W=1000, H=240, P={{l:58,r:18,t:16,b:30}};
  const fmax = bins[bins.length-1].freq_hz || 1;
  const amax = Math.max(1e-4, ...bins.map(b=>b.amp))*1.15;
  const tx=f=>P.l+f/fmax*(W-P.l-P.r);
  const ty=a=>H-P.b-a/amax*(H-P.t-P.b);
  let out = "";
  for (let i=0;i<=4;i++) {{
    const av = amax*i/4, yp = ty(av);
    out += `<line x1="${{P.l}}" y1="${{yp}}" x2="${{W-P.r}}" y2="${{yp}}" stroke="#1e293b"/>`;
    out += `<text x="6" y="${{yp+4}}" fill="#94a3b8" font-size="11">${{av.toFixed(3)}}</text>`;
  }}
  const pts = bins.map(b=>`${{tx(b.freq_hz).toFixed(1)}},${{ty(b.amp).toFixed(1)}}`).join(" ");
  out += `<polyline fill="none" stroke="#38bdf8" stroke-width="2" points="${{pts}}"/>`;
  out += `<text x="${{W-90}}" y="${{H-8}}" fill="#94a3b8" font-size="11">0..${{fmax.toFixed(0)}} Hz</text>`;
  svg.innerHTML = out;
}})();
</script></body></html>
"""
    out_html.parent.mkdir(parents=True, exist_ok=True)
    out_html.write_text(html_doc, encoding="utf-8")


# ─────────────────────────── 基于 CMD 130 的 Bode 扫频与 Notch 自整定 ───────────────────────────


def compute_step_bode(
    captures: list[list[dict[str, Any]]],
    sample_rate_hz: int,
    *,
    freqs_hz: list[float] | None = None,
    in_field: str = "iq_ref_a",
    out_field: str = "iq_meas_a",
) -> dict[str, Any]:
    """由多组 20 kHz 片上阶跃录波做相干差分脉冲响应 DFT，直接求取宽带闭环 Bode 曲线。"""
    valid_caps = [c for c in captures if len(c) >= 16]
    if not valid_caps or sample_rate_hz <= 0:
        return {
            "points": [],
            "bandwidth_3db_hz": None,
            "peaking_db": 0.0,
            "peaking_freq_hz": 0.0,
            "phase_at_bw_deg": None,
        }
    n = min(len(c) for c in valid_caps)
    if freqs_hz is None:
        f_lo = max(50.0, float(sample_rate_hz) / float(n))
        f_hi = min(4500.0, 0.25 * float(sample_rate_hz))
        n_pts = 28
        freqs_hz = [round(f_lo * ((f_hi / f_lo) ** (i / (n_pts - 1))), 1) for i in range(n_pts)]

    # 对齐步进沿并求各次差分脉冲响应平均，降低 ADC 白噪声
    du_avg = [0.0] * n
    dy_avg = [0.0] * n
    for cap in valid_caps:
        u = [0.0] + [float(cap[i].get(in_field, 0.0)) for i in range(n)]
        y = [0.0] + [float(cap[i].get(out_field, 0.0)) for i in range(n)]
        for i in range(n):
            du_avg[i] += (u[i + 1] - u[i]) / len(valid_caps)
            dy_avg[i] += (y[i + 1] - y[i]) / len(valid_caps)

    points: list[dict[str, float]] = []
    prev_ph = 0.0
    for idx_f, freq in enumerate(freqs_hz):
        w = -2.0 * math.pi * freq / float(sample_rate_hz)
        u_c = sum(du_avg[k] * cmath.exp(1j * w * k) for k in range(n))
        y_c = sum(dy_avg[k] * cmath.exp(1j * w * k) for k in range(n))
        if abs(u_c) < 1e-6:
            continue
        h_c = y_c / u_c
        mag_db = 20.0 * math.log10(max(abs(h_c), 1e-6))
        ph_deg = math.degrees(cmath.phase(h_c))
        if idx_f > 0:
            while ph_deg - prev_ph > 180.0:
                ph_deg -= 360.0
            while ph_deg - prev_ph < -180.0:
                ph_deg += 360.0
        prev_ph = ph_deg
        points.append(
            {
                "freq_hz": round(float(freq), 2),
                "mag_db": round(mag_db, 2),
                "phase_deg": round(ph_deg, 1),
            }
        )

    bw_hz: float | None = None
    phase_at_bw: float | None = None
    for i in range(1, len(points)):
        m0 = points[i - 1]["mag_db"]
        m1 = points[i]["mag_db"]
        if m0 >= -3.0 and m1 <= -3.0 and (m0 - m1) > 1e-6:
            frac = (m0 - (-3.0)) / (m0 - m1)
            f0 = points[i - 1]["freq_hz"]
            f1 = points[i]["freq_hz"]
            bw_hz = round(f0 * ((f1 / f0) ** frac), 1)
            phase_at_bw = round(
                points[i - 1]["phase_deg"]
                + frac * (points[i]["phase_deg"] - points[i - 1]["phase_deg"]),
                1,
            )
            break

    peak_pt = max(points, key=lambda p: p["mag_db"], default={"mag_db": 0.0, "freq_hz": 0.0})
    return {
        "captures": len(valid_caps),
        "sample_rate_hz": sample_rate_hz,
        "points": points,
        "bandwidth_3db_hz": bw_hz,
        "phase_at_bw_deg": phase_at_bw,
        "peaking_db": round(max(0.0, float(peak_pt["mag_db"])), 2),
        "peaking_freq_hz": round(float(peak_pt["freq_hz"]), 1),
    }


def analyze_stepped_sine_point(
    samples: list[dict[str, Any]],
    sample_rate_hz: int,
    freq_hz: float,
    *,
    in_field: str = "iq_meas_a",
    out_field: str = "vel_rad_s",
) -> dict[str, float]:
    """对单频步进正弦片上录波截取整周期并做相干正交解调，求取幅频、相频与信噪比。"""
    n_raw = len(samples)
    if n_raw < 8 or sample_rate_hz <= 0 or freq_hz <= 0.0:
        return {
            "freq_hz": round(freq_hz, 2),
            "in_amp": 0.0,
            "out_amp": 0.0,
            "mag_linear": 0.0,
            "mag_db": -60.0,
            "phase_deg": 0.0,
            "snr_db": 0.0,
        }
    samples_per_cyc = float(sample_rate_hz) / freq_hz
    n_cyc = max(1, int(n_raw / samples_per_cyc))
    n = min(n_raw, max(8, int(round(n_cyc * samples_per_cyc))))

    u = [float(samples[i].get(in_field, 0.0)) for i in range(n)]
    y = [float(samples[i].get(out_field, 0.0)) for i in range(n)]
    u_mean = sum(u) / n
    y_mean = sum(y) / n
    u_ac = [v - u_mean for v in u]
    y_ac = [v - y_mean for v in y]

    w = -2.0 * math.pi * freq_hz / float(sample_rate_hz)
    u_c = (2.0 / n) * sum(u_ac[k] * cmath.exp(1j * w * k) for k in range(n))
    y_c = (2.0 / n) * sum(y_ac[k] * cmath.exp(1j * w * k) for k in range(n))
    in_amp = abs(u_c)
    out_amp = abs(y_c)
    h_c = y_c / u_c if in_amp > 1e-6 else 0j
    mag_lin = abs(h_c)
    mag_db = 20.0 * math.log10(max(mag_lin, 1e-6))
    ph_deg = math.degrees(cmath.phase(h_c))

    # 估计输出端在目标频点的单频信噪比
    sig_pow = 0.5 * (out_amp * out_amp)
    tot_pow = sum(v * v for v in y_ac) / n
    noise_pow = max(tot_pow - sig_pow, 1e-9)
    snr_db = 10.0 * math.log10(max(sig_pow / noise_pow, 1e-6))
    return {
        "freq_hz": round(freq_hz, 2),
        "in_amp": round(in_amp, 5),
        "out_amp": round(out_amp, 5),
        "mag_linear": round(mag_lin, 5),
        "mag_db": round(mag_db, 2),
        "phase_deg": round(ph_deg, 1),
        "snr_db": round(snr_db, 1),
    }


def recommend_notch_from_bode(
    points: list[dict[str, Any]],
    *,
    min_freq_hz: float = 15.0,
    prominence_db: float = 4.0,
    max_notches: int = 2,
) -> list[dict[str, Any]]:
    """基于机械/闭环 Bode 幅频曲线自动检测谐振峰并推荐 Biquad Notch (freq_hz, Q)。"""
    if len(points) < 3:
        return []
    ordered = sorted(points, key=lambda p: float(p["freq_hz"]))
    candidates: list[dict[str, float]] = []
    for i in range(1, len(ordered) - 1):
        f_c = float(ordered[i]["freq_hz"])
        if f_c < min_freq_hz:
            continue
        m_l = float(ordered[i - 1]["mag_db"])
        m_c = float(ordered[i]["mag_db"])
        m_r = float(ordered[i + 1]["mag_db"])
        if m_c > m_l and m_c >= m_r:
            # 用左右两侧各 1..2 点的对数频线性基线估算突出度
            idx_lo = max(0, i - 2)
            idx_hi = min(len(ordered) - 1, i + 2)
            f_lo = math.log10(max(float(ordered[idx_lo]["freq_hz"]), 1e-3))
            f_hi = math.log10(max(float(ordered[idx_hi]["freq_hz"]), 1e-3))
            t = (math.log10(f_c) - f_lo) / max(f_hi - f_lo, 1e-6)
            base_db = float(ordered[idx_lo]["mag_db"]) + t * (
                float(ordered[idx_hi]["mag_db"]) - float(ordered[idx_lo]["mag_db"])
            )
            prom = m_c - base_db
            if prom >= prominence_db:
                f_span = max(
                    float(ordered[i + 1]["freq_hz"]) - float(ordered[i - 1]["freq_hz"]),
                    f_c / 10.0,
                )
                q_est = max(1.5, min(12.0, f_c / (0.65 * f_span)))
                candidates.append(
                    {
                        "freq_hz": round(f_c, 2),
                        "q": round(q_est, 2),
                        "prominence_db": round(prom, 2),
                        "peak_db": round(m_c, 2),
                    }
                )
    candidates.sort(key=lambda c: c["prominence_db"], reverse=True)
    out: list[dict[str, Any]] = []
    for slot, item in enumerate(candidates[:max_notches]):
        out.append({"slot": int(slot), **item})
    return out


def render_bode_html(
    bode_report: dict[str, Any],
    out_html: Path,
    *,
    title: str = "5D Servo Bode & Auto-Notch Report",
) -> None:
    """将电流环/机械频响 Bode 扫频结果导出为自包含交互式 HTML Bode 报告。"""
    payload_json = json.dumps(bode_report, ensure_ascii=False)
    html_doc = f"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>{title}</title>
<style>
body{{margin:0;background:#0b1120;color:#e2e8f0;font-family:system-ui,-apple-system,sans-serif;padding:22px}}
.wrap{{max-width:1180px;margin:0 auto}}
.card{{background:#111c33;border:1px solid #243452;border-radius:14px;padding:16px 18px;margin-bottom:16px}}
h1{{margin:0 0 8px;font-size:21px}} h2{{margin:0 0 10px;font-size:15px;color:#93c5fd}}
.meta{{display:flex;gap:12px;flex-wrap:wrap;font-size:13px;color:#cbd5e1}}
.badge{{background:#0f172a;border:1px solid #334155;border-radius:8px;padding:4px 10px}}
svg{{width:100%;height:260px;background:#091020;border-radius:10px;display:block}}
table{{width:100%;border-collapse:collapse;font-size:13px}}
th,td{{padding:7px 10px;border-bottom:1px solid #1e2d48;text-align:left}}
th{{color:#93c5fd}}
</style></head><body><div class="wrap">
<div class="card"><h1>{title}</h1><div class="meta" id="meta"></div></div>
<div class="card"><h2>幅频特性 Magnitude (dB vs log10 Hz)</h2><svg id="svgMag" viewBox="0 0 1000 260"></svg></div>
<div class="card"><h2>相频特性 Phase (deg vs log10 Hz)</h2><svg id="svgPh" viewBox="0 0 1000 260"></svg></div>
<div class="card"><h2>自动 Notch 推荐与扫频明细</h2><div id="notches"></div><table id="tbl"></table></div>
</div><script>
const R = {payload_json};
const B = R.bode || R;
const P = B.points || [];
const N = B.recommended_notches || [];
const metaItems = [
  `回路: ${{R.loop || "current"}}`,
  `频点数: ${{P.length}}`,
  B.bandwidth_3db_hz ? `-3 dB 带宽: ${{B.bandwidth_3db_hz}} Hz` : null,
  B.phase_at_bw_deg !== null && B.phase_at_bw_deg !== undefined ? `带宽处相位: ${{B.phase_at_bw_deg}}°` : null,
  B.peaking_db !== undefined ? `谐振峰值: +${{B.peaking_db}} dB @ ${{B.peaking_freq_hz}} Hz` : null,
  `推荐 Notch: ${{N.length}} 个`
].filter(Boolean);
document.getElementById("meta").innerHTML = metaItems.map(x=>`<span class="badge">${{x}}</span>`).join("");
function plotBode(svgId, key, color, refY, refLabel) {{
  const svg = document.getElementById(svgId);
  if (!P.length) return;
  const W=1000, H=260, m={{l:60,r:20,t:16,b:32}};
  const fmin = Math.log10(Math.max(P[0].freq_hz, 0.1));
  const fmax = Math.log10(Math.max(P[P.length-1].freq_hz, P[0].freq_hz*1.2));
  let ymin = Math.min(...P.map(p=>p[key])), ymax = Math.max(...P.map(p=>p[key]));
  if (refY !== null) {{ ymin = Math.min(ymin, refY); ymax = Math.max(ymax, refY); }}
  const pad = Math.max((ymax-ymin)*0.15, 2.0); ymin -= pad; ymax += pad;
  const tx = f => m.l + (Math.log10(f)-fmin)/Math.max(fmax-fmin,1e-6)*(W-m.l-m.r);
  const ty = y => H-m.b - (y-ymin)/Math.max(ymax-ymin,1e-6)*(H-m.t-m.b);
  let out = "";
  for (let i=0;i<=4;i++) {{
    const yv = ymin+(ymax-ymin)*i/4, yp = ty(yv);
    out += `<line x1="${{m.l}}" y1="${{yp}}" x2="${{W-m.r}}" y2="${{yp}}" stroke="#1e293b"/>`;
    out += `<text x="6" y="${{yp+4}}" fill="#94a3b8" font-size="11">${{yv.toFixed(1)}}</text>`;
  }}
  if (refY !== null) {{
    const yr = ty(refY);
    out += `<line x1="${{m.l}}" y1="${{yr}}" x2="${{W-m.r}}" y2="${{yr}}" stroke="#fb7185" stroke-dasharray="5 4"/>`;
    out += `<text x="${{W-m.r-4}}" y="${{yr-5}}" fill="#fb7185" font-size="11" text-anchor="end">${{refLabel}}</text>`;
  }}
  for (const nt of N) {{
    const xn = tx(nt.freq_hz);
    out += `<line x1="${{xn}}" y1="${{m.t}}" x2="${{xn}}" y2="${{H-m.b}}" stroke="#fbbf24" stroke-dasharray="4 4"/>`;
    out += `<text x="${{xn+4}}" y="${{m.t+14}}" fill="#fbbf24" font-size="11">Notch ${{nt.freq_hz}} Hz (Q=${{nt.q}})</text>`;
  }}
  const pts = P.map(p=>`${{tx(p.freq_hz).toFixed(1)}},${{ty(p[key]).toFixed(1)}}`).join(" ");
  out += `<polyline fill="none" stroke="${{color}}" stroke-width="2.4" points="${{pts}}"/>`;
  for (const p of P) out += `<circle cx="${{tx(p.freq_hz).toFixed(1)}}" cy="${{ty(p[key]).toFixed(1)}}" r="3" fill="${{color}}"/>`;
  for (const fv of [1,2,5,10,20,50,100,200,500,1000,2000,3000,4000]) {{
    if (fv >= P[0].freq_hz*0.95 && fv <= P[P.length-1].freq_hz*1.05) {{
      const xf = tx(fv);
      out += `<text x="${{xf}}" y="${{H-10}}" fill="#94a3b8" font-size="11" text-anchor="middle">${{fv}}Hz</text>`;
    }}
  }}
  svg.innerHTML = out;
}}
plotBode("svgMag", "mag_db", "#38bdf8", -3.0, "-3 dB");
plotBode("svgPh", "phase_deg", "#34d399", -90.0, "-90°");
document.getElementById("notches").innerHTML = N.length
  ? N.map(n=>`<p>推荐槽位 ${{n.slot}}: <code>load_notch${{n.slot}}_freq_hz = ${{n.freq_hz}}</code>, <code>load_notch${{n.slot}}_q = ${{n.q}}</code> (突出 +${{n.prominence_db}} dB)</p>`).join("")
  : `<p style="color:#94a3b8">未检测到超过 +4 dB 的显著结构谐振峰（当前回路刚性良好）。</p>`;
document.getElementById("tbl").innerHTML = "<thead><tr><th>频率 (Hz)</th><th>幅值 (dB)</th><th>相位 (deg)</th></tr></thead><tbody>" +
  P.map(p=>`<tr><td>${{p.freq_hz}}</td><td>${{p.mag_db}}</td><td>${{p.phase_deg}}</td></tr>`).join("") + "</tbody>";
</script></body></html>
"""
    out_html.parent.mkdir(parents=True, exist_ok=True)
    out_html.write_text(html_doc, encoding="utf-8")


def run_bode_sweep(
    client: Platform5dClient,
    *,
    loop: str = "current",
    f_min_hz: float = 5.0,
    f_max_hz: float = 80.0,
    n_points: int = 10,
    repeats: int = 3,
    pulse_torque_nm: float | None = None,
    sine_amp: float | None = None,
    sine_bias: float = 0.0,
    clock: Callable[[], float] = time.monotonic,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> dict[str, Any]:
    """依托 Type 130 片上高速示波器执行电流环宽带阶跃 Bode 或机械/速度环步进正弦 Bode 扫频。"""
    _, pp_v = client.read_param("motor_pole_pairs")
    _, flux_v = client.read_param("motor_flux_wb")
    _, gear_v = client.read_param("load_trans_ratio")
    pp = int(pp_v)
    flux = float(flux_v)
    gear = float(gear_v)
    kt_out = max(1.5 * pp * flux * gear, 0.05)

    try:
        if loop == "current":
            # 阶跃瞬间临时屏蔽齿槽与库仑摩擦前馈，防止刚起步时 iq_ref 二次跳变干扰频响
            _, orig_cog = client.read_param("cogging_comp_gain")
            _, orig_fc = client.read_param("load_coulomb_friction")
            client.write_param("cogging_comp_gain", 0.0)
            client.write_param("load_coulomb_friction", 0.0)
            tau_step = (
                float(pulse_torque_nm) if pulse_torque_nm is not None else round(1.0 * kt_out, 3)
            )
            captures: list[list[dict[str, Any]]] = []
            rate_hz = 20000
            try:
                for _ in range(max(1, repeats)):
                    client.stop()
                    sleep_fn(0.08)
                    client.scope_arm(trigger="on-run", decim=1, count=SCOPE_CAPACITY)
                    t0 = clock()
                    while clock() - t0 < 0.025:
                        client.send_control(1, tau_step)
                        sleep_fn(0.002)
                    client.stop()
                    client.scope_wait_ready(timeout_s=2.0)
                    sc = client.scope_fetch()
                    rate_hz = int(sc["sample_rate_hz"])
                    captures.append(sc["samples"])
            finally:
                try:
                    client.write_param("cogging_comp_gain", float(orig_cog))
                    client.write_param("load_coulomb_friction", float(orig_fc))
                except Exception:
                    pass
            bode = compute_step_bode(captures, rate_hz)
            bode["recommended_notches"] = recommend_notch_from_bode(
                bode["points"], min_freq_hz=80.0, prominence_db=4.5
            )
            return {
                "loop": "current",
                "pulse_torque_nm": tau_step,
                "bode": bode,
                "passed": len(bode["points"]) >= 5,
            }

        # plant (vel / iq) 或 speed 步进正弦 + 片上 CMD 130 同步采集
        pts_count = max(4, min(24, n_points))
        freqs = [
            round(f_min_hz * ((f_max_hz / f_min_hz) ** (i / (pts_count - 1))), 2)
            for i in range(pts_count)
        ]
        amp = (
            float(sine_amp) if sine_amp is not None else (0.35 * kt_out if loop == "plant" else 1.5)
        )
        ctrl_mode = 1 if loop == "plant" else 2
        in_field = "iq_meas_a" if loop == "plant" else "iq_ref_a"
        out_field = "vel_rad_s"
        bode_pts: list[dict[str, float]] = []
        for freq in freqs:
            # 自动选择降采样率，使 384 点覆盖约 4 个完整激励周期
            decim = max(1, min(100, int(round(20000.0 / (96.0 * freq)))))
            win_s = (SCOPE_CAPACITY * decim) / 20000.0
            settle_s = max(0.15, 2.5 / freq)
            t_start = clock()
            armed = False
            while True:
                elapsed = clock() - t_start
                ref_val = sine_bias + amp * math.sin(2.0 * math.pi * freq * elapsed)
                client.send_control(ctrl_mode, ref_val)
                if not armed and elapsed >= settle_s:
                    client.scope_arm(trigger="immediate", decim=decim, count=SCOPE_CAPACITY)
                    armed = True
                if armed and elapsed >= settle_s + win_s + 0.03:
                    break
                sleep_fn(0.002)
            client.scope_wait_ready(timeout_s=2.0)
            sc = client.scope_fetch()
            pt = analyze_stepped_sine_point(
                sc["samples"],
                int(sc["sample_rate_hz"]),
                freq,
                in_field=in_field,
                out_field=out_field,
            )
            bode_pts.append(pt)
        notches = recommend_notch_from_bode(bode_pts, min_freq_hz=15.0, prominence_db=4.0)
        return {
            "loop": loop,
            "amp": amp,
            "bias": sine_bias,
            "bode": {"points": bode_pts, "recommended_notches": notches},
            "passed": len(bode_pts) == len(freqs),
        }
    finally:
        try:
            client.stop()
        except Exception:
            pass

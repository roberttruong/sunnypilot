#!/usr/bin/env python3
"""
Subaru longitudinal maneuver report: what was sent to the car (Cruise_Throttle, Cruise_RPM, Brake_Pressure),
the road grade estimate, and how the car responded, optionally overlaying two routes (e.g. baseline vs new tables).

  python openpilot/tools/longitudinal_maneuvers/subaru_report.py <route> [<compare route>] [--labels baseline new]
"""
import argparse
import base64
import io
import os
import re
import sys
import webbrowser
from collections import defaultdict
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from opendbc.can import CANParser
from opendbc.car.subaru.longitudinal import HILL_ACCEL_MAX
from opendbc.car.subaru.values import DBC
from openpilot.common.hardware.hw import Paths
from openpilot.common.utils import tabulate
from openpilot.tools.lib.logreader import LogReader

COLORS = ["#2a78d6", "#eb6834"]  # first route, second route
HILL_RC = 1.0  # s, same filter as carstate


def open_route(route: str) -> LogReader:
  if '/' in route or '|' in route:
    return LogReader(route, sort_by_time=True)
  segs = sorted(
    (seg for seg in os.listdir(Paths.log_root())
     if route in seg and os.path.isfile(os.path.join(Paths.log_root(), seg, 'rlog.zst'))),
    key=lambda s: int(s.rsplit('--', 1)[-1]) if s.rsplit('--', 1)[-1].isdigit() else 0,
  )
  if not segs:
    raise FileNotFoundError(f'no local rlog.zst segments matching {route!r} in {Paths.log_root()}')
  return LogReader([os.path.join(Paths.log_root(), seg, 'rlog.zst') for seg in segs], sort_by_time=True)


def parse_route_maneuvers(lr, dbc: str) -> dict[str, list[dict]]:
  """Parse a full route continuously so the road-grade filter stays converged across maneuver starts."""
  sent = CANParser(dbc, [("ES_Distance", 20), ("ES_Status", 20), ("ES_Brake", 20)], 0)
  pt = CANParser(dbc, [("G_Sensor", 50), ("Throttle", 100)], 0)
  g_sensor_addr = pt.dbc.name_to_msg["G_Sensor"].address

  maneuvers: dict[str, list[dict]] = defaultdict(list)
  active = False
  cur_desc = None
  cur_out: dict[str, list] | None = None
  t0 = None
  cur_valid = True
  seen_cc = False

  hill = 0.0
  a_ego = 0.0
  seen_cs = False
  in_reverse = False
  standstill = False
  t_prev = None

  def finish_run():
    nonlocal cur_out
    if cur_out is not None and cur_desc is not None and any(len(v) for v in cur_out.values()):
      run_data = {k: np.array(v) for k, v in cur_out.items()}
      run_data['valid'] = cur_valid and seen_cc and len(cur_out.get('t_cs', ())) > 0
      maneuvers[cur_desc].append(run_data)
    cur_out = None

  for m in lr:
    w = m.which()
    t_sec = m.logMonoTime * 1e-9

    if w == 'alertDebug':
      now_active = 'Maneuver Active' in m.alertDebug.alertText1
      if now_active and not active:
        cur_desc = m.alertDebug.alertText2
        cur_out = defaultdict(list)
        t0 = m.logMonoTime
        cur_valid = True
        seen_cc = False
      elif not now_active and active:
        finish_run()
      active = now_active

    # Always keep a_ego and the hill filter running continuously across the route
    if w == 'carState':
      a_ego = m.carState.aEgo
      seen_cs = True
      in_reverse = str(m.carState.gearShifter) == 'reverse'
      standstill = m.carState.standstill
      if active and cur_out is not None:
        t = (m.logMonoTime - t0) * 1e-9
        cur_out['t_cs'].append(t)
        cur_out['v'].append(m.carState.vEgo)
        cur_out['a'].append(a_ego)
        if m.carState.gasPressed or m.carState.brakePressed:
          cur_valid = False
    elif w == 'carControl':
      if active and cur_out is not None:
        seen_cc = True
        if not m.carControl.longActive:
          cur_valid = False
    elif w == 'longitudinalPlan':
      if active and cur_out is not None:
        t = (m.logMonoTime - t0) * 1e-9
        cur_out['t_plan'].append(t)
        cur_out['a_target'].append(m.longitudinalPlan.aTarget)
    elif w == 'sendcan':
      updated = sent.update([(m.logMonoTime, [(c.address, c.dat, c.src) for c in m.sendcan])])
      if active and cur_out is not None and updated:
        t = (m.logMonoTime - t0) * 1e-9
        cur_out['t_sent'].append(t)
        cur_out['throttle'].append(sent.vl['ES_Distance']['Cruise_Throttle'])
        cur_out['rpm_cmd'].append(sent.vl['ES_Status']['Cruise_RPM'])
        cur_out['brake'].append(sent.vl['ES_Brake']['Brake_Pressure'])
    elif w == 'can':
      updated = pt.update([(m.logMonoTime, [(c.address, c.dat, c.src) for c in m.can])])
      if g_sensor_addr in updated:
        dt = 0.02 if t_prev is None else max(t_sec - t_prev, 1e-3)
        t_prev = t_sec
        if seen_cs:
          if standstill:
            raw_hill = float(np.clip(pt.vl['G_Sensor']['Longitudinal'], -HILL_ACCEL_MAX, HILL_ACCEL_MAX))
            hill += dt / (HILL_RC + dt) * (raw_hill - hill)
          elif in_reverse:
            hill = 0.0
          else:
            raw_hill = float(np.clip(pt.vl['G_Sensor']['Longitudinal'] - a_ego, -HILL_ACCEL_MAX, HILL_ACCEL_MAX))
            hill += dt / (HILL_RC + dt) * (raw_hill - hill)
        if active and cur_out is not None:
          t = (m.logMonoTime - t0) * 1e-9
          cur_out['t_pt'].append(t)
          cur_out['hill'].append(hill)
          cur_out['engine_rpm'].append(pt.vl['Throttle']['Engine_RPM'])

  if active:
    finish_run()

  return dict(maneuvers)


def run_metrics(r: dict) -> dict:
  """Time for aEgo to cross the initial target, overshoot past it, and speed drift over the run."""
  metrics = {'cross_time': None, 'overshoot': None, 'speed_drift': None}
  if len(r.get('a_target', ())) == 0 or len(r.get('a', ())) == 0:
    return metrics
  target = r['a_target'][0]
  a, t = r['a'], r['t_cs']
  if abs(target) > 0.05:
    crossed = np.flatnonzero((a >= target) if target > 0 else (a <= target))
    if len(crossed):
      metrics['cross_time'] = round(float(t[crossed[0]]), 2)
    raw_overshoot = float(np.max(a - target) if target > 0 else np.max(target - a))
    metrics['overshoot'] = round(max(0.0, raw_overshoot), 2)
  else:
    metrics['speed_drift'] = round(float(r['v'][-1] - r['v'][0]), 2)
  return metrics


def plot_run(runs, labels):
  fig, ax = plt.subplots(5, 1, figsize=(10, 12), sharex=True, gridspec_kw={'height_ratios': [3, 2, 2, 2, 1.5]})
  for r, label, color in zip(runs, labels, COLORS, strict=False):
    if r is None:
      continue
    if len(r.get('t_cs', ())):
      ax[0].plot(r['t_cs'], r['a'], color=color, lw=2, label=f'{label}: aEgo')
    if len(r.get('t_plan', ())):
      ax[0].plot(r['t_plan'], r['a_target'], color=color, lw=1.2, ls='--', label=f'{label}: aTarget')
    if len(r.get('t_sent', ())):
      ax[1].plot(r['t_sent'], r['throttle'], color=color, lw=2, label=label)
      ax[2].plot(r['t_sent'], r['rpm_cmd'], color=color, lw=2, label=f'{label}: Cruise_RPM sent')
      ax[3].plot(r['t_sent'], r['brake'], color=color, lw=2, label=label)
    if len(r.get('t_pt', ())):
      ax[2].plot(r['t_pt'], r['engine_rpm'], color=color, lw=1, alpha=0.6, label=f'{label}: Engine_RPM')
      ax[4].plot(r['t_pt'], r['hill'], color=color, lw=2, label=label)
  ax[1].axhline(3400, color='#52514e', lw=1, ls=':')
  labels_y = ['accel (m/s²)', 'Cruise_Throttle', 'RPM', 'Brake_Pressure', 'hill (m/s²)']
  for a, lab in zip(ax, labels_y, strict=True):
    a.set_ylabel(lab)
    a.grid(True, color='#ebeae5')
    handles, _ = a.get_legend_handles_labels()
    if handles:
      a.legend(loc='upper right', fontsize=8)
  ax[-1].set_xlabel('Time (s)')
  fig.tight_layout()
  buffer = io.BytesIO()
  fig.savefig(buffer, format='webp')
  plt.close(fig)
  return f"<img src='data:image/webp;base64,{base64.b64encode(buffer.getvalue()).decode()}' style='width:100%; max-width:900px;'>\n"


def sanitize_filename(name: str) -> str:
  return re.sub(r'[^A-Za-z0-9._-]+', '_', name).strip('_') or 'route'


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument('routes', nargs='+', help='one or two route names')
  parser.add_argument('--labels', nargs='+')
  parser.add_argument('--no-open', action='store_true', help='do not open the generated HTML report in a browser')
  args = parser.parse_args()
  assert len(args.routes) <= 2, 'at most two routes'
  labels = args.labels or args.routes
  assert len(labels) == len(args.routes), f'expected {len(args.routes)} labels, got {len(labels)}'

  route_maneuvers, platforms = [], []
  for route in args.routes:
    lr = open_route(route)
    cp = lr.first('carParams')
    assert cp is not None, f'carParams missing from route {route}'
    platform = cp.carFingerprint
    platforms.append(platform)
    dbc = DBC[platform]['pt']
    maneuvers = parse_route_maneuvers(lr, dbc)
    route_maneuvers.append(maneuvers)
    print(f'{route}: {platform}, {len(maneuvers)} maneuvers')

  descriptions = list(dict.fromkeys(d for m in route_maneuvers for d in m))
  platform_header = ' vs '.join(dict.fromkeys(platforms))
  builder = ["<style>summary { cursor: pointer; } td, th { padding: 6px; }</style>\n",
             f"<h1>Subaru longitudinal maneuver report</h1><h3>{platform_header}</h3>\n"]
  builder += [f"<h3>{label}: {route}</h3>\n" for label, route in zip(labels, args.routes, strict=True)]
  summary_rows = []

  body = []
  for desc in descriptions:
    body.append(f"<hr><h2>{desc}</h2>\n")
    n_runs = max(len(m.get(desc, [])) for m in route_maneuvers)
    for i in range(n_runs):
      runs = [m[desc][i] if i < len(m.get(desc, [])) else None for m in route_maneuvers]
      any_invalid = any(r is not None and not r.get('valid', True) for r in runs)
      invalid_tag = ' <span style="color: red">(invalid maneuver!)</span>' if any_invalid else ''
      open_attr = 'open' if i == 0 and not any_invalid else ''
      body.append(f"<details {open_attr}><summary><h3 style='display:inline-block'>Run #{i + 1}{invalid_tag}</h3></summary>\n")
      body.append(plot_run(runs, labels))
      body.append("</details>\n")
      for label, r in zip(labels, runs, strict=True):
        if r is not None:
          mt = run_metrics(r)
          summary_rows.append([desc, label, i + 1, 'yes' if r.get('valid', True) else 'no',
                               mt['cross_time'], mt['overshoot'], mt['speed_drift']])

  builder.append("<h2>Summary</h2>\n")
  builder.append(tabulate(summary_rows,
                          headers=['maneuver', 'route', 'run', 'valid', 'time to target (s)', 'overshoot (m/s²)', 'speed drift (m/s)'],
                          tablefmt='html', numalign='left') + '\n')
  builder += body

  out_dir = Path(__file__).resolve().parent / 'longitudinal_reports'
  out_dir.mkdir(exist_ok=True)
  out_fn = out_dir / f"subaru_{'_vs_'.join(sanitize_filename(r) for r in args.routes)}.html"
  out_fn.write_text(''.join(builder))
  print(f'Report written to {out_fn}')
  if not args.no_open and (sys.platform != 'linux' or os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
    webbrowser.open_new_tab(str(out_fn))


if __name__ == '__main__':
  main()

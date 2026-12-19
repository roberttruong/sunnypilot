#!/usr/bin/env python3
import argparse
import base64
import io
import os
import math
import pprint
import re
import sys
import webbrowser
from collections import defaultdict
from pathlib import Path
import matplotlib.pyplot as plt
from openpilot.common.utils import tabulate

from openpilot.tools.lib.logreader import LogReader
from openpilot.common.hardware.hw import Paths


def format_car_params(CP):
  return pprint.pformat({k: v for k, v in CP.to_dict().items() if not k.endswith('DEPRECATED')}, indent=2)


def report(platform, route, _description, CP, ID, maneuvers, open_browser=True):
  output_path = Path(__file__).resolve().parent / "longitudinal_reports"
  safe_route = re.sub(r'[^A-Za-z0-9._-]+', '_', route).strip('_') or 'route'
  output_fn = output_path / f"{platform}_{safe_route}.html"
  output_path.mkdir(exist_ok=True)
  target_cross_times = defaultdict(list)

  builder = [
    "<style>summary { cursor: pointer; }\n td, th { padding: 8px; } </style>\n",
    "<h1>Longitudinal maneuver report</h1>\n",
    f"<h3>{platform}</h3>\n",
    f"<h3>{route}</h3>\n",
    f"<h3>{ID.gitCommit}, {ID.gitBranch}, {ID.gitRemote}</h3>\n",
  ]
  if _description is not None:
    builder.append(f"<h3>Description: {_description}</h3>\n")
  builder.append(f"<details><summary><h3 style='display: inline-block;'>CarParams</h3></summary><pre>{format_car_params(CP)}</pre></details>\n")
  builder.append('{ summary }')  # to be replaced below
  for description, runs in maneuvers:
    print(f'plotting maneuver: {description}, runs: {len(runs)}')
    builder.append("<div style='border-top: 1px solid #000; margin: 20px 0;'></div>\n")
    builder.append(f"<h2>{description}</h2>\n")
    for run, msgs in enumerate(runs):
      carControl_pairs = [(m.logMonoTime, m.carControl) for m in msgs if m.which() == 'carControl']
      carOutput_pairs = [(m.logMonoTime, m.carOutput) for m in msgs if m.which() == 'carOutput']
      carState_pairs = [(m.logMonoTime, m.carState) for m in msgs if m.which() == 'carState']
      deviceMotion_pairs = [(m.logMonoTime, m.deviceMotion) for m in msgs if m.which() == 'deviceMotion']
      longPlan_pairs = [(m.logMonoTime, m.longitudinalPlan) for m in msgs if m.which() == 'longitudinalPlan']
      if not all((carControl_pairs, carOutput_pairs, carState_pairs, deviceMotion_pairs, longPlan_pairs)):
        print(f'  skipping truncated run #{run + 1} (missing required log streams)')
        continue

      t_carControl, carControl = zip(*carControl_pairs, strict=True)
      t_carOutput, carOutput = zip(*carOutput_pairs, strict=True)
      t_carState, carState = zip(*carState_pairs, strict=True)
      t_deviceMotion, deviceMotion = zip(*deviceMotion_pairs, strict=True)
      t_longitudinalPlan, longitudinalPlan = zip(*longPlan_pairs, strict=True)

      # make time relative seconds
      t_carControl = [(t - t_carControl[0]) / 1e9 for t in t_carControl]
      t_carOutput = [(t - t_carOutput[0]) / 1e9 for t in t_carOutput]
      t_carState = [(t - t_carState[0]) / 1e9 for t in t_carState]
      t_deviceMotion = [(t - t_deviceMotion[0]) / 1e9 for t in t_deviceMotion]
      t_longitudinalPlan = [(t - t_longitudinalPlan[0]) / 1e9 for t in t_longitudinalPlan]

      # maneuver validity
      longActive = [m.longActive for m in carControl]
      maneuver_valid = all(longActive) and (not any(cs.cruiseState.standstill for cs in carState) or CP.autoResumeSng)

      _open = 'open' if maneuver_valid else ''
      title = f'Run #{int(run)+1}' + (' <span style="color: red">(invalid maneuver!)</span>' if not maneuver_valid else '')

      builder.append(f"<details {_open}><summary><h3 style='display: inline-block;'>{title}</h3></summary>\n")

      # get first acceleration target and first intersection
      aTarget = longitudinalPlan[0].aTarget
      target_cross_time = None
      builder.append(f'<h3 style="font-weight: normal">Initial aTarget: {round(aTarget, 2)} m/s^2')

      # Localizer is noisy, require two consecutive 20Hz frames above threshold
      if abs(aTarget) < 0.05:
        drift = carState[-1].vEgo - carState[0].vEgo
        builder.append(f', <strong>hold speed (drift {drift:+.2f} m/s)</strong>')
      else:
        prev_crossed = False
        for t, lp in zip(t_deviceMotion, deviceMotion, strict=True):
          crossed = (0 < aTarget < lp.accelerationDevice.x) or (0 > aTarget > lp.accelerationDevice.x)
          if crossed and prev_crossed:
            builder.append(f', <strong>crossed in {t:.3f}s</strong>')
            target_cross_time = t
            if maneuver_valid:
              target_cross_times[description].append(t)
            break
          prev_crossed = crossed
        else:
          builder.append(', <strong>not crossed</strong>')
      builder.append('</h3>')

      pitches = [math.degrees(m.orientationNED[1]) for m in carControl
                 if len(m.orientationNED) >= 2 and math.isfinite(m.orientationNED[1])]
      avg_pitch = f"{sum(pitches) / len(pitches):0.2f} degrees" if pitches else "N/A"
      builder.append(f'<h3 style="font-weight: normal">Average pitch: <strong>{avg_pitch}</strong></h3>')

      plt.rcParams['font.size'] = 40
      fig = plt.figure(figsize=(30, 26))
      ax = fig.subplots(4, 1, sharex=True, gridspec_kw={'height_ratios': [5, 3, 1, 1]})

      ax[0].grid(linewidth=4)
      ax[0].plot(t_carControl, [m.actuators.accel for m in carControl], label='carControl.actuators.accel', linewidth=6)
      ax[0].plot(t_carOutput, [m.actuatorsOutput.accel for m in carOutput], label='carOutput.actuatorsOutput.accel', linewidth=6)
      ax[0].plot(t_longitudinalPlan, [m.aTarget for m in longitudinalPlan], label='longitudinalPlan.aTarget', linewidth=6)
      ax[0].plot(t_carState, [m.aEgo for m in carState], label='carState.aEgo', linewidth=6)
      ax[0].plot(t_deviceMotion, [m.accelerationDevice.x for m in deviceMotion], label='deviceMotion.accelerationDevice.x', linewidth=6)
      # TODO localizer accel
      ax[0].set_ylabel('Acceleration (m/s^2)')
      #ax[0].set_ylim(-6.5, 6.5)
      ax[0].legend(prop={'size': 30})

      if target_cross_time is not None:
        ax[0].plot(target_cross_time, aTarget, marker='o', markersize=50, markeredgewidth=7, markeredgecolor='black', markerfacecolor='None')

      ax[1].grid(linewidth=4)
      ax[1].plot(t_carState, [m.vEgo for m in carState], 'g', label='vEgo', linewidth=6)
      ax[1].set_ylabel('Velocity (m/s)')
      ax[1].legend()

      ax[2].plot(t_carControl, longActive, label='longActive', linewidth=6)
      ax[3].plot(t_carState, [m.gasPressed for m in carState], label='gasPressed', linewidth=6)
      ax[3].plot(t_carState, [m.brakePressed for m in carState], label='brakePressed', linewidth=6)
      for i in (2, 3):
        ax[i].set_yticks([0, 1], minor=False)
        ax[i].set_ylim(-1, 2)
        ax[i].legend()

      ax[-1].set_xlabel("Time (s)")
      fig.tight_layout()

      buffer = io.BytesIO()
      fig.savefig(buffer, format='webp')
      plt.close(fig)
      buffer.seek(0)
      builder.append(f"<img src='data:image/webp;base64,{base64.b64encode(buffer.getvalue()).decode()}' style='width:100%; max-width:800px;'>\n")
      builder.append("</details>\n")

  summary = ["<h2>Summary</h2>\n"]
  cols = ['maneuver', 'crossed', 'runs', 'mean', 'min', 'max']
  table = []
  for description, runs in maneuvers:
    times = target_cross_times[description]
    l = [description, len(times), len(runs)]
    if len(times):
      l.extend([round(sum(times) / len(times), 2), round(min(times), 2), round(max(times), 2)])
    table.append(l)
  summary.append(tabulate(table, headers=cols, tablefmt='html', numalign='left') + '\n')

  sum_idx = builder.index('{ summary }')
  builder[sum_idx:sum_idx + 1] = summary

  with open(output_fn, "w") as f:
    f.write(''.join(builder))

  print(f"\nWrote report: {output_fn}\n")
  if open_browser and (sys.platform != 'linux' or os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
    webbrowser.open_new_tab(str(output_fn))


def get_maneuvers(lr) -> list[tuple[str, list[list]]]:
  """Split a route into [(description, [run messages, ...]), ...] using maneuversd's alerts."""
  maneuvers: list[tuple[str, list[list]]] = []
  active_prev = False
  description_prev = None

  for msg in lr:
    if msg.which() == 'alertDebug':
      active = 'Maneuver Active' in msg.alertDebug.alertText1
      if active and not active_prev:
        if msg.alertDebug.alertText2 == description_prev:
          maneuvers[-1][1].append([])
        else:
          maneuvers.append((msg.alertDebug.alertText2, [[]]))
        description_prev = maneuvers[-1][0]
      active_prev = active

    if active_prev:
      maneuvers[-1][1][-1].append(msg)

  return maneuvers


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description='Generate longitudinal maneuver report from route')
  parser.add_argument('route', type=str, help='Route name (e.g. 00000000--5f742174be)')
  parser.add_argument('description', type=str, nargs='?')
  parser.add_argument('--no-open', action='store_true', help='do not launch browser')

  args = parser.parse_args()

  if '/' in args.route or '|' in args.route:
    lr = LogReader(args.route, sort_by_time=True)
  else:
    segs = sorted(
      (seg for seg in os.listdir(Paths.log_root())
       if args.route in seg and os.path.isfile(os.path.join(Paths.log_root(), seg, 'rlog.zst'))),
      key=lambda s: int(s.rsplit('--', 1)[-1]) if s.rsplit('--', 1)[-1].isdigit() else 0,
    )
    if not segs:
      raise FileNotFoundError(f'no local rlog.zst segments matching {args.route!r} in {Paths.log_root()}')
    lr = LogReader([os.path.join(Paths.log_root(), seg, 'rlog.zst') for seg in segs], sort_by_time=True)

  CP = lr.first('carParams')
  ID = lr.first('initData')
  platform = CP.carFingerprint
  print('processing report for', platform)

  report(platform, args.route, args.description, CP, ID, get_maneuvers(lr), open_browser=not args.no_open)

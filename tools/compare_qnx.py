"""Run on an idle, verified VM. Capture real launcher logs and cycle CSVs over SSH."""
import csv
import argparse
import io
import math
import re
import secrets
import statistics
from pathlib import Path

import deploy_qnx as deploy

CORE = ('ds_plant', 'ds_brake', 'ds_stability', 'ds_guard', 'ds_telemetry')
LOAD = ('ds_infotainment', 'ds_inject')


def command(mode, run):
    args = './ds_launcher --scenario MOVING_OBSTACLE --duration-s 60 --friction 0.65 --experiment-id ' + run
    if mode == 'A':
        args += ' --mode normal'
    else:
        args += (' --mode fault --infotainment-period-ms 20 --infotainment-work-ms 8'
                 ' --inject-period-ms 20 --inject-work-ms 10')
    return args + (' --supervisor-mode intervention --auto-supervision on' if mode == 'C'
                   else ' --supervisor-mode monitor --auto-supervision off')


def summarize(data, run, name, pid):
    rows = list(csv.DictReader(io.StringIO(data.decode())))
    tasks = [r for r in rows if r['kind'] == 'task']
    if not tasks or any(r['source'] != name or r['pid'] != pid for r in rows):
        raise ValueError(f'No matching task data for {name} PID {pid}')
    if len({r['sequence'] for r in tasks}) != len(tasks):
        raise ValueError(f'Duplicate task records for {name}')
    delay = sorted(int(r['release_delay_ns']) for r in tasks)
    span = (int(tasks[-1]['finish_ns']) - int(tasks[0]['start_ns'])) / 1e9
    ipc = [int(r['ipc_latency_ns']) for r in rows if r['kind']=='ipc']
    return dict(run=run, workload=name, pid=pid, tasks=len(tasks),
                misses=sum(int(r['deadline_miss']) for r in tasks),
                p95_delay_ns=delay[math.ceil(.95*len(delay))-1],
                mean_wall_ns=statistics.mean(int(r['wall_exec_ns']) for r in tasks),
                mean_thread_cpu_ns=statistics.mean(int(r['thread_cpu_ns']) for r in tasks),
                dropped=max(int(r['dropped_total']) for r in rows),
                observed_span_s=span,
                task_throughput_hz=len(tasks)/span if span>0 else '',
                cpu_pct=sum(int(r['thread_cpu_ns']) for r in tasks)/1e7/span if span>0 else '',
                mean_ipc_ns=statistics.mean(ipc) if ipc else '')


def capture(mode, tag, out):
    run = mode + '-' + tag
    folder = out / run
    folder.mkdir()
    args = command(mode, run)
    print(args, flush=True)
    (folder / 'command.txt').write_text(args)
    # Preserve the fixed-name CSV outputs before their next fopen("w").
    saved = '/tmp/ds-before-' + run
    log = deploy.remote(f"""cd {deploy.DEST}
mkdir {saved}
for f in /tmp/deadlineshield_vehicle.csv /tmp/deadlineshield_guard.csv; do
    if test -f "$f"; then cp "$f" {saved}/; fi
done
export DS_DASHBOARD_HOST=192.168.56.1 DS_TELEMETRY_PORT=5005
rc=0
{args} </dev/null 2>&1 || rc=$?
echo "DS_EXIT=$rc"
""")
    (folder / 'launcher.log').write_bytes(log)
    text = log.decode(errors='replace')
    if not (text.rstrip().endswith('DS_EXIT=0') and 'experiment duration reached' in text
            and 'shutdown complete' in text and 'SIGKILL' not in text):
        raise RuntimeError(f'Run failed. Inspect {folder}/launcher.log')
    pids = dict(re.findall(r'\[LAUNCHER\]\[INFO\] started (ds_\w+) pid=([1-9][0-9]*)', text))
    expected = CORE if mode == 'A' else CORE + LOAD
    if set(pids) != set(expected):
        raise RuntimeError(f'Unexpected process set {pids}')
    files = {n: '/tmp/deadlineshield_metrics_' + pids[n] + '.csv' for n in expected}
    files.update(vehicle='/tmp/deadlineshield_vehicle.csv', guard='/tmp/deadlineshield_guard.csv')
    raw = deploy.remote('\n'.join(f'wc -c < {p}\ncat {p}' for p in files.values()))
    summary = []
    for name in files:
        size, _, raw = raw.partition(b'\n')
        n = int(size)
        data, raw = raw[:n], raw[n:]
        (folder / (name + '.csv')).write_bytes(data)
        if len(data) != n or data.count(b'\n') < 2:
            raise RuntimeError(f'Incomplete CSV for {name}')
        if name in pids:
            summary.append(summarize(data, run, name, pids[name]))
    if raw:
        raise RuntimeError('Extra data in CSV transfer')
    events = [line for line in text.splitlines() if '[SUPERVISOR][EVENT]' in line
              or '[SUPERVISOR][CONTROL]' in line]
    (folder / 'events.log').write_text('\n'.join(events))
    print(run, 'accepted suspensions:', sum('suspended ' in line for line in events))
    return summary


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repeats',type=int,default=3)
    args=parser.parse_args()
    if not 1 <= args.repeats <= 20:
        parser.error('--repeats must be between 1 and 20')
    tag = secrets.token_hex(6)
    out = deploy.ROOT / 'build' / ('comparison-' + tag)
    out.mkdir()
    print(out, flush=True)
    deploy.inspect(deploy.manifest(False), verify=True)
    (out/'vm-baseline.txt').write_bytes(deploy.remote(
        'uname -a\npidin info\npidin sched\ndf -k /tmp\n'))
    all_rows=[]
    with (out / 'comparison.csv').open('x', newline='') as f:
        writer=None
        for repetition in range(args.repeats):
            order='ABC'[repetition%3:]+'ABC'[:repetition%3]
            for mode in order:
                rows = capture(mode, tag+'-'+str(repetition+1), out)
                if writer is None:
                    writer=csv.DictWriter(f,fieldnames=list(rows[0]))
                    writer.writeheader()
                writer.writerows(rows)
                all_rows.extend(rows)
                f.flush()
                for row in rows:
                    print(row)
    with (out/'variability.csv').open('x',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['mode','workload','runs','p95_delay_mean_ns',
                         'p95_delay_stdev_ns','recorded_misses_mean',
                         'producer_drops_total'])
        for mode in 'ABC':
            for workload in CORE+LOAD:
                group=[r for r in all_rows if r['run'].startswith(mode+'-') and r['workload']==workload]
                if not group:
                    continue
                delays=[r['p95_delay_ns'] for r in group]
                writer.writerow([mode,workload,len(group),statistics.mean(delays),
                                 statistics.stdev(delays) if len(group)>1 else '',
                                 statistics.mean(r['misses'] for r in group),
                                 sum(r['dropped'] for r in group)])


if __name__ == '__main__':
    main()

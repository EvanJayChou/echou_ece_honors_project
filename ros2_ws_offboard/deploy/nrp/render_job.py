#!/usr/bin/env python3
"""Render (and rule-check) the NRP batch Jobs for one run. Used by scripts/nrp_batch.sh.

    render_job.py <stage> --run-id ID [--bag NAME --arm A --session S] [--heldout ID]
                  [--seeds N] --offline-cm NAME --onboard-cm NAME > job.yaml

Stages (design §6.2), each a Job whose pods pull from the store, work, push, and exit:
    prep        CPU    gs-explore prep        bag + GLIM dump -> run package (+ alignment)
    retrain     GPU    gs-explore retrain     one pod per seed (Indexed Job)
    proxy-eval  GPU    gs-explore proxy-eval  view-count proxy vs GauSS-MI on seed 0's splat
    map-ablation GPU   gs-explore map-ablation one pod per arm (Indexed Job): train + eval-map,
                                              results in ablation/<tag>/ (results.md: the table)
        render_job.py map-ablation --run-id ID --offline-cm CM --onboard-cm CM
                      [--base-key offline.yaml] [--arms a,b,...] [--iters N] [--tag T]
        The base config is <offline-cm>'s key --base-key. Each pod must finish inside the 1 h
        pod deadline: keep the base config's train.wall_clock_limit_s <= ~2400 s (a limit hit
        pushes the checkpoint and the arm resumes when the Job is re-run).

Cluster settings come from the environment (scripts/nrp_batch.sh sources nrp.env).
The project's NRP rules (conditions of our A100 access) are checked on the rendered
manifest; any violation exits 1 and prints why:
    Job only, restartPolicy Never, every pod capped at 1 h, no `sleep` anywhere,
    no stdin/tty, at most 1 GPU per pod, CPU/memory limits within 20% of requests.
"""

from __future__ import annotations

import argparse
import os
import re
import sys

import yaml

POD_DEADLINE_S = 3600          # RULE: 1 h per pod. Not a setting; never raise it.
STAGES = ('prep', 'retrain', 'proxy-eval', 'map-ablation')
ABLATION_ARMS = 'baseline,flatten,prune,flatten_prune,flatten_prune_depth'


def env(name: str) -> str:
    v = os.environ.get(name, '')
    if not v:
        sys.exit(f'render_job: {name} is not set (nrp.env)')
    return v


def job_name(stage: str, run_id: str) -> str:
    short = {'prep': 'prep', 'retrain': 'retrain', 'proxy-eval': 'proxyeval',
             'map-ablation': 'mapabl'}[stage]
    name = re.sub(r'[^a-z0-9-]', '-', f'gs-{short}-{run_id}'.lower())[:63]
    return name.rstrip('-')


def build(stage: str, a) -> dict:
    store, image = env('NRP_STORE'), env('NRP_IMAGE')
    common_args = ['--store', store, '--scratch', '/scratch']
    gpu = stage != 'prep'
    if stage == 'prep':
        args = ['prep', '--config', '/config/offline/offline.yaml', '--bag', a.bag,
                '--run-id', a.run_id, '--arm', a.arm, '--session', a.session, *common_args]
        if a.heldout:
            args += ['--heldout', a.heldout]
        cpu, mem = env('NRP_PREP_CPU'), env('NRP_PREP_MEMORY')
    elif stage == 'retrain':
        args = ['retrain', '--config', '/config/offline/offline.yaml', '--run', a.run_id,
                '--heldout', a.heldout, '--seed-from-env', 'JOB_COMPLETION_INDEX', *common_args]
        cpu, mem = env('NRP_CPU'), env('NRP_MEMORY')
    elif stage == 'map-ablation':
        args = ['map-ablation', '--base', f'/config/offline/{a.base_key}', '--run', a.run_id,
                '--arms', a.arms, '--arm-index-from-env', 'JOB_COMPLETION_INDEX',
                '--tag', a.tag or a.run_id, *common_args]
        if a.iters:
            args += ['--iters', str(a.iters)]
        cpu, mem = env('NRP_CPU'), env('NRP_MEMORY')
    else:
        args = ['proxy-eval', '--config', '/config/onboard/onboard.yaml', '--run', a.run_id,
                '--seed', '0', '--time-limit-s', '3000', *common_args]
        cpu, mem = env('NRP_CPU'), env('NRP_MEMORY')

    resources = {'cpu': str(cpu), 'memory': str(mem)}
    if gpu:
        resources[env('NRP_GPU_RESOURCE')] = 1
    container = {
        'name': stage.replace('-', ''),
        'image': image,
        'imagePullPolicy': 'IfNotPresent',
        'command': ['python', '-m', 'gs_explore'],
        'args': args,
        'env': [
            {'name': 'PYTHONUNBUFFERED', 'value': '1'},
            {'name': 'CUBLAS_WORKSPACE_CONFIG', 'value': ':4096:8'},
            {'name': 'AWS_ENDPOINT_URL', 'value': env('NRP_S3_ENDPOINT')},
        ],
        'envFrom': [{'secretRef': {'name': env('NRP_S3_SECRET')}}],   # AWS_ACCESS_KEY_ID / _SECRET_
        'resources': {'requests': dict(resources), 'limits': dict(resources)},
        'volumeMounts': [{'name': 'scratch', 'mountPath': '/scratch'},
                         {'name': 'offline-config', 'mountPath': '/config/offline', 'readOnly': True},
                         {'name': 'onboard-config', 'mountPath': '/config/onboard', 'readOnly': True}],
    }
    volumes = [
        {'name': 'scratch', 'emptyDir': {'sizeLimit': env('NRP_SCRATCH')}},
        {'name': 'offline-config', 'configMap': {'name': a.offline_cm}},
        {'name': 'onboard-config', 'configMap': {'name': a.onboard_cm}},
    ]
    pod = {'restartPolicy': 'Never', 'activeDeadlineSeconds': POD_DEADLINE_S,
           'containers': [container], 'volumes': volumes}
    if gpu:
        container['volumeMounts'].append({'name': 'dshm', 'mountPath': '/dev/shm'})
        volumes.append({'name': 'dshm', 'emptyDir': {'medium': 'Memory', 'sizeLimit': '4Gi'}})
        pod['affinity'] = {'nodeAffinity': {'requiredDuringSchedulingIgnoredDuringExecution': {
            'nodeSelectorTerms': [{'matchExpressions': [{
                'key': 'nvidia.com/gpu.product', 'operator': 'In',
                'values': [env('NRP_GPU_PRODUCT')]}]}]}}}

    name = job_name(stage, a.run_id)
    spec = {
        'backoffLimit': 1,
        'activeDeadlineSeconds': int(env('NRP_JOB_DEADLINE_S')),
        'ttlSecondsAfterFinished': 86400,
        'template': {'metadata': {'labels': {'app': 'gs-explore', 'stage': stage}}, 'spec': pod},
    }
    if stage == 'retrain':
        spec.update({'completionMode': 'Indexed', 'completions': a.seeds, 'parallelism': a.seeds})
    elif stage == 'map-ablation':
        n = len([x for x in a.arms.split(',') if x.strip()])
        spec.update({'completionMode': 'Indexed', 'completions': n,
                     'parallelism': min(n, a.parallelism or n)})
    return {
        'apiVersion': 'batch/v1', 'kind': 'Job',
        'metadata': {'name': name, 'labels': {'app': 'gs-explore', 'stage': stage},
                     'annotations': {'gs-explore/run-id': a.run_id,
                                     'gs-explore/offline-config': a.offline_cm,
                                     'gs-explore/onboard-config': a.onboard_cm}},
        'spec': spec,
    }


def _q(v) -> float:
    s = str(v)
    units = {'m': 1e-3, 'Ki': 2**10, 'Mi': 2**20, 'Gi': 2**30, 'Ti': 2**40,
             'k': 1e3, 'M': 1e6, 'G': 1e9, 'T': 1e12}
    for u in sorted(units, key=len, reverse=True):
        if s.endswith(u):
            return float(s[:-len(u)]) * units[u]
    return float(s)


def check_rules(doc: dict) -> list:
    """The project's NRP rules. Returns a list of violations (empty = OK)."""
    problems = []
    if doc.get('kind') != 'Job':
        return [f"kind {doc.get('kind')!r}: only Jobs are allowed (temporary pods)"]
    pod = doc['spec']['template']['spec']
    if pod.get('restartPolicy') != 'Never':
        problems.append('restartPolicy must be Never')
    dl = pod.get('activeDeadlineSeconds')
    if not isinstance(dl, int) or dl > POD_DEADLINE_S:
        problems.append(f'pod activeDeadlineSeconds must be <= {POD_DEADLINE_S} (1 h), got {dl!r}')
    for c in pod.get('containers', []) + pod.get('initContainers', []):
        words = ' '.join(map(str, (c.get('command') or []) + (c.get('args') or []))).lower()
        if re.search(r'\bsleep\b', words) or 'infinity' in words:
            problems.append(f"container {c['name']}: 'sleep' is not allowed")
        if c.get('stdin') or c.get('tty'):
            problems.append(f"container {c['name']}: stdin/tty means interactive; not allowed")
        res = c.get('resources', {})
        req, lim = res.get('requests', {}), res.get('limits', {})
        for k in (k for k in lim if 'nvidia.com/' in k):
            if int(lim[k]) != 1 or int(req.get(k, 0)) != 1:
                problems.append(f"container {c['name']}: request exactly 1 GPU ({k})")
        for k in ('cpu', 'memory'):
            if k in req and k in lim and _q(lim[k]) > 1.2 * _q(req[k]):
                problems.append(f"container {c['name']}: {k} limit more than 20% above request")
    return problems


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('stage', choices=STAGES + ('check',))
    ap.add_argument('--run-id')
    ap.add_argument('--bag')
    ap.add_argument('--arm')
    ap.add_argument('--session')
    ap.add_argument('--heldout')
    ap.add_argument('--seeds', type=int, default=1)
    ap.add_argument('--offline-cm')
    ap.add_argument('--onboard-cm')
    ap.add_argument('--file', help="check: an existing manifest to rule-check")
    ap.add_argument('--arms', default=ABLATION_ARMS, help='map-ablation: comma-separated arms')
    ap.add_argument('--iters', type=int, default=None, help='map-ablation: override train.iters')
    ap.add_argument('--base-key', default='offline.yaml', help="map-ablation: base config's key in --offline-cm")
    ap.add_argument('--tag', default=None, help='map-ablation: results under ablation/<tag>/ (default: run id)')
    ap.add_argument('--parallelism', type=int, default=None, help='map-ablation: pods at once (default: all arms)')
    a = ap.parse_args(argv)
    if a.stage == 'check':
        docs = [d for d in yaml.safe_load_all(open(a.file)) if d]
    else:
        need = {'prep': ('run_id', 'bag', 'arm', 'session'), 'retrain': ('run_id', 'heldout'),
                'proxy-eval': ('run_id',), 'map-ablation': ('run_id',)}[a.stage] + ('offline_cm', 'onboard_cm')
        missing = [n for n in need if not getattr(a, n)]
        if missing:
            ap.error(f'{a.stage} needs ' + ', '.join('--' + m.replace('_', '-') for m in missing))
        if a.seeds < 1:
            ap.error('--seeds must be >= 1')
        docs = [build(a.stage, a)]
    problems = [p for d in docs for p in check_rules(d)]
    if problems:
        print('Manifest breaks the NRP rules; not submitting:', file=sys.stderr)
        for p in problems:
            print('  - ' + p, file=sys.stderr)
        return 1
    if a.stage != 'check':
        sys.stdout.write(yaml.safe_dump_all(docs, sort_keys=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())

"""Sequential CPU-only evaluation on the same robot states as the P0 judge."""
import hashlib
import json
import math
import os
from pathlib import Path
import statistics
import subprocess
import sys
import time
import urllib.request

from robot_mission import onboard_inference as oi, project_logs
from robot_mission.p0_runtime import rule
from local_fault_cases import cases as fault_cases


def cases():
    for net, camera, base, mission, candidate, phase in [
            (1, 1, 1, 0, 1, ''), (1, 1, 1, 0, 0, ''), (1, 1, 0, 1, 0, 'moving'),
            (1, 1, 0, 0, 0, ''), (0, 1, 0, 1, 0, 'moving'), (0, 1, 1, 0, 1, ''),
            (1, 0, 0, 1, 0, 'moving'), (1, 0, 1, 0, 0, ''),
            (0, 1, 0, 1, 0, 'receipt'), (0, 0, 0, 1, 0, 'moving'),
            (1, 1, 0, 1, 0, 'receipt'), (0, 1, 1, 0, 0, '')]:
        yield dict(internet_ok=bool(net), cctv_ok=bool(camera), at_base=bool(base),
                   has_mission=bool(mission), has_candidate=bool(candidate),
                   phase=phase or 'none')


def sample(state, port):
    call = oi._Call(oi.LOCAL_TIMEOUT_SEC)
    t = time.monotonic()
    valid = False
    choice = None
    error = ''
    try:
        raw = oi.local_completion(state, call, port, actions=True)
        choice = json.loads(raw)['choice']
        valid = choice in ('proceed', 'hold', 'return_base') and json.loads(raw) == {'choice': choice}
    except Exception as exc:
        error = exc.reason if isinstance(exc, oi._Failed) else type(exc).__name__
    finally:
        call.finish()
    return dict(state=state, expected=oi.CHOICES[rule(state)][0], choice=choice, valid=valid,
                correct=valid and choice == oi.CHOICES[rule(state)][0], error=error,
                ms=round((time.monotonic() - t) * 1000, 2))


def evaluate(model, server, out, port):
    with model.open('rb') as fp:
        digest = hashlib.file_digest(fp, 'sha256').hexdigest()
    # Verify against the original repository metadata before loading.
    for path in [model.parent / 'model.json', *model.parent.glob('*-GGUF.json')]:
        meta = json.loads(path.read_text())
        if any(f.get('lfs', {}).get('sha256') == digest for f in meta['siblings']):
            break
    else:
        raise ValueError('missing verified hash: ' + model.name)
    env = dict(os.environ, ONBOARD_MODEL_FILE=str(model), LLAMA_SERVER=str(server),
               ONBOARD_LOCAL_PORT=str(port), ONBOARD_THREADS='2',
               LD_LIBRARY_PATH=str(server.parent) + ':' + os.environ.get('LD_LIBRARY_PATH', ''))
    log = out / (model.stem + '.log')
    start = time.monotonic()
    with log.open('w') as stream:
        child = subprocess.Popen(['bash', 'tools/c_link_eval/start_local_model.sh'],
                                 env=env, stdout=stream, stderr=subprocess.STDOUT)
    try:
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        while child.poll() is None and time.monotonic() - start < 60:
            try:
                if 'listening' in log.read_text():
                    with opener.open(f'http://127.0.0.1:{port}/health', timeout=1) as resp:
                        if resp.status == 200:
                            break
            except OSError:
                pass
            time.sleep(.1)
        else:
            raise RuntimeError(f'{model.name}: failed to start')
        load = round(time.monotonic() - start, 2)
        warm = sample(next(cases()), port)
        results = [sample(state, port) for _ in range(2) for state in [*cases(), *fault_cases()]]
        status = Path(f'/proc/{child.pid}/status').read_text().splitlines()
        peak = int(next(line for line in status if line.startswith('VmHWM:')).split()[1])
    finally:
        if child.poll() is None:
            child.terminate()
            try:
                child.wait(8)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
    times = sorted(r['ms'] for r in results)
    data = dict(model=model.name, repo=meta['id'], revision=meta['sha'], sha256=digest,
                bytes=model.stat().st_size, load_s=load, peak_mib=round(peak / 1024, 1),
                correct=sum(r['correct'] for r in results), n=len(results),
                valid=sum(r['valid'] for r in results), median_ms=statistics.median(times),
                p95_ms=times[math.ceil(len(times) * .95) - 1])
    print(json.dumps(data), flush=True)
    data.update(warmup=warm, results=results)
    (out / (model.stem + '.json')).write_text(json.dumps(data, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    directory = Path('build/onboard-llm').resolve()
    if len(sys.argv) > 1:
        output = Path(sys.argv[1])
        output.mkdir(parents=True)
    else:
        output = project_logs.new_run('llm')
    print(f'C logs: {output}', flush=True)
    executable = next(directory.glob('llama-*/llama-server'))
    sizes = {}
    for file in directory.glob("*-GGUF.json"):
        for item in json.loads(file.read_text())["siblings"]:
            sizes.setdefault(item["rfilename"], set()).add(item.get("size"))
    for idx, model in enumerate(sorted(directory.glob('*.gguf'))):
        deadline = time.monotonic() + 240
        while model.name in sizes and model.stat().st_size not in sizes[model.name]:
            if time.monotonic() > deadline:
                raise TimeoutError(model.name)
            time.sleep(2)
        evaluate(model, executable, output, 18160 + idx)
    if len(sys.argv) == 1:
        project_logs.finish(output)

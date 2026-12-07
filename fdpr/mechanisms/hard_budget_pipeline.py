from pathlib import Path
import importlib.util
import json
import subprocess
import sys

ROOT = Path(__file__).resolve().parent

def save(path, value):
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(value, indent=2))
    temp.replace(path)


def audit(record, inp, output, env):
    from certify_own_solution import R10, Packing, certify, load_contract
    spec = importlib.util.spec_from_file_location('timed_normalizer', R10/'normalize.py')
    normalizer = importlib.util.module_from_spec(spec); spec.loader.exec_module(normalizer)
    normalizer.external = lambda event, *a, **kw: (event, {})
    contract = load_contract(inp/'OrderData_need_3.csv', inp/'distance_need_1.csv')
    rejected = []
    candidates = sorted((r for r in record['received'] if r['timely'] and r['producer_cost'] is not None),
                        key=lambda r: r['producer_cost'])
    for number, item in enumerate(candidates):
        event = json.loads(Path(item['path']).read_text())
        try:
            if event['format'] == 'route_pool':
                solution = output/f'audit_{number}_solution.json'
                certificate = output/f'audit_{number}_certificate.json'
                save(solution, event['solution'])
                with (output/f'audit_{number}.log').open('wb') as log:
                    subprocess.run([sys.executable, str(ROOT/'certify_own_solution.py'),
                                    '--solution', str(solution), '--input-dir', str(inp),
                                    '--output', str(certificate)], env=env, stdout=log,
                                   stderr=subprocess.STDOUT, check=True)
                certified = json.loads(certificate.read_text())
            elif event['format'] == 'decoder_detail':
                normalized, numeric = normalizer.own(event, inp/'OrderData_need_3.csv', inp/'distance_need_1.csv')
                checked, geometry = certify(normalized, contract, Packing())
                certified = dict(status='passed', event=checked, audit=geometry,
                                 numeric=numeric, recomputed_cost=normalized['cost'])
            else:
                raise ValueError('Unsupported incumbent format')
            save(output/'BEST_CERTIFIED.json', certified)
            save(output/'BEST_TIMELY_EVENT.json', event)
            return dict(status='verified', cost=certified['recomputed_cost'], selected=item,
                        timely_candidates=len(candidates), rejected=rejected)
        except Exception as exc:
            rejected.append(dict(event=item['path'], error=f'{type(exc).__name__}: {exc}'))
    return dict(status='no_verified_incumbent', timely_candidates=len(candidates), rejected=rejected)


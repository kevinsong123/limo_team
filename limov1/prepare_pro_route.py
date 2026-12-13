"""Calculate a companion CSV with the reference optimizer in a temporary workspace."""

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import yaml

import robot_path
from race_route import validate_route_on_map


ROOT = Path(__file__).resolve().parent


def generate_route(map_yaml, destination):
    if destination.exists():
        validate_route_on_map(map_yaml, destination)
        return

    missing = robot_path.missing_modules()
    if robot_path.scipy_too_new():
        missing.append('scipy<1.16')
    if missing:
        raise ValueError(f'경로 생성 패키지가 필요합니다 ({", ".join(missing)}). '
                         f'처음 한 번 python3 {ROOT / "install_raceline.py"}를 실행하세요.')
    metadata = yaml.safe_load(map_yaml.read_text())
    if not isinstance(metadata, dict):
        raise ValueError(f'{map_yaml}: 지도 YAML 형식을 확인하세요.')
    image = map_yaml.parent / metadata['image']
    if not image.is_file():
        raise ValueError(f'지도 이미지를 찾을 수 없습니다: {image}')
    if image.suffix.lower() not in ('.pgm', '.png') or int(metadata.get('negate', 0)) != 0 \
            or abs(float(metadata['origin'][2])) > 1e-9:
        raise ValueError('원본 최적화기는 회전이 없는 일반 ROS PGM/PNG 지도를 사용합니다. '
                         '이 지도는 검증된 CSV를 --route로 지정하세요.')
    with tempfile.TemporaryDirectory(prefix='limo-pro-route-') as directory:
        work = Path(directory)
        for script in ('robot_path.py', 'global_path_maker.py', 'race_route.py'):
            shutil.copy2(ROOT / script, work / script)
        optimizer = work / 'Raceline-Optimization'
        shutil.copytree(ROOT / optimizer.name, optimizer,
                        ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
        shutil.copy2(image, work / f'track{image.suffix.lower()}')
        metadata['image'] = f'track{image.suffix.lower()}'
        staged_map = work / 'track.yaml'
        staged_map.write_text(yaml.safe_dump(metadata))
        env = dict(os.environ, LIMO_RACELINE_DIR=str(optimizer), MPLBACKEND='Agg',
                   OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
        code = ('import sys, robot_path; from race_route import validate_route_on_map; '
                'sys.exit(0 if robot_path.make(sys.argv[1], "track", '
                'validate=lambda csv: validate_route_on_map(sys.argv[1], csv)) else 1)')
        result = subprocess.run([sys.executable, '-u', '-c', code, str(staged_map)], cwd=work, env=env)
        generated = work / 'global_path.csv'
        if result.returncode or not generated.is_file():
            raise ValueError('원본 최적화기가 이 지도에서 검증된 한 바퀴 경로를 찾지 못했습니다.')
        validate_route_on_map(map_yaml, generated)
        with tempfile.NamedTemporaryFile(dir=destination.parent, prefix='.limo-route-', delete=False) as saved:
            temporary = Path(saved.name)
            try:
                with generated.open('rb') as source:
                    shutil.copyfileobj(source, saved)
                saved.flush()
                os.chmod(temporary, 0o644)
                try:
                    os.link(temporary, destination)
                except FileExistsError:
                    validate_route_on_map(map_yaml, destination)
            finally:
                temporary.unlink(missing_ok=True)
    print(f'경로 저장: {destination}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map', type=Path)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()
    try:
        generate_route(args.map, args.destination)
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
        parser.exit(1, f'경로 생성 중단: {exc}\n')


if __name__ == '__main__':
    main()

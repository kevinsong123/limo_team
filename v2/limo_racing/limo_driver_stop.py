"""Check or patch the known LIMO driver's zero-speed Twist handling."""
import argparse
import os
from pathlib import Path
import re
import shutil
from tempfile import NamedTemporaryFile


DEFAULT_SETUP = '/home/agilex/Documents/limo_basic_ws/install/setup.bash'
CALLBACK = re.compile(
    r'(^[ \t]*case MODE_ACKERMANN: \{\n)([ \t]+)double r = msg->linear.x / msg->angular.z;',
    re.MULTILINE,
)
STOP_CODE = (
    'if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z) ||',
    '    std::fabs(msg->linear.x) < 1e-6) {',
    '    setMotionCommand(0.0, 0.0, 0.0, 0.0);',
    '    break;',
    '}',
    'if (std::fabs(msg->angular.z) < 1e-6) {',
    '    setMotionCommand(msg->linear.x, 0.0, 0.0, 0.0);',
    '    break;',
    '}',
)


def driver_source():
    override = os.environ.get('LIMO_BASE_SOURCE')
    if override:
        return Path(override).expanduser().resolve()
    setup = Path(os.environ.get('LIMO_DRIVER_SETUP', DEFAULT_SETUP)).expanduser()
    source_root = setup.parent.parent / 'src'
    driver_path = 'limo_base/src/limo_driver.cpp'
    usual_paths = ['limo_basic/limo_ros2', 'limo_ros2', 'limo_ros', '.']
    candidates = [(source_root / path / driver_path).resolve() for path in usual_paths]
    found = {path for path in candidates if path.is_file()}
    if not found:
        found = {path.resolve() for path in source_root.glob(f'**/{driver_path}') if path.is_file()}
    if len(found) > 1:
        raise ValueError('Multiple limo_base source files found. Set LIMO_BASE_SOURCE to the actual driver.')
    return next(iter(found), candidates[0])


def replace_stop_code(source):
    if patched(source):
        return source

    def replace(match):
        indent = match[2]
        guards = ''.join(indent + line + '\n' for line in STOP_CODE)
        return match[1] + guards + indent + 'double r = msg->linear.x / msg->angular.z;'

    if len(list(CALLBACK.finditer(source))) != 1:
        raise ValueError('Expected exactly one original MODE_ACKERMANN Twist callback')
    updated = CALLBACK.sub(replace, source)
    if '#include <cmath>' not in source:
        header = '#include "limo_base/limo_driver.h"'
        if header not in updated:
            raise ValueError('Expected the original limo_base driver include')
        updated = updated.replace(header, f'{header}\n#include <cmath>', 1)
    return updated


def patched(source):
    lines = [line.strip() for line in source.splitlines()]
    target = ['case MODE_ACKERMANN: {', *(line.strip() for line in STOP_CODE),
              'double r = msg->linear.x / msg->angular.z;']
    return any(lines[i:i + len(target)] == target for i, line in enumerate(lines)
               if line == target[0])


def require_stop_fix():
    path = driver_source()
    if not path.is_file() or not patched(path.read_text()):
        raise ValueError(
            f'Twist hardware mode requires verified zero-speed handling in {path}. '
            'Apply the LIMO driver stop fix, rebuild limo_base, and restart the driver. '
            'Use --preview to verify planning first.')


def main():
    parser = argparse.ArgumentParser(description='Handle zero speed in the original LIMO Twist driver')
    parser.add_argument('--apply', action='store_true', help='Back up and patch the source file')
    args = parser.parse_args()
    path = driver_source()
    try:
        source = path.read_text()
        updated = replace_stop_code(source)
        if source == updated:
            print(f'Stop handling already present in {path}')
            return
        if not args.apply:
            print(f'Original Twist callback found in {path}. Use --apply to patch it.')
            return
        backup = path.with_name(path.name + '.before_limo_race')
        with backup.open('xb') as output, path.open('rb') as original:
            shutil.copyfileobj(original, output)
        with NamedTemporaryFile('w', dir=path.parent, delete=False) as output:
            output.write(updated)
        try:
            shutil.copymode(path, output.name)
            os.replace(output.name, path)
        finally:
            Path(output.name).unlink(missing_ok=True)
        print(f'Patched {path}. Backup: {backup}. Rebuild and restart limo_base.')
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()

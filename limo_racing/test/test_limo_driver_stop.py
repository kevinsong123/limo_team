from pathlib import Path

import pytest

from limo_racing.limo_driver_stop import driver_source, patched, replace_stop_code, require_stop_fix


DRIVER = '''#include "limo_base/limo_driver.h"
void callback() {
    switch (motion_mode_) {
        case MODE_ACKERMANN: {
            double r = msg->linear.x / msg->angular.z;
            send(r);
            break;
        }
    }
}
'''


def test_patcher_only_inserts_stop_handling_in_known_ackermann_branch():
    updated = replace_stop_code(DRIVER)
    assert patched(updated)
    assert updated.count('#include <cmath>') == 1
    assert updated.index('setMotionCommand(0.0, 0.0, 0.0, 0.0)') < updated.index('double r =')
    assert 'send(r);' in updated
    assert replace_stop_code(updated) == updated
    with pytest.raises(ValueError, match='exactly one'):
        replace_stop_code(DRIVER.replace('MODE_ACKERMANN', 'MODE_FOUR_DIFF'))


def test_real_twist_gate_rejects_unpatched_driver_source(monkeypatch, tmp_path):
    source = tmp_path / 'limo_driver.cpp'
    monkeypatch.setenv('LIMO_BASE_SOURCE', str(source))
    assert driver_source() == Path(source)
    source.write_text(DRIVER)
    with pytest.raises(ValueError, match='zero-speed handling'):
        require_stop_fix()
    source.write_text(replace_stop_code(DRIVER))
    require_stop_fix()

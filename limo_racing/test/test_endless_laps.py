"""ROS-independent checks for cyclic lap state and no finish-line stop."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from limo_racing.common import nearest_forward_index


def _controller_class_ast():
    src=Path(__file__).resolve().parents[1] / 'limo_racing' / 'controller_node.py'
    tree=ast.parse(src.read_text())
    return next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name=='LiveController')


def test_finish_does_not_disable_driving():
    klass=_controller_class_ast()
    tick=next(node for node in klass.body if isinstance(node, ast.FunctionDef) and node.name=='tick')
    text=ast.unparse(tick)
    assert 'self._lap_done()' in text
    assert 'self.laps_completed += 1' in text
    assert 'self.steps = 0' in text
    assert 'self.enable = False' not in text
    assert 'self.done = True' not in text
    assert "'LAP COMPLETE: vehicle stopped.'" not in text


def test_full_lap_trigger_can_rearm_for_next_lap():
    klass=_controller_class_ast()
    method=next(node for node in klass.body if isinstance(node, ast.FunctionDef) and node.name=='_lap_done')
    # Extract only the pure progress function, without importing ROS.
    mod=ast.fix_missing_locations(ast.Module(body=[method],type_ignores=[]))
    scope={'np':np,'nearest_forward_index':nearest_forward_index}
    exec(compile(mod,'<lap-progress>','exec'),scope)
    n=600
    angles=np.linspace(0,2*math.pi,n,endpoint=False)
    path=np.column_stack((4*np.cos(angles),4*np.sin(angles)))
    obj=SimpleNamespace(global_path=path,pose=None,global_nearest=None,
                        start_xy=path[0].copy(),steps=0,
                        get_parameter=lambda name:SimpleNamespace(value={'finish_fraction':.90,'finish_near':.75}[name]))
    lap_count=0
    for i in range(2*n+40):
        obj.pose=np.r_[path[i%n],0.]
        if scope['_lap_done'](obj):
            lap_count+=1
            obj.steps=0
    assert lap_count==2

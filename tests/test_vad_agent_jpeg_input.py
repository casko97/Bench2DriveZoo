"""VAD must see the same compression while driving as in its training data."""
import ast
from pathlib import Path
import types

import cv2
import numpy as np

SOURCE = Path(__file__).resolve().parents[1] / 'team_code/vad_b2d_agent.py'
CAMERAS = ['CAM_FRONT', 'CAM_FRONT_LEFT', 'CAM_FRONT_RIGHT', 'CAM_BACK', 'CAM_BACK_LEFT', 'CAM_BACK_RIGHT']


def agent_functions():
    """Load only the two functions; importing the agent needs CARLA."""
    import math
    tree = ast.parse(SOURCE.read_text())
    wanted = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name in ('tick', 'jpeg_roundtrip')]
    names = {'cv2': cv2, 'np': np, 'math': math}
    exec(compile(ast.Module(body=wanted, type_ignores=[]), str(SOURCE), 'exec'), names)
    return names


def test_model_images_match_the_original_agents_compression():
    image = np.random.RandomState(0).randint(0, 255, (48, 64, 4), dtype=np.uint8)
    data = {name: (1, image) for name in CAMERAS}
    data.update(GPS=(1, np.zeros(3)), SPEED=(1, {'speed': 0.}), IMU=(1, np.zeros(7)))
    planner = types.SimpleNamespace(run_step=lambda pos: (pos, 4))
    agent = types.SimpleNamespace(step=0, save_path=None, gps_to_location=lambda gps: gps, _route_planner=planner)
    result = agent_functions()['tick'](agent, data)
    raw = cv2.cvtColor(image[:, :, :3], cv2.COLOR_BGR2RGB)
    expected = cv2.imdecode(cv2.imencode('.jpg', raw, [int(cv2.IMWRITE_JPEG_QUALITY), 20])[1], cv2.IMREAD_COLOR)
    for name in CAMERAS:
        assert np.array_equal(result['imgs'][name], expected)
        assert np.array_equal(result['raw_imgs'][name], raw)

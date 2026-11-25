import numpy as np
import pytest

from feedback_pipeline.vad_input_comparison import agent_matrix_literals


def test_reads_literal_camera_matrices(tmp_path):
    source = tmp_path / 'agent.py'
    source.write_text("class Agent:\n    def setup(self):\n        self.lidar2img = {'CAM_FRONT': np.array([[1., -2.], [3., 4.]])}\n")
    matrices = agent_matrix_literals(source, 'lidar2img')
    assert np.array_equal(matrices['CAM_FRONT'], [[1., -2.], [3., 4.]])


def test_rejects_executable_matrix_expressions(tmp_path):
    source = tmp_path / 'agent.py'
    source.write_text("class Agent:\n    def setup(self):\n        self.lidar2img = {'CAM_FRONT': dangerous()}\n")
    with pytest.raises(ValueError, match='unexpected expression'):
        agent_matrix_literals(source, 'lidar2img')

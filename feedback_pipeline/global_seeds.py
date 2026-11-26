"""Optional process-level seeds for controlled feedback experiments."""
import os
import random


def seed_feedback_process(value):
    """Seed process RNGs before loading the evaluator or model.

    PYTHONHASHSEED must already have been set before interpreter startup by
    the launcher. This does not guarantee deterministic GPU or CARLA behavior.
    """
    if not isinstance(value, str) or not value.isascii() or not value.isdecimal():
        raise ValueError('FEEDBACK_RANDOM_SEED must be an integer in [0, 4294967295]')
    seed = int(value)
    if seed > 4294967295:
        raise ValueError('FEEDBACK_RANDOM_SEED must be an integer in [0, 4294967295]')
    if os.environ.get('PYTHONHASHSEED') != str(seed):
        raise ValueError('PYTHONHASHSEED must equal FEEDBACK_RANDOM_SEED before Python starts')
    import numpy as np
    import torch
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    torch.cuda.manual_seed_all(seed)
    torch.backends.cudnn.benchmark = False
    torch.backends.cudnn.deterministic = True
    return seed

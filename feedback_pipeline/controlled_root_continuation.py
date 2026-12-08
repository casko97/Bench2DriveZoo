"""Check the compared observations of a controlled root continuation."""


def require_matching_continuation(summary, expected_frames):
    fields = ('triggerer_equal_frames', 'physics_equal_frames', 'provider_equal_frames',
              'drive_distance_equal_frames', 'timeout_semantic_equal_frames',
              'criterion_semantic_equal_frames', 'scenario_sequence_equal_frames', 'route_root_equal_frames')
    if (type(expected_frames) is not int or expected_frames <= 0 or not isinstance(summary, dict) or
            type(summary.get('frames')) is not int or summary['frames'] != expected_frames or
            any(type(summary.get(field)) is not int or summary[field] != expected_frames for field in fields) or
            summary.get('background_road_exact') is not True):
        raise ValueError('controlled continuation observations differ or are incomplete')

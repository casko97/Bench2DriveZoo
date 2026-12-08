"""VAD input bridge for the controlled camera/navigation reconstruction probe."""
from pathlib import Path


def input_from_capture(snapshot, cameras, navigation, cv2, np):
    """Read only the already persisted observations for this exact world frame."""
    frame = snapshot.frame
    if not cameras.targets or cameras.targets[-1]['frame'] != frame:
        raise ValueError('camera capture is not aligned to the world frame')
    if not navigation.rows or navigation.rows[-1]['frame'] != frame:
        raise ValueError('navigation capture is not aligned to the world frame')
    row = navigation.rows[-1]
    result = {}
    for name in cameras.names:
        path = Path(cameras.output) / name / ('%010d.png' % frame)
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        spec = cameras.configs[name]
        if image is None or image.shape != (spec['height'], spec['width'], 3):
            raise ValueError('missing or invalid camera observation: ' + name)
        result[name] = (frame, cv2.cvtColor(image, cv2.COLOR_BGR2BGRA))
    for name in ('GPS', 'IMU'):
        if row[name]['frame'] != frame:
            raise ValueError('navigation measurement is not aligned: ' + name)
        result[name] = (frame, np.asarray(row[name]['values'], dtype=np.float64))
    result['SPEED'] = (frame, {'speed': np.float64(row['speed_mps'])})
    return result


def validate_applied_decisions(decisions, actions, navigation_rows):
    """Check that each continuation action came from the immediately preceding frame."""
    if not actions or len(decisions) != len(navigation_rows) - 1:
        raise ValueError('incomplete VAD decision history')
    if [row['frame'] for row in decisions] != [row['frame'] for row in navigation_rows[:-1]]:
        raise ValueError('VAD decisions and observation frames differ')
    prefix_count = sum(row['phase'] == 'prefix' for row in navigation_rows)
    if prefix_count < 1 or len(actions) != len(navigation_rows) - prefix_count:
        raise ValueError('unexpected continuation length')
    if ([row['phase'] for row in navigation_rows] !=
            ['prefix'] * prefix_count + ['continuation'] * len(actions)):
        raise ValueError('unexpected observation phases')
    if actions != [row['action'] for row in decisions[prefix_count - 1:]]:
        raise ValueError('applied controls differ from VAD decisions')


def validate_boundary_navigation(source, replay, frame, phase='prefix'):
    if (phase not in ('prefix', 'continuation') or source['phase'] != phase or replay['phase'] != phase or replay['frame'] != frame or
            any(source[name]['values'] != replay[name]['values'] for name in ('GPS', 'IMU')) or
            source['speed_mps'] != replay['speed_mps']):
        raise ValueError('PDM boundary navigation differs from the VAD source')


def journalable_vad_control(action):
    """Keep the automatic gearbox's observed gear out of a requested command."""
    fields = {'throttle', 'steer', 'brake', 'hand_brake', 'reverse', 'manual_gear_shift', 'gear'}
    if not isinstance(action, dict) or set(action) != fields or action['manual_gear_shift'] is not False:
        raise ValueError('expected a complete VAD control using automatic gears')
    return {key: value for key, value in action.items() if key != 'gear'}


def validate_vad_prefix_decisions(decisions, journal_frames, navigation_rows):
    """Check every VAD-driven prefix tick against the preceding sensor frame."""
    count = len(journal_frames)
    if count < 2 or len(decisions) < count or len(navigation_rows) < count:
        raise ValueError('incomplete VAD prefix')
    for index in range(1, count):
        prior = decisions[index - 1]
        if (prior['frame'] != navigation_rows[index - 1]['frame'] or
                journal_frames[index]['control'] != journalable_vad_control(prior['action'])):
            raise ValueError('VAD prefix action does not match the previous observation')

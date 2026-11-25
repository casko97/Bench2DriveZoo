"""Select a bounded source window after a rolling checkpoint trigger."""
import math


def select_event_window(frames, checkpoint_frame, trigger_frame, history_ticks, continuation_ticks):
    if (not frames or any(type(value) is not int for value in
                          (checkpoint_frame, trigger_frame, history_ticks, continuation_ticks)) or
            history_ticks < 0 or continuation_ticks < 1):
        raise ValueError('valid frames and nonnegative history and positive continuation are required')
    numbers = [frame.frame_number for frame in frames]
    times = [frame.simulation_time_seconds for frame in frames]
    if (any(type(number) is not int or number < 0 for number in numbers) or
            any(type(value) not in (int, float) or not math.isfinite(value) for value in times) or
            any(b != a + 1 for a, b in zip(numbers, numbers[1:])) or
            any(b <= a for a, b in zip(times, times[1:]))):
        raise ValueError('source frames must be consecutive with increasing timestamps')
    if checkpoint_frame not in numbers or trigger_frame not in numbers:
        raise ValueError('checkpoint or trigger frame is missing')
    anchor_index, trigger_index = numbers.index(checkpoint_frame), numbers.index(trigger_frame)
    if trigger_index < anchor_index:
        raise ValueError('trigger precedes checkpoint')
    start, end = anchor_index - history_ticks, anchor_index + continuation_ticks
    if start < 0 or end >= len(frames) or trigger_index > end:
        raise ValueError('insufficient history or continuation around checkpoint')
    return frames[start:end + 1], frames[start:anchor_index], frames[anchor_index], frames[trigger_index]

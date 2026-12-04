"""Capture raw batch responses for a dedicated provider experiment only."""


def _transform(value):
    if value is None:
        return None
    return {'location': [value.location.x, value.location.y, value.location.z],
            'rotation': [value.rotation.pitch, value.rotation.yaw, value.rotation.roll]}


def correlate_batch_responses(commands, responses, returned_ids):
    """Associate raw response indices with returned IDs; never infer missing actors."""
    if (not isinstance(commands, list) or not isinstance(responses, list) or len(commands) != len(responses) or
            not isinstance(returned_ids, list) or any(type(ident) is not int or ident <= 0 for ident in returned_ids) or
            len(set(returned_ids)) != len(returned_ids)):
        raise ValueError('invalid commands, responses or returned actor IDs')
    successful, output = set(), []
    for index, response in enumerate(responses):
        if (not isinstance(response, dict) or set(response) != {'actor_id', 'error'} or
                type(response['actor_id']) is not int or not isinstance(response['error'], str)):
            raise ValueError('invalid batch response')
        ident, error = response['actor_id'], response['error']
        if not error:
            if ident <= 0 or ident in successful:
                raise ValueError('invalid or duplicate successful actor ID')
            successful.add(ident)
        output.append({'command_index': index, 'actor_id': None if error else ident,
                       'error': error, 'returned': False if error else ident in returned_ids})
    if not set(returned_ids).issubset(successful):
        raise ValueError('returned actor lacks a successful response')
    return output


class BatchClientProbe:
    """Forward client methods and record explicitly routed batch calls.

    This proxy adds reads and can affect timing. It is not complete benchmark
    instrumentation or a supported replacement for the CARLA Client.
    """
    def __init__(self, client, context):
        self.client, self.context = client, context
        self.calls = []

    def __getattr__(self, name):
        return getattr(self.client, name)

    def apply_batch_sync(self, batch, do_tick=False):
        before = self.context()
        commands = [{'type': type(command).__name__, 'transform': _transform(getattr(command, 'transform', None))}
                    for command in batch]
        row = {'frame_before': before, 'do_tick': do_tick, 'commands': commands}
        self.calls.append(row)
        try:
            responses = self.client.apply_batch_sync(batch, do_tick)
            row['responses'] = [{'actor_id': response.actor_id, 'error': str(response.error)} for response in responses]
            row['frame_after'] = self.context()
            return responses
        except Exception as exc:
            row['error'] = {'type': type(exc).__name__, 'message': str(exc)}
            row['frame_after'] = self.context()
            raise

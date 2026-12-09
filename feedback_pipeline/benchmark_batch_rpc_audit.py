"""Summarize observed CARLA batch calls; no simulator replay assertion."""
from collections import defaultdict, Counter


def audit_batch_rpc(records):
    groups = defaultdict(lambda: {'begin': [], 'end': []})
    for row in records:
        kind = row.get('kind')
        if kind in ('batch_rpc_begin', 'batch_rpc_end'):
            groups[row.get('call_id')]['begin' if kind.endswith('begin') else 'end'].append(row)
    results = []
    counts = Counter()
    for call_id, pair in groups.items():
        item = {'call_id': call_id, 'begin_count': len(pair['begin']), 'end_count': len(pair['end'])}
        if len(pair['begin']) == len(pair['end']) == 1:
            begin, end = pair['begin'][0], pair['end'][0]
            commands, responses = begin.get('commands'), end.get('responses')
            item.update(start_frame=begin.get('frame'), end_frame=end.get('frame'), do_tick=begin.get('do_tick'),
                        command_count=len(commands) if isinstance(commands, list) else None,
                        response_count=len(responses) if isinstance(responses, list) else None,
                        error=end.get('error'))
            unsupported = []
            if isinstance(commands, list):
                for index, command in enumerate(commands):
                    if not isinstance(command, dict):
                        unsupported.append(index)
                        continue
                    counts[command.get('type', '<missing>')] += 1
                    if command.get('unsupported') or any(
                            not isinstance(child, dict) or child.get('unsupported')
                            for child in command.get('do_after', [])):
                        unsupported.append(index)
            item['unsupported_command_indices'] = unsupported
            item['recorded_commands_and_responses'] = (
                isinstance(commands, list) and isinstance(responses, list) and
                len(commands) == len(responses) and not unsupported and
                type(begin.get('do_tick')) is bool and end.get('error') is None)
            item['failed_response_indices'] = [i for i, response in enumerate(responses)
                                               if response.get('error')] if isinstance(responses, list) else None
        results.append(item)
    paired = all(item['begin_count'] == item['end_count'] == 1 for item in results)
    capture_complete = bool(results) and paired and all(
        item.get('recorded_commands_and_responses') is True for item in results)
    return {'scope': 'observed Python batch calls only; does not establish exact server timing or complete lifecycle coverage',
            'calls': len(results), 'all_paired': paired, 'recorded_batch_fields_complete': capture_complete, 'command_types': dict(counts),
            'batches': sorted(results, key=lambda x: (x['call_id'] is None, x['call_id']))}

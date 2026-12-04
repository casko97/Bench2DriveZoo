"""Summarize bounded observations of the corrected provider batch path."""
from collections import Counter


def summarize_provider_batch_fix(records):
    begins, ends, parents, parent_ends = {}, {}, {}, {}
    for row in records:
        kind = row.get('kind')
        if kind in ('provider_batch_fix_begin', 'provider_batch_fix_end'):
            target = begins if kind.endswith('_begin') else ends
            ident = row.get('call_id')
            if type(ident) is not int or ident in target:
                raise ValueError('invalid or duplicate fixed batch call ID')
            target[ident] = row
        elif kind in ('provider_mutation_begin', 'provider_mutation_end'):
            target = parents if kind.endswith('_begin') else parent_ends
            ident = row.get('call_id')
            if type(ident) is not int or ident in target:
                raise ValueError('invalid or duplicate provider call ID')
            target[ident] = row
    counts, calls = Counter(), []
    for ident in sorted(begins.keys() & ends.keys()):
        begin, end = begins[ident], ends[ident]
        parent = begin.get('parent_call_id')
        if (type(parent) is not int or parent != end.get('parent_call_id') or parent not in parents or
                parent not in parent_ends or parents[parent].get('method') != 'request_new_batch_actors' or
                parent_ends[parent].get('method') != 'request_new_batch_actors' or
                not (parents[parent]['sequence'] < begin['sequence'] < end['sequence'] < parent_ends[parent]['sequence']) or
                begin.get('thread_id') != end.get('thread_id')):
            raise ValueError('fixed batch and provider call boundaries do not match')
        columns = [begin.get('commands'), end.get('responses'), end.get('returned_actors'),
                   end.get('completed_registrations')]
        complete = all(isinstance(value, dict) and value.get('truncated') is False and
                       isinstance(value.get('items'), list) and value.get('count') == len(value['items'])
                       for value in columns)
        counts['calls'] += 1
        counts['method_errors'] += end.get('method_error') is not None
        counts['incomplete_observations'] += not complete
        row = {'call_id': ident, 'parent_call_id': parent, 'frame_before': begin.get('frame'),
               'frame_after': end.get('frame'), 'tick': begin.get('tick'),
               'complete_observation': complete, 'method_error': end.get('method_error'),
               'mapping_valid': None, 'successful_ids_not_returned': None,
               'blueprint_details_complete': None}
        details = begin.get('blueprint_details')
        if details is not None:
            command_count = begin.get('commands', {}).get('count') if isinstance(begin.get('commands'), dict) else None
            items = details.get('items') if isinstance(details, dict) else None
            detail_complete = (isinstance(items, list) and details.get('count') == command_count and
                               details.get('count') == len(items) and details.get('truncated') is False)
            if detail_complete:
                for item in items:
                    attrs = item.get('attributes') if isinstance(item, dict) else None
                    if (not isinstance(item, dict) or not isinstance(item.get('id'), str) or
                            type(item.get('autopilot')) is not bool or type(item.get('traffic_manager_port')) is not int or
                            not isinstance(attrs, dict) or not isinstance(attrs.get('items'), list) or
                            attrs.get('truncated') is not False or attrs.get('count') != len(attrs['items']) or
                            any(not isinstance(a, dict) or not isinstance(a.get('id'), str) or
                                a.get('type') not in ('Bool', 'Int', 'Float', 'String', 'RGBColor') or
                                'value' not in a or type(a.get('is_modifiable')) is not bool
                                for a in attrs['items'])):
                        detail_complete = False
                        break
            row['blueprint_details_complete'] = detail_complete
            counts['incomplete_blueprint_details'] += not detail_complete
        if complete:
            commands, responses, actors, registered = [value['items'] for value in columns]
            if len(commands) != len(responses):
                raise ValueError('batch command and response counts differ')
            successes = {}
            for index, response in enumerate(responses):
                if (not isinstance(response, dict) or type(response.get('actor_id')) is not int or
                        not isinstance(response.get('error'), str)):
                    raise ValueError('malformed batch response')
                if response['error']:
                    counts['failed_responses'] += 1
                else:
                    actor_id = response['actor_id']
                    if actor_id <= 0 or actor_id in successes:
                        raise ValueError('invalid successful batch actor ID')
                    successes[actor_id] = index
                    counts['successful_responses'] += 1
            actor_ids = [actor['id'] for actor in actors if actor is not None]
            if (any(type(actor_id) is not int for actor_id in actor_ids) or len(actor_ids) != len(set(actor_ids)) or
                    not set(actor_ids).issubset(successes)):
                raise ValueError('returned actors do not match successful responses')
            registration_pairs = [(item['actor_id'], item['command_index']) for item in registered]
            expected_pairs = [(actor_id, successes[actor_id]) for actor_id in actor_ids]
            row['mapping_valid'] = registration_pairs == expected_pairs
            row['successful_ids_not_returned'] = sorted(set(successes) - set(actor_ids))
            counts['returned_actors'] += len(actor_ids)
            counts['successful_ids_not_returned'] += len(row['successful_ids_not_returned'])
            counts['invalid_mappings'] += not row['mapping_valid']
        calls.append(row)
    return {'scope': 'bounded corrected provider batch observations', 'replayable_journal': False,
            'counts': dict(counts), 'unmatched_begin_ids': sorted(begins.keys() - ends.keys()),
            'unmatched_end_ids': sorted(ends.keys() - begins.keys()), 'calls': calls,
            'limitations': ['Python-visible responses and registration are not a complete lifecycle journal',
                'blueprints and autopilot settings cover only the corrected provider batch path',
                'frame reads are not atomic and instrumentation may affect timing']}

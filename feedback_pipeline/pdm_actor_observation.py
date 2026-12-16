"""Observe the vehicles passed to Garage's route-obstacle policy."""


class VehicleInputObserver:
    def __init__(self, method):
        self.method = method
        self.samples = []

    def __call__(self, target_speed, ego_speed, route_waypoints, list_vehicles, route_points):
        actors = sorted(({'id': int(actor.id), 'type': str(actor.type_id)} for actor in list_vehicles),
                        key=lambda item: item['id'])
        if len({item['id'] for item in actors}) != len(actors):
            raise ValueError('duplicate vehicle in PDM input')
        self.samples.append(actors)
        return self.method(target_speed, ego_speed, route_waypoints, list_vehicles, route_points)


def single_walker_forecast(samples, has_scenario_entries):
    """Return the step's forecast, or None when PDM skipped it.

    PDM-Lite skips all forecasts while it overtakes on a path it found clear.
    Only its obstacle scenario entries can cause that.
    """
    if not samples and has_scenario_entries:
        return None
    if len(samples) != 1:
        raise RuntimeError('diagnostic PDM walker forecast missing or ambiguous')
    return samples[0]


class WalkerForecastObserver:
    """Observe Garage's actual walker forecast without modifying its result."""
    def __init__(self, method):
        self.method = method
        self.samples = []

    def __call__(self, actors, ego_location, future_frames):
        available = sorted(({'id': int(actor.id), 'type': str(actor.type_id)}
                            for actor in actors.filter('*walker*')), key=lambda item: item['id'])
        if len({item['id'] for item in available}) != len(available):
            raise ValueError('duplicate walker in PDM input')
        result = self.method(actors, ego_location, future_frames)
        if not isinstance(result, tuple) or len(result) != 2:
            raise ValueError('unexpected PDM walker forecast result')
        boxes, ids = result
        if (len(boxes) != len(ids) or len(set(ids)) != len(ids) or
                any(type(ident) is not int or ident not in {item['id'] for item in available} for ident in ids)):
            raise ValueError('invalid PDM walker forecast identities')
        self.samples.append({'available_walkers': available, 'forecast_walker_ids': list(ids),
                             'forecast_lengths': [len(sequence) for sequence in boxes]})
        return result

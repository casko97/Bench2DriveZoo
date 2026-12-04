"""Opt-in, source-guarded correction of provider batch registration.

This substitutes the verified batch request path when explicitly enabled. It
does not make actor spawning or checkpoints atomic.
"""
import ast
import functools
import hashlib
import inspect
import textwrap
from .benchmark_provider_trace import MAX_ITEMS

_EXPECTED_HANDLE = '''
def handle_actor_batch(batch, tick=True):
    sync_mode = CarlaDataProvider.is_sync_mode()
    actors = []
    if CarlaDataProvider._client:
        responses = CarlaDataProvider._client.apply_batch_sync(batch, sync_mode and tick)
    else:
        raise ValueError("class member 'client'' not initialized yet")
    if not tick:
        pass
    elif CarlaDataProvider.is_runtime_init_mode():
        CarlaDataProvider._world.wait_for_tick()
    elif sync_mode:
        CarlaDataProvider._world.tick()
    else:
        CarlaDataProvider._world.wait_for_tick()
    actor_ids = [r.actor_id for r in responses if not r.error]
    for r in responses:
        if r.error:
            print("WARNING: Not all actors were spawned")
            break
    actors = list(CarlaDataProvider._world.get_actors(actor_ids))
    return actors
'''

_EXPECTED_REQUEST = '''
def request_new_batch_actors(model, amount, spawn_points, autopilot=False,
                             random_location=False, rolename='scenario', attribute_filter=None, tick=True):
    SpawnActor = carla.command.SpawnActor
    SetAutopilot = carla.command.SetAutopilot
    FutureActor = carla.command.FutureActor
    CarlaDataProvider.generate_spawn_points()
    batch = []
    for i in range(amount):
        blueprint = CarlaDataProvider.create_blueprint(model, rolename, attribute_filter=attribute_filter)
        if random_location:
            if CarlaDataProvider._spawn_index >= len(CarlaDataProvider._spawn_points):
                print("No more spawn points to use. Spawned {} actors out of {}".format(i + 1, amount))
                break
            else:
                spawn_point = CarlaDataProvider._spawn_points[CarlaDataProvider._spawn_index]
                CarlaDataProvider._spawn_index += 1
        else:
            try:
                spawn_point = spawn_points[i]
            except IndexError:
                print("The amount of spawn points is lower than the amount of vehicles spawned")
                break
        if spawn_point:
            batch.append(SpawnActor(blueprint, spawn_point).then(
                SetAutopilot(FutureActor, autopilot, CarlaDataProvider._traffic_manager_port)))
    actors = CarlaDataProvider.handle_actor_batch(batch, tick)
    for actor, command in zip(actors, batch):
        if actor is None:
            continue
        CarlaDataProvider._carla_actor_pool[actor.id] = actor
        CarlaDataProvider.register_actor(actor, command.transform)
    return actors
'''


def _shape(source):
    tree = ast.parse(textwrap.dedent(source))
    if len(tree.body) != 1 or not isinstance(tree.body[0], ast.FunctionDef):
        raise ValueError('expected one provider method')
    function = tree.body[0]
    if function.decorator_list and (len(function.decorator_list) != 1 or
            not isinstance(function.decorator_list[0], ast.Name) or function.decorator_list[0].id != 'staticmethod'):
        raise ValueError('unexpected provider method decorator')
    function.decorator_list = []
    if (function.body and isinstance(function.body[0], ast.Expr) and
            isinstance(function.body[0].value, ast.Constant) and isinstance(function.body[0].value.value, str)):
        function.body.pop(0)
    return ast.dump(tree, include_attributes=False)


def _verify(method, expected):
    if hasattr(method, '__wrapped__') or getattr(method, '_feedback_provider_batch_fix', False):
        raise ValueError('provider method is already wrapped')
    try:
        source = inspect.getsource(method)
        matches = _shape(source) == _shape(expected)
    except (OSError, TypeError, SyntaxError, IndentationError) as exc:
        raise ValueError('cannot verify provider method source') from exc
    if not matches:
        raise ValueError('provider method differs from the verified protocol')
    return hashlib.sha256(source.encode('utf-8')).hexdigest()


def command_pairs(batch, responses, actors):
    """Resolve each returned actor to its own successful response index."""
    if len(responses) != len(batch):
        raise ValueError('batch response count differs from command count')
    by_id = {}
    for index, response in enumerate(responses):
        if not response.error:
            ident = response.actor_id
            if type(ident) is not int or ident <= 0 or ident in by_id:
                raise ValueError('invalid or duplicate successful batch actor ID')
            by_id[ident] = batch[index]
    pairs, seen = [], set()
    for actor in actors:
        if actor is None:
            continue
        ident = actor.id
        if type(ident) is not int or ident in seen or ident not in by_id:
            raise ValueError('returned actor lacks a unique successful response')
        seen.add(ident)
        pairs.append((actor, by_id[ident]))
    return pairs


def install(provider, carla_module, observer=None):
    """Install the corrected path only for the exact verified local provider."""
    original = provider.request_new_batch_actors
    hashes = {'request_sha256': _verify(original, _EXPECTED_REQUEST),
              'handler_sha256': _verify(provider.handle_actor_batch, _EXPECTED_HANDLE)}

    @functools.wraps(original)
    def request(model, amount, spawn_points, autopilot=False, random_location=False,
                rolename='scenario', attribute_filter=None, tick=True):
        spawn_actor = carla_module.command.SpawnActor
        set_autopilot = carla_module.command.SetAutopilot
        future_actor = carla_module.command.FutureActor
        provider.generate_spawn_points()
        batch, blueprint_details = [], []
        for i in range(amount):
            blueprint = provider.create_blueprint(model, rolename, attribute_filter=attribute_filter)
            if random_location:
                if provider._spawn_index >= len(provider._spawn_points):
                    print('No more spawn points to use. Spawned {} actors out of {}'.format(i + 1, amount))
                    break
                else:
                    spawn_point = provider._spawn_points[provider._spawn_index]
                    provider._spawn_index += 1
            else:
                try:
                    spawn_point = spawn_points[i]
                except IndexError:
                    print('The amount of spawn points is lower than the amount of vehicles spawned')
                    break
            if spawn_point:
                batch.append(spawn_actor(blueprint, spawn_point).then(
                    set_autopilot(future_actor, autopilot, provider._traffic_manager_port)))
                if observer is not None and len(blueprint_details) < MAX_ITEMS:
                    blueprint_details.append(observer.blueprint(blueprint, autopilot, provider._traffic_manager_port))

        # Equivalent to the source-verified handler, with the response list
        # retained for registration. Other provider callers remain untouched.
        details = {'items': blueprint_details, 'count': len(batch), 'truncated': len(batch) > len(blueprint_details)}
        token = observer.begin(batch, tick, details) if observer is not None else None
        responses, actors, pairs, error = None, None, None, None
        completed = []
        try:
            sync_mode = provider.is_sync_mode()
            if provider._client:
                responses = provider._client.apply_batch_sync(batch, sync_mode and tick)
            else:
                raise ValueError("class member 'client'' not initialized yet")
            if not tick:
                pass
            elif provider.is_runtime_init_mode():
                provider._world.wait_for_tick()
            elif sync_mode:
                provider._world.tick()
            else:
                provider._world.wait_for_tick()
            actor_ids = [response.actor_id for response in responses if not response.error]
            for response in responses:
                if response.error:
                    print('WARNING: Not all actors were spawned')
                    break
            actors = list(provider._world.get_actors(actor_ids))
            pairs = command_pairs(batch, responses, actors)
            for actor, command in pairs:
                provider._carla_actor_pool[actor.id] = actor
                provider.register_actor(actor, command.transform)
                completed.append((actor, command))
            return actors
        except BaseException as exc:
            error = {'type': type(exc).__name__, 'message': str(exc)}
            raise
        finally:
            if observer is not None:
                observer.end(token, batch, responses, actors, completed, error)

    request._feedback_provider_batch_fix = True
    provider.request_new_batch_actors = staticmethod(request)
    return hashes

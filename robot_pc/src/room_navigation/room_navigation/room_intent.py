"""Interpret a room command before looking up coordinates in the local catalog."""
from dataclasses import dataclass
import json
import re
from urllib.request import Request, urlopen


CUBE = 'зелёный куб'


@dataclass(frozen=True)
class Mission:
    room: str
    action: str
    target: str | None = None

    def as_intent(self):
        """Use the model's field names for the validated command and its context."""
        return {'action': self.action, 'room': self.room, 'object': self.target}


def request_json(url, model, name, properties, messages):
    schema = {'type': 'object', 'properties': properties, 'required': list(properties),
              'additionalProperties': False}
    payload = {'model': model, 'temperature': 0, 'messages': messages,
               'response_format': {'type': 'json_schema', 'json_schema': {
                   'name': name, 'strict': True, 'schema': schema}}}
    request = Request(url.rstrip('/') + '/chat/completions', data=json.dumps(payload).encode(),
                      headers={'Content-Type': 'application/json'})
    with urlopen(request, timeout=30) as response:
        try:
            content = json.load(response)['choices'][0]['message']['content']
            value = json.loads(content)
        except (ValueError, KeyError, IndexError, TypeError) as exc:
            raise OSError('Некорректный JSON от модельного сервера') from exc
    if not isinstance(value, dict) or set(value) != set(properties):
        raise OSError('Ответ модели не соответствует схеме ' + name)
    return value


def parse_mission(text, rooms, previous, mode, model_url, model_name, *, search=False,
                  any_object=False):
    if mode == 'llm':
        actions = ['go', 'find', 'clarify'] if search else ['go', 'clarify']
        properties = {'action': {'type': 'string', 'enum': actions},
                      'room': {'enum': [*rooms, None]},
                      'object': {'type': ['string', 'null']}}
        catalog = {key: spec['aliases'] for key, spec in rooms.items()}
        rules = ('Преобразуй одну команду в JSON. go — поехать, object=null. '
                 'find — найти конкретный видимый предмет, object — краткое название с признаками. '
                 'Для отрицаний, нескольких заданий, неизвестной комнаты, неподдерживаемой '
                 'или двусмысленной команды верни clarify с room=null и object=null. '
                 'Поездка в комнату для поиска одного предмета — одно задание find. '
                 'Не придумывай комнату или предмет. Учитывай предыдущее задание только '
                 'при явной ссылке пользователя. ')
        if not search:
            rules += 'Доступны только поездки. '
        elif not any_object:
            rules += 'Для поиска поддерживается только зелёный куб, object="зелёный куб". '
        if search and previous and previous.action == 'find':
            rules += ('Просьба проверить другую комнату без указания нового предмета '
                      '(«теперь проверь в …», «поищи ещё в …») — явное продолжение поиска. '
                      'В этом случае верни action="find", room из новой команды, '
                      'а object скопируй из previous.object со всеми признаками. '
                      'Обычная поездка в другую комнату остаётся go. ')
        context = {'rooms': catalog, 'previous': previous.as_intent() if previous else None}
        intent = request_json(model_url, model_name, 'room_mission', properties, [
            {'role': 'system', 'content': rules + json.dumps(context, ensure_ascii=False)},
            {'role': 'user', 'content': text}])
        room, action, target = intent['room'], intent['action'], intent['object']
        if isinstance(room, str) and room in rooms:
            if action == 'go' and target is None:
                return Mission(room, action)
            if (search and action == 'find' and isinstance(target, str)
                    and 0 < len(target.strip()) <= 120 and (any_object or target == CUBE)):
                return Mission(room, action, target.strip())
        raise ValueError('Уточните одну комнату и доступное действие.')

    command = ' '.join(text.lower().replace('ё', 'е').strip(' .!?').split())
    # Match the entire instruction so an unknown destination or object cannot be discarded.
    for room, spec in rooms.items():
        name = '(?:' + '|'.join(map(re.escape, spec['aliases'])) + ')'
        where = r'(?:(?:в|на) )?' + name
        travel = r'(?:поезжай|езжай|отправляйся|приезжай) ' + where
        target = r'(?:зеленый )?куб(?:ик)?'
        if re.fullmatch(travel, command):
            return Mission(room, 'go')
        if not search:
            continue
        if (re.fullmatch(travel + r',? и найди ' + target, command)
                or re.fullmatch('найди ' + target + ' ' + where, command)):
            return Mission(room, 'find', CUBE)
        if re.fullmatch(r'(?:теперь )?проверь ' + where, command) and previous and previous.action == 'find':
            return Mission(room, 'find', previous.target)
    names = ', '.join(spec['aliases'][0] for spec in rooms.values())
    raise ValueError(f'Уточните действие и комнату. Доступны: {names}.')


def interpret(text, rooms, previous, mode, model_url, model_name, *, search=False):
    """Compatibility interface for navigation and the simulated green cube task."""
    last = Mission('', 'find', CUBE) if previous == 'find_cube' else None
    mission = parse_mission(text, rooms, last, mode, model_url, model_name, search=search)
    return mission.room, 'find_cube' if mission.action == 'find' else 'go'

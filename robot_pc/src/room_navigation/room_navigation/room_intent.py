"""Translate a room command to a catalog key and a bounded task."""
import json
import re
from urllib.request import Request, urlopen


def interpret(text, rooms, previous, mode, model_url, model_name, *, search=False):
    if mode == 'llm':
        aliases = {room: spec['aliases'] for room, spec in rooms.items()}
        tasks = ('go', 'find_cube') if search else ('go',)
        task_help = ('go для поездки, find_cube для поиска зелёного куба.' if search else
                     'только go для поездки. Для поиска предметов верни null.')
        instructions = (
            'Разбери одну команду для домашнего робота. Верни JSON только с ключами room и task. '
            f'Имена комнат и синонимы: {aliases}. '
            f'task: {task_help} '
            f'Предыдущее задание: {previous}. Для «теперь проверь» продолжи поиск, если он задан. '
            'Для неизвестной или неоднозначной комнаты, отрицания, неподдерживаемой цели '
            'или непонятного задания верни null в соответствующем поле.'
        )
        payload = dict(model=model_name, temperature=0, response_format={'type': 'json_object'},
                       messages=[{'role': 'system', 'content': instructions},
                                 {'role': 'user', 'content': text}])
        request = Request(model_url.rstrip('/') + '/chat/completions',
                          data=json.dumps(payload).encode(),
                          headers={'Content-Type': 'application/json'})
        with urlopen(request, timeout=15) as response:
            content = json.load(response)['choices'][0]['message']['content']
        intent = json.loads(content)
        if isinstance(intent, dict) and set(intent) == {'room', 'task'}:
            room, task = intent['room'], intent['task']
            if isinstance(room, str) and room in rooms and task in tasks:
                return room, task
        raise ValueError('Уточните одну комнату и доступное действие.')

    command = ' '.join(text.lower().replace('ё', 'е').strip(' .!?').split())
    # Match the entire instruction so an unknown destination or object cannot be discarded.
    for room, spec in rooms.items():
        name = '(?:' + '|'.join(map(re.escape, spec['aliases'])) + ')'
        where = r'(?:(?:в|на) )?' + name
        travel = r'(?:поезжай|езжай|отправляйся|приезжай) ' + where
        target = r'(?:зеленый )?куб(?:ик)?'
        if re.fullmatch(travel, command):
            return room, 'go'
        if not search:
            continue
        if (re.fullmatch(travel + r',? и найди ' + target, command)
                or re.fullmatch('найди ' + target + ' ' + where, command)):
            return room, 'find_cube'
        if re.fullmatch(r'(?:теперь )?проверь ' + where, command) and previous == 'find_cube':
            return room, previous
    names = ', '.join(spec['aliases'][0] for spec in rooms.values())
    raise ValueError(f'Уточните действие и комнату. Доступны: {names}.')

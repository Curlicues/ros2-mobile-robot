"""Show the dispatcher's interpretation of text without starting ROS or Nav2."""
import argparse
from itertools import repeat
import json
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_path, PackageNotFoundError
from room_navigation.dispatcher import load_rooms
from room_navigation.room_intent import parse_mission
import yaml


EXAMPLES = ('Найди зарядник в спальне', 'Теперь проверь в игровой')


def main(argv=None):
    """Run a live dialogue or step through the two presentation commands."""
    parser = argparse.ArgumentParser(description='Разбор команд без управления роботом')
    parser.add_argument('--demo', action='store_true', help='Два примера по нажатию Enter')
    parser.add_argument('--rooms-file', type=Path, help='Путь к каталогу комнат YAML')
    parser.add_argument('--model-url', default='http://localhost:9931/v1')
    parser.add_argument('--model-name', default='qwen3-vl-8b-instruct')
    args = parser.parse_args(argv)
    try:
        path = args.rooms_file or get_package_share_path('launchers') / 'maps/2_floor_rooms.yaml'
        rooms = load_rooms(path)
    except (OSError, ValueError, yaml.YAMLError, PackageNotFoundError) as exc:
        parser.error(f'Не удалось загрузить каталог комнат. {exc}')

    previous = None
    print(f'Разбор текстовых команд  ·  {args.model_name}')
    print('Enter — следующая команда' if args.demo else '/reset — сброс   /exit — выход')
    commands = EXAMPLES if args.demo else repeat(None)
    try:
        for example in commands:
            if example is not None:
                # Wait before revealing the next example so the presenter controls the pace.
                input()
                text = example
                print(f'Команда  ›  {text}', flush=True)
            else:
                text = input('\nКоманда  ›  ').strip()
                if not text:
                    continue
                if text == '/exit':
                    break
                if text == '/reset':
                    previous = None
                    print('Контекст сброшен.')
                    continue
            try:
                mission = parse_mission(text, rooms, previous, 'llm', args.model_url,
                                        args.model_name, search=True, any_object=True)
            except ValueError as exc:
                print(exc)
                if args.demo:
                    return 1
                continue
            except OSError as exc:
                print(f'Ошибка модели ({args.model_url}). {exc}', file=sys.stderr)
                if args.demo:
                    return 1
                continue

            previous = mission
            print(json.dumps(mission.as_intent(), ensure_ascii=False, indent=2), flush=True)
    except (EOFError, KeyboardInterrupt):
        print()
    return 0


if __name__ == '__main__':
    sys.exit(main())

"""Exercise the actual command parser with simulated model responses."""
from io import BytesIO
import json
from unittest.mock import patch

from launchers.command_demo import EXAMPLES, main
import rclpy


def reply(action, room=None, target=None):
    """Return one OpenAI-compatible response body."""
    content = json.dumps({'action': action, 'room': room, 'object': target})
    return BytesIO(json.dumps({'choices': [{'message': {'content': content}}]}).encode())


def test_presentation_context_and_json(capsys):
    """Pass the first mission to the second prompt without initialising ROS."""
    responses = [reply('find', room, 'зарядник') for room in ('bedroom', 'playroom')]
    with patch('builtins.input', side_effect=['', '']), \
            patch('room_navigation.room_intent.urlopen', side_effect=responses) as http, \
            patch.object(rclpy, 'init') as init:
        assert main(['--demo', '--model-url', 'http://localhost:8080/v1']) == 0
    init.assert_not_called()
    requests = [call.args[0] for call in http.call_args_list]
    assert all(r.full_url == 'http://localhost:8080/v1/chat/completions' for r in requests)
    messages = [json.loads(r.data)['messages'] for r in requests]
    assert [m[1]['content'] for m in messages] == list(EXAMPLES)
    assert '"previous": null' in messages[0][0]['content']
    first = {'action': 'find', 'room': 'bedroom', 'object': 'зарядник'}
    followup = messages[1][0]['content']
    assert 'previous.object' in followup
    assert '"previous": ' + json.dumps(first, ensure_ascii=False) in followup
    output = capsys.readouterr().out
    assert output.count('"object": "зарядник"') == 2
    assert '"room": "bedroom"' in output and '"room": "playroom"' in output


def test_interactive_errors_and_reset(capsys):
    """Preserve context after errors until the operator explicitly clears it."""
    commands = ['Езжай в спальню', 'Куда-то', 'Туда', '/reset', 'Езжай в игровую', '/exit']
    responses = [reply('go', 'bedroom'), reply('clarify'), OSError('offline'),
                 reply('go', 'playroom')]
    with patch('builtins.input', side_effect=commands), \
            patch('room_navigation.room_intent.urlopen', side_effect=responses) as http:
        assert main([]) == 0
    prompts = [json.loads(call.args[0].data)['messages'][0]['content']
               for call in http.call_args_list]
    assert prompts[1] == prompts[2] and prompts[0] == prompts[3]
    output = capsys.readouterr()
    assert 'Уточните' in output.out and 'offline' in output.err
    assert output.out.count('"object": null') == 2


def test_demo_stops_on_invalid_response(capsys):
    """Do not show a fabricated result or continue without the first mission."""
    with patch('builtins.input', return_value=''), \
            patch('room_navigation.room_intent.urlopen', return_value=BytesIO(b'{}')) as http:
        assert main(['--demo']) == 1
    http.assert_called_once()
    output = capsys.readouterr()
    assert 'Ошибка модели' in output.err
    assert '"action"' not in output.out and EXAMPLES[1] not in output.out


def test_demo_respects_clarification_on_second_command(capsys):
    """Keep the model's decision if the follow-up is still ambiguous."""
    responses = [reply('find', 'bedroom', 'зарядник'), reply('clarify')]
    with patch('builtins.input', side_effect=['', '']), \
            patch('room_navigation.room_intent.urlopen', side_effect=responses):
        assert main(['--demo']) == 1
    output = capsys.readouterr().out
    assert 'Уточните' in output and output.count('"action"') == 1

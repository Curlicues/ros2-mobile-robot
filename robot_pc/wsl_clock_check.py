#!/usr/bin/env python3
"""Compare WSL and Windows clocks locally, without ROS, networking or clock changes."""
import argparse
from pathlib import Path
import shutil
import statistics
import subprocess
import time


def measure(seconds):
    powershell = shutil.which('powershell.exe')
    if not powershell:
        raise SystemExit('Для сравнения с Windows нужен powershell.exe в PATH WSL.')
    # Keep one host process for the whole measurement. Exclude its startup time.
    script = f'''
    $timer = [Diagnostics.Stopwatch]::StartNew()
    0..{seconds} | ForEach-Object {{
        $utc = [DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds()
        [Console]::WriteLine("$utc $($timer.ElapsedMilliseconds)")
        if ($_ -lt {seconds}) {{ Start-Sleep -Milliseconds 1000 }}
    }}
    '''
    with subprocess.Popen([powershell, '-NoProfile', '-NonInteractive', '-Command', script],
                          stdout=subprocess.PIPE, text=True) as host:
        samples = []
        for line in host.stdout:
            mono, wall = time.monotonic_ns() / 1e6, time.time_ns() / 1e6
            utc, stopwatch = map(int, line.split())
            samples.append((mono - stopwatch, wall - mono, utc - stopwatch, wall - utc))
        if host.wait() or len(samples) != seconds + 1:
            raise SystemExit('Не удалось получить все отсчёты Windows.')
    return samples


def report(samples):
    # Compare medians to reduce the effect of pipe scheduling on a single sample.
    for title, series in zip(('Таймер WSL относительно секундомера Windows',
                              'Системное время WSL относительно таймера WSL',
                              'Системное время Windows относительно секундомера Windows',
                              'Системное время WSL относительно Windows'), zip(*samples)):
        change = statistics.median(series[-3:]) - statistics.median(series[1:4])
        print(f'{title} за интервал измерения  {change:+.1f} мс')
    offsets = [row[1] for row in samples]
    for i, (start, end) in enumerate(zip(offsets, offsets[1:]), 1):
        if abs(end - start) >= 10:
            print(f'Шаг системных часов WSL к отсчёту {i}  {end-start:+.1f} мс')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', default=70, type=int)
    args = parser.parse_args()
    if args.seconds < 8:
        parser.error('Для сравнения нужно минимум 8 секунд.')
    source = Path('/sys/devices/system/clocksource/clocksource0/current_clocksource')
    print(f'Источник WSL  {source.read_text().strip()}. Замер займёт около {args.seconds} с.',
          flush=True)
    report(measure(args.seconds))

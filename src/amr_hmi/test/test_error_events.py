import json

from amr_hmi.error_events import (
    ErrorEventRegistry,
    classify_output_line,
    normalize_message,
    ros_severity_name,
)


def test_normalize_ros_and_launch_prefixes():
    line = (
        '\x1b[31m[controller_server-12] [ERROR] [123.456] '
        '[controller_server]:   planner failed  \x1b[0m'
    )
    assert normalize_message(line) == 'planner failed'


def test_same_episode_is_emitted_and_written_once(tmp_path):
    registry = ErrorEventRegistry(
        log_dir=tmp_path, recovery_timeout_sec=30.0, clock=lambda: 100.0
    )

    first = registry.record(
        'navi', 'ERROR', 'goal failed', source='rosout', now=100.0
    )
    duplicate = registry.record(
        '/navi', 'ERROR', '  goal   failed ', source='process', now=105.0
    )

    assert first is not None
    assert duplicate is None
    assert registry.active_count == 1
    records = _records(tmp_path)
    assert len(records) == 1
    assert records[0]['status'] == 'open'


def test_recovery_allows_a_new_episode(tmp_path):
    registry = ErrorEventRegistry(log_dir=tmp_path, clock=lambda: 100.0)
    first = registry.record(
        'navigation', 'ERROR', 'path unavailable', source='state', now=100.0
    )
    resolved = registry.resolve(component='navigation', now=110.0)
    second = registry.record(
        'navigation', 'ERROR', 'path unavailable', source='state', now=120.0
    )

    assert first is not None and first.episode == 1
    assert len(resolved) == 1 and resolved[0].status == 'resolved'
    assert second is not None and second.episode == 2
    assert [record['status'] for record in _records(tmp_path)] == [
        'open',
        'resolved',
        'open',
    ]


def test_auto_recovery_uses_last_occurrence(tmp_path):
    registry = ErrorEventRegistry(
        log_dir=tmp_path, recovery_timeout_sec=30.0, clock=lambda: 100.0
    )
    registry.record('bell', 'WARN', '연결 끊김', source='process', now=100.0)
    registry.record('bell', 'WARN', '연결 끊김', source='process', now=120.0)

    assert registry.expire(now=149.0) == []
    assert len(registry.expire(now=150.0)) == 1
    assert _records(tmp_path)[-1]['count'] == 2


def test_classify_critical_output_and_ignore_normal_lines():
    assert ros_severity_name(30) == 'WARN'
    assert ros_severity_name(40) == 'ERROR'
    assert ros_severity_name(50) == 'FATAL'
    assert ros_severity_name(20) is None

    assert classify_output_line('[node-1] [INFO] ready') is None
    assert classify_output_line('[node-1] [WARN] temporary retry') is None

    candidate = classify_output_line(
        '[bell_driver-7] [INFO] [1.0] [bell_driver]: 수신기 연결 끊김(EOF)'
    )
    assert candidate == ('bell_driver', 'WARN', '수신기 연결 끊김(EOF)')

    died = classify_output_line(
        '[ERROR] [md_robot_node-2]: process has died [pid 42, exit code -11]'
    )
    assert died is not None
    assert died[0] == 'md_robot_node'
    assert died[1] == 'ERROR'

    modbus = classify_output_line(
        '[status_light-4] [INFO] Modbus 통신 실패: connection refused'
    )
    assert modbus is not None
    assert modbus[:2] == ('status_light', 'WARN')


def test_expected_shutdown_noise_is_ignored():
    assert classify_output_line(
        '[ERROR] cannot publish data: context is invalid',
        expected_shutdown=True,
    ) is None


def _records(path):
    records = []
    for log_file in sorted(path.glob('*.jsonl')):
        records.extend(
            json.loads(line)
            for line in log_file.read_text(encoding='utf-8').splitlines()
        )
    return records

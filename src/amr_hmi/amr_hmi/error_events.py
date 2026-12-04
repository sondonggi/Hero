"""AMR HMI error event normalization, de-duplication, and persistence."""

from __future__ import annotations

import json
import os
import re
import time
import uuid
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple


ANSI_RE = re.compile(r'\x1b\[[0-?]*[ -/]*[@-~]')
SPACE_RE = re.compile(r'\s+')
LAUNCH_PREFIX_RE = re.compile(r'^\[[^\]]+-\d+\]\s*')
LOG_META_RE = re.compile(
    r'^\[(?:FATAL|ERROR|WARN(?:ING)?|INFO|DEBUG)\]\s*'
    r'(?:\[[0-9.]+\]\s*)?(?:\[[^\]]+\]\s*:?\s*)?',
    re.IGNORECASE,
)

SEVERITY_RE = re.compile(r'\[(FATAL|ERROR|WARN(?:ING)?|INFO|DEBUG)\]', re.IGNORECASE)
COMPONENT_RE = re.compile(
    r'^(?:\[(?:FATAL|ERROR|WARN(?:ING)?|INFO|DEBUG)\]\s*)?'
    r'\[([^\]]+)-\d+\]\s*|'
    r'\[[0-9.]+\]\s*\[([^\]]+)\]\s*:',
    re.IGNORECASE,
)

CRITICAL_WARNING_RE = re.compile(
    r'(process has died|segmentation fault|sigsegv|exit(?:ed)? (?:code|with)|'
    r'traceback|exception|crash|fault|emergency|e-?stop|비상정지|'
    r'연결 (?:끊김|실패)|통신 (?:두절|실패|오류)|포트 열기 실패|'
    r'no (?:data|message|transform)|stale|timeout|timed out|'
    r'checksum|체크섬|센서.*(?:정지|없음)|토픽.*(?:정지|없음)|'
    r'노드 (?:누락|종료)|자동복구 제한 초과)',
    re.IGNORECASE,
)

EXPECTED_SHUTDOWN_RE = re.compile(
    r'(keyboardinterrupt|signal_handler\(signum=2\)|'
    r'process has finished cleanly|user interrupted|'
    r'context is invalid|cannot publish data|'
    r'delete_data(?:writer|reader)|destroying (?:publisher|subscription))',
    re.IGNORECASE,
)


def normalize_message(message: str) -> str:
    """Strip transport-specific decoration so duplicate inputs share a key."""
    text = ANSI_RE.sub('', str(message or '')).strip()
    text = LAUNCH_PREFIX_RE.sub('', text)
    text = LOG_META_RE.sub('', text)
    text = text.strip(' \t:-')
    return SPACE_RE.sub(' ', text)


def normalize_component(component: str) -> str:
    text = str(component or 'system').strip().strip('/')
    text = re.sub(r'-\d+$', '', text)
    return text or 'system'


def severity_from_line(line: str) -> Optional[str]:
    match = SEVERITY_RE.search(ANSI_RE.sub('', line or ''))
    if not match:
        return None
    value = match.group(1).upper()
    return 'WARN' if value == 'WARNING' else value


def ros_severity_name(level: int) -> Optional[str]:
    """Map rcl_interfaces/Log numeric levels without relying on byte constants."""
    return {30: 'WARN', 40: 'ERROR', 50: 'FATAL'}.get(int(level))


def component_from_line(line: str, default: str = 'nav_stack') -> str:
    text = ANSI_RE.sub('', line or '').strip()
    match = COMPONENT_RE.search(text)
    if match:
        return normalize_component(match.group(1) or match.group(2) or default)
    return normalize_component(default)


def classify_output_line(
    line: str,
    default_component: str = 'nav_stack',
    expected_shutdown: bool = False,
) -> Optional[Tuple[str, str, str]]:
    """Return ``(component, severity, message)`` for reportable process output."""
    text = ANSI_RE.sub('', line or '').strip()
    if not text:
        return None
    if expected_shutdown and EXPECTED_SHUTDOWN_RE.search(text):
        return None

    severity = severity_from_line(text)
    if severity not in ('ERROR', 'FATAL'):
        if not CRITICAL_WARNING_RE.search(text):
            return None
        severity = 'WARN'

    message = normalize_message(text)
    if not message:
        return None
    return component_from_line(text, default_component), severity, message


@dataclass
class ErrorEvent:
    event_id: str
    episode: int
    status: str
    timestamp: str
    timestamp_unix: float
    component: str
    severity: str
    message: str
    normalized_message: str
    source: str
    code: str
    count: int = 1

    @property
    def key(self) -> str:
        return '|'.join((self.component, self.severity, self.code, self.normalized_message))


@dataclass
class _ActiveEpisode:
    event: ErrorEvent
    last_seen: float
    count: int = 1
    auto_recover: bool = True


class ErrorEventRegistry:
    """Tracks active error episodes and writes one record per state transition."""

    def __init__(
        self,
        log_dir: Optional[Path] = None,
        recovery_timeout_sec: float = 30.0,
        retention_days: int = 30,
        clock: Callable[[], float] = time.time,
    ) -> None:
        env_dir = os.environ.get('AMR_HMI_ERROR_LOG_DIR')
        self.log_dir = Path(
            log_dir
            or env_dir
            or (Path.home() / '.local' / 'state' / 'amr_hmi' / 'errors')
        )
        self.recovery_timeout_sec = float(recovery_timeout_sec)
        self.retention_days = int(retention_days)
        self._clock = clock
        self._active: Dict[str, _ActiveEpisode] = {}
        self._episode_numbers: Dict[str, int] = {}
        self.last_io_error: Optional[str] = None
        self._cleanup_old_logs()

    @property
    def active_count(self) -> int:
        return len(self._active)

    @property
    def active_events(self) -> List[ErrorEvent]:
        return [
            state.event
            for state in sorted(
                self._active.values(),
                key=lambda item: item.event.timestamp_unix,
                reverse=True,
            )
        ]

    def record(
        self,
        component: str,
        severity: str,
        message: str,
        source: str,
        code: str = '',
        auto_recover: bool = True,
        now: Optional[float] = None,
    ) -> Optional[ErrorEvent]:
        now = self._clock() if now is None else float(now)
        component = normalize_component(component)
        severity = str(severity or 'ERROR').upper()
        normalized = normalize_message(message)
        if not normalized:
            return None
        key = '|'.join((component, severity, str(code or ''), normalized))

        current = self._active.get(key)
        if current is not None:
            current.last_seen = now
            current.count += 1
            current.event.count = current.count
            return None

        episode = self._episode_numbers.get(key, 0) + 1
        self._episode_numbers[key] = episode
        event = ErrorEvent(
            event_id=uuid.uuid4().hex,
            episode=episode,
            status='open',
            timestamp=self._iso_timestamp(now),
            timestamp_unix=now,
            component=component,
            severity=severity,
            message=str(message).strip(),
            normalized_message=normalized,
            source=str(source or 'unknown'),
            code=str(code or ''),
        )
        self._active[key] = _ActiveEpisode(
            event=event,
            last_seen=now,
            auto_recover=auto_recover,
        )
        self._write(event)
        return event

    def resolve(
        self,
        component: Optional[str] = None,
        code: Optional[str] = None,
        key: Optional[str] = None,
        now: Optional[float] = None,
    ) -> List[ErrorEvent]:
        now = self._clock() if now is None else float(now)
        normalized_component = normalize_component(component) if component else None
        resolved: List[ErrorEvent] = []
        for active_key, state in list(self._active.items()):
            event = state.event
            if key is not None and active_key != key:
                continue
            if normalized_component is not None and event.component != normalized_component:
                continue
            if code is not None and event.code != code:
                continue
            resolved.append(self._close(active_key, state, now))
        return resolved

    def expire(self, now: Optional[float] = None) -> List[ErrorEvent]:
        now = self._clock() if now is None else float(now)
        resolved: List[ErrorEvent] = []
        for key, state in list(self._active.items()):
            if not state.auto_recover:
                continue
            if now - state.last_seen >= self.recovery_timeout_sec:
                resolved.append(self._close(key, state, now))
        return resolved

    def _close(
        self, key: str, state: _ActiveEpisode, now: float
    ) -> ErrorEvent:
        original = state.event
        event = ErrorEvent(
            event_id=original.event_id,
            episode=original.episode,
            status='resolved',
            timestamp=self._iso_timestamp(now),
            timestamp_unix=now,
            component=original.component,
            severity=original.severity,
            message=original.message,
            normalized_message=original.normalized_message,
            source=original.source,
            code=original.code,
            count=state.count,
        )
        del self._active[key]
        self._write(event)
        return event

    def _write(self, event: ErrorEvent) -> None:
        try:
            self.log_dir.mkdir(parents=True, exist_ok=True)
            day = datetime.fromtimestamp(event.timestamp_unix).strftime('%Y-%m-%d')
            path = self.log_dir / f'{day}.jsonl'
            with path.open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(asdict(event), ensure_ascii=False) + '\n')
                stream.flush()
            self.last_io_error = None
        except OSError as exc:
            self.last_io_error = str(exc)

    def _cleanup_old_logs(self) -> None:
        try:
            if not self.log_dir.exists():
                return
            cutoff = self._clock() - max(self.retention_days, 1) * 86400
            for path in self.log_dir.glob('*.jsonl'):
                try:
                    if path.stat().st_mtime < cutoff:
                        path.unlink()
                except OSError:
                    continue
        except OSError as exc:
            self.last_io_error = str(exc)

    @staticmethod
    def _iso_timestamp(timestamp: float) -> str:
        return datetime.fromtimestamp(timestamp).astimezone().isoformat(timespec='milliseconds')

"""Конфиг читалки: frozen dataclass-ы и загрузка YAML с проверкой.

Любая ошибка конфига — исключение ConfigError при старте с путём до ключа
(`camera.width: ждали int, получили str`). Дефолтов в коде нет: всё задаётся в
barcode_reader.yaml, чтобы на борту не работало что-то, чего в файле не видно.
"""

from __future__ import annotations

import re
import types
import typing
from dataclasses import MISSING, dataclass, fields, is_dataclass, replace
from pathlib import Path
from typing import Any

import yaml

KNOWN_FORMATS = ("QR", "Code128")
V4L2_CONTROL_NAME = re.compile(r"[a-z0-9_]+")  # иначе «,» или «=» в имени подсунут лишний контрол
RIGHT_ANGLES = (0, 90, 180, 270)


class ConfigError(ValueError):
    """Конфиг не прошёл проверку."""


@dataclass(frozen=True)
class CameraConfig:
    device: str | int
    width: int
    height: int
    fourcc: str
    fps: int
    reopen_pause_s: float
    stall_fail_s: float
    require_format: bool
    v4l2_ctl_timeout_s: float
    close_timeout_s: float
    v4l2_controls: dict[str, int]


@dataclass(frozen=True)
class RotateConfig:
    deg: int


@dataclass(frozen=True)
class DecodeConfig:
    formats: tuple[str, ...]
    value_pattern: str


@dataclass(frozen=True)
class LogConfig:
    dir: str
    repeat_row_interval_s: float
    evidence_jpeg_quality: int
    evidence_queue: int
    close_timeout_s: float


@dataclass(frozen=True)
class PerfConfig:
    interval_s: float


@dataclass(frozen=True)
class TimingConfig:
    cam_lag_s: float


@dataclass(frozen=True)
class PauseMarkerConfig:
    enabled: bool = False
    path: str = "/dev/shm/inventory-barcode-pause"
    confirm_reads: int = 2


@dataclass(frozen=True)
class ReaderConfig:
    camera: CameraConfig
    rotate: RotateConfig
    decode: DecodeConfig
    log: LogConfig
    perf: PerfConfig
    timing: TimingConfig
    pause_marker: PauseMarkerConfig = PauseMarkerConfig()


def _type_name(tp: Any) -> str:
    return getattr(tp, "__name__", None) or str(tp)


def _convert(value: Any, tp: Any, where: str) -> Any:
    """Проверить и привести значение из YAML к типу поля (без «умных» преобразований)."""
    origin = typing.get_origin(tp)
    if tp is type(None):
        if value is None:
            return None
        raise ConfigError(f"{where}: ждали null, получили {type(value).__name__}")
    if is_dataclass(tp):
        return _build(tp, value, where)
    if origin in (typing.Union, types.UnionType):
        errors = []
        for alt in typing.get_args(tp):
            try:
                return _convert(value, alt, where)
            except ConfigError as e:
                errors.append(str(e))
        raise ConfigError(f"{where}: ни один вариант типа не подошёл ({'; '.join(errors)})")
    if origin is tuple:
        (item_tp, _ellipsis) = typing.get_args(tp)
        if not isinstance(value, list):
            raise ConfigError(f"{where}: ждали список, получили {type(value).__name__}")
        return tuple(_convert(v, item_tp, f"{where}[{i}]") for i, v in enumerate(value))
    if origin is dict:
        key_tp, val_tp = typing.get_args(tp)
        if not isinstance(value, dict):
            raise ConfigError(f"{where}: ждали словарь, получили {type(value).__name__}")
        return {
            _convert(k, key_tp, f"{where}.<ключ>"): _convert(v, val_tp, f"{where}.{k}")
            for k, v in value.items()
        }
    if tp is float:
        # int в YAML для float-поля допустим (2 → 2.0); bool — нет (он подкласс int).
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ConfigError(f"{where}: ждали число, получили {type(value).__name__}")
        return float(value)
    if tp is int:
        if isinstance(value, bool) or not isinstance(value, int):
            raise ConfigError(f"{where}: ждали int, получили {type(value).__name__}")
        return value
    if tp is bool:
        if not isinstance(value, bool):
            raise ConfigError(f"{where}: ждали true/false, получили {type(value).__name__}")
        return value
    if tp is str:
        if not isinstance(value, str):
            raise ConfigError(f"{where}: ждали str, получили {type(value).__name__}")
        return value
    raise ConfigError(f"{where}: неподдержанный тип поля {_type_name(tp)}")


def _build(cls: type, raw: Any, where: str) -> Any:
    if not isinstance(raw, dict):
        raise ConfigError(f"{where or 'корень'}: ждали словарь, получили {type(raw).__name__}")
    hints = typing.get_type_hints(cls)
    names = {f.name for f in fields(cls)}
    extra = sorted(map(str, set(raw) - names))
    if extra:
        raise ConfigError(f"{where or 'корень'}: лишние ключи {extra}")
    kwargs = {}
    for f in fields(cls):
        path = f"{where}.{f.name}" if where else f.name
        if f.name not in raw:
            if f.default is MISSING and f.default_factory is MISSING:
                raise ConfigError(f"{path}: нет ключа")
            continue
        kwargs[f.name] = _convert(raw[f.name], hints[f.name], path)
    return cls(**kwargs)


def _check_semantics(cfg: ReaderConfig) -> None:
    c = cfg.camera
    if c.width <= 0 or c.height <= 0 or c.fps <= 0:
        raise ConfigError("camera: width, height, fps должны быть > 0")
    if isinstance(c.device, str) and not c.device.strip():
        raise ConfigError("camera.device: пустая строка")
    bad_controls = sorted(k for k in c.v4l2_controls if not V4L2_CONTROL_NAME.fullmatch(k))
    if bad_controls:
        raise ConfigError(f"camera.v4l2_controls: недопустимые имена {bad_controls}")
    if not cfg.log.dir.strip():
        raise ConfigError("log.dir: пустая строка — писать было бы в текущую папку")
    if len(c.fourcc) != 4:
        raise ConfigError(f"camera.fourcc: ждали 4 символа, получили {c.fourcc!r}")
    for name in ("reopen_pause_s", "stall_fail_s", "v4l2_ctl_timeout_s", "close_timeout_s"):
        if getattr(c, name) <= 0:
            raise ConfigError(f"camera.{name} должен быть > 0")
    if cfg.rotate.deg not in RIGHT_ANGLES:
        raise ConfigError(f"rotate.deg: {cfg.rotate.deg}, допустимы {list(RIGHT_ANGLES)}")
    unknown = sorted(set(cfg.decode.formats) - set(KNOWN_FORMATS))
    if unknown:
        raise ConfigError(f"decode.formats: неизвестные форматы {unknown}, допустимы {list(KNOWN_FORMATS)}")
    if not cfg.decode.formats:
        raise ConfigError("decode.formats: пустой список — читать нечего")
    try:
        re.compile(cfg.decode.value_pattern)
    except re.error as e:
        raise ConfigError(f"decode.value_pattern: не регулярное выражение ({e})") from e
    if not 1 <= cfg.log.evidence_jpeg_quality <= 100:
        raise ConfigError("log.evidence_jpeg_quality: ждали 1..100")
    if cfg.log.evidence_queue < 1:
        raise ConfigError("log.evidence_queue должен быть ≥ 1")
    if cfg.log.close_timeout_s <= 0:
        raise ConfigError("log.close_timeout_s должен быть > 0")
    if cfg.log.repeat_row_interval_s < 0:
        raise ConfigError("log.repeat_row_interval_s должен быть ≥ 0")
    if cfg.perf.interval_s <= 0:
        raise ConfigError("perf.interval_s должен быть > 0")
    if cfg.timing.cam_lag_s < 0:
        raise ConfigError("timing.cam_lag_s должен быть ≥ 0")
    if cfg.pause_marker.enabled and not cfg.pause_marker.path.strip():
        raise ConfigError("pause_marker.path: пустая строка при enabled=true")
    if cfg.pause_marker.confirm_reads < 1:
        raise ConfigError("pause_marker.confirm_reads должен быть ≥ 1")


def parse_config(raw: Any) -> ReaderConfig:
    """Построить ReaderConfig из уже разобранного YAML (словаря)."""
    cfg = _build(ReaderConfig, raw, "")
    _check_semantics(cfg)
    return cfg


def load_config(path: Path) -> ReaderConfig:
    try:
        raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as e:
        raise ConfigError(f"{path}: не читается ({e})") from e
    return parse_config(raw)


def with_overrides(
    cfg: ReaderConfig,
    *,
    rotate_deg: int | None = None,
    log_dir: str | None = None,
    device: str | int | None = None,
    pause_marker: str | None = None,
) -> ReaderConfig:
    """Копия конфига с ключами командной строки (исходный объект не меняется)."""
    out = cfg
    if rotate_deg is not None:
        out = replace(out, rotate=replace(out.rotate, deg=rotate_deg))
    if log_dir is not None:
        out = replace(out, log=replace(out.log, dir=log_dir))
    if device is not None:
        out = replace(out, camera=replace(out.camera, device=device))
    if pause_marker is not None:
        if pause_marker.strip().lower() in ("", "off", "none", "false", "0"):
            out = replace(out, pause_marker=replace(out.pause_marker, enabled=False))
        else:
            out = replace(
                out, pause_marker=replace(out.pause_marker, enabled=True, path=pause_marker)
            )
    _check_semantics(out)
    return out

"""Strict JSON boundary: no implicit booleans, non-finite numbers or unknown keys."""
from dataclasses import fields, is_dataclass
import json
import math
from types import UnionType
from typing import get_args, get_origin, get_type_hints, Union


def _pairs(items):
    result = {}
    for k, v in items:
        if k in result:
            raise ValueError(f"duplicate key {k}")
        result[k] = v
    return result


def _nonfinite(value):
    raise ValueError(f"invalid JSON number {value}")


def reads(line):
    return json.loads(line, object_pairs_hook=_pairs, parse_constant=_nonfinite)


def value(cls, obj):
    if cls is type(None) and obj is None:
        return None
    if cls is float and type(obj) in (int, float) and math.isfinite(obj):
        return float(obj)
    if cls in (int, bool, str) and type(obj) is cls:
        return obj
    origin = get_origin(cls)
    args = get_args(cls)
    if origin in (Union, UnionType):
        for variant in args:
            try:
                return value(variant, obj)
            except (TypeError, ValueError):
                pass
    if origin is tuple and isinstance(obj, (tuple, list)):
        if len(args) == 2 and args[1] is Ellipsis:
            return tuple(value(args[0], x) for x in obj)
        if len(obj) == len(args):
            return tuple(value(t, x) for t, x in zip(args, obj))
    if isinstance(cls, type) and is_dataclass(cls):
        return record(cls, obj)
    raise ValueError(f"expected {cls}")


def record(cls, obj):
    if not isinstance(obj, dict):
        raise ValueError(f"{cls.__name__} requires an object")
    types = get_type_hints(cls)
    names = {f.name for f in fields(cls) if f.init}
    if set(obj) - names:
        raise ValueError(f"{cls.__name__}: unknown fields {sorted(set(obj) - names)}")
    parsed = {}
    for k, v in obj.items():
        try:
            parsed[k] = value(types[k], v)
        except (ValueError, TypeError, OverflowError) as error:
            raise ValueError(f"{cls.__name__}.{k}: {error}") from error
    return cls(**parsed)

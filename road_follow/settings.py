"""Налаштування: config.yaml (стандартні, з коментарями) + config.local.yaml (ваші зміни).

Веб-сторінка міняє значення в пам'яті (застосовуються одразу), а «Зберегти» пише
тільки відмінності від стандартних у config.local.yaml. config.yaml не переписується.
"""
import copy
import os
import threading

import yaml

from .settings_schema import FIELDS, coerce


def get_path(d, path):
    for p in path.split("."):
        d = d[p]
    return d


def set_path(d, path, value):
    parts = path.split(".")
    for p in parts[:-1]:
        d = d.setdefault(p, {})
    d[parts[-1]] = value


def deep_merge(base, over):
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            deep_merge(base[k], v)
        else:
            base[k] = v
    return base


class Settings:
    def __init__(self, config_path, cli_overrides=None):
        self.config_path = config_path
        root, _ = os.path.splitext(config_path)
        self.local_path = root + ".local.yaml"
        self.cli = cli_overrides or {}       # {path: value} — з командного рядка, не зберігаються
        self.lock = threading.Lock()
        self.defaults = self._load(config_path)
        self.local = self._load(self.local_path) if os.path.exists(self.local_path) else {}
        self.saved = deep_merge(copy.deepcopy(self.defaults), self.local)
        self.cfg = copy.deepcopy(self.saved)          # «живий» словник, його читають модулі
        for p, v in self.cli.items():
            set_path(self.cfg, p, v)
        self.restart_needed = set()

    @staticmethod
    def _load(path):
        with open(path) as f:
            return yaml.safe_load(f) or {}

    # ---------- для веб ----------
    def value(self, path, src=None):
        try:
            return get_path(src if src is not None else self.cfg, path)
        except (KeyError, TypeError):
            return None

    def describe(self):
        """Поточні/збережені/стандартні значення для сторінки."""
        out = {}
        for key in FIELDS:
            out[key] = dict(value=self.value(key), saved=self.value(key, self.saved),
                            default=self.value(key, self.defaults), cli=key in self.cli)
        return out

    def validate(self, changes: dict):
        ok, errors = {}, {}
        for path, raw in changes.items():
            f = FIELDS.get(path)
            if f is None:
                errors[path] = "невідомий параметр"
                continue
            try:
                ok[path] = coerce(f, raw)
            except (ValueError, TypeError) as e:
                errors[path] = str(e)
        return ok, errors

    def unsaved(self):
        return [k for k in FIELDS if k not in self.cli and self.value(k) != self.value(k, self.saved)]

    def save(self):
        """Записати у config.local.yaml усе, що відрізняється від config.yaml."""
        with self.lock:
            diff = {}
            for key in FIELDS:
                v = self.value(key, self.saved) if key in self.cli else self.value(key)
                if v != self.value(key, self.defaults):
                    set_path(diff, key, v)
            tmp = self.local_path + ".tmp"
            with open(tmp, "w") as f:
                f.write("# Зміни з веб-сторінки. Стандартні значення — у config.yaml.\n")
                yaml.safe_dump(diff, f, allow_unicode=True, sort_keys=False)
            os.replace(tmp, self.local_path)
            self.local = diff
            self.saved = deep_merge(copy.deepcopy(self.defaults), diff)

    def target_values(self, which):
        """Значення для «відкинути незбережене» (saved) або «стандартні» (defaults)."""
        src = self.saved if which == "saved" else self.defaults
        return {k: self.value(k, src) for k in FIELDS
                if k not in self.cli and self.value(k) != self.value(k, src)}

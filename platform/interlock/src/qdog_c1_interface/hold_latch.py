"""Disk-backed navigation hold. Invalid storage fails closed, never auto-releases."""
import json
import os
from pathlib import Path
import uuid


class HoldLatch:
    SCHEMA = 'qdog.c1.hold_latch/1'

    def __init__(self, path):
        self.path = Path(path)
        self.latched = False
        self.origin = None
        self.persistence_ok = True
        self.error = None
        try:
            value = json.loads(self.path.read_text(encoding='utf-8'))
            if value.get('schema') != self.SCHEMA or type(value.get('latched')) is not bool:
                raise ValueError('invalid hold-latch record')
            self.latched = value['latched']
            self.origin = value.get('origin', 'operator' if self.latched else None)
        except FileNotFoundError:
            pass
        except (OSError, ValueError, TypeError, AttributeError) as exc:
            self.latched = True
            self.origin = 'operator'
            self.persistence_ok = False
            self.error = str(exc)

    def _write(self, value, origin=None):
        temporary = None
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.path.with_name(self.path.name+'.'+uuid.uuid4().hex+'.tmp')
            with temporary.open('x', encoding='utf-8') as stream:
                json.dump({'schema': self.SCHEMA, 'latched': value, 'origin': origin}, stream)
                stream.write('\n'); stream.flush(); os.fsync(stream.fileno())
            os.replace(temporary, self.path)
            if os.name == 'posix':
                descriptor = os.open(self.path.parent, os.O_RDONLY | os.O_DIRECTORY)
                try:
                    os.fsync(descriptor)
                finally:
                    os.close(descriptor)
            self.persistence_ok, self.error = True, None
            return True
        except OSError as exc:
            self.persistence_ok, self.error = False, str(exc)
            return False
        finally:
            if temporary is not None:
                try:
                    temporary.unlink(missing_ok=True)
                except OSError:
                    pass

    def activate(self, origin='operator'):
        self.latched = True  # Memory gate is active even when persistence fails.
        self.origin = origin
        return self._write(True, origin)

    def release(self):
        if not self._write(False):
            return False
        self.latched = False
        self.origin = None
        return True

"""Open existing feedback records without creating or modifying the database."""
from pathlib import Path
import sqlite3

from .store import FeedbackStore, IntegrityError


class ReadOnlyFeedbackStore(FeedbackStore):
    def __init__(self, root):
        self.root = Path(root)
        self.blobs = self.root / 'blobs'
        database = (self.root / 'feedback.sqlite3').resolve()
        self.connection = sqlite3.connect(database.as_uri() + '?mode=ro', uri=True, timeout=30)
        try:
            self.connection.execute('PRAGMA query_only=ON')
            if self.connection.execute('PRAGMA user_version').fetchone()[0] != 1:
                raise IntegrityError('Unsupported or uninitialized database version')
        except Exception:
            self.connection.close()
            raise

    def put_artifact(self, data, media_type='application/octet-stream'):
        raise IntegrityError('Read-only feedback store')

    def save(self, *records):
        raise IntegrityError('Read-only feedback store')

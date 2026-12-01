"""Where batch inputs and results live between NRP Jobs (design §6.2).

A store is either an S3 prefix (`s3://bucket/prefix`, NRP's Ceph S3) or a local
directory (a mounted volume, or tests). Layout under it:

    bags/<bag>/            the sensor bag, as recorded (uploaded from the Jetson)
    bags/<bag>_glim/       GLIM's offline dump (traj_lidar.txt is all export needs)
    runs/<run_id>/         run package (stage 1, `prep`); manifest.yaml is written last
    results/<run_id>/seed_<s>/      retrain outputs (stage 2); DONE is written last
    results/<run_id>/proxy_eval/    proxy vs GauSS-MI (stage 3); DONE is written last

Pods download what they need into scratch, work, upload, and exit: nothing waits for
data, which is what the "temporary pods only, no sleep" rules need. Each tree is
uploaded with its completion marker (manifest.yaml or DONE) last, so a reader that
checks the marker never sees half a tree.

S3 credentials and endpoint come from the standard AWS variables: AWS_ACCESS_KEY_ID,
AWS_SECRET_ACCESS_KEY and AWS_ENDPOINT_URL (NRP's S3 endpoint).
"""

from __future__ import annotations

import logging
import os
import shutil
from abc import ABC, abstractmethod
from pathlib import Path
from typing import List

log = logging.getLogger(__name__)
MARKERS = ('manifest.yaml', 'DONE')


def _ordered(files: List[Path], root: Path) -> List[Path]:
    """Completion markers last."""
    return sorted(files, key=lambda f: (f.name in MARKERS, str(f.relative_to(root))))


class Store(ABC):
    url: str

    @abstractmethod
    def exists(self, key: str) -> bool: ...

    @abstractmethod
    def get_tree(self, key: str, dest: Path) -> int:
        """Download every object under key/ into dest/. Returns the file count (0 = none)."""

    @abstractmethod
    def put_file(self, src: Path, key: str) -> None: ...

    def put_tree(self, src: Path, key: str) -> int:
        src = Path(src)
        files = [src] if src.is_file() else _ordered([p for p in src.rglob('*') if p.is_file()], src)
        for f in files:
            rel = f.name if src.is_file() else f.relative_to(src).as_posix()
            self.put_file(f, f'{key.rstrip("/")}/{rel}')
        log.info('uploaded %d files to %s/%s', len(files), self.url, key)
        return len(files)


class LocalStore(Store):
    def __init__(self, root: Path):
        self.root = Path(root)
        self.url = str(self.root)

    def exists(self, key: str) -> bool:
        return (self.root / key).exists()

    def get_tree(self, key: str, dest: Path) -> int:
        src = self.root / key
        if not src.is_dir():
            return 0
        shutil.copytree(src, dest, dirs_exist_ok=True)
        return sum(1 for p in Path(dest).rglob('*') if p.is_file())

    def put_file(self, src: Path, key: str) -> None:
        dst = self.root / key
        dst.parent.mkdir(parents=True, exist_ok=True)
        tmp = dst.with_name(dst.name + '.part')
        shutil.copyfile(src, tmp)
        os.replace(tmp, dst)


class S3Store(Store):
    def __init__(self, url: str, client=None):
        rest = url[len('s3://'):]
        self.bucket, _, prefix = rest.partition('/')
        if not self.bucket:
            raise ValueError(f'bad S3 URL {url!r}: expected s3://bucket[/prefix]')
        self.prefix = prefix.strip('/')
        self.url = url.rstrip('/')
        if client is None:
            import boto3
            client = boto3.client('s3', endpoint_url=os.environ.get('AWS_ENDPOINT_URL') or None)
        self.s3 = client

    def _key(self, key: str) -> str:
        key = key.strip('/')
        return f'{self.prefix}/{key}' if self.prefix else key

    def exists(self, key: str) -> bool:
        resp = self.s3.list_objects_v2(Bucket=self.bucket, Prefix=self._key(key), MaxKeys=1)
        return resp.get('KeyCount', 0) > 0

    def get_tree(self, key: str, dest: Path) -> int:
        base = self._key(key) + '/'
        n = 0
        token = None
        while True:
            kw = {'Bucket': self.bucket, 'Prefix': base}
            if token:
                kw['ContinuationToken'] = token
            resp = self.s3.list_objects_v2(**kw)
            for obj in resp.get('Contents', []):
                rel = obj['Key'][len(base):]
                if not rel or rel.endswith('/'):
                    continue
                out = Path(dest) / rel
                out.parent.mkdir(parents=True, exist_ok=True)
                self.s3.download_file(self.bucket, obj['Key'], str(out))
                n += 1
            if not resp.get('IsTruncated'):
                break
            token = resp.get('NextContinuationToken')
        log.info('downloaded %d files from %s/%s', n, self.url, key)
        return n

    def put_file(self, src: Path, key: str) -> None:
        self.s3.upload_file(str(src), self.bucket, self._key(key))


def open_store(url: str) -> Store:
    if url.startswith('s3://'):
        return S3Store(url)
    if '://' in url and not url.startswith('file://'):
        raise ValueError(f'unsupported store {url!r}: use s3://bucket/prefix or a directory')
    return LocalStore(Path(url[len('file://'):] if url.startswith('file://') else url))


def fetch(store: Store, key: str, dest: Path, what: str) -> Path:
    """get_tree, failing with a clear message if nothing is there."""
    if store.get_tree(key, dest) == 0:
        raise FileNotFoundError(f'{what}: nothing at {store.url}/{key}')
    return dest

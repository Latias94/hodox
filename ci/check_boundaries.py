#!/usr/bin/env python3
"""Check workspace ownership, runtime feature closures and public files (Python 3.9+)."""

import ipaddress
import json
import os
from pathlib import Path
import re
import subprocess
import sys
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]
RUNTIME = {'hodox', 'hodox-avoid', 'hodox-grid', 'hodox-cook'}
MEMBERS = RUNTIME | {'hodox-bake', 'hodox-oracle'}
BANNED = {'rerecast', 'spade', 'rstar', 'glam', 'baryx', 'krisix', 'nara',
          'reelback', 'afterpose', 'prepose', 'rayon', 'hodox-bake', 'hodox-oracle'}


def cargo(*args):
    env = {**os.environ, 'CARGO_TERM_COLOR': 'never'}
    return subprocess.check_output(['cargo', *args], cwd=ROOT, env=env, text=True)


def check_workspace():
    data = json.loads(cargo('metadata', '--format-version', '1', '--all-features'))
    packages = {p['id']: p for p in data['packages']}
    members = {packages[i]['name']: packages[i] for i in data['workspace_members']}
    if set(members) != MEMBERS:
        yield f'unexpected workspace membership: {sorted(members)}'
        return
    if members['hodox-oracle']['publish'] != []:
        yield 'hodox-oracle requires publish = false'
    normal = {node['id']: [dep['pkg'] for dep in node['deps']
                           if any(k['kind'] is None for k in dep['dep_kinds'])]
              for node in data['resolve']['nodes']}
    for name, pkg in members.items():
        root = ROOT / 'crates' / name / 'src/lib.rs'
        if not any(Path(t['src_path']) == root and 'lib' in t['kind'] for t in pkg['targets']):
            yield f'{name}: expected the canonical library root'
            continue
        source = re.sub(r'/\*.*?\*/|//[^\n]*', '', root.read_text(encoding='utf-8'), flags=re.S)
        required = ['#![forbid(unsafe_code)]']
        if name in RUNTIME:
            required += ['#![no_std]', 'extern crate alloc;']
        lines = {line.strip() for line in source.splitlines()}
        for item in required:
            if item not in lines:
                yield f'{name}: missing {item}'
        if name not in RUNTIME:
            continue
        direct = [d for d in pkg['dependencies'] if d['kind'] is None]
        names = {d['name'] for d in direct}
        if name == 'hodox-avoid' and names != {'verim'}:
            yield 'hodox-avoid must depend only on verim'
        if name == 'hodox-grid' and names != {'verim', 'blake3'}:
            yield 'hodox-grid must depend only on verim and blake3'
        required_deps = {'verim'} if name == 'hodox-avoid' else {'verim', 'blake3'}
        for dep in required_deps - names:
            yield f'{name}: missing {dep}'
        for dep in direct:
            if dep['uses_default_features'] and dep['name'] in MEMBERS | required_deps:
                yield f"{name}: disable default features on {dep['name']}"
            if dep['name'] == 'blake3' and dep['features'] != ['pure']:
                yield f'{name}: enable only the pure BLAKE3 feature'
        if name == 'hodox' and any(pkg['features'].get(f) != [] for f in ('2d', '3d')):
            yield 'hodox: keep dimension features independent'
        if pkg['features'].get('default') != []:
            yield f'{name}: default features must be empty'
        seen = set()
        pending = [pkg['id']]
        while pending:
            current = pending.pop()
            if current in seen:
                continue
            seen.add(current)
            if packages[current]['name'] in BANNED:
                yield f"{name}: forbidden normal dependency {packages[current]['name']}"
            pending.extend(normal[current])

    # Separate invocations avoid workspace feature unification hiding a leaked feature.
    for name, dimension in [('hodox', '2d'), ('hodox', '3d'), ('hodox-avoid', ''), ('hodox-grid', ''), ('hodox-cook', '')]:
        flags = ['--features', dimension] if dimension else []
        tree = cargo('tree', '-p', name, '--no-default-features', *flags, '--target', 'all',
                     '-e', 'normal', '--prefix', 'none', '--format', '{p}|{f}')
        expected = {'verim': '', 'blake3': 'pure', 'hodox': dimension, name: dimension}
        for row in tree.splitlines():
            if not row.strip():
                continue
            package, features = row.removesuffix(' (*)').rsplit('|', 1)
            dep = package.split()[0]
            if ('std' in features.split(',') or dep in BANNED
                    or (dep in expected and features != expected[dep])):
                yield f'{name} {dimension}: unexpected dependency or features {dep} [{features}]'


def check_docs():
    guides = [ROOT / f for f in ('AGENTS.md', 'ARCHITECTURE.md', 'README.md')]
    for path in guides + sorted((ROOT / 'docs/adr').glob('*.md')):
        text = path.read_text(encoding='utf-8')
        if path.name == 'AGENTS.md':
            count = len(text.splitlines())
            if count > 150:
                yield f'AGENTS.md exceeds hard limit of 150 lines ({count})'
            elif count > 100:
                print(f'AGENTS.md exceeds target of 100 lines ({count})', file=sys.stderr)
        links = re.findall(r'\]\(<?([^\s)>]+)|^\s*\[[^]]+\]:\s*<?([^\s>]+)', text, re.M)
        for inline, reference in links:
            url = urlsplit(inline or reference)
            if url.scheme or url.netloc or not url.path:
                continue
            target = (path.parent / unquote(url.path)).resolve()
            if not target.is_relative_to(ROOT) or not target.exists():
                yield f'{path.relative_to(ROOT)}: broken local link {url.path}'


def check_hygiene():
    private = re.compile(r'(?i)(?:/(?:Users|home)/|\b[a-z]:[\\/]|\bssh\s+[\w.-]+|AGENT_' + r'SCRATCH)')
    ipv4 = re.compile(r'(?<!\d)(?:\d{1,3}\.){3}\d{1,3}(?!\d)')
    networks = [ipaddress.ip_network((base, size)) for base, size in
                [(0x0A000000, 8), (0xAC100000, 12), (0xC0A80000, 16)]]
    for parent, dirs, files in os.walk(ROOT):
        dirs[:] = [d for d in dirs if d not in {'.git', 'node_modules', 'dist', '.astro'}]
        if 'target' in dirs:
            yield f'{Path(parent).relative_to(ROOT)}: keep target directories outside the repository'
            dirs.remove('target')
        for filename in files:
            if filename == '.git':
                continue
            path = Path(parent) / filename
            if path.is_symlink() or not path.is_file():
                continue
            try:
                text = path.read_text(encoding='utf-8')
            except UnicodeDecodeError:
                continue
            for number, line in enumerate(text.splitlines(), 1):
                if private.search(line):
                    yield f'{path.relative_to(ROOT)}:{number}: local path or private variable'
                for token in ipv4.findall(line):
                    try:
                        addr = ipaddress.IPv4Address(token)
                    except ipaddress.AddressValueError:
                        continue
                    if any(addr in net for net in networks):
                        yield f'{path.relative_to(ROOT)}:{number}: private network address'


def main():
    errors = [*check_hygiene(), *check_docs(), *check_workspace()]
    if errors:
        print(*sorted(errors), sep='\n', file=sys.stderr)
        return 1
    print('Workspace, runtime features, documentation and public files passed.')
    return 0


if __name__ == '__main__':
    sys.exit(main())

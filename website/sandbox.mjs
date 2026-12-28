import { execFileSync } from 'node:child_process';
import { copyFileSync, cpSync, mkdirSync } from 'node:fs';
import { homedir } from 'node:os';
import { isAbsolute, join, resolve } from 'node:path';

// Stage only deployable files. Keep Cargo products outside the site and checkout.
export function prepareSandbox() {
  const target = process.env.CARGO_TARGET_DIR;
  if (!target || !isAbsolute(target)) {
    throw new Error('Set CARGO_TARGET_DIR to an absolute build directory outside the checkout.');
  }
  const triple = 'wasm32-unknown-unknown';
  const out = '.astro/public/sandbox';
  mkdirSync(`${out}/pkg`, { recursive: true });
  cpSync('public', '.astro/public', { recursive: true });
  copyFileSync('../sandbox/app.js', `${out}/app.js`);
  // Panic locations in the shipped Wasm must be independent of the build machine.
  const flags = [
    ...(process.env.CARGO_ENCODED_RUSTFLAGS?.split('\x1f') ?? process.env.RUSTFLAGS?.split(/\s+/) ?? []),
    `--remap-path-prefix=${homedir()}=~`,
    `--remap-path-prefix=${resolve('..')}=.`,
  ];
  execFileSync('cargo', [
    'build', '--release', '--locked', '--target', triple, '--manifest-path', '../sandbox/Cargo.toml',
  ], { stdio: 'inherit', env: { ...process.env, CARGO_ENCODED_RUSTFLAGS: flags.filter(Boolean).join('\x1f') } });
  execFileSync('wasm-bindgen', [
    join(target, triple, 'release', 'hodox_sandbox.wasm'),
    '--target', 'web', '--no-typescript', '--out-dir', `${out}/pkg`,
  ], { stdio: 'inherit' });
}

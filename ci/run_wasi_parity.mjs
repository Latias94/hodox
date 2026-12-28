#!/usr/bin/env node
// Node 20+ WASI preview1 runner for hodox Gate A parity verification.
import assert from 'node:assert/strict';
import { closeSync, mkdtempSync, openSync, readFileSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { parseArgs } from 'node:util';
import { WASI } from 'node:wasi';

const usage = 'Usage: run_wasi_parity.mjs <file.wasm> [--expect-wide4 Scalar4|Wasm128] | --self-test';

// Keep the frozen digest in the shared Rust contract test alone.
const source = readFileSync(
  new URL('../crates/hodox-oracle/tests/contracts/m7_gate_a.rs', import.meta.url),
  'utf8',
);
const arrayMatch = source.match(/first\.gate_a_digest,\s*\[([\s\S]*?)\]/);
assert.ok(arrayMatch, 'Missing pinned gate_a_digest in crates/hodox-oracle/tests/contracts/m7_gate_a.rs');
const digestBytes = arrayMatch[1].match(/0x[0-9a-fA-F]{2}/g) ?? [];
assert.equal(digestBytes.length, 32, 'Expected 32 digest bytes in m7_gate_a.rs');
const golden = digestBytes.map((byte) => byte.slice(2).toLowerCase()).join('');

function parse(args) {
  const { values, positionals } = parseArgs({
    args,
    allowPositionals: true,
    options: {
      'self-test': { type: 'boolean' },
      'expect-wide4': { type: 'string' },
    },
  });
  const expected = values['expect-wide4'];
  if (values['self-test'] && args.length === 1) return { selfTest: true };
  if (
    values['self-test'] ||
    positionals.length !== 1 ||
    ![undefined, 'Scalar4', 'Wasm128'].includes(expected)
  ) {
    throw new Error(usage);
  }
  return { file: positionals[0], expected };
}

function run(bytes) {
  const dir = mkdtempSync(join(tmpdir(), 'hodox-wasi-parity-'));
  const output = join(dir, 'stdout');
  try {
    const stdout = openSync(output, 'w');
    try {
      const wasi = new WASI({
        version: 'preview1',
        args: ['parity_runner'],
        env: {},
        stdout,
        returnOnExit: true,
      });
      const instance = new WebAssembly.Instance(new WebAssembly.Module(bytes), {
        wasi_snapshot_preview1: wasi.wasiImport,
      });
      assert.equal(wasi.start(instance), 0, 'WASI parity execution failed');
    } finally {
      closeSync(stdout);
    }
    return readFileSync(output, 'utf8').trim();
  } finally {
    rmSync(dir, { recursive: true, force: true });
  }
}

function verify(output, expected) {
  const lines = output.split(/\r?\n/).map((line) => line.trim()).filter(Boolean);
  const targetMatch = /^target=wasm32-wasi\+(scalar|simd128)$/.exec(lines[0] ?? '');
  assert.ok(targetMatch, `Unexpected target line: ${lines[0] ?? '<empty>'}`);
  const backendMatch = /^wide4=(Scalar4|Wasm128) auto=\1$/.exec(lines[1] ?? '');
  assert.ok(backendMatch, `Unexpected backend line: ${lines[1] ?? '<empty>'}`);
  const digestLine = lines.find((line) => line.startsWith('gate_a_digest='));
  const digestMatch = /^gate_a_digest=([a-f0-9]{64})$/.exec(digestLine ?? '');
  assert.ok(digestMatch, `Missing gate_a_digest line in:\n${output}`);
  assert.equal(digestMatch[1], golden, 'Gate A golden digest mismatch');
  if (expected) {
    assert.equal(backendMatch[1], expected, 'Unexpected Wide4 backend');
    const expectedSimd = expected === 'Wasm128' ? 'simd128' : 'scalar';
    assert.equal(targetMatch[1], expectedSimd, 'Unexpected WASI SIMD target feature');
  }
}

try {
  const options = parse(process.argv.slice(2));
  if (options.selfTest) {
    assert.deepEqual(parse(['a.wasm', '--expect-wide4', 'Wasm128']), {
      file: 'a.wasm',
      expected: 'Wasm128',
    });
    assert.throws(() => parse([]));
    assert.throws(() => parse(['a.wasm', '--expect-wide4', 'Neon']));
    // (module (memory (export "memory") 1) (func (export "_start")))
    const tiny = '0061736d01000000010401600000030201000503010001071302066d656d6f72790200065f737461727400000a040102000b';
    assert.equal(run(Buffer.from(tiny, 'hex')), '');
    const sampleScalar = [
      'target=wasm32-wasi+scalar',
      'wide4=Scalar4 auto=Scalar4',
      `gate_a_digest=${golden}`,
    ].join('\n');
    const sampleSimd = [
      'target=wasm32-wasi+simd128',
      'wide4=Wasm128 auto=Wasm128',
      `gate_a_digest=${golden}`,
    ].join('\n');
    verify(sampleScalar, 'Scalar4');
    verify(sampleSimd, 'Wasm128');
    assert.throws(() => verify(sampleScalar, 'Wasm128'));
    assert.throws(() => verify(sampleScalar.replace(golden, '0'.repeat(64)), 'Scalar4'));
    console.log(`WASI parity self-test passed (golden=${golden})`);
  } else {
    const output = run(readFileSync(options.file));
    verify(output, options.expected);
    console.log(output);
  }
} catch (error) {
  console.error(error.message);
  process.exitCode = 1;
}

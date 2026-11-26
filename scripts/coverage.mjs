import { mkdirSync } from 'node:fs';
import { spawnSync } from 'node:child_process';
import { resolve } from 'node:path';

mkdirSync('coverage', { recursive: true });
const result = spawnSync(
  process.execPath,
  [
    '--test',
    '--experimental-test-coverage',
    '--test-coverage-include=packages/*/dist/**/*.js',
    '--test-coverage-include=apps/server/dist/**/*.js',
    '--test-coverage-include=apps/web/dist-core/**/*.js',
    '--test-coverage-exclude=**/*.test.js',
    '--test-coverage-exclude=**/*.spec.js',
    '--test-coverage-lines=60',
    '--test-reporter=dot',
    '--test-reporter=lcov',
    '--test-reporter-destination=stdout',
    '--test-reporter-destination=coverage/lcov.info',
    'packages/*/dist/**/*.test.js',
    'apps/web/dist-core/**/*.test.js',
    'apps/server/dist/**/*.test.js',
  ],
  { stdio: 'inherit', cwd: resolve(import.meta.dirname, '..') },
);
if (result.error) throw result.error;
if (result.status !== 0) {
  process.exitCode = result.status ?? 1;
} else {
  const check = spawnSync(
    process.execPath,
    ['scripts/check-sim-core-coverage.mjs'],
    {
      cwd: resolve(import.meta.dirname, '..'),
      stdio: 'inherit',
    },
  );
  if (check.error) throw check.error;
  process.exitCode = check.status ?? 1;
}

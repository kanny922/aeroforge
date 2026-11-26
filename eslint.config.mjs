import { defineConfig, globalIgnores } from 'eslint/config';
import typescriptPlugin from './scripts/eslint-typescript.mjs';

export default defineConfig([
  globalIgnores([
    'node_modules/**',
    '**/dist/**',
    '**/dist-core/**',
    'coverage/**',
    'artifacts/**',
    'pnpm-lock.yaml',
  ]),
  {
    files: ['**/*.{js,mjs,cjs}'],
    plugins: { '@typescript-eslint': typescriptPlugin },
    languageOptions: { ecmaVersion: 'latest', sourceType: 'module' },
    rules: {
      '@typescript-eslint/no-explicit-any': 'error',
      'no-restricted-properties': [
        'error',
        {
          object: 'Math',
          property: 'random',
          message: '仿真随机源必须使用注入的 PRNG。',
        },
      ],
      'max-lines': [
        'warn',
        { max: 300, skipBlankLines: true, skipComments: true },
      ],
      'max-lines-per-function': [
        'warn',
        { max: 50, skipBlankLines: true, skipComments: true },
      ],
    },
  },
  {
    files: ['**/*.{ts,tsx,mts,cts}'],
    plugins: { '@typescript-eslint': typescriptPlugin },
    processor: '@typescript-eslint/typescript',
    rules: {
      '@typescript-eslint/no-explicit-any': 'error',
      'no-restricted-properties': [
        'error',
        {
          object: 'Math',
          property: 'random',
          message: '仿真随机源必须使用注入的 PRNG。',
        },
      ],
      'max-lines': [
        'warn',
        { max: 300, skipBlankLines: true, skipComments: true },
      ],
      'max-lines-per-function': [
        'warn',
        { max: 50, skipBlankLines: true, skipComments: true },
      ],
    },
  },
  {
    files: ['**/*.{test,spec}.{ts,tsx,js,mjs}', '**/*.{test,spec}.{ts,tsx}.js'],
    rules: {
      'no-restricted-properties': 'off',
      'no-console': 'off',
    },
  },
  {
    files: ['scripts/**', 'apps/**', 'packages/cli/src/**'],
    rules: {
      'no-console': 'off',
    },
  },
  {
    files: ['packages/*/src/**'],
    ignores: [
      '**/*.{test,spec}.{ts,tsx}',
      '**/*.{test,spec}.{ts,tsx}.js',
      'packages/cli/src/**',
      'packages/cli/src/**/*.js',
    ],
    rules: {
      'no-console': ['error', { allow: ['warn', 'error'] }],
    },
  },
]);

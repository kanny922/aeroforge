import { readFileSync } from 'node:fs';
import ts from 'typescript';

const transpileOptions = {
  compilerOptions: {
    target: ts.ScriptTarget.ESNext,
    module: ts.ModuleKind.ESNext,
    jsx: ts.JsxEmit.ReactJSX,
    sourceMap: true,
    inlineSources: true,
  },
  fileName: 'source.tsx',
};

export default {
  rules: {
    'no-explicit-any': {
      meta: {
        type: 'problem',
        docs: { description: '禁止显式使用 TypeScript any 类型' },
        schema: [],
      },
      create(context) {
        return {
          Program() {
            const filename = context.physicalFilename;
            if (!/\.[cm]?tsx?$/.test(filename)) return;
            const sourceFile = ts.createSourceFile(
              filename,
              readFileSync(filename, 'utf8'),
              ts.ScriptTarget.Latest,
              true,
            );
            const visit = (node) => {
              if (node.kind === ts.SyntaxKind.AnyKeyword) {
                const position = sourceFile.getLineAndCharacterOfPosition(
                  node.getStart(sourceFile),
                );
                context.report({
                  loc: { start: position, end: position },
                  message: '禁止显式使用 any，请使用 unknown 或明确类型。',
                });
              }
              ts.forEachChild(node, visit);
            };
            visit(sourceFile);
          },
        };
      },
    },
  },
  processors: {
    typescript: {
      supportsAutofix: true,
      preprocess(text, filename) {
        const result = ts.transpileModule(text, {
          ...transpileOptions,
          fileName: filename,
        });
        return [
          {
            filename: `${filename.split(/[\\/]/).at(-1)}.js`,
            text: result.outputText,
          },
        ];
      },
      postprocess(messages) {
        return messages.flat();
      },
    },
  },
};

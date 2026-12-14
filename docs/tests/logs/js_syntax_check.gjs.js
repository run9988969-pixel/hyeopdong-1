// ES 모듈의 import/export 선언만 지우고 나머지를 함수 본문으로 파싱해 문법을 확인한다
const [, src] = imports.gi.GLib.file_get_contents(ARGV[0]);
const text = new TextDecoder().decode(src)
  .replace(/^import[\s\S]*?from\s+['"][^'"]+['"];?/gm, '')
  .replace(/^export /gm, '');
try { new Function(text); print('syntax OK'); } catch (e) { print('SYNTAX ERROR: ' + e); }

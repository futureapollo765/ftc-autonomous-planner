import assert from 'node:assert/strict';
import { createServer, request } from 'node:http';
import test from 'node:test';
import { once } from 'node:events';
import { bridge } from '../apps/cli/bridge.ts';
import { exampleProject, serializeProject } from '../packages/project/index.ts';

test('local bridge preserves UTF-8 project data split between request chunks', async () => {
  const server = createServer((incoming, response) => {
    void bridge(incoming, response, () => { response.statusCode = 404; response.end(); });
  });
  server.listen(0, '127.0.0.1');
  await once(server, 'listening');
  try {
    const address = server.address();
    assert.ok(address && typeof address !== 'string');
    const project = exampleProject();
    project.name = '机器人 · practice';
    const body = Buffer.from(serializeProject(project));
    const split = body.indexOf(Buffer.from('机')) + 1;
    const bundle = await new Promise<Record<string, string>>((resolve, reject) => {
      const outgoing = request({ hostname: '127.0.0.1', port: address.port, path: '/api/export', method: 'POST', headers: { 'Content-Type': 'application/json' } }, response => {
        assert.equal(response.headers['cache-control'], 'no-store');
        let output = '';
        response.setEncoding('utf8');
        response.on('data', chunk => { output += chunk; });
        response.on('end', () => {
          try { assert.equal(response.statusCode, 200); resolve(JSON.parse(output)); }
          catch (error) { reject(error); }
        });
      });
      outgoing.on('error', reject);
      outgoing.write(body.subarray(0, split), () => setTimeout(() => outgoing.end(body.subarray(split)), 10));
    });
    assert.equal(JSON.parse(bundle['project.ftcplan.json']).name, project.name);
  } finally {
    server.closeAllConnections();
    await new Promise<void>((resolve, reject) => server.close(error => error ? reject(error) : resolve()));
  }
});

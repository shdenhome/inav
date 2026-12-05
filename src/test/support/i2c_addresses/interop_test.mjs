import assert from 'node:assert/strict';
import {spawn} from 'node:child_process';
import {createInterface} from 'node:readline';
import {webcrypto} from 'node:crypto';
import {pathToFileURL} from 'node:url';
import {resolve} from 'node:path';

const [binary, configurator] = process.argv.slice(2);
const {I2cDeviceClient} = await import(pathToFileURL(resolve(configurator, 'js/i2cDeviceClient.js')));
const child = spawn(binary, [], {stdio: ['pipe', 'pipe', 'inherit']});
const lines = createInterface({input: child.stdout});
let pending;
lines.on('line', line => {
    const request = pending;
    pending = undefined;
    assert.ok(request, 'one outstanding native request');
    clearTimeout(request.timer);
    request.resolve(line === '!' ? {unsupported: true} : new Uint8Array(Buffer.from(line, 'hex')).buffer);
});
const exchange = (command, bytes) => new Promise((resolve, reject) => {
    assert.equal(pending, undefined);
    pending = {resolve, reject, timer: setTimeout(() => reject(new Error('native reply timeout')), 5000)};
    child.stdin.write(`${command.toString(16)}:${Buffer.from(bytes).toString('hex')}\n`);
});
const client = () => new I2cDeviceClient(exchange, () => 1, webcrypto);
try {
    const initial = client();
    await initial.detect(); await initial.load(); await initial.status();
    assert.equal(initial.catalog.length, 49);
    assert.equal(initial.writable(), true);
    const bmp = initial.catalog.find(e => e.endpointId === 0x0102);
    assert.deepEqual(bmp.defaults, [0x76]);
    assert.equal(bmp.actual, 0);
    const entry = {endpointId: 0x0102, instance: 0, busId: 2, address: 0x40};
    const saved = await initial.save([entry]);
    assert.equal(saved.persistedGeneration, saved.configGeneration);
    assert.equal(saved.configGeneration, 2);
    assert.equal(saved.flags & 1, 0);
    assert.ok(saved.flags & 2);
    const reloaded = client();
    await reloaded.detect(); await reloaded.load(); await reloaded.status();
    assert.deepEqual(reloaded.overrides, [entry]);
    assert.equal(reloaded.catalog.find(e => e.endpointId === 0x0102).resolved, 0x40);
    // LM75's unconditional probe must reject the whole candidate on the FC.
    await assert.rejects(reloaded.save([{...entry, address: 0x48}]));
    const afterFailure = client();
    await afterFailure.detect(); await afterFailure.load(); await afterFailure.status();
    assert.deepEqual(afterFailure.overrides, [entry]);
    assert.equal(afterFailure.state.persistedGeneration, 2);
    const reset = await afterFailure.save([]);
    assert.equal(reset.configGeneration, 3);
    assert.equal(reset.persistedGeneration, 3);
    console.log('real JS client ↔ real C MSP/core: catalog, save/persist, conflict atomicity and DEFAULT reset passed');
} finally {
    if (pending) clearTimeout(pending.timer);
    child.stdin.end(); lines.close(); child.kill();
}

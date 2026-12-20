'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const sourcePath = path.resolve(__dirname, '../../main/web_server/cam_stream.cc');

test('V2 HTTPS sends a known-length JPEG while legacy paths retain chunked output', () => {
    const source = fs.readFileSync(sourcePath, 'utf8');
    const response = source.slice(source.indexOf('    esp_err_t result = ESP_OK;'),
        source.indexOf('static esp_err_t frame_handler('));
    // This checks routing only; device tests must verify FPS and complete JPEG delivery.
    assert.match(response, /#if CONFIG_BOARD_TYPE_S3_ROBOT_V2\s+if \(encoder\) \{/);
    assert.match(response, /httpd_resp_send\(req, reinterpret_cast<const char\*>\(data\), length\)/);
    assert.match(response, /\} else\s+#endif\s+\{\s+for \(size_t off = 0;/);
    assert.match(response, /httpd_resp_send_chunk\(req, nullptr, 0\)/);
    assert.match(source, /CompleteSecureFrame\(req, HandleFrame\(req, &encoder, &stats\)\)/);
});

function decodeAdjacentStrings(source, offset) {
    const token = /\s+|\/\/[^\r\n]*|\/\*[\s\S]*?\*\/|"(?:\\.|[^"\\])*"|;/y;
    const strings = [];
    while (offset < source.length) {
        token.lastIndex = offset;
        const match = token.exec(source);
        assert.ok(match, `Unsupported C string initializer near offset ${offset}`);
        offset = token.lastIndex;
        if (match[0] === ';') {
            assert.ok(strings.length, 'PAGE must contain adjacent string literals');
            return strings.join('');
        }
        if (match[0].startsWith('"')) strings.push(JSON.parse(match[0]));
    }
    assert.fail('PAGE initializer has no terminating semicolon');
}

function extractPage(source, board = 'CONFIG_BOARD_TYPE_S3_ROBOT_V2') {
    const handler = source.indexOf('static esp_err_t cam_page_handler(');
    assert.notEqual(handler, -1, 'Cannot find cam_page_handler');
    source = source.slice(handler);
    source = source.replace(
        /#if (CONFIG_BOARD_TYPE_\w+(?: \|\| CONFIG_BOARD_TYPE_\w+)*)\s*\n([\s\S]*?)(?:#else\s*\n([\s\S]*?))?#endif/g,
        (_, condition, enabled, disabled = '') => condition.split(' || ').includes(board) ? enabled : disabled,
    );
    const initializer = /\bstatic\s+const\s+char\s*\*\s*PAGE\s*=/g;
    assert.ok(initializer.exec(source), 'Cannot find PAGE initializer');
    return decodeAdjacentStrings(source, initializer.lastIndex);
}

const html = extractPage(fs.readFileSync(sourcePath, 'utf8'));
const scripts = Array.from(html.matchAll(/<script\b[^>]*>([\s\S]*?)<\/script\s*>/gi));
assert.equal(scripts.length, 1, 'Expected one inline camera-page script');
const pageScript = new vm.Script(scripts[0][1], { filename: `${sourcePath}:PAGE` });

function createClock() {
    let now = 1700000000000;
    let nextId = 1;
    const active = new Map();
    const history = new Map();

    function schedule(callback, delay, repeat, args) {
        assert.equal(typeof callback, 'function', 'Timers must use callable callbacks');
        const timer = {
            id: nextId++, callback, delay: Math.max(0, Number(delay) || 0), repeat, args,
        };
        timer.due = now + timer.delay;
        active.set(timer.id, timer);
        history.set(timer.id, timer);
        return timer.id;
    }

    class FakeDate extends Date {
        constructor(...args) {
            if (args.length) super(...args);
            else super(now);
        }
        static now() { return now; }
    }

    return {
        Date: FakeDate,
        performance: { now: () => now - 1700000000000 },
        setTimeout: (callback, delay, ...args) => schedule(callback, delay, false, args),
        setInterval: (callback, delay, ...args) => schedule(callback, delay, true, args),
        clearTimeout: (id) => active.delete(id),
        clearInterval: (id) => active.delete(id),
        timeouts: () => [...active.values()].filter((timer) => !timer.repeat),
        has: (id) => active.has(id),
        advance(milliseconds) {
            const target = now + milliseconds;
            let iterations = 0;
            while (true) {
                const timer = [...active.values()]
                    .filter((item) => item.due <= target)
                    .sort((a, b) => a.due - b.due || a.id - b.id)[0];
                if (!timer) break;
                assert.ok(++iterations <= 1000, 'Timer loop did not settle');
                now = timer.due;
                if (timer.repeat) timer.due += Math.max(1, timer.delay);
                else active.delete(timer.id);
                timer.callback(...timer.args);
            }
            now = target;
        },
        fireLate(id) {
            // Model a callback already queued by the browser before cancellation.
            const timer = history.get(id);
            assert.ok(timer, `Unknown timer ${id}`);
            timer.callback(...timer.args);
        },
    };
}

function eventTarget() {
    const listeners = new Map();
    return {
        addEventListener(type, listener) {
            if (!listeners.has(type)) listeners.set(type, []);
            listeners.get(type).push(listener);
        },
        dispatch(type, properties = {}) {
            for (const listener of listeners.get(type) || []) {
                listener({ type, preventDefault() {}, ...properties });
            }
        },
    };
}

function createHarness({ secure = false, board = 'CONFIG_BOARD_TYPE_S3_ROBOT_V2', streaming = false } = {}) {
    const html = extractPage(fs.readFileSync(sourcePath, 'utf8'), board);
    const script = html.match(/<script\b[^>]*>([\s\S]*?)<\/script\s*>/i);
    assert.ok(script, 'Expected an inline camera-page script');
    const pageScript = new vm.Script(script[1], { filename: `${sourcePath}:PAGE:${board}` });
    const clock = createClock();
    const elements = new Map();
    const requests = [];
    const fetches = [];
    const sockets = [];
    function fetch(url, options) {
        return new Promise((resolve, reject) => {
            fetches.push({
                url: String(url), options, reject, resolve,
                respond(body, { ok = true, status = ok ? 200 : 400 } = {}) {
                    resolve({ ok, status, json: async () => body });
                },
            });
        });
    }
    for (const match of html.matchAll(/\bid=['"]([^'"]+)['"]/g)) {
        const attributes = new Map();
        const element = Object.assign(eventTarget(), {
            style: {}, textContent: '', offsetWidth: 64,
            classList: { toggle() {} },
            getBoundingClientRect: () => ({ left: 0, top: 0, width: 240, height: 240 }),
            getAttribute: (name) => attributes.has(name) ? attributes.get(name) : null,
            hasAttribute: (name) => attributes.has(name),
            removeAttribute: (name) => attributes.delete(name),
            setAttribute(name, value) {
                if (name === 'src') this.src = value;
                else attributes.set(name, String(value));
            },
        });
        Object.defineProperty(element, 'src', {
            get: () => attributes.get('src') || '',
            set(value) {
                attributes.set('src', String(value));
                if (match[1] === 'v' && value) requests.push(String(value));
            },
        });
        elements.set(match[1], element);
    }

    class FakeWebSocket {
        static OPEN = 1;
        constructor(url) {
            this.url = url;
            this.readyState = FakeWebSocket.OPEN;
            this.sent = [];
            sockets.push(this);
        }
        send(data) { this.sent.push(data); }
        close() {
            this.readyState = 3;
            if (this.onclose) this.onclose({});
        }
    }

    const opened = [];
    const selectors = new Map();
    const window = Object.assign(eventTarget(), {
        isSecureContext: secure,
        open: (...args) => opened.push(args),
    });
    const document = Object.assign(eventTarget(), {
        hidden: false,
        querySelector(selector) {
            if (!selectors.has(selector)) selectors.set(selector, {});
            return selectors.get(selector);
        },
        getElementById: (id) => elements.get(id) || null,
    });
    const location = {
        protocol: secure ? 'https:' : 'http:', hostname: 'robot.test', host: 'robot.test', href: '/cam',
        reloadCount: 0,
        reload() { this.reloadCount++; },
    };
    const sandbox = {
        window, document, location, navigator: {}, console,
        WebSocket: FakeWebSocket, Date: clock.Date, performance: clock.performance, fetch,
        setTimeout: clock.setTimeout, clearTimeout: clock.clearTimeout,
        setInterval: clock.setInterval, clearInterval: clock.clearInterval,
    };
    if (streaming) Object.assign(sandbox, { AbortController, ReadableStream, Blob, URL });
    Object.assign(window, sandbox);
    const context = vm.createContext(sandbox);
    pageScript.runInContext(context, { timeout: 1000 });
    return { clock, context, elements, location, requests, fetches, sockets, window, opened, selectors, image: elements.get('v') };
}

function cameraTimeouts(harness) {
    return harness.clock.timeouts().filter(timer => timer.id !== harness.context.profileTimer);
}

function onlyRetry(harness, delay) {
    const timers = cameraTimeouts(harness);
    assert.equal(timers.length, 1, 'Exactly one reconnect timer must be pending');
    if (delay !== undefined) assert.equal(timers[0].delay, delay, 'Unexpected reconnect delay');
    return timers[0];
}

function assertStreamRemoved(harness) {
    assert.equal(harness.image.getAttribute('src'), null, 'Camera src must be removed');
}

const profileState = (profile, camMode = 1) => ({
    cam_mode: camMode,
    profile,
    jpeg_quality: profile === 'quality' ? 65 : 28,
    frame_period_ms: profile === 'quality' ? 250 : 0,
});

function assertProfileSelected(harness, profile) {
    for (const name of ['speed', 'quality']) {
        const button = harness.elements.get(name === 'speed' ? 'profileSpeed' : 'profileQuality');
        assert.equal(button.getAttribute('aria-pressed'), String(name === profile));
    }
}

// Drain fetch and response.json promise continuations across the VM boundary.
const settleAsync = () => new Promise(setImmediate);

async function readProfile(harness, profile = 'speed') {
    assert.equal(harness.fetches.length, 1, 'V2 must read profile state once on page load');
    assert.equal(harness.fetches[0].url, '/cam_mode?read=1');
    assert.equal(harness.fetches[0].options.cache, 'no-store');
    harness.fetches[0].respond(profileState(profile));
    await settleAsync();
    assertProfileSelected(harness, profile);
}

function startStream(h) {
    const request = h.fetches.at(-1);
    assert.match(request.url, /^http:\/\/robot\.test:81\/stream\?/);
    let controller;
    const body = new ReadableStream({ start(c) { controller = c; } });
    request.resolve({ ok: true, body });
    return controller;
}

const part = value => Buffer.from(`--camframe\r\nContent-Type: image/jpeg\r\nContent-Length: ${value.length}\r\n\r\n${value}\r\n`);

test('HTTP split frames and slow decode retain only the latest waiting frame', async () => {
    const h = createHarness({ streaming: true });
    const stream = startStream(h);
    for (const byte of part('one')) stream.enqueue(Uint8Array.of(byte));
    stream.enqueue(Buffer.concat([part('two'), part('three')]));
    await settleAsync();
    const { resolveObjectURL } = require('node:buffer');
    assert.equal(h.requests.length, 1);
    assert.equal(await resolveObjectURL(h.requests[0]).text(), 'one');
    h.image.onload();
    assert.equal(resolveObjectURL(h.requests[0]), undefined);
    assert.equal(await resolveObjectURL(h.requests[1]).text(), 'three');
    h.image.onload();
    assert.equal(h.requests.length, 2);
    stream.close();
    await settleAsync();
    assert.equal(h.fetches[1].options.signal.aborted, true);
    onlyRetry(h, 1000);
});

test('HTTP unavailable stream reader releases fetch before serial JPEG fallback', async () => {
    const h = createHarness({ streaming: true });
    h.fetches[1].resolve({ ok: true, body: {} });
    await settleAsync();
    assert.equal(h.fetches[1].options.signal.aborted, true);
    assert.equal(h.requests.length, 0);
    h.clock.advance(1000);
    assert.ok(h.requests[0].startsWith('http://robot.test:81/frame?'));
    h.clock.advance(500);
    assert.equal(h.requests.length, 1);
    h.image.onload();
    h.clock.advance(1);
    assert.equal(h.requests.length, 2);
    assert.equal(h.elements.get('tip').textContent, '');
    h.context.leaveCamPage();
    h.clock.advance(10000);
    assert.equal(h.requests.length, 2);
});

test('HTTP mid-frame stall aborts one connection and ignores late data after retry', async () => {
    const h = createHarness({ streaming: true });
    const stream = startStream(h);
    stream.enqueue(part('first'));
    await settleAsync();
    h.clock.advance(5000);
    h.image.onload();
    const oldError = h.image.onerror;
    stream.enqueue(part('slow').subarray(0, -3));
    await settleAsync();
    h.clock.advance(7999);
    assert.equal(h.fetches[1].options.signal.aborted, false);
    h.clock.advance(1);
    assert.equal(h.fetches[1].options.signal.aborted, true);
    assertStreamRemoved(h);
    h.clock.advance(1000);
    assert.equal(h.fetches.length, 3);
    const fresh = startStream(h);
    stream.enqueue(Buffer.from('w\r\n'));
    oldError();
    await settleAsync();
    assert.equal(h.requests.length, 1);
    fresh.enqueue(part('new'));
    await settleAsync();
    h.image.onload();
    assert.equal(h.elements.get('tip').textContent, '');
    assert.equal(h.fetches[2].options.signal.aborted, false);
    h.context.leaveCamPage();
    assert.equal(h.fetches[2].options.signal.aborted, true);
});

test('HTTP repeated opens, visibility changes and late responses cannot duplicate streams', async () => {
    const h = createHarness({ streaming: true });
    const doc = h.context.document;
    for (const hidden of [false, true, true, false, false]) {
        doc.hidden = hidden;
        doc.dispatch('visibilitychange');
        h.context.toggleCam(true);
        h.context.openCamStream();
    }
    assert.equal(h.fetches.length, 3, 'One profile read and two stream sessions');
    assert.equal(h.fetches[1].options.signal.aborted, true);
    h.fetches[1].reject(new Error('old session'));
    await settleAsync();
    assert.equal(h.fetches[2].options.signal.aborted, false);
    const stream = startStream(h);
    stream.enqueue(Buffer.from('--camframe\r\nContent-Length: 99999999\r\n\r\n'));
    await settleAsync();
    assert.equal(h.fetches[2].options.signal.aborted, true);
    onlyRetry(h, 1000);
    h.context.toggleCam(false);
    h.clock.advance(20000);
    assert.equal(h.fetches.length, 3);
});

test('V2 HTTP keeps one MJPEG stream across profile changes and reconnects after a drop', async () => {
    const h = createHarness();
    await readProfile(h);
    assert.equal(h.sockets[0].url, 'ws://robot.test/ws');
    assert.ok(h.requests[0].startsWith('http://robot.test:81/stream?t='));
    for (const profile of ['quality', 'speed']) {
        h.context.setCamProfile(profile);
        h.fetches.at(-1).respond(profileState(profile));
        await settleAsync();
        assertProfileSelected(h, profile);
        h.image.onload();
        assert.equal(h.requests.length, 1);
    }
    h.image.onerror();
    onlyRetry(h, 1000).callback();
    assert.equal(h.requests.length, 2);
    assert.ok(h.requests[1].startsWith('http://robot.test:81/stream?t='));
    h.elements.get('exit').onclick();
    assertStreamRemoved(h);
});

test('camera-only mode never starts audio or redirects when talk is disabled', () => {
    assert.match(html, /id='talk' disabled/);
    for (const secure of [false, true]) {
        const h = createHarness({ secure });
        assert.equal(h.context.audioEnabled, false);
        h.elements.get('talk').onclick();
        assert.equal(h.location.href, '/cam');
        assert.equal(h.context.talkOn, false);
        assert.equal(h.sockets[0].sent.length, 0);
        assert.match(h.elements.get('tip').textContent, /声传已关闭/);
    }
});

// Exercise the dormant microphone implementation separately from the shipped camera-only UI.
function intercomHarness(board) {
    const h = createHarness({ secure: true, board });
    h.context.audioEnabled = true;
    return h;
}

test('V2 joy requires a fresh pong, stamps repeats and releases immediately on backlog', () => {
    const h = createHarness();
    const sock = h.sockets[0];
    const press = () => h.elements.get('joy').dispatch('mousedown', { clientX: 120, clientY: 32 });
    const joy = () => sock.sent.map(JSON.parse).filter(m => m.t === 'joy');
    sock.onopen();
    press();
    assert.equal(h.context.drag, false);
    assert.deepEqual(joy().at(-1), { t:'joy', s:0, th:0 });
    sock.onmessage({ data:'{"t":"pong","ms":4294967295}' });
    press();
    h.clock.advance(200);
    assert.deepEqual(joy().slice(-2), [1, 2].map(seq => ({ t:'joy', s:0, th:100, seq, stamp:4294967295 })));
    sock.bufferedAmount = 1;
    h.clock.advance(200);
    assert.equal(h.context.drag, false);
    assert.deepEqual(joy().at(-1), { t:'joy', s:0, th:0 });
    sock.bufferedAmount = 0;
    h.clock.advance(800);
    press();
    assert.equal(h.context.drag, false);
    assert.equal(joy().filter(m => m.th).length, 2);
});

test('V2 heartbeat timeout, late callbacks and old drag cannot affect the replacement socket', () => {
    const h = createHarness({ secure:true });
    const old = h.sockets[0];
    old.onopen();
    old.onmessage({ data:'{"t":"pong","ms":100}' });
    h.elements.get('joy').dispatch('mousedown', { clientX:120, clientY:32 });
    h.context.document.dispatch('mousemove', { clientX:100, clientY:40 });
    const { jTimer, keepAlive, heartbeat } = h.context;
    assert.ok(jTimer && keepAlive && heartbeat);
    h.clock.advance(3000);
    old.onmessage({ data:'{"t":"pong","ms":-1}' });
    old.onmessage({ data:'{"t":"hb"}' });
    h.clock.advance(500);
    assert.equal(old.readyState, 3);
    assert.equal(h.context.ws, null);
    old.onerror();
    h.clock.advance(1000);
    assert.equal(h.sockets.length, 2);
    const next = h.sockets[1];
    next.onopen();
    old.onmessage({ data:'{"t":"pong","ms":222}' });
    assert.equal(h.context.driveStamp, null);
    next.onmessage({ data:'{"t":"pong","ms":333}' });
    h.elements.get('joy').dispatch('mousedown', { clientX:120, clientY:32 });
    const before = [...next.sent];
    for (const timer of [jTimer, keepAlive, heartbeat]) h.clock.fireLate(timer);
    old.onopen(); old.onclose(); old.onerror();
    assert.deepEqual(next.sent, before);
    assert.equal(h.context.ws, next);
    h.context.document.dispatch('mouseup');
    assert.deepEqual(JSON.parse(next.sent.at(-1)), { t:'joy', s:0, th:0 });
});

test('V2 hidden page stops and cancels retries, foreground requires a new gesture', () => {
    const h = createHarness();
    const doc = h.context.document;
    const sock = h.sockets[0];
    sock.onopen();
    sock.onmessage({ data:'{"t":"pong","ms":100}' });
    h.elements.get('joy').dispatch('mousedown', { clientX:120, clientY:32 });
    doc.hidden = true;
    doc.dispatch('visibilitychange');
    assert.equal(JSON.parse(sock.sent.at(-1)).t, 'stop');
    assert.equal(h.context.drag, false);
    h.clock.advance(5000);
    assert.equal(h.sockets.length, 1);
    doc.hidden = false;
    doc.dispatch('visibilitychange');
    h.sockets[1].onopen();
    h.sockets[1].onmessage({ data:'{"t":"pong","ms":5000}' });
    h.clock.advance(600);
    assert.equal(h.sockets[1].sent.map(JSON.parse).some(m => m.t === 'joy'), false);
});

test('HTTPS shows camera and controls with same-origin frames and WSS', () => {
    const h = createHarness({ secure: true });
    assert.equal(h.sockets[0].url, 'wss://robot.test/ws');
    assert.equal(h.requests.length, 1);
    assert.ok(h.requests[0].startsWith('https://robot.test/frame?'));
    assert.equal(h.context.camOn, true);
    assert.equal(h.selectors.size, 0);
    h.sockets[0].onopen();
    assert.deepEqual(h.sockets[0].sent.map(JSON.parse).map(m => m.t), ['ping', 'control_enter']);
    h.context.talkOn = true;
    for (let i = 0; i < 20; i++) {
        h.clock.advance(500);
        assert.deepEqual(JSON.parse(h.sockets[0].sent.at(-1)), { t: 'ping', drive: 1 });
        h.sockets[0].onmessage({ data: JSON.stringify({ t: 'pong', ms: i * 500 }) });
    }
    h.sockets[0].onmessage({ data: JSON.stringify({ t: 'state', ctrl: false }) });
    assert.equal(h.context.talkOn, false);
    h.elements.get('exit').onclick();
    h.clock.advance(300);
    assert.equal(h.location.href, 'http://robot.test/');
});

test('HTTPS microphone sends 16k PCM and drops audio during network backlog', async () => {
    const h = intercomHarness();
    let stopped = 0;
    const processor = { connect() {}, disconnect() {} };
    const ac = {
        state: 'running', sampleRate: 16000, destination: {},
        createMediaStreamSource: () => ({ connect() {}, disconnect() {} }),
        createScriptProcessor: () => processor,
    };
    h.context.actx = ac;
    h.context.navigator.mediaDevices = {
        getUserMedia: async () => ({ getTracks: () => [{ stop() { stopped++; } }] }),
    };
    h.context.toggleTalk();
    await new Promise(setImmediate);
    assert.equal(h.context.talkOn, true);
    const input = new Float32Array(1024).fill(0.5);
    const output = new Float32Array(1024).fill(1);
    const event = {
        inputBuffer: { getChannelData: () => input },
        outputBuffer: { getChannelData: () => output },
    };
    processor.onaudioprocess(event);
    const binary = h.sockets[0].sent.filter((frame) => typeof frame !== 'string');
    assert.equal(binary.length, 3);
    assert.ok(binary.every((frame) => frame.byteLength === 640));
    assert.equal(new Int16Array(binary[0])[0], 16383);
    assert.ok(output.every((value) => value === 0));
    h.sockets[0].bufferedAmount = 6401;
    const before = h.sockets[0].sent.length;
    processor.onaudioprocess(event);
    assert.equal(h.sockets[0].sent.length, before);
    h.context.stopTalk();
    assert.equal(stopped, 1);
    assert.equal(processor.onaudioprocess, null);
});

test('HTTPS frame polling is sequential and stops when camera closes', () => {
    const h = createHarness({ secure: true });
    assert.equal(h.requests.length, 1);
    h.clock.advance(1000);
    assert.equal(h.requests.length, 1, 'Do not request another frame before image load');
    h.image.onload();
    assert.equal(onlyRetry(h, 0).delay, 0);
    h.clock.advance(0);
    assert.equal(h.requests.length, 2);
    h.clock.advance(1000);
    assert.equal(h.requests.length, 2, 'The next request must still wait for image load');
    h.context.talkOn = true;
    h.image.onload();
    const timer = onlyRetry(h, 0);
    h.context.toggleCam(false);
    h.clock.fireLate(timer.id);
    assert.equal(h.requests.length, 2);
    assertStreamRemoved(h);
});

for (const [board, intercomDelay] of [
    ['CONFIG_BOARD_TYPE_S3_ROBOT_V2', 0],
    ['CONFIG_BOARD_TYPE_ZHENGCHEN_TOY', 20],
]) {
    test(`${board} HTTPS requests promptly without accumulating requests during intercom`, () => {
        const h = createHarness({ secure: true, board });
        for (let i = 0; i < 3; i++) {
            h.image.onload();
            onlyRetry(h, 0);
            h.clock.advance(0);
            assert.equal(h.requests.length, i + 2);
        }
        h.context.talkOn = true;
        h.image.onload();
        onlyRetry(h, intercomDelay);
        if (intercomDelay) {
            h.clock.advance(intercomDelay - 1);
            assert.equal(h.requests.length, 4);
            h.clock.advance(1);
        } else {
            h.clock.advance(0);
        }
        assert.equal(h.requests.length, 5);
        h.clock.advance(1000);
        assert.equal(h.requests.length, 5, 'Slow frames cannot create a request backlog');
        h.context.leaveCamPage();
        h.clock.advance(10000);
        assert.equal(h.requests.length, 5);
        assertStreamRemoved(h);
    });
}

test('V2 reads the actual camera profile without changing control or starting another frame', async () => {
    const h = createHarness({ secure: true });
    assert.equal(h.context.camProfile, 'speed');
    assert.equal(h.context.camFramePeriod, 0);
    assert.ok(h.elements.get('profileSpeed'));
    assert.ok(h.elements.get('profileQuality'));
    h.sockets[0].onopen();
    const commands = [...h.sockets[0].sent];
    await readProfile(h, 'quality');
    assert.equal(h.context.camProfile, 'quality');
    assert.equal(h.context.camFramePeriod, 250);
    assert.equal(h.requests.length, 1, 'Reading state must leave the in-flight frame alone');
    assert.deepEqual(h.sockets[0].sent, commands, 'Profile reads must not enter or exit control');
});

test('V2 profile selection waits for and applies the authoritative response', async () => {
    const h = createHarness({ secure: true });
    await readProfile(h);
    h.sockets[0].onopen();
    h.context.talkOn = true;
    const commands = [...h.sockets[0].sent];
    h.elements.get('profileQuality').onclick();
    const request = h.fetches.at(-1);
    assert.equal(request.url, '/cam_mode?profile=quality');
    assert.equal(request.options.cache, 'no-store');
    assert.equal(h.context.camProfile, 'speed', 'A requested profile is not yet applied');
    assert.equal(h.context.camFramePeriod, 0);
    assertProfileSelected(h, 'speed');
    assert.equal(h.elements.get('profileSpeed').disabled, true);
    assert.equal(h.elements.get('profileQuality').disabled, true);
    request.respond(profileState('quality', 0));
    await settleAsync();
    assert.equal(h.context.camProfile, 'quality');
    assert.equal(h.context.camFramePeriod, 250);
    assert.equal(h.context.talkOn, true, 'Profile-only changes must preserve intercom');
    assert.equal(h.context.camOn, true, 'Profile response control state must not close the camera');
    assert.deepEqual(h.sockets[0].sent, commands, 'Selecting a profile must send no control commands');
    assert.equal(h.requests.length, 1, 'Selection must not overlap the pending frame');
    assert.equal(h.elements.get('profileSpeed').disabled, false);
    assert.equal(h.elements.get('profileQuality').disabled, false);

    h.elements.get('profileSpeed').onclick();
    assert.equal(h.fetches.at(-1).url, '/cam_mode?profile=speed');
    h.fetches.at(-1).respond(profileState('quality'));
    await settleAsync();
    assert.equal(h.context.camProfile, 'quality', 'Server response takes precedence over requested selection');
    assert.equal(h.context.camFramePeriod, 250);
    assertProfileSelected(h, 'quality');
});

test('V2 validates profile values and serializes requests while a selection is pending', async () => {
    const h = createHarness({ secure: true });
    await readProfile(h);
    for (const invalid of ['', 'Quality', 'quality&on=0', 'speed ', null, undefined]) {
        h.context.setCamProfile(invalid);
    }
    assert.equal(h.fetches.length, 1, 'Invalid profiles must not issue requests');
    h.elements.get('profileQuality').onclick();
    h.context.setCamProfile('speed');
    h.elements.get('profileQuality').onclick();
    assert.equal(h.fetches.length, 2, 'Only one profile mutation may be in flight');
    h.fetches[1].respond(profileState('quality'));
    await settleAsync();
    assertProfileSelected(h, 'quality');
});

test('V2 rejects malformed profile responses without applying their selection or pacing', async () => {
    const h = createHarness({ secure: true });
    await readProfile(h, 'quality');
    for (const invalid of [
        null,
        { ...profileState('speed'), profile: 'fast' },
        { ...profileState('speed'), jpeg_quality: 65 },
        { ...profileState('speed'), frame_period_ms: 250 },
        { ...profileState('speed'), frame_period_ms: '0' },
    ]) {
        h.elements.get('profileSpeed').onclick();
        h.fetches.at(-1).respond(invalid);
        await settleAsync();
        assert.equal(h.context.camProfile, 'quality');
        assert.equal(h.context.camFramePeriod, 250);
        assertProfileSelected(h, 'quality');
        assert.equal(h.elements.get('profileSpeed').disabled, false);
        assert.match(h.elements.get('profileStatus').textContent, /失败/);
    }
    assert.equal(h.requests.length, 1, 'Rejected responses cannot start frame requests');
});

for (const requestKind of ['read', 'selection']) {
    test(`V2 stalled ${requestKind} times out, permits retry, and fences the old response`, async () => {
        const h = createHarness({ secure: true });
        if (requestKind === 'selection') {
            await readProfile(h);
            h.elements.get('profileQuality').onclick();
        }
        // Keep frame retries out of this profile request deadline test.
        h.context.toggleCam(false);
        const stale = h.fetches.at(-1);
        const timeout = h.context.profileTimer;
        assert.ok(h.clock.has(timeout));
        assert.equal(h.clock.timeouts().length, 1);
        h.clock.advance(7999);
        assert.equal(h.elements.get('profileSpeed').disabled, true);
        h.clock.advance(1);
        assert.equal(h.context.profileBusy, false);
        assert.equal(h.context.profileTimer, null);
        assert.equal(h.clock.timeouts().length, 0);
        assert.equal(h.context.camProfile, 'speed');
        assert.match(h.elements.get('profileStatus').textContent, /超时/);
        assert.equal(h.elements.get('profileSpeed').disabled, false);
        assert.equal(h.elements.get('profileQuality').disabled, false);

        h.elements.get('profileSpeed').onclick();
        const retry = h.fetches.at(-1);
        const retryTimeout = h.context.profileTimer;
        assert.notEqual(retry, stale);
        // An old timer callback already queued must not release the new request.
        h.clock.fireLate(timeout);
        assert.equal(h.context.profileBusy, true);
        assert.equal(h.context.profileTimer, retryTimeout);
        retry.respond(profileState('speed'));
        await settleAsync();
        assert.equal(h.clock.has(retryTimeout), false, 'Success cancels the profile timeout');
        assert.equal(h.clock.timeouts().length, 0);
        const status = h.elements.get('profileStatus').textContent;
        stale.respond(profileState('quality'));
        await settleAsync();
        assert.equal(h.context.camProfile, 'speed', 'Late timed-out response cannot override the retry');
        assert.equal(h.context.camFramePeriod, 0);
        assertProfileSelected(h, 'speed');
        assert.equal(h.elements.get('profileStatus').textContent, status);
        assert.equal(h.requests.length, 1, 'Timeout and retry must not restart a closed camera');
        assertStreamRemoved(h);
    });
}

for (const failure of ['network', 'http']) {
    test(`V2 ${failure} profile failure retains the applied profile and frame pacing`, async () => {
        const h = createHarness({ secure: true });
        await readProfile(h, 'quality');
        h.elements.get('profileSpeed').onclick();
        if (failure === 'network') h.fetches.at(-1).reject(new Error('offline'));
        else h.fetches.at(-1).respond(profileState('speed'), { ok: false, status: 400 });
        await settleAsync();
        assert.equal(h.context.camProfile, 'quality');
        assert.equal(h.context.camFramePeriod, 250);
        assert.equal(h.elements.get('profileSpeed').disabled, false);
        assert.equal(h.elements.get('profileQuality').disabled, false);
        assert.ok(h.elements.get('profileStatus').textContent, 'Failure must remain visible');
        const status = h.elements.get('profileStatus').textContent;
        h.clock.advance(50);
        h.image.onload();
        assert.equal(h.elements.get('profileStatus').textContent, status,
            'A successful frame must not erase a profile request error');
        onlyRetry(h, 200);
        h.clock.advance(200);
        assert.equal(h.requests.length, 2);
    });
}

test('V2 quality pacing is start-to-start and sequential even when frames are slow', async () => {
    const h = createHarness({ secure: true });
    await readProfile(h, 'quality');
    h.clock.advance(80);
    h.image.onload();
    onlyRetry(h, 170);
    h.clock.advance(169);
    assert.equal(h.requests.length, 1);
    h.clock.advance(1);
    assert.equal(h.requests.length, 2, 'The next frame starts 250ms after the preceding start');
    h.clock.advance(600);
    assert.equal(h.requests.length, 2, 'A slow frame must not create overlapping requests');
    h.image.onload();
    onlyRetry(h, 0);
    h.clock.advance(0);
    assert.equal(h.requests.length, 3, 'A frame taking over 250ms needs no additional delay');
    h.clock.advance(30);
    h.image.onload();
    onlyRetry(h, 220);
    h.context.leaveCamPage();
});

test('V2 switching back to speed removes the quality delay without overlapping frames', async () => {
    const h = createHarness({ secure: true });
    await readProfile(h, 'quality');
    h.clock.advance(60);
    h.elements.get('profileSpeed').onclick();
    h.fetches.at(-1).respond(profileState('speed'));
    await settleAsync();
    assert.equal(h.requests.length, 1, 'Applying speed must not restart an in-flight image');
    h.image.onload();
    onlyRetry(h, 0);
    h.clock.advance(0);
    assert.equal(h.requests.length, 2);
    h.clock.advance(1000);
    assert.equal(h.requests.length, 2, 'Speed still waits for each image to complete');
    h.image.onload();
    onlyRetry(h, 0);
    h.clock.advance(0);
    assert.equal(h.requests.length, 3);
    h.context.leaveCamPage();
});

for (const action of ['exit', 'beforeunload', 'pagehide']) {
    for (const requestKind of ['read', 'selection']) {
        test(`V2 late ${requestKind} response after ${action} cannot restart camera frames`, async () => {
            const h = createHarness({ secure: true });
            if (requestKind === 'selection') {
                await readProfile(h);
                h.elements.get('profileQuality').onclick();
            }
            const pending = h.fetches.at(-1);
            const profileBefore = h.context.camProfile;
            const deadline = onlyRetry(h, 8000);
            const profileTimeout = h.context.profileTimer;
            assert.ok(h.clock.has(profileTimeout));
            if (action === 'exit') h.elements.get('exit').onclick();
            else h.window.dispatch(action);
            assert.equal(h.clock.has(profileTimeout), false, 'Leaving cancels the profile timeout');
            assert.equal(h.context.profileTimer, null);
            const status = h.elements.get('profileStatus').textContent;
            h.clock.fireLate(profileTimeout);
            assert.equal(h.elements.get('profileStatus').textContent, status,
                'A canceled profile timeout must not update the departed page');
            const frames = h.requests.length;
            pending.respond(profileState('quality'));
            await settleAsync();
            assert.equal(h.context.camProfile, profileBefore, 'A departed page must ignore profile responses');
            h.clock.fireLate(deadline.id);
            h.image.onload();
            h.image.onerror();
            h.clock.advance(20000);
            assert.equal(h.requests.length, frames);
            assert.equal(h.clock.timeouts().length, 0);
            assertStreamRemoved(h);
        });
    }
}

for (const board of ['CONFIG_BOARD_TYPE_S3_ROBOT', 'CONFIG_BOARD_TYPE_ZHENGCHEN_TOY']) {
    test(`${board} keeps existing frame behavior without V2 profile requests`, () => {
        const h = createHarness({ secure: true, board });
        assert.equal(h.fetches.length, 0);
        assert.equal(h.elements.has('profileSpeed'), false);
        assert.equal(h.elements.has('profileQuality'), false);
        const sequential = board === 'CONFIG_BOARD_TYPE_ZHENGCHEN_TOY';
        const expectedPath = sequential ? '/frame' : '/stream';
        assert.equal(new URL(h.requests[0]).pathname, expectedPath);
        h.image.onload();
        if (sequential) {
            onlyRetry(h, 0);
            h.clock.advance(0);
            assert.equal(h.requests.length, 2);
        } else {
            assert.equal(h.clock.timeouts().length, 0);
            assert.equal(h.requests.length, 1);
        }
        h.context.leaveCamPage();
    });
}

test('HTTPS stalled frame is canceled and retried after a bounded deadline', () => {
    const h = createHarness({ secure: true });
    const watchdog = onlyRetry(h, 8000);
    h.clock.advance(7999);
    assert.equal(h.requests.length, 1);
    h.clock.advance(1);
    assertStreamRemoved(h);
    assert.equal(onlyRetry(h, 1000).delay, 1000);
    h.clock.advance(1000);
    assert.equal(h.requests.length, 2);
    h.clock.fireLate(watchdog.id);
    assert.equal(h.requests.length, 2, 'Old deadline must not cancel a newer frame');
    assert.ok(h.image.hasAttribute('src'));
});

test('HTTPS deadline is canceled on camera close and page exit', () => {
    for (const leave of [h => h.context.toggleCam(false), h => h.context.leaveCamPage()]) {
        const h = createHarness({ secure: true });
        const watchdog = onlyRetry(h, 8000);
        leave(h);
        h.clock.fireLate(watchdog.id);
        h.clock.advance(10000);
        assert.equal(h.requests.length, 1);
        assertStreamRemoved(h);
    }
});

test('HTTPS restored video clears reconnect notice while intercom remains on', () => {
    const h = createHarness({ secure: true });
    h.context.talkOn = true;
    h.image.onerror();
    assert.match(h.elements.get('tip').textContent, /正在重连/);
    h.clock.advance(1000);
    h.image.onload();
    assert.equal(h.context.talkOn, true);
    assert.equal(h.elements.get('tip').textContent, '');
});

test('talk button requests permission on click and toggles off', async () => {
    const h = intercomHarness();
    let requested = 0;
    let stopped = 0;
    h.context.actx = {
        state: 'running', sampleRate: 16000, destination: {},
        createMediaStreamSource: () => ({ connect() {}, disconnect() {} }),
        createScriptProcessor: () => ({ connect() {}, disconnect() {} }),
    };
    h.context.navigator.mediaDevices = { getUserMedia: async () => {
        requested++;
        return { getTracks: () => [{ stop() { stopped++; } }] };
    } };
    assert.equal(requested, 0);
    h.elements.get('talk').onclick();
    await new Promise(setImmediate);
    assert.equal(requested, 1);
    assert.equal(h.context.talkOn, true);
    h.elements.get('talk').onclick();
    assert.equal(h.context.talkOn, false);
    assert.equal(stopped, 1);
    assert.deepEqual(h.opened, []);
    assert.equal(h.location.href, '/cam');
    assert.equal(h.context.camOn, true);
});

test('permission denial returns talk toggle to off', async () => {
    const h = intercomHarness();
    h.context.actx = { state: 'running' };
    h.context.navigator.mediaDevices = { getUserMedia: async () => {
        throw { name: 'NotAllowedError' };
    } };
    h.elements.get('talk').onclick();
    await new Promise(setImmediate);
    assert.equal(h.context.talkOn, false);
    assert.equal(JSON.parse(h.sockets[0].sent.at(-1)).t, 'audio_off');
});

test('late permission result cannot attach an older microphone request', async () => {
    const h = intercomHarness();
    const resolveRequests = [];
    let staleStopped = 0;
    h.context.actx = { state: 'running' };
    h.context.navigator.mediaDevices = { getUserMedia: () => new Promise(resolve => resolveRequests.push(resolve)) };
    h.elements.get('talk').onclick();
    h.elements.get('talk').onclick();
    h.elements.get('talk').onclick();
    resolveRequests[0]({ getTracks: () => [{ stop() { staleStopped++; } }] });
    await new Promise(setImmediate);
    assert.equal(staleStopped, 1);
    assert.equal(h.context.micStream, null);
    h.context.stopTalk();
});

test('Zhengchen hides driving controls and never enters motor control on connect or reconnect', () => {
    const board = 'CONFIG_BOARD_TYPE_ZHENGCHEN_TOY';
    const zhengchen = extractPage(fs.readFileSync(sourcePath, 'utf8'), board);
    assert.ok(zhengchen.includes('var secureIntercom=false;'));
    assert.ok(zhengchen.includes("<div class='drive-row' hidden>"));
    const h = createHarness({ secure: true, board });
    assert.equal(h.context.driveEnabled, false);
    assert.ok(h.requests[0].startsWith('https://robot.test/frame?'));
    h.sockets[0].onopen();
    h.context.sendJoy(80, 100);
    h.context.joySend(80, 100);
    h.elements.get('joy').dispatch('mousedown', { clientX: 200, clientY: 200 });
    h.context.document.dispatch('mouseup');
    h.sockets[0].close();
    h.clock.advance(1000);
    h.sockets[1].onopen();
    assert.ok(h.sockets.every(socket => socket.sent.length === 0));
    h.elements.get('rotate').onclick();
    assert.equal(JSON.parse(h.sockets[1].sent[0]).t, 'cam_rotate');
});

for (const action of ['exit', 'beforeunload', 'pagehide']) {
    test(`Zhengchen ${action} keeps intercom independent of control state and cleans up without motor commands`, async () => {
        const h = intercomHarness('CONFIG_BOARD_TYPE_ZHENGCHEN_TOY');
        let stopped = 0;
        const processor = { connect() {}, disconnect() {} };
        h.context.actx = {
            state: 'running', sampleRate: 16000, destination: {},
            createMediaStreamSource: () => ({ connect() {}, disconnect() {} }),
            createScriptProcessor: () => processor,
        };
        h.context.navigator.mediaDevices = {
            getUserMedia: async () => ({ getTracks: () => [{ stop() { stopped++; } }] }),
        };
        h.sockets[0].onopen();
        h.elements.get('talk').onclick();
        await new Promise(setImmediate);
        assert.equal(h.context.talkOn, true);
        h.sockets[0].onmessage({ data: JSON.stringify({ t: 'state', ctrl: false }) });
        assert.equal(h.context.talkOn, true, 'Motor state must not stop toy intercom');
        processor.onaudioprocess({
            inputBuffer: { getChannelData: () => new Float32Array(320).fill(0.5) },
            outputBuffer: { getChannelData: () => new Float32Array(320) },
        });
        assert.ok(h.sockets[0].sent.some(frame => typeof frame !== 'string' && frame.byteLength === 640));
        if (action === 'exit') h.elements.get('exit').onclick();
        else h.window.dispatch(action);
        const commands = h.sockets[0].sent.filter(frame => typeof frame === 'string').map(frame => JSON.parse(frame).t);
        assert.deepEqual(commands, ['audio_on', 'audio_off']);
        assert.equal(stopped, 1);
        assert.equal(h.context.talkOn, false);
        assert.equal(h.context.ws, null);
        assert.equal(h.sockets[0].readyState, 3);
        assertStreamRemoved(h);
    });
}

test('other boards retain their existing HTTP intercom behavior', () => {
    const other = extractPage(fs.readFileSync(sourcePath, 'utf8'), 'CONFIG_BOARD_TYPE_S3_ROBOT');
    assert.ok(other.includes('var secureIntercom=false;'));
    assert.ok(!other.includes('var secureIntercom=true;'));
});

test('adjacent C strings decode with JSON escaping and skip comments', () => {
    const initializer = ' "a\\\"b" /* "ignored" */ "\\n" // "ignored"\n ";" ; tail';
    assert.equal(decodeAdjacentStrings(initializer, 0), 'a"b\n;');
    assert.throws(() => decodeAdjacentStrings('"\\x41";', 0), SyntaxError);
});

test('PAGE JavaScript parses, initializes one stream, and retains public handlers', () => {
    const harness = createHarness();
    assert.equal(harness.requests.length, 1);
    const url = new URL(harness.requests[0]);
    assert.equal(url.hostname, 'robot.test');
    assert.equal(url.port, '81');
    assert.equal(url.pathname, '/stream');
    assert.equal(typeof harness.context.toggleCam, 'function');
    assert.equal(typeof harness.image.onerror, 'function');
    assert.equal(typeof harness.image.onload, 'function');
    assert.equal(typeof harness.elements.get('exit').onclick, 'function');
    onlyRetry(harness, 8000);
});

test('errors schedule one timer with 1s/2s/4s backoff capped at 5s', () => {
    const harness = createHarness();
    for (const delay of [1000, 2000, 4000, 5000, 5000, 5000]) {
        const before = harness.requests.length;
        harness.image.onerror();
        const timer = onlyRetry(harness, delay);
        harness.image.onerror();
        harness.image.onerror();
        assert.equal(onlyRetry(harness, delay).id, timer.id, 'Duplicate errors must not replace the timer');
        harness.clock.advance(delay - 1);
        assert.equal(harness.requests.length, before, 'Reconnect must wait for its deadline');
        harness.clock.advance(1);
        assert.equal(harness.requests.length, before + 1, 'Reconnect must start one stream request');
        onlyRetry(harness, 8000);
    }
});

test('only a new successful stream resets backoff to 1s', () => {
    const harness = createHarness();
    for (const delay of [1000, 2000]) {
        harness.image.onerror();
        onlyRetry(harness, delay);
        harness.clock.advance(delay);
    }
    harness.image.onerror();
    const timer = onlyRetry(harness, 4000);
    harness.image.onload();
    assert.equal(harness.clock.has(timer.id), true, 'Late load cannot revive a failed stream');
    harness.clock.advance(4000);
    harness.image.onload();
    assert.equal(cameraTimeouts(harness).length, 0);
    const before = harness.requests.length;
    harness.clock.advance(10000);
    assert.equal(harness.requests.length, before, 'Successful load must prevent the pending retry');
    harness.image.onerror();
    onlyRetry(harness, 1000);
});

test('manual close removes src and ignores later image events', () => {
    const harness = createHarness();
    harness.context.toggleCam(false);
    assertStreamRemoved(harness);
    const before = harness.requests.length;
    harness.image.onload();
    harness.image.onerror();
    harness.clock.advance(20000);
    assert.equal(harness.requests.length, before);
    assert.equal(cameraTimeouts(harness).length, 0);
    assertStreamRemoved(harness);
});

test('manual close cancels retries and a late canceled callback cannot reopen', () => {
    const harness = createHarness();
    harness.image.onerror();
    const timer = onlyRetry(harness, 1000);
    harness.context.toggleCam(false);
    assertStreamRemoved(harness);
    assert.equal(harness.clock.has(timer.id), false);
    const before = harness.requests.length;
    harness.clock.fireLate(timer.id);
    harness.image.onerror();
    harness.clock.advance(20000);
    assert.equal(harness.requests.length, before);
    assert.equal(cameraTimeouts(harness).length, 0);
    assertStreamRemoved(harness);
});

test('manual reopen starts a stream immediately without waiting for a timer', () => {
    const harness = createHarness();
    harness.context.toggleCam(false);
    const before = harness.requests.length;
    harness.context.toggleCam(true);
    assert.equal(harness.requests.length, before + 1);
    assert.ok(harness.image.getAttribute('src'));
    onlyRetry(harness, 8000);
});

for (const action of ['exit', 'beforeunload', 'pagehide']) {
    function leave(harness) {
        if (action === 'exit') harness.elements.get('exit').onclick();
        else harness.window.dispatch(action);
    }

    test(`${action} removes an active stream and ignores subsequent errors`, () => {
        const harness = createHarness();
        leave(harness);
        assertStreamRemoved(harness);
        const before = harness.requests.length;
        harness.image.onerror();
        harness.clock.advance(20000);
        assert.equal(harness.requests.length, before);
        assertStreamRemoved(harness);
        if (action === 'exit') assert.equal(harness.location.href, '/');
    });

    test(`${action} cancels retries and rejects a late canceled callback`, () => {
        const harness = createHarness();
        harness.image.onerror();
        const timer = onlyRetry(harness, 1000);
        leave(harness);
        assertStreamRemoved(harness);
        assert.equal(harness.clock.has(timer.id), false);
        const before = harness.requests.length;
        harness.clock.fireLate(timer.id);
        harness.image.onload();
        harness.image.onerror();
        harness.clock.advance(20000);
        assert.equal(harness.requests.length, before);
        assertStreamRemoved(harness);
        assert.equal(cameraTimeouts(harness).length, 0);
    });
}

test('onload invalidates a late retry without disturbing a newer retry', () => {
    const harness = createHarness();
    harness.image.onerror();
    const stale = onlyRetry(harness, 1000);
    harness.clock.advance(1000);
    harness.image.onload();
    const before = harness.requests.length;
    harness.clock.fireLate(stale.id);
    assert.equal(harness.requests.length, before, 'A canceled callback must not reopen a loaded stream');
    assert.equal(cameraTimeouts(harness).length, 0);

    harness.image.onerror();
    const current = onlyRetry(harness, 1000);
    harness.clock.fireLate(stale.id);
    assert.equal(harness.requests.length, before);
    assert.equal(onlyRetry(harness, 1000).id, current.id, 'A stale callback must not consume a newer retry');
    harness.clock.advance(1000);
    assert.equal(harness.requests.length, before + 1);
});

test('closing then reopening invalidates a retry from the previous stream', () => {
    const harness = createHarness();
    harness.image.onerror();
    const stale = onlyRetry(harness, 1000);
    harness.context.toggleCam(false);
    harness.context.toggleCam(true);
    const before = harness.requests.length;
    harness.clock.fireLate(stale.id);
    assert.equal(harness.requests.length, before, 'An old callback must not restart the manually reopened stream');
    onlyRetry(harness, 8000);

    harness.image.onerror();
    const current = onlyRetry(harness, 1000);
    harness.clock.fireLate(stale.id);
    assert.equal(harness.requests.length, before);
    assert.equal(onlyRetry(harness, 1000).id, current.id);
    harness.clock.advance(1000);
    assert.equal(harness.requests.length, before + 1);
});

test('exit and pagehide block queued WebSocket reconnects and late socket events', () => {
    const enterCount = (harness) => harness.sockets.reduce((count, socket) => count +
        socket.sent.filter((message) => typeof message === 'string' &&
            JSON.parse(message).t === 'control_enter').length, 0);

    for (const action of ['exit', 'beforeunload', 'pagehide']) {
        const leave = (harness) => {
            if (action === 'exit') harness.elements.get('exit').onclick();
            else harness.window.dispatch(action);
        };
        const harness = createHarness();
        const first = harness.sockets[0];
        first.onopen({});
        assert.equal(enterCount(harness), 1);
        harness.image.onload();
        first.close();
        const queued = onlyRetry(harness, 1000);
        leave(harness);
        const entered = enterCount(harness);
        const pendingTimers = cameraTimeouts(harness).length;
        first.onopen({});
        first.onclose({});
        assert.equal(cameraTimeouts(harness).length, pendingTimers,
            `${action}: late onclose must not queue another reconnect`);
        harness.clock.advance(20000);
        harness.clock.fireLate(queued.id);
        assert.equal(harness.sockets.length, 1, `${action}: queued connect must not create a socket`);
        assert.equal(enterCount(harness), entered, `${action}: late onopen must not enter control`);
        assert.equal(cameraTimeouts(harness).length, 0, `${action}: late onclose must not schedule reconnect`);

        // A reconnect may already have created a socket whose open event is still queued.
        const connecting = createHarness();
        connecting.sockets[0].close();
        connecting.clock.advance(1000);
        assert.equal(connecting.sockets.length, 2);
        const pending = connecting.sockets[1];
        pending.readyState = 0;
        leave(connecting);
        const pendingAfterLeave = connecting.clock.timeouts().length;
        pending.readyState = 1;
        pending.onopen({});
        pending.onclose({});
        assert.equal(connecting.clock.timeouts().length, pendingAfterLeave,
            `${action}: pending handshake must not queue another reconnect`);
        connecting.clock.advance(20000);
        assert.equal(enterCount(connecting), 0, `${action}: pending handshake must not enter control`);
        assert.equal(connecting.sockets.length, 2);
        assert.equal(connecting.clock.timeouts().length, 0);
    }
});

test('pageshow reloads a restored cached page but not a normal page', () => {
    const harness = createHarness();
    harness.window.dispatch('pageshow');
    harness.window.dispatch('pageshow', { persisted: false });
    assert.equal(harness.location.reloadCount, 0, 'Normal pageshow must not reload');

    harness.window.dispatch('pagehide', { persisted: true });
    harness.window.dispatch('pageshow', { persisted: true });
    assert.equal(harness.location.reloadCount, 1, 'A BFCache restore must reload the page');
});

for (const action of ['exit', 'beforeunload', 'pagehide']) {
    test(`${action} stops microphone tracks and closes the old WebSocket without reconnecting`, () => {
        const harness = createHarness();
        const socket = harness.sockets[0];
        const tracks = [{ stops: 0 }, { stops: 0 }];
        for (const track of tracks) track.stop = () => { track.stops++; };
        let processorDisconnects = 0;
        let sourceDisconnects = 0;
        harness.context.talkOn = true;
        harness.context.micStream = { getTracks: () => tracks };
        harness.context.proc = { disconnect() { processorDisconnects++; } };
        harness.context.micSrc = { disconnect() { sourceDisconnects++; } };

        if (action === 'exit') harness.elements.get('exit').onclick();
        else harness.window.dispatch(action, { persisted: true });
        if (action === 'beforeunload') harness.window.dispatch('pagehide');

        assert.equal(harness.context.talkOn, false, `${action}: talk must be disabled`);
        assert.deepEqual(tracks.map((track) => track.stops), [1, 1]);
        assert.equal(processorDisconnects, 1);
        assert.equal(sourceDisconnects, 1);
        assert.equal(harness.context.micStream, null);
        assert.equal(harness.context.proc, null);
        assert.equal(harness.context.micSrc, null);
        assert.equal(harness.context.ws, null, `${action}: old socket must be detached`);
        assert.equal(socket.readyState, 3, `${action}: old socket must be closed`);
        const commands = socket.sent.filter((message) => typeof message === 'string')
            .map((message) => JSON.parse(message).t);
        assert.ok(commands.includes('audio_off'), `${action}: audio subscription must be stopped`);
        assert.deepEqual(commands.slice(-2), ['stop', 'control_exit']);

        socket.onclose({});
        harness.clock.advance(20000);
        assert.equal(harness.sockets.length, 1, `${action}: socket cleanup must not reconnect`);
        assert.equal(cameraTimeouts(harness).length, 0);
        assert.deepEqual(tracks.map((track) => track.stops), [1, 1]);
    });
}

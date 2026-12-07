'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const sourcePath = path.resolve(__dirname, '../../main/web_server/cam_stream.cc');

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
        /#if (CONFIG_BOARD_TYPE_\w+(?: \|\| CONFIG_BOARD_TYPE_\w+)*)\s*\n([\s\S]*?)#else\s*\n([\s\S]*?)#endif/g,
        (_, condition, enabled, disabled) => condition.split(' || ').includes(board) ? enabled : disabled,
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

function createHarness({ secure = false, board = 'CONFIG_BOARD_TYPE_S3_ROBOT_V2' } = {}) {
    const html = extractPage(fs.readFileSync(sourcePath, 'utf8'), board);
    const script = html.match(/<script\b[^>]*>([\s\S]*?)<\/script\s*>/i);
    assert.ok(script, 'Expected an inline camera-page script');
    const pageScript = new vm.Script(script[1], { filename: `${sourcePath}:PAGE:${board}` });
    const clock = createClock();
    const elements = new Map();
    const requests = [];
    const sockets = [];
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
        WebSocket: FakeWebSocket, Date: clock.Date,
        setTimeout: clock.setTimeout, clearTimeout: clock.clearTimeout,
        setInterval: clock.setInterval, clearInterval: clock.clearInterval,
    };
    Object.assign(window, sandbox);
    const context = vm.createContext(sandbox);
    pageScript.runInContext(context, { timeout: 1000 });
    return { clock, context, elements, location, requests, sockets, window, opened, selectors, image: elements.get('v') };
}

function onlyRetry(harness, delay) {
    const timers = harness.clock.timeouts();
    assert.equal(timers.length, 1, 'Exactly one reconnect timer must be pending');
    if (delay !== undefined) assert.equal(timers[0].delay, delay, 'Unexpected reconnect delay');
    return timers[0];
}

function assertStreamRemoved(harness) {
    assert.equal(harness.image.getAttribute('src'), null, 'Camera src must be removed');
}

test('HTTP fallback stays in the same tab when switching to HTTPS', () => {
    const h = createHarness();
    h.elements.get('talk').onclick();
    assert.deepEqual(h.opened, []);
    assert.equal(h.location.href, 'https://robot.test/cam');
    assert.equal(h.context.talkOn, false);
    assert.equal(h.sockets[0].sent.length, 0);
});

test('HTTPS shows camera and controls with same-origin frames and WSS', () => {
    const h = createHarness({ secure: true });
    assert.equal(h.sockets[0].url, 'wss://robot.test/ws');
    assert.equal(h.requests.length, 1);
    assert.ok(h.requests[0].startsWith('https://robot.test/frame?'));
    assert.equal(h.context.camOn, true);
    assert.equal(h.selectors.size, 0);
    h.sockets[0].onopen();
    assert.equal(JSON.parse(h.sockets[0].sent[0]).t, 'control_enter');
    h.context.talkOn = true;
    h.clock.advance(10000);
    assert.equal(JSON.parse(h.sockets[0].sent.at(-1)).t, 'ping');
    h.sockets[0].onmessage({ data: JSON.stringify({ t: 'state', ctrl: false }) });
    assert.equal(h.context.talkOn, false);
    h.elements.get('exit').onclick();
    h.clock.advance(300);
    assert.equal(h.location.href, 'http://robot.test/');
});

test('HTTPS microphone sends 16k PCM and drops audio during network backlog', async () => {
    const h = createHarness({ secure: true });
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
    const timer = onlyRetry(h, 20);
    h.context.toggleCam(false);
    h.clock.fireLate(timer.id);
    assert.equal(h.requests.length, 2);
    assertStreamRemoved(h);
});

test('HTTPS requests promptly after display without accumulating requests during intercom', () => {
    const h = createHarness({ secure: true });
    for (let i = 0; i < 3; i++) {
        h.image.onload();
        onlyRetry(h, 0);
        h.clock.advance(0);
        assert.equal(h.requests.length, i + 2);
    }
    h.context.talkOn = true;
    h.image.onload();
    onlyRetry(h, 20);
    h.clock.advance(19);
    assert.equal(h.requests.length, 4);
    h.clock.advance(1);
    assert.equal(h.requests.length, 5);
    h.clock.advance(1000);
    assert.equal(h.requests.length, 5, 'Slow frames cannot create a request backlog');
    h.context.leaveCamPage();
    h.clock.advance(10000);
    assert.equal(h.requests.length, 5);
    assertStreamRemoved(h);
});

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
    const h = createHarness({ secure: true });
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
    const h = createHarness({ secure: true });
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
    const h = createHarness({ secure: true });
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
    assert.ok(zhengchen.includes('var secureIntercom=true;'));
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

for (const action of ['exit', 'pagehide']) {
    test(`Zhengchen ${action} keeps intercom independent of control state and cleans up without motor commands`, async () => {
        const h = createHarness({ secure: true, board: 'CONFIG_BOARD_TYPE_ZHENGCHEN_TOY' });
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
        else h.window.dispatch('pagehide');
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
    assert.equal(harness.clock.timeouts().length, 0);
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
        assert.equal(harness.clock.timeouts().length, 0, 'A fired retry must no longer be pending');
    }
});

test('onload cancels a pending reconnect and resets backoff to 1s', () => {
    const harness = createHarness();
    for (const delay of [1000, 2000]) {
        harness.image.onerror();
        onlyRetry(harness, delay);
        harness.clock.advance(delay);
    }
    harness.image.onerror();
    const timer = onlyRetry(harness, 4000);
    harness.image.onload();
    assert.equal(harness.clock.has(timer.id), false);
    assert.equal(harness.clock.timeouts().length, 0);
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
    assert.equal(harness.clock.timeouts().length, 0);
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
    assert.equal(harness.clock.timeouts().length, 0);
    assertStreamRemoved(harness);
});

test('manual reopen starts a stream immediately without waiting for a timer', () => {
    const harness = createHarness();
    harness.context.toggleCam(false);
    const before = harness.requests.length;
    harness.context.toggleCam(true);
    assert.equal(harness.requests.length, before + 1);
    assert.ok(harness.image.getAttribute('src'));
    assert.equal(harness.clock.timeouts().length, 0);
});

for (const action of ['exit', 'pagehide']) {
    function leave(harness) {
        if (action === 'exit') harness.elements.get('exit').onclick();
        else harness.window.dispatch('pagehide');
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
        assert.equal(harness.clock.timeouts().length, 0);
    });
}

test('onload invalidates a late retry without disturbing a newer retry', () => {
    const harness = createHarness();
    harness.image.onerror();
    const stale = onlyRetry(harness, 1000);
    harness.image.onload();
    const before = harness.requests.length;
    harness.clock.fireLate(stale.id);
    assert.equal(harness.requests.length, before, 'A canceled callback must not reopen a loaded stream');
    assert.equal(harness.clock.timeouts().length, 0);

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
    assert.equal(harness.clock.timeouts().length, 0);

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

    for (const action of ['exit', 'pagehide']) {
        const leave = (harness) => {
            if (action === 'exit') harness.elements.get('exit').onclick();
            else harness.window.dispatch('pagehide');
        };
        const harness = createHarness();
        const first = harness.sockets[0];
        first.onopen({});
        assert.equal(enterCount(harness), 1);
        first.close();
        const queued = onlyRetry(harness, 1000);
        leave(harness);
        const entered = enterCount(harness);
        const pendingTimers = harness.clock.timeouts().length;
        first.onopen({});
        first.onclose({});
        assert.equal(harness.clock.timeouts().length, pendingTimers,
            `${action}: late onclose must not queue another reconnect`);
        harness.clock.advance(20000);
        harness.clock.fireLate(queued.id);
        assert.equal(harness.sockets.length, 1, `${action}: queued connect must not create a socket`);
        assert.equal(enterCount(harness), entered, `${action}: late onopen must not enter control`);
        assert.equal(harness.clock.timeouts().length, 0, `${action}: late onclose must not schedule reconnect`);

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

for (const action of ['exit', 'pagehide']) {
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
        else harness.window.dispatch('pagehide', { persisted: true });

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
        assert.equal(harness.clock.timeouts().length, 0);
        assert.deepEqual(tracks.map((track) => track.stops), [1, 1]);
    });
}

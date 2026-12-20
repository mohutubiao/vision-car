'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');
const zlib = require('node:zlib');

const root = path.resolve(__dirname, '../..');
const source = fs.readFileSync(path.join(root, 'main/web_server/web_server.cc'), 'utf8')
    .replace(/\r\n/g, '\n');
const html = source.match(/R"html\(([\s\S]*?)\)html"/)[1];
const script = new vm.Script(html.match(/<script>([\s\S]*?)<\/script>/)[1]);

function eventTarget() {
    const listeners = new Map();
    return {
        addEventListener(type, callback) {
            if (!listeners.has(type)) listeners.set(type, []);
            listeners.get(type).push(callback);
        },
        dispatch(type) {
            for (const callback of listeners.get(type) || []) {
                callback({ target: this, preventDefault() {} });
            }
        },
    };
}

function harness({ toy = false } = {}) {
    const elements = new Map();
    for (const match of html.matchAll(/<[^>]*\bid="([^"]+)"[^>]*>/g)) {
        elements.set(match[1], Object.assign(eventTarget(), {
            style: {}, classList: { add() {}, remove() {}, toggle() {} },
            value: match[0].match(/\bvalue="([^"]*)"/)?.[1] || '',
            checked: false, disabled: /\bdisabled\b/.test(match[0]),
            hidden: /\bhidden\b/.test(match[0]), textContent: '',
        }));
    }
    elements.get('lightMode').options = Array.from(
        html.match(/<select id="lightMode"[\s\S]*?<\/select>/)[0]
            .matchAll(/<option value="([^"]+)"/g),
        match => ({ value: match[1], hidden: false, disabled: false }));
    const intervals = [];
    const timeouts = [];
    const sockets = [];
    class Socket {
        constructor() { this.readyState = 0; this.sent = []; sockets.push(this); }
        send(data) { this.sent.push(JSON.parse(data)); }
        open() { this.readyState = 1; this.onopen(); }
        receive(d, error) { this.onmessage({ data: JSON.stringify({ t: 'light', d, error }) }); }
        close() { this.readyState = 3; if (this.onclose) this.onclose(); }
    }
    const requests = [];
    const document = Object.assign(eventTarget(), {
        body: { dataset: { motors: toy ? 'false' : 'true' } },
        hidden: false, activeElement: null, getElementById: id => elements.get(id),
    });
    const window = eventTarget();
    const context = vm.createContext({
        document, window, WebSocket: Socket, location: { protocol: 'http:', host: 'robot.test' },
        localStorage: { getItem() { return null; }, setItem() {} },
        fetch: url => { requests.push(url); return new Promise(() => {}); },
        setInterval(callback, delay) { intervals.push({ callback, delay }); return intervals.length; },
        clearInterval() {},
        setTimeout(callback, delay) { timeouts.push({ callback, delay }); return timeouts.length; },
        clearTimeout() {}, console,
    });
    script.runInContext(context, { timeout: 1000 });
    return { elements, document, window, requests, sockets, intervals, timeouts, socket: sockets[0],
        el: id => elements.get(id),
        lightFrames: () => sockets.flatMap(s => s.sent).filter(m => m.t.startsWith('light_')) };
}

test('drive repeats stop on release, backlog and stale socket callbacks', () => {
    const h = harness();
    const ready = sock => {
        sock.open();
        assert.ok(sock.sent.some(m => m.t === 'ping' && m.drive));
        sock.onmessage({ data: JSON.stringify({ t:'pong', ms:1234 }) });
        sock.onmessage({ data: JSON.stringify({ t:'state', s:'idle', ctrl:true }) });
    };
    ready(h.socket);
    h.window.actionDown('move_forward');
    const repeat = h.intervals.find(t => t.delay === 300).callback;
    repeat();
    const actions = sock => sock.sent.filter(m => m.t === 'act');
    assert.deepEqual(actions(h.socket).map(m => [m.seq, m.stamp]), [[1,1234],[2,1234]]);
    h.window.actionUp();
    repeat();
    assert.equal(actions(h.socket).length, 2);
    h.window.actionDown('turn_left');
    const turn = h.intervals.at(-1).callback;
    h.socket.bufferedAmount = 50;
    turn();
    assert.deepEqual(h.socket.sent.at(-1), {t:'joy', s:0, th:0});
    h.socket.close();
    h.timeouts.find(t => t.delay === 1000).callback();
    const next = h.sockets[1];
    ready(next);
    h.window.actionDown('turn_right');
    const again = h.intervals.at(-1).callback;
    h.socket.onclose();
    repeat(); turn(); again();
    assert.deepEqual(actions(next).map(m => m.a), ['turn_right','turn_right']);
});

const initial = { available: true, on: false, red: 255, green: 255, blue: 255,
    brightness: 20, pending: false, error: '' };

function connected() {
    const h = harness();
    h.socket.open();
    h.socket.receive(initial);
    return h;
}

test('lamp is outside motor control view and initializes off at 20 percent', () => {
    assert.ok(html.indexOf('id="lightPanel"') > html.indexOf('</div><!-- /controlView -->'));
    const h = harness();
    assert.equal(h.el('lightPanel').hidden, true);
    assert.equal(h.el('lightControls').disabled, true);
    h.socket.open();
    assert.deepEqual(h.lightFrames(), [{ t: 'light_get' }]);
    h.socket.receive(initial);
    assert.equal(h.el('lightPanel').hidden, false);
    assert.equal(h.el('lightControls').disabled, false);
    assert.equal(h.el('lightOn').checked, false);
    assert.equal(h.el('lightColor').value, '#ffffff');
    assert.equal(h.el('lightBrightnessVal').textContent, '20%');
});

test('toggle and color changes do not enter control mode or reset brightness', () => {
    const h = connected();
    h.el('lightOn').checked = true;
    h.el('lightOn').dispatch('change');
    assert.deepEqual(h.lightFrames().at(-1), { t: 'light_set', on: true });
    h.el('lightColor').value = '#ff0080';
    h.el('lightColor').dispatch('change');
    assert.deepEqual(h.lightFrames().at(-1), {
        t: 'light_set', on: true, red: 255, green: 0, blue: 128,
    });
    assert.equal(h.socket.sent.some(m => m.t === 'control_enter'), false);
});

test('brightness drag sends only the committed value including zero', () => {
    const h = connected();
    const before = h.lightFrames().length;
    for (let value = 20; value >= 0; value--) {
        h.el('lightBrightness').value = String(value);
        h.el('lightBrightness').dispatch('input');
    }
    assert.equal(h.lightFrames().length, before);
    assert.equal(h.el('lightBrightnessVal').textContent, '0%');
    h.el('lightBrightness').dispatch('change');
    assert.deepEqual(h.lightFrames().at(-1), { t: 'light_set', on: false, brightness: 0 });
});

test('voice state syncs while an active color or brightness edit is retained', () => {
    const h = connected();
    h.socket.receive({ ...initial, on: true, red: 0, green: 64, blue: 255, brightness: 65 });
    assert.equal(h.el('lightColor').value, '#0040ff');
    assert.equal(h.el('lightBrightnessVal').textContent, '65%');
    h.document.activeElement = h.el('lightBrightness');
    h.el('lightBrightness').value = '35';
    h.el('lightBrightness').dispatch('input');
    h.socket.receive({ ...initial, brightness: 90 });
    assert.equal(h.el('lightBrightness').value, '35');
    assert.equal(h.el('lightBrightnessVal').textContent, '35%');
    h.document.activeElement = h.el('lightColor');
    h.el('lightColor').value = '#112233';
    h.el('lightColor').dispatch('input');
    h.socket.receive(initial);
    assert.equal(h.el('lightColor').value, '#112233');
    h.el('lightBrightness').dispatch('change');
    h.el('lightColor').dispatch('change');
    h.socket.receive({ ...initial, brightness: 80, red: 1, green: 2, blue: 3 });
    assert.equal(h.el('lightBrightnessVal').textContent, '80%');
    assert.equal(h.el('lightColor').value, '#010203');
});

test('pending, driver errors and invalid commands are not shown as success', () => {
    const h = connected();
    h.socket.receive({ ...initial, pending: true });
    assert.notEqual(h.el('lightStatus').textContent, '已关闭');
    h.socket.receive({ ...initial, error: 'ESP_FAIL' });
    assert.equal(h.el('lightStatus').textContent, 'ESP_FAIL');
    h.socket.receive(initial, 'invalid command');
    assert.equal(h.el('lightStatus').textContent, 'invalid command');
});

test('unsupported boards hide lamp; initialization failure remains visible and disabled', () => {
    const h = connected();
    h.socket.receive({ available: false });
    assert.equal(h.el('lightPanel').hidden, true);
    h.socket.receive({ ...initial, available: false, error: 'ESP_ERR_NO_MEM' });
    assert.equal(h.el('lightPanel').hidden, false);
    assert.equal(h.el('lightControls').disabled, true);
    const before = h.lightFrames().length;
    h.el('lightOn').dispatch('change');
    assert.equal(h.lightFrames().length, before);
});

test('disconnect disables changes; reconnect fetches device state without replaying a set', () => {
    const h = connected();
    h.socket.close();
    assert.equal(h.el('lightControls').disabled, true);
    const before = h.lightFrames().length;
    h.el('lightOn').dispatch('change');
    assert.equal(h.lightFrames().length, before);
    h.timeouts.find(t => t.delay === 1000).callback();
    const next = h.sockets.at(-1);
    next.open();
    assert.deepEqual(next.sent.filter(m => m.t.startsWith('light_')), [{ t: 'light_get' }]);
});

test('state polling is low rate, stops in background and never replays settings', () => {
    const h = connected();
    const poll = h.intervals.find(t => t.delay === 2000);
    const before = h.lightFrames().length;
    poll.callback();
    assert.equal(h.lightFrames().length, before + 1);
    assert.deepEqual(h.lightFrames().at(-1), { t: 'light_get' });
    h.document.hidden = true;
    h.document.dispatch('visibilitychange');
    assert.equal(h.el('lightControls').disabled, true);
    poll.callback();
    assert.equal(h.lightFrames().length, before + 1);
});

test('board brightness cap is applied and missing capability defaults to 100', () => {
    const h = connected();
    assert.equal(h.el('lightBrightness').max, 100);
    h.socket.receive({ ...initial, max_brightness: 30, pixel_count: 8 });
    assert.equal(h.el('lightBrightness').max, 30);
    h.socket.receive(initial);
    assert.equal(h.el('lightBrightness').max, 100);
});

test('toy root keeps voice and lamp without fetching or sending motor controls', () => {
    const h = harness({ toy: true });
    assert.deepEqual(h.requests, ['/api/wakeword']);
    h.socket.open();
    assert.deepEqual(h.socket.sent, [{ t: 'light_get' }]);
    h.socket.onmessage({ data: JSON.stringify({ t: 'state', s: 'idle', ctrl: false }) });
    assert.equal(h.el('controlView').hidden, false);
    h.window.sendInterrupt();
    assert.deepEqual(h.socket.sent.at(-1), { t: 'interrupt' });
    h.document.hidden = true;
    h.document.dispatch('visibilitychange');
    assert.equal(h.socket.sent.some(m => ['joy', 'act', 'stop'].includes(m.t)), false);
    for (const selector of ['#btnEnterCtrl', '.speed-row', '#calibPanel', '#distPanel',
        '.drive-row', '.actions', '#btnExitCtrl']) {
        assert.ok(source.includes(selector), selector);
    }
    assert.ok(source.includes('data-motors=\\"false\\"'));
    assert.match(source, /#if CONFIG_BOARD_TYPE_ZHENGCHEN_TOY\n\s*\/\/ The precompressed index/);
});

test('toy server binds intercom performance mode to audio subscription, not camera entry', () => {
    const audioOn = source.slice(source.indexOf('} else if (is_audio_on)'),
        source.indexOf('} else if (is_audio_off)'));
    assert.match(audioOn, /if \(!kHasMotors\)/);
    assert.match(audioOn, /busy \|= client\.fd != fd && client\.audio_on/);
    assert.ok(audioOn.indexOf('if (busy)') < audioOn.indexOf('SetWsClientControl(fd, true)'));
    assert.ok(audioOn.indexOf('SetWsClientControl(fd, true)') < audioOn.indexOf('SetWsClientAudio(fd, true)'));
    const audioOff = source.slice(source.indexOf('} else if (is_audio_off)'),
        source.indexOf('} else if (is_ctrl_enter)'));
    assert.match(audioOff, /if \(kHasMotors \|\| server->IsWsClientAudio\(fd\)\)/);
    assert.match(audioOff, /if \(!kHasMotors\) server->SetWsClientControl\(fd, false\)/);
    assert.match(source, /const bool is_toy_camera_rotate = !kHasMotors/);
    assert.match(source, /&& !is_toy_camera_rotate\)/);
    assert.match(source, /strcmp\(name, "control_enter"\) == 0/);
});

const effectModes = ['steady', 'breathe', 'chase', 'rainbow', 'rhythm'];
const effectState = { ...initial, mode: 'steady', modes: effectModes };

test('effect dropdown requires advertised mode capability and keeps V2 controls unchanged', () => {
    const h = connected();
    assert.equal(h.el('lightModeRow').hidden, true);
    assert.equal(h.el('lightMode').disabled, true);
    h.socket.receive({ ...initial, mode: 'steady' });
    assert.equal(h.el('lightModeRow').hidden, true);
    h.socket.receive({ ...initial, modes: effectModes });
    assert.equal(h.el('lightModeRow').hidden, true);
    h.socket.receive(effectState);
    assert.equal(h.el('lightModeRow').hidden, false);
    assert.equal(h.el('lightMode').disabled, false);
    assert.deepEqual(h.el('lightMode').options.filter(o => !o.hidden).map(o => o.value), effectModes);
    h.socket.receive({ ...effectState, modes: ['steady', 'rhythm'] });
    assert.deepEqual(h.el('lightMode').options.filter(o => !o.disabled).map(o => o.value),
        ['steady', 'rhythm']);
    h.socket.receive(initial);
    assert.equal(h.el('lightModeRow').hidden, true);
    assert.equal(h.el('lightControls').disabled, false);
    const before = h.lightFrames().length;
    h.el('lightMode').dispatch('change');
    assert.equal(h.lightFrames().length, before);
});

test('toy effect changes send only mode and sync from actual state including pending and errors', () => {
    const h = harness({ toy: true });
    h.socket.open();
    h.socket.receive(effectState);
    for (const mode of effectModes) {
        h.el('lightMode').value = mode;
        h.el('lightMode').dispatch('change');
        assert.deepEqual(h.lightFrames().at(-1), { t: 'light_set', on: false, mode });
        assert.equal(h.el('lightStatus').textContent, '正在更新...');
        h.socket.receive({ ...effectState, mode, pending: true });
        assert.equal(h.el('lightStatus').textContent, '正在更新...');
        h.socket.receive({ ...effectState, mode });
        assert.equal(h.el('lightMode').value, mode);
    }
    h.socket.receive(effectState, 'effect rejected');
    assert.equal(h.el('lightMode').value, 'steady');
    assert.equal(h.el('lightStatus').textContent, 'effect rejected');
    h.socket.receive({ ...effectState, available: false, error: 'ESP_FAIL' });
    assert.equal(h.el('lightMode').disabled, true);
    assert.equal(h.el('lightStatus').textContent, 'ESP_FAIL');
    assert.equal(h.socket.sent.some(m => m.t === 'control_enter'), false);
});

test('active effect selection survives polls and reconnect reads state without replay', () => {
    const h = connected();
    h.socket.receive(effectState);
    h.el('lightMode').dispatch('focus');
    h.el('lightMode').value = 'rainbow';
    h.socket.receive({ ...effectState, mode: 'breathe' });
    assert.equal(h.el('lightMode').value, 'rainbow');
    h.el('lightMode').dispatch('blur');
    h.socket.receive({ ...effectState, mode: 'rhythm' });
    assert.equal(h.el('lightMode').value, 'rhythm');
    h.el('lightMode').dispatch('change');
    h.socket.close();
    const before = h.lightFrames().length;
    h.el('lightMode').dispatch('change');
    assert.equal(h.lightFrames().length, before);
    h.timeouts.find(t => t.delay === 1000).callback();
    const next = h.sockets.at(-1);
    next.open();
    assert.deepEqual(next.sent.filter(m => m.t.startsWith('light_')), [{ t: 'light_get' }]);
    next.receive({ ...effectState, mode: 'chase' });
    assert.equal(h.el('lightMode').value, 'chase');
});

test('server source contract validates exact effect enums before one atomic setter', () => {
    const handler = source.slice(source.indexOf('} else if (set) {'),
        source.indexOf('cJSON_Delete(command);', source.indexOf('} else if (set) {')));
    const validation = handler.slice(handler.indexOf('if (mode) {'), handler.indexOf('if (!valid)'));
    assert.match(validation, /valid = valid && cJSON_IsString\(mode\) &&/);
    assert.deepEqual(Array.from(validation.matchAll(/strcmp\(mode->valuestring, "([^"]+)"\) == 0/g),
        match => match[1]), ['steady', 'breathe', 'chase', 'rainbow', 'candle', 'rhythm']);
    // Wrong types, null, empty/unknown/case-changed strings fail validation before either hook.
    assert.ok(handler.indexOf('if (!valid)') < handler.indexOf('SetBoardLightEffect'));
    assert.match(handler, /else if \(mode \? \(!SetBoardLightEffect \|\|\s*!SetBoardLightEffect\(cJSON_IsTrue\(on\), values\[0\], values\[1\],\s*values\[2\], values\[3\], mode->valuestring\)\)\s*: \(!SetBoardLight \|\| !SetBoardLight\(/);
    assert.equal((handler.match(/!SetBoardLightEffect\(/g) || []).length, 1);
    assert.equal((handler.match(/!SetBoardLight\(/g) || []).length, 1);
    assert.match(handler, /int values\[\] = \{-1, -1, -1, -1\}/);
    assert.ok(handler.includes('error = "彩灯不可用或提交失败"'));
    assert.match(source, /bool SetBoardLightEffect\(bool on, int red, int green, int blue, int brightness,\s*const char\* mode\) __attribute__\(\(weak\)\)/);
});

test('visual car branding keeps the toy page title unchanged', () => {
    assert.ok(html.includes('<title>视觉小车遥控</title>'));
    assert.ok(html.includes('🚗 视觉小车'));
    const toyBranch = source.slice(source.indexOf('static const std::string toy_page'),
        source.indexOf('return toy_page.c_str();'));
    let toyHtml = html;
    for (const match of toyBranch.matchAll(/replace\("((?:[^"\\]|\\.)*)", "((?:[^"\\]|\\.)*)"\);/g)) {
        toyHtml = toyHtml.replace(JSON.parse(`"${match[1]}"`), JSON.parse(`"${match[2]}"`));
    }
    assert.ok(toyHtml.includes('<title>小智玩具</title>'));
    assert.ok(!toyHtml.includes('视觉小车'));
});

test('gzip served to browsers matches the edited raw page', () => {
    const header = fs.readFileSync(path.join(root, 'main/web_server/gzip_html.h'), 'utf8');
    const array = header.match(/kIndexHtmlGz\[\]\s*=\s*\{([^}]+)\}/)[1];
    const bytes = Buffer.from(Array.from(array.matchAll(/0x([\da-f]{2})/gi), m => parseInt(m[1], 16)));
    assert.equal(zlib.gunzipSync(bytes).toString('utf8'), html);
});

test('V2 speed, candle, color and low power use only lamp commands', () => {
    const h = connected();
    const state = { ...initial, on:true, mode:'candle', speed:43,
        modes:['steady','breathe','rainbow','candle','rhythm'] };
    const before = h.socket.sent.length;
    h.socket.receive(state);
    assert.equal(h.el('lightSpeedRow').hidden, false);
    assert.equal(h.el('lightSpeedVal').textContent, '43%');
    h.el('lightSpeed').value = '0';
    h.el('lightSpeed').dispatch('input');
    h.socket.receive(state);
    assert.equal(h.el('lightSpeedVal').textContent, '0%');
    h.el('lightSpeed').dispatch('change');
    h.socket.receive({...state, mode:'rainbow'});
    assert.equal(h.el('lightColor').disabled, true);
    h.el('lightMode').value = 'candle';
    h.el('lightMode').dispatch('change');
    h.socket.receive({...state, mode:'steady'});
    assert.equal(h.el('lightSpeedRow').hidden, true);
    h.socket.receive({...state, low:true, on:false});
    assert.equal(h.el('lightControls').disabled, true);
    h.el('lightOn').dispatch('change');
    assert.deepEqual(h.socket.sent.slice(before), [
        {t:'light_set', on:true, speed:0}, {t:'light_set', on:true, mode:'candle'}]);
});

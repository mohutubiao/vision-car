'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');
const zlib = require('node:zlib');

const root = path.resolve(__dirname, '../..');
const source = fs.readFileSync(path.join(root, 'main/web_server/web_server.cc'), 'utf8').replace(/\r\n/g, '\n');
const applicationSource = fs.readFileSync(path.join(root, 'main/application.cc'), 'utf8').replace(/\r\n/g, '\n');
const html = source.match(/R"html\(([\s\S]*?)\)html"/)[1];
const script = new vm.Script(html.match(/<script>([\s\S]*?)<\/script>/)[1]);
const idle = {available:true, running:false, observe_only:false, target:false,
    x:0, y:0, area:0, state:'stopped', left_s:0, error:''};
const running = {...idle, left_s:undefined, target:undefined, x:undefined, y:undefined,
    running:true, state:'tracking', remaining_ms:59000, found:true, cx:30, cy:45};

function eventTarget() {
    const listeners = new Map();
    return {
        addEventListener(type, fn) {
            if (!listeners.has(type)) listeners.set(type, []);
            listeners.get(type).push(fn);
        },
        dispatch(type) {
            for (const fn of listeners.get(type) || []) fn({target:this, preventDefault() {}});
        },
    };
}

function harness({toy = false, abort = true} = {}) {
    const elements = new Map();
    for (const match of html.matchAll(/<[^>]*\bid="([^"]+)"[^>]*>/g)) {
        elements.set(match[1], Object.assign(eventTarget(), {
            style:{}, classList:{add() {}, remove() {}, toggle() {}},
            value:match[0].match(/\bvalue="([^"]*)"/)?.[1] || '',
            hidden:/\bhidden\b/.test(match[0]), disabled:/\bdisabled\b/.test(match[0]),
            checked:false, textContent:'',
        }));
    }
    elements.get('lightMode').options = Array.from(html.matchAll(/<option value="([^"]+)"/g),
        match => ({value:match[1], hidden:false, disabled:false}));
    const timers = new Map();
    let nextTimer = 0;
    const requests = [];
    const sockets = [];
    class Socket {
        constructor() { this.readyState = 0; this.sent = []; sockets.push(this); }
        send(data) { this.sent.push(JSON.parse(data)); }
        open() { this.readyState = 1; this.onopen(); }
        close() { this.readyState = 3; if (this.onclose) this.onclose(); }
    }
    const document = Object.assign(eventTarget(), {hidden:false, activeElement:null,
        body:{dataset:{motors:toy ? 'false' : 'true'}}, getElementById:id => elements.get(id)});
    const window = eventTarget();
    const context = vm.createContext({document, window, WebSocket:Socket,
        location:{protocol:'http:', host:'robot.test'},
        localStorage:{getItem() { return null; }, setItem() {}},
        AbortController:abort ? AbortController : undefined, console,
        fetch(url, options) {
            if (url !== '/api/follow') return new Promise(() => {});
            let resolve, reject;
            const promise = new Promise((yes, no) => { resolve = yes; reject = no; });
            requests.push({url, options, resolve, reject});
            return promise;
        },
        setTimeout(fn, delay) { const id = ++nextTimer; timers.set(id, {fn, delay}); return id; },
        clearTimeout(id) { timers.delete(id); },
        setInterval() { return ++nextTimer; }, clearInterval() {},
    });
    script.runInContext(context, {timeout:1000});
    return {document, window, requests, sockets, timers, el:id => elements.get(id),
        fire(delay) {
            const timer = Array.from(timers).find(([, value]) => value.delay === delay);
            assert.ok(timer, `expected ${delay} ms timer`);
            timers.delete(timer[0]); timer[1].fn();
        },
        polls:() => Array.from(timers.values()).filter(t => t.delay === 1000),
    };
}

async function flush() { for (let i = 0; i < 12; i++) await Promise.resolve(); }
async function reply(request, state = idle, status = 200) {
    request.resolve({ok:status >= 200 && status < 300, status, json:async () => state});
    await flush();
}
async function ready(options) {
    const h = harness(options);
    await reply(h.requests[0]);
    return h;
}
function body(request) { return JSON.parse(request.options.body); }
function assertNoControl(h) {
    assert.equal(h.sockets.flatMap(s => s.sent).some(m =>
        ['control_enter', 'control_exit', 'audio_on', 'audio_off'].includes(m.t)), false);
}

test('standalone section is outside control view, hidden until authoritative capability', async () => {
    assert.ok(html.indexOf('id="followPanel"') > html.indexOf('</div><!-- /controlView -->'));
    const h = harness();
    assert.equal(h.el('followPanel').hidden, true);
    assert.equal(h.requests.length, 1);
    await reply(h.requests[0]);
    assert.equal(h.el('followPanel').hidden, false);
    assert.equal(h.el('followDuration').value, '60');
    assert.equal(h.el('followStart').disabled, false);
    assert.equal(h.polls().length, 0);
    assert.match(h.el('followStatus').textContent, /已停止/);
    assertNoControl(h);
});

test('unsupported 501 and available false hide UI with no further requests or polling', async () => {
    for (const status of [200, 501]) {
        const h = harness();
        await reply(h.requests[0], {available:false}, status);
        assert.equal(h.el('followPanel').hidden, true);
        assert.equal(h.el('followStart').disabled, true);
        assert.equal(h.polls().length, 0);
        h.document.hidden = true; h.document.dispatch('visibilitychange');
        h.document.hidden = false; h.document.dispatch('visibilitychange');
        h.el('followStart').dispatch('click');
        assert.equal(h.requests.length, 1);
        assertNoControl(h);
    }
    const h = harness({toy:true});
    assert.equal(h.requests.length, 0);
    h.sockets[0].open();
    assertNoControl(h);
});

test('start is serialized, defaults to 60 seconds, and waits for board confirmation', async () => {
    const h = await ready();
    h.sockets[0].open();
    h.el('followStart').dispatch('click');
    h.el('followStart').dispatch('click');
    h.el('followStop').dispatch('click');
    assert.equal(h.requests.length, 2);
    assert.deepEqual(body(h.requests[1]), {on:true, duration_s:60, observe_only:false});
    assert.equal(h.el('followStart').disabled, true);
    assert.equal(h.el('followStop').disabled, true);
    assert.match(h.el('followStatus').textContent, /等待设备确认/);
    assert.equal(h.polls().length, 0);
    await reply(h.requests[1], running);
    assert.match(h.el('followStatus').textContent, /正在跟随.*59 秒/);
    assert.equal(h.el('followStart').disabled, true);
    assert.equal(h.el('followStop').disabled, false);
    assert.equal(h.polls().length, 1);
    assertNoControl(h);
});

test('observe-only mode, strict UI duration boundaries, stop and target telemetry', async () => {
    const h = await ready();
    for (const value of ['', '29', '121', '60.5', 'NaN']) {
        h.el('followDuration').value = value;
        h.el('followStart').dispatch('click');
        assert.equal(h.requests.length, 1);
        assert.match(h.el('followStatus').textContent, /30 至 120/);
    }
    h.el('followDuration').value = '120'; h.el('followObserve').checked = true;
    h.el('followStart').dispatch('click');
    assert.deepEqual(body(h.requests[1]), {on:true, duration_s:120, observe_only:true});
    await reply(h.requests[1], {...running, observe_only:true, state:'observing', found:true,
        cx:30, cy:45, area:800});
    assert.match(h.el('followStatus').textContent, /只检测不动车.*30, 45.*800/);
    h.el('followStop').dispatch('click');
    assert.deepEqual(body(h.requests[2]), {on:false});
    assert.equal(h.polls().length, 0);
    await reply(h.requests[2]);
    assert.equal(h.el('followStart').disabled, false);
    assert.match(h.el('followStatus').textContent, /已停止/);
    assert.equal(h.polls().length, 0);
    assertNoControl(h);
});

test('HTTP errors and invalid JSON are failures, including failed-start 409 board state', async () => {
    for (const status of [400, 409, 500, 503]) {
        const h = await ready();
        h.el('followStart').dispatch('click');
        await reply(h.requests[1], {...idle, error:'设备拒绝启动'}, status);
        assert.equal(h.el('followStatus').textContent, '设备拒绝启动');
        assert.equal(h.el('followStart').disabled, false);
        assert.equal(h.polls().length, 0);
        assertNoControl(h);
    }
    const h = await ready();
    h.el('followStart').dispatch('click');
    h.requests[1].resolve({ok:true, status:200, json:async () => { throw new Error('bad json'); }});
    await flush();
    assert.match(h.el('followStatus').textContent, /响应无效/);
    assert.equal(h.el('followStart').disabled, false);
    h.el('followStart').dispatch('click');
    await reply(h.requests[2], {available:true, running:true});
    assert.match(h.el('followStatus').textContent, /响应无效/);
    assert.equal(h.polls().length, 0);
});

test('8 second deadline bounds body reads; late responses cannot overwrite a newer stop', async () => {
    for (const abort of [true, false]) {
        const h = await ready({abort});
        h.el('followStart').dispatch('click');
        let resolveBody;
        h.requests[1].resolve({ok:true, status:200,
            json:() => new Promise(resolve => { resolveBody = resolve; })});
        await flush();
        h.fire(8000); await flush();
        assert.match(h.el('followStatus').textContent, /请求超时/);
        if (abort) assert.equal(h.requests[1].options.signal.aborted, true);
        assert.equal(h.el('followStop').disabled, false);
        h.el('followStop').dispatch('click');
        await reply(h.requests[2]);
        resolveBody(running); await flush();
        assert.match(h.el('followStatus').textContent, /已停止/);
        assert.equal(h.polls().length, 0);
        assert.equal(h.timers.size, 0);
    }
});

test('polls at most once a second while running and serializes poll/commands', async () => {
    const h = harness();
    await reply(h.requests[0], running);
    h.fire(1000);
    assert.equal(h.requests.length, 2);
    assert.equal(h.polls().length, 0);
    h.el('followStop').dispatch('click');
    assert.equal(h.requests.length, 2);
    await reply(h.requests[1], {...running, left_s:58});
    assert.equal(h.polls().length, 1);
    h.fire(1000);
    await reply(h.requests[2]);
    assert.equal(h.polls().length, 0);
});

test('visibility cancels polling and pending requests; resume reads without replay', async () => {
    const h = harness();
    await reply(h.requests[0], running);
    h.document.hidden = true; h.document.dispatch('visibilitychange');
    assert.equal(h.polls().length, 0);
    assert.equal(h.el('followStop').disabled, true);
    h.document.hidden = false; h.document.dispatch('visibilitychange');
    assert.equal(h.requests[1].options.method, undefined);
    await reply(h.requests[1]);
    h.el('followStart').dispatch('click');
    h.document.hidden = true; h.document.dispatch('visibilitychange');
    assert.equal(h.requests[2].options.signal.aborted, true);
    await reply(h.requests[2], running);
    assert.match(h.el('followStatus').textContent, /等待设备确认/);
    h.document.hidden = false; h.document.dispatch('visibilitychange');
    assert.equal(h.requests[3].options.method, undefined);
    await reply(h.requests[3]);
    assert.match(h.el('followStatus').textContent, /已停止/);
    assertNoControl(h);
});

test('page exit guards late results; bfcache restore reads fresh authoritative state', async () => {
    const h = await ready();
    h.el('followStart').dispatch('click');
    h.window.dispatch('pagehide');
    assert.equal(h.el('followStart').disabled, true);
    assert.equal(h.el('followStop').disabled, true);
    assert.equal(h.timers.size, 0);
    h.document.dispatch('visibilitychange');
    assert.equal(h.requests.length, 2);
    await reply(h.requests[1], running);
    assert.match(h.el('followStatus').textContent, /等待设备确认/);
    h.window.dispatch('pageshow');
    assert.equal(h.requests[2].options.method, undefined);
    await reply(h.requests[2]);
    assert.match(h.el('followStatus').textContent, /已停止/);
    assertNoControl(h);
});

test('network rejection releases pending; unsupported non-JSON responses retire feature', async () => {
    const h = await ready();
    h.el('followStart').dispatch('click');
    h.requests[1].reject(new Error('网络断开')); await flush();
    assert.equal(h.el('followStatus').textContent, '网络断开');
    assert.equal(h.el('followStart').disabled, false);
    assert.equal(h.timers.size, 0);
    h.el('followStart').dispatch('click');
    h.requests[2].resolve({ok:false, status:501, json:async () => { throw new Error('html'); }});
    await flush();
    assert.equal(h.el('followPanel').hidden, true);
    assert.equal(h.el('followStop').disabled, true);
    assert.equal(h.timers.size, 0);
});

test('follow API source contract has two bounded routes and strict schema before mutation', () => {
    const handler = source.slice(source.indexOf('esp_err_t WebServer::api_follow_handler'),
        source.indexOf('//  /api/max_speed'));
    assert.equal((source.match(/\.uri = "\/api\/follow"/g) || []).length, 2);
    assert.match(handler, /#if CONFIG_BOARD_TYPE_S3_ROBOT_V2/);
    assert.match(handler, /StartBoardGreenFollow && StopBoardGreenFollow && GetBoardGreenFollowState/);
    assert.match(handler, /constexpr size_t kMaxBody = 256/);
    assert.match(handler, /while \(received < req->content_len\)/);
    assert.match(handler, /n <= 0 \|\| esp_timer_get_time\(\) > deadline/);
    assert.match(handler, /memchr\(body, '\\0', received\)/);
    assert.match(handler, /cJSON_ParseWithLengthOpts\(body, received \+ 1, nullptr, true\)/);
    assert.match(handler, /cJSON_IsBool\(item\)/);
    assert.match(handler, /item->valuedouble >= 30/);
    assert.match(handler, /item->valuedouble <= 120 && item->valuedouble == item->valueint/);
    assert.match(handler, /!field \|\| \(seen & field\)/);
    assert.ok(handler.indexOf('if (!valid)') < handler.indexOf('!StartBoardGreenFollow('));
    assert.match(handler, /int duration_s = 60/);
    assert.match(handler, /bool observe_only = false/);
    assert.match(handler, /409 Conflict/);
    assert.match(handler, /const std::string snapshot\(state\)/);
    assert.doesNotMatch(handler, /StartControlMode|AudioBridge|IsSessionActive/);
    assert.match(handler, /server->IsControlMode\(\)/);
    assert.match(source, /void WebServer::StartControlMode\(\) \{\s*std::lock_guard<std::mutex> follow_admission\(green_follow_admission_mutex\);\s*StopBoardGreenFollowIfSupported\(\);/);
    assert.match(applicationSource, /extern "C" void OnVideoStreamActive\(bool active\)/);
    assert.match(applicationSource, /if \(active && StopBoardGreenFollow\) StopBoardGreenFollow\(\);\s*Application::GetInstance\(\)\.NotifyVideoStream\(active\);/);
});

test('runner status contract renders remaining time, found target and grid coordinates', async () => {
    const h = await ready();
    const state = {available:true, running:true, observe_only:false, state:'tracking',
        remaining_ms:12500, frame_age_ms:33, frames:40, found:true, acquired:true, near:false,
        cx:17, cy:22, area:512, bbox:{x:10, y:15, w:20, h:30}, steer:4, throttle:6,
        grid_w:80, grid_h:60, error:''};
    h.el('followStart').dispatch('click');
    await reply(h.requests[1], state);
    assert.match(h.el('followStatus').textContent, /剩余 13 秒/);
    assert.match(h.el('followStatus').textContent, /17, 22.*512/);
});

test('generated gzip matches complete raw page', () => {
    const header = fs.readFileSync(path.join(root, 'main/web_server/gzip_html.h'), 'utf8');
    const array = header.match(/kIndexHtmlGz\[\]\s*=\s*\{([^}]+)\}/)[1];
    const bytes = Buffer.from(Array.from(array.matchAll(/0x([\da-f]{2})/gi), m => parseInt(m[1], 16)));
    assert.equal(zlib.gunzipSync(bytes).toString('utf8'), html);
});

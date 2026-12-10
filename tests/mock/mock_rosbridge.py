"""[테스트 전용] Mock rosbridge 서버 (실제 로봇 대신 127.0.0.1 에서 동작).

rosbridge v2 프로토콜 중 advertise / unadvertise / publish / subscribe / unsubscribe 만 구현.
- 받은 모든 publish 를 JSON Lines 로그(--log)에 기록 (시간, 클라이언트 번호, 토픽, 메시지)
- 로봇 쪽 gesture_pick.py 를 흉내냄: /gesture 로 색이 오면 /gesture_pick/status 회신
    --pick-behavior done      : busy -> (pick-delay 초 후) done:<색>
    --pick-behavior failed    : busy -> failed:<색>
    --pick-behavior silent    : 어떤 명령에도 응답 없음 (로봇 쪽 gesture_pick 노드가 꺼진 상황, cancel 도 무응답)
    --pick-behavior busy_only : busy 만 보내고 끝을 안 알림 (물체를 못 찾는 상황)
  cancel 수신 시: 작업 중이면 canceled (실제 코드처럼 작업 중이 아니어도 canceled 발행)
  작업 중 색 요청이 또 오면 rejected:busy
- --drop-after N : 서버 시작 N초 후 모든 연결을 강제로 끊고 종료 (통신 끊김 테스트)
- --drop-on-gesture N : 첫 색 명령을 받고 N초 후 연결을 끊고 종료 (작업 도중 통신 끊김)
- --start-busy : 로봇이 이미 다른 작업 중인 상태로 시작 (rejected:busy 테스트)
- --bind 는 항상 127.0.0.1 (외부 노출 금지)
"""
import argparse
import json
import sys
import threading
import time

from autobahn.twisted.websocket import WebSocketServerFactory, WebSocketServerProtocol
from twisted.internet import reactor

ap = argparse.ArgumentParser()
ap.add_argument('--port', type=int, default=9090)
ap.add_argument('--log', required=True)
ap.add_argument('--pick-behavior', default='done', choices=['done', 'failed', 'silent', 'busy_only'])
ap.add_argument('--pick-delay', type=float, default=3.0)
ap.add_argument('--drop-after', type=float, default=0.0)
ap.add_argument('--drop-on-gesture', type=float, default=0.0)
ap.add_argument('--start-busy', action='store_true', help='로봇이 이미 다른 작업 중인 상태로 시작')
args = ap.parse_args()

T0 = time.time()
LOG = open(args.log, 'a', buffering=1)
CLIENTS = []
SUBS = {}  # topic -> set(protocol)
STATE = {'running': False, 'color': None, 'token': 0}
LOCK = threading.Lock()
if args.start_busy:
    STATE.update(running=True, color='red', token=1)


def log(kind, **kw):
    rec = {'t': round(time.time() - T0, 3), 'kind': kind}
    rec.update(kw)
    LOG.write(json.dumps(rec, ensure_ascii=False) + '\n')


def deliver(topic, msg):
    payload = json.dumps({'op': 'publish', 'topic': topic, 'msg': msg}).encode('utf8')
    for p in list(SUBS.get(topic, ())):
        p.sendMessage(payload, False)
    log('robot_out', topic=topic, msg=msg)


def robot_status(text):
    reactor.callFromThread(deliver, '/gesture_pick/status', {'data': text})


def on_gesture(cmd):
    """gesture_pick.py 의 gesture_cb 흉내."""
    if args.pick_behavior == 'silent':
        return
    if args.drop_on_gesture > 0 and cmd in ('red', 'green', 'blue') and not STATE.get('drop_armed'):
        STATE['drop_armed'] = True
        reactor.callFromThread(reactor.callLater, args.drop_on_gesture, drop_all)
    if cmd == 'cancel':
        with LOCK:
            STATE['running'] = False
            STATE['token'] += 1
        robot_status('canceled')
        return
    if cmd in ('red', 'green', 'blue'):
        with LOCK:
            if STATE['running']:
                busy = True
            else:
                busy = False
                STATE['running'] = True
                STATE['color'] = cmd
                STATE['token'] += 1
                token = STATE['token']
        if busy:
            robot_status('rejected:busy')
            return
        robot_status(f'busy:{cmd}')
        if args.pick_behavior == 'busy_only':
            return

        def finish():
            time.sleep(args.pick_delay)
            with LOCK:
                if STATE['token'] != token or not STATE['running']:
                    return
                STATE['running'] = False
            robot_status(('done:' if args.pick_behavior == 'done' else 'failed:') + cmd)
        threading.Thread(target=finish, daemon=True).start()


class Proto(WebSocketServerProtocol):
    def onOpen(self):
        CLIENTS.append(self)
        self.cid = len(CLIENTS)
        log('connect', client=self.cid, peer=self.peer)

    def onClose(self, wasClean, code, reason):
        log('disconnect', client=getattr(self, 'cid', None), code=code)
        for s in SUBS.values():
            s.discard(self)

    def onMessage(self, payload, isBinary):
        try:
            m = json.loads(payload.decode('utf8'))
        except Exception:
            log('bad_json', client=self.cid)
            return
        op = m.get('op')
        topic = m.get('topic')
        if op == 'publish':
            log('publish', client=self.cid, topic=topic, msg=m.get('msg'))
            if topic == '/gesture':
                threading.Thread(target=on_gesture, args=(m['msg'].get('data', ''),), daemon=True).start()
        elif op == 'subscribe':
            SUBS.setdefault(topic, set()).add(self)
            log('subscribe', client=self.cid, topic=topic, type=m.get('type'))
        elif op == 'unsubscribe':
            SUBS.get(topic, set()).discard(self)
            log('unsubscribe', client=self.cid, topic=topic)
        elif op in ('advertise', 'unadvertise'):
            log(op, client=self.cid, topic=topic, type=m.get('type'))
        else:
            log('other_op', client=self.cid, op=op)


def drop_all():
    log('drop_all')
    for c in list(CLIENTS):
        try:
            c.dropConnection(abort=True)
        except Exception:
            pass
    reactor.stop()


factory = WebSocketServerFactory(f'ws://127.0.0.1:{args.port}')
factory.protocol = Proto
reactor.listenTCP(args.port, factory, interface='127.0.0.1')
if args.drop_after > 0:
    reactor.callLater(args.drop_after, drop_all)
log('server_start', port=args.port, behavior=args.pick_behavior)
sys.stderr.write(f'[MOCK] rosbridge mock on 127.0.0.1:{args.port} behavior={args.pick_behavior}\n')
reactor.run()

"""[테스트 전용] 네트워크 보호장치 (팀 코드는 수정하지 않고 감싸서 실행).

- socket.connect / create_connection 을 감싸서 127.0.0.1(loopback) 이외의 주소로는
  절대 연결하지 못하게 막는다. -> 실제 로봇(192.168.100.2)으로 모터 명령이 나갈 수 없음.
- roslibpy.Ros 를 감싸서 host 인자를 강제로 127.0.0.1(Mock rosbridge)로 바꾼다.
  pick_place_node.py 는 IP가 코드에 하드코딩되어 있어 이 방법으로만 Mock에 연결 가능.

사용법:  python net_guard.py <대상 스크립트> [인자...]
환경변수: MOCK_PORT (기본 9090)
"""
import ipaddress
import os
import runpy
import socket
import sys

MOCK_HOST = '127.0.0.1'
MOCK_PORT = int(os.environ.get('MOCK_PORT', '9090'))
BLOCKED = []


def _is_loopback(addr):
    try:
        host = addr[0] if isinstance(addr, tuple) else addr
        if isinstance(host, str) and host in ('localhost',):
            return True
        return ipaddress.ip_address(host).is_loopback
    except Exception:
        # AF_UNIX 등 경로형 주소는 로컬 IPC이므로 허용
        return not isinstance(addr, tuple)


_orig_connect = socket.socket.connect
_orig_connect_ex = socket.socket.connect_ex


def _guard(addr):
    if self_family_inet(addr) and not _is_loopback(addr):
        BLOCKED.append(addr)
        sys.stderr.write(f'[NET-GUARD] 차단됨: {addr}\n')
        raise ConnectionRefusedError(f'[NET-GUARD] non-loopback connect blocked: {addr}')


def self_family_inet(addr):
    return isinstance(addr, tuple)


def guarded_connect(self, addr):
    _guard(addr)
    return _orig_connect(self, addr)


def guarded_connect_ex(self, addr):
    _guard(addr)
    return _orig_connect_ex(self, addr)


socket.socket.connect = guarded_connect
socket.socket.connect_ex = guarded_connect_ex

try:
    import roslibpy  # noqa: E402

    _OrigRos = roslibpy.Ros

    class GuardedRos(_OrigRos):
        def __init__(self, host, port=None, *args, **kwargs):
            sys.stderr.write(f'[NET-GUARD] roslibpy.Ros({host}:{port}) -> {MOCK_HOST}:{MOCK_PORT} 로 강제 변경\n')
            super().__init__(MOCK_HOST, MOCK_PORT, *args, **kwargs)

    roslibpy.Ros = GuardedRos
except ImportError:
    pass

if __name__ == '__main__':
    target = sys.argv[1]
    sys.argv = sys.argv[1:]
    sys.path.insert(0, os.path.dirname(os.path.abspath(target)))
    runpy.run_path(target, run_name='__main__')
